import CMuJoCo
import Foundation
import RMMath
import ReachyMiniAssets
import ReachyMiniDaemon
import ReachyMiniProtocol

// Port of daemon/backend/mujoco/backend.py @ 03fc795, headless. Links the
// exact libmujoco 3.3.0 binary the Python daemon's wheel ships (see
// Scripts/setup_mujoco.sh), loading the same vendored MJCF scene.
//
// Conventions preserved from upstream:
// - antennas: MuJoCo qpos/ctrl carry the NEGATED protocol values, actuator
//   order [right_antenna, left_antenna] (the last two actuators);
// - the published head pose comes from the sim's "head" site (ground truth),
//   not from FK, with the 0.177 m z offset removed;
// - startup: settle 100 steps with robot self-collisions disabled, enable,
//   settle 100 more, then seed IK/FK state with 20 iterations.

public final class MuJoCoBackend: Backend, @unchecked Sendable {
    public enum MuJoCoError: Error {
        case loadFailed(String)
        case siteNotFound(String)
    }

    let model: UnsafeMutablePointer<mjModel>
    let data: UnsafeMutablePointer<mjData>
    /// Guards mjData between the physics thread and state accessors.
    let mjLock = NSLock()

    let headSiteID: Int32
    let jointNames: [String]
    let jointQposAddr: [Int]
    var collisionDisabledGeoms: [Int] = []

    public let decimation = 10  // 500 Hz physics -> 50 Hz control
    public let headless = true

    private let motorMode = Mutex(MotorControlMode.enabled)

    public init(scene: String = "empty") throws {
        let scenePath = ReachyMiniAssets.descriptionsURL
            .appending(path: "reachy_mini/mjcf/scenes/\(scene).xml").path

        var errorBuffer = [CChar](repeating: 0, count: 1024)
        guard let model = mj_loadXML(scenePath, nil, &errorBuffer, 1024) else {
            throw MuJoCoError.loadFailed(String(cString: errorBuffer))
        }
        self.model = model
        guard let data = mj_makeData(model) else {
            mj_deleteModel(model)
            throw MuJoCoError.loadFailed("mj_makeData failed")
        }
        self.data = data

        model.pointee.opt.timestep = 0.002  // 500 Hz physics

        headSiteID = mj_name2id(model, Int32(mjOBJ_SITE.rawValue), "head")
        guard headSiteID >= 0 else {
            throw MuJoCoError.siteNotFound("head")
        }

        // Actuator names define the joint order (yaw_body, stewart_1..6,
        // right_antenna, left_antenna).
        var names: [String] = []
        var qposAddr: [Int] = []
        for i in 0..<Int(model.pointee.nu) {
            guard let cName = mj_id2name(model, Int32(mjOBJ_ACTUATOR.rawValue), Int32(i)) else {
                continue
            }
            let name = String(cString: cName)
            names.append(name)
            let jointID = mj_name2id(model, Int32(mjOBJ_JOINT.rawValue), name)
            qposAddr.append(Int(model.pointee.jnt_qposadr[Int(jointID)]))
        }
        jointNames = names
        jointQposAddr = qposAddr

        try super.init()

        // Disable unnamed colliding geoms for smoother initialization
        // (named geoms like duck_geom / table_top_collision stay on).
        for i in 0..<Int(model.pointee.ngeom) where model.pointee.geom_contype[i] != 0 {
            if mj_id2name(model, Int32(mjOBJ_GEOM.rawValue), Int32(i)) == nil {
                collisionDisabledGeoms.append(i)
                model.pointee.geom_contype[i] = 0
                model.pointee.geom_conaffinity[i] = 0
            }
        }
    }

    deinit {
        mj_deleteData(data)
        mj_deleteModel(model)
    }

    // MARK: - Run loop

    public override func run() throws {
        // Real-robot antennas convention is [right, left]; in the MuJoCo
        // model the values are negated: flipped sleep values + negation give
        // the correct startup configuration (see upstream comment).
        let sleepAntennasMJ = [
            Backend.sleepAntennasJointPositions[1],
            Backend.sleepAntennasJointPositions[0],
        ]
        let initialQpos = Backend.sleepHeadJointPositions + sleepAntennasMJ

        mjLock.withLock {
            for (value, addr) in zip(initialQpos, jointQposAddr) {
                data.pointee.qpos[addr] = value
            }
            for (i, value) in initialQpos.enumerated() {
                data.pointee.ctrl[i] = value
            }
            mj_forward(model, data)
            for _ in 0..<100 {
                mj_step(model, data)
            }
            for i in collisionDisabledGeoms {
                model.pointee.geom_contype[i] = 1
                model.pointee.geom_conaffinity[i] = 1
            }
            for _ in 0..<100 {
                mj_step(model, data)
            }
            mj_step(model, data)
        }

        // Seed IK/FK internal state at the settled configuration so the
        // robot doesn't jump on the first target (upstream uses 20 iters).
        _ = headKinematics.ik(pose: getMJPresentHeadPose())
        headKinematics.resetForwardKinematics(headPose: getMJPresentHeadPose())
        _ = headKinematics.fk(jointAngles: getPresentHeadJointPositions(), noIterations: 20)

        var step = 1
        let timestep = model.pointee.opt.timestep

        while !shouldStop.isSet {
            let startT = Date()

            if step % decimation == 0 {
                let headJoints = getPresentHeadJointPositions()
                let antennas = getPresentAntennaJointPositions()

                // FK (and current state) from measured joints, then override
                // the pose with the sim's ground truth like upstream.
                updateHeadKinematicsModel(
                    headJointPositions: headJoints,
                    antennasJointPositions: antennas
                )
                overrideCurrentHeadPose(getMJPresentHeadPose())

                if isIKRequired {
                    do {
                        try updateTargetHeadJointsFromIK()
                    } catch {
                        logger.warning("IK error: \(error)")
                    }
                }

                let (targetHead, targetAntennas) = targetJointSnapshot()
                mjLock.withLock {
                    if let targetHead {
                        for (i, value) in targetHead.prefix(7).enumerated() {
                            data.pointee.ctrl[i] = value
                        }
                    }
                    if let targetAntennas, targetAntennas.count == 2 {
                        let n = Int(model.pointee.nu)
                        data.pointee.ctrl[n - 2] = -targetAntennas[0]
                        data.pointee.ctrl[n - 1] = -targetAntennas[1]
                    }
                }

                publishStateTick(headJoints: headJoints, antennas: antennas)
            }

            mjLock.withLock {
                mj_step(model, data)
            }

            let took = Date().timeIntervalSince(startT)
            if timestep - took > 0 {
                Thread.sleep(forTimeInterval: timestep - took)
            }
            step += 1
        }
    }

    /// Head pose from the sim "head" site, z offset removed (4x4, row-major
    /// semantics identical to upstream's site_xmat reshape).
    public func getMJPresentHeadPose() -> Matrix4 {
        mjLock.withLock {
            var pose = Matrix4.identity
            let base = Int(headSiteID) * 9
            for r in 0..<3 {
                for c in 0..<3 {
                    pose[r, c] = data.pointee.site_xmat[base + r * 3 + c]
                }
            }
            let posBase = Int(headSiteID) * 3
            pose[0, 3] = data.pointee.site_xpos[posBase]
            pose[1, 3] = data.pointee.site_xpos[posBase + 1]
            pose[2, 3] = data.pointee.site_xpos[posBase + 2] - 0.177
            return pose
        }
    }

    public override func getStatus() -> BackendStatus {
        .sim(SimBackendStatus(motorControlMode: getMotorControlMode()))
    }

    public override func getPresentHeadJointPositions() -> [Double] {
        mjLock.withLock {
            jointQposAddr.prefix(7).map { data.pointee.qpos[$0] }
        }
    }

    public override func getPresentAntennaJointPositions() -> [Double] {
        mjLock.withLock {
            jointQposAddr.suffix(2).map { -data.pointee.qpos[$0] }
        }
    }

    public override func getMotorControlMode() -> MotorControlMode {
        motorMode.withLock { $0 }
    }

    public override func setMotorControlMode(_ mode: MotorControlMode) throws {
        // Upstream MuJoCo backend ignores mode changes (always enabled);
        // we remember the value only for status reporting parity.
        motorMode.withLock { $0 = mode }
    }

    public override func setMotorTorqueIDs(_ ids: [String], on: Bool) {
        // No-op in simulation (upstream behavior).
    }

    /// Number of active contacts involving robot geoms — used by the sim
    /// gauntlet's "the head never crashes into the body" assertion.
    public func activeContactCount() -> Int {
        mjLock.withLock { Int(data.pointee.ncon) }
    }
}
