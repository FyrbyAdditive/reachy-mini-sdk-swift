import Foundation
import RMMath

// Port of reachy_mini/kinematics/analytical_kinematics.py @ 03fc795.

/// `SLEEP_HEAD_POSE` (duplicated in analytical_kinematics.py, used to seed
/// the FK state at startup).
public let sleepHeadPose = Matrix4(rowMajor: [
    [0.911, 0.004, 0.413, -0.021],
    [-0.004, 1.0, -0.001, 0.001],
    [-0.413, -0.001, 0.911, -0.044],
    [0.0, 0.0, 0.0, 1.0],
])

/// Reachy Mini analytical kinematics: closed-form IK plus Newton FK over the
/// Stewart platform, with the safety yaw clamps used in `automatic_body_yaw`
/// mode (relative yaw 65 deg, body yaw 160 deg — mechanical limits).
public final class AnalyticalKinematics {
    public static let maxRelativeYaw = 65.0 * Double.pi / 180.0
    public static let maxBodyYaw = 160.0 * Double.pi / 180.0

    public var automaticBodyYaw: Bool
    public let headZOffset: Double
    let kin: StewartKinematics

    public convenience init(automaticBodyYaw: Bool = true, dataURL: URL) throws {
        try self.init(automaticBodyYaw: automaticBodyYaw, data: KinematicsData.load(from: dataURL))
    }

    public init(automaticBodyYaw: Bool = true, data: KinematicsData) {
        self.automaticBodyYaw = automaticBodyYaw
        self.headZOffset = data.headZOffset
        self.kin = StewartKinematics(motorArmLength: data.motorArmLength, rodLength: data.rodLength)

        for motor in data.motors {
            kin.addBranch(
                branchPlatform: Vector3(motor.branchPosition[0], motor.branchPosition[1], motor.branchPosition[2]),
                // The JSON stores T_motor_world; the wrapper inverts it.
                tWorldMotor: Matrix4(rowMajor: motor.tMotorWorld).inverse(),
                solution: motor.solution != 0 ? 1.0 : -1.0
            )
        }

        var seed = sleepHeadPose
        seed[2, 3] += headZOffset
        kin.resetForwardKinematics(tWorldPlatform: seed)
    }

    /// Inverse kinematics for a head pose (z offset applied internally).
    /// Returns 7 joint angles: [bodyYaw, stewart1...stewart6]. Unreachable
    /// poses produce NaN entries (see StewartKinematics.inverseKinematics).
    public func ik(pose: Matrix4, bodyYaw: Double = 0.0) -> [Double] {
        var p = pose
        p[2, 3] += headZOffset

        if automaticBodyYaw {
            // Modulates body yaw to stay within mechanical limits, and keeps
            // the head-to-body relative yaw within its limit.
            return kin.inverseKinematicsSafe(
                tWorldPlatform: p,
                bodyYaw: bodyYaw,
                maxRelativeYaw: Self.maxRelativeYaw,
                maxBodyYaw: Self.maxBodyYaw
            )
        } else {
            // Direct solution with the body yaw as given.
            let stewart = kin.inverseKinematics(tWorldPlatform: p, bodyYaw: bodyYaw)
            return [bodyYaw] + stewart
        }
    }

    /// Forward kinematics for [bodyYaw, stewart1...stewart6] (7 angles).
    /// Newton-iterates `noIterations` times, re-seeding and perturbing if the
    /// converged head is not upright (roll/pitch beyond 90 deg) — a faithful
    /// port of the wrapper's recompute loop.
    public func fk(jointAngles: [Double], noIterations: Int = 3) -> Matrix4 {
        precondition(jointAngles.count == 7, "expected 7 joint angles")
        precondition(noIterations >= 1, "noIterations must be at least 1")

        var bodyYaw = jointAngles[0]
        var angles = Array(jointAngles[1...])

        var tWorldPlatform = Matrix4.identity
        var ok = false
        while !ok {
            for _ in 0..<noIterations {
                tWorldPlatform = kin.forwardKinematics(jointAngles: angles, bodyYaw: bodyYaw)
            }
            let (roll, pitch, _) = Rotation3.eulerXYZ(from: tWorldPlatform.rotation)
            let rollDeg = roll * 180.0 / .pi
            let pitchDeg = pitch * 180.0 / .pi
            if !(rollDeg > 90 || rollDeg < -90 || pitchDeg > 90 || pitchDeg < -90) {
                ok = true
            } else {
                // Head is not upright: nudge and re-seed, like upstream.
                bodyYaw += 0.001
                angles = angles.map { $0 + 0.001 }
                var tmp = Matrix4.identity
                tmp[2, 3] += headZOffset
                kin.resetForwardKinematics(tWorldPlatform: tmp)
            }
        }

        var result = tWorldPlatform
        result[2, 3] -= headZOffset
        return result
    }

    public func resetForwardKinematics(headPose: Matrix4) {
        var p = headPose
        p[2, 3] += headZOffset
        kin.resetForwardKinematics(tWorldPlatform: p)
    }
}
