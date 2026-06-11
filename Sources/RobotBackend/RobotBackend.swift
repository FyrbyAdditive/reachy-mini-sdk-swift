import DynamixelProtocol
import Foundation
import MotorController
import RMMath
import ReachyMiniDaemon
import ReachyMiniProtocol

// Port of daemon/backend/robot/backend.py @ 03fc795 — the real-hardware
// backend: 50 Hz control loop over ReachyMiniControlLoop, IK pipeline,
// pin-targets-before-torque-enable, 1 s communication watchdog, 1 Hz
// hardware error checks. Gravity compensation requires the Placo engine
// upstream and is rejected the same way here (analytical engine only).

public final class RobotBackend: Backend, @unchecked Sendable {
    public let controlLoopFrequency = 50.0
    let hardwareErrorCheckPeriod: TimeInterval

    var controlLoop: ReachyMiniControlLoop?
    let robotState = Mutex(RobotMutableState())

    struct RobotMutableState {
        var motorControlMode: MotorControlMode = .disabled
        var torqueEnabled = false
        var lastAlive: Double?
        var currentHeadOperationMode = -1
        var currentAntennasOperationMode = -1
        var statsTimestamps: [Double] = []
        var nbError = 0
        var controlLoopStats: [String: JSONValue] = [:]
    }

    public enum RobotBackendError: Error, CustomStringConvertible {
        case noResponse
        case gravityCompensationUnsupported

        public var description: String {
            switch self {
            case .noResponse:
                return "No response from the robot's motor for the last second."
            case .gravityCompensationUnsupported:
                return "Gravity compensation mode is only supported with the Placo kinematics engine."
            }
        }
    }

    /// Open the bus and start the motor control loop (50 Hz reads).
    public convenience init(
        serialPort: String,
        hardwareErrorCheckFrequency: Double = 1.0
    ) throws {
        let loop = try ReachyMiniControlLoop(
            serialPort: serialPort,
            readPositionLoopPeriod: 1.0 / 50.0,
            statsPubPeriod: 1.0,
            readAllowedRetries: 5
        )
        try self.init(controlLoop: loop, hardwareErrorCheckFrequency: hardwareErrorCheckFrequency)
    }

    /// Test entry point: inject a control loop running on a mock transport.
    public init(
        controlLoop: ReachyMiniControlLoop,
        hardwareErrorCheckFrequency: Double = 1.0
    ) throws {
        precondition(hardwareErrorCheckFrequency > 0,
                     "hardware_error_check_frequency must be positive and non-zero (Hz).")
        self.hardwareErrorCheckPeriod = 1.0 / hardwareErrorCheckFrequency
        self.controlLoop = controlLoop
        try super.init()

        // Infer the motor control mode from the live torque/mode state.
        let torque = (try? controlLoop.isTorqueEnabled()) ?? false
        let mode: MotorControlMode
        if !torque {
            mode = .disabled
        } else {
            let opMode = (try? controlLoop.getControlMode()) ?? 3
            mode = opMode == 1 ? .gravityCompensation : .enabled
        }
        robotState.withLock { s in
            s.motorControlMode = mode
            s.torqueEnabled = mode != .disabled
        }
        logger.info("Motor control mode: \(mode.rawValue)")
    }

    // MARK: - Control loop

    public override func run() throws {
        guard let c = controlLoop else {
            preconditionFailure("Motor controller not initialized or already closed.")
        }
        let period = 1.0 / controlLoopFrequency

        // Initial FK convergence so wake_up starts from the true pose.
        let (headPositions, antennas) = getAllJointPositions()
        updateHeadKinematicsModel(headJointPositions: headPositions, antennasJointPositions: antennas)
        let initialPose = headKinematics.fk(jointAngles: headPositions, noIterations: 20)
        overrideCurrentHeadPose(initialPose)
        _ = headKinematics.ik(pose: initialPose)

        var statsRecordT0 = Date()
        var lastHardwareErrorCheck = Date()

        while !shouldStop.isSet {
            let startT = Date()
            robotState.withLock { $0.statsTimestamps.append(startT.timeIntervalSince1970) }

            do {
                try update(c, statsRecordT0: &statsRecordT0, lastHardwareErrorCheck: &lastHardwareErrorCheck)
            } catch {
                self.error = String(describing: error)
                logger.error("No response from the robot for the last second, stopping.")
                throw error
            }

            let took = Date().timeIntervalSince(startT)
            let sleepTime = max(period - took, 0.001)
            if period - took < 0 {
                logger.debug("Control loop took too long: \(took * 1000) ms")
            }
            Thread.sleep(forTimeInterval: sleepTime)
        }
    }

    private func update(
        _ c: ReachyMiniControlLoop,
        statsRecordT0: inout Date,
        lastHardwareErrorCheck: inout Date
    ) throws {
        let (torqueEnabled, headOpMode, antennasOpMode) = robotState.withLock {
            ($0.torqueEnabled, $0.currentHeadOperationMode, $0.currentAntennasOperationMode)
        }

        if torqueEnabled {
            let (targetHead, targetAntennas) = targetJointSnapshot()
            if headOpMode != 0 {  // position control
                if let targetHead {
                    c.pushCommand(.setStewartPlatformPosition(Array(targetHead[1...6])))
                    c.pushCommand(.setBodyRotation(targetHead[0]))
                }
            }
            // torque-control current path requires Placo gravity comp: not ported.
            if antennasOpMode != 0, let targetAntennas {
                c.pushCommand(.setAntennasPositions(targetAntennas))
            }
        }

        if hasStatePublishers {
            do {
                // getLastPosition throws on communication loss.
                _ = try c.getLastPosition()
                let (headPositions, antennaPositions) = getAllJointPositions()

                updateHeadKinematicsModel(
                    headJointPositions: headPositions,
                    antennasJointPositions: antennaPositions
                )

                if isIKRequired {
                    do {
                        try updateTargetHeadJointsFromIK()
                    } catch {
                        logger.warning("IK error: \(error)")
                    }
                }

                if !isShuttingDown {
                    publishStateTick(headJoints: headPositions, antennas: antennaPositions)
                } else {
                    ready.set()
                }

                robotState.withLock { $0.lastAlive = Date().timeIntervalSince1970 }
            } catch {
                // Communication error this tick: count it; trip the 1 s watchdog.
                let lastAlive = robotState.withLock { s -> Double? in
                    s.nbError += 1
                    return s.lastAlive
                }
                if let lastAlive, lastAlive + 1 < Date().timeIntervalSince1970 {
                    throw RobotBackendError.noResponse
                }
                if lastAlive == nil {
                    throw RobotBackendError.noResponse
                }
            }

            if Date().timeIntervalSince(statsRecordT0) > 1.0 {
                robotState.withLock { s in
                    let timestamps = s.statsTimestamps
                    if timestamps.count > 2 {
                        var meanFreq = 0.0
                        var maxInterval = 0.0
                        for i in 1..<timestamps.count {
                            let dt = timestamps[i] - timestamps[i - 1]
                            meanFreq += 1.0 / dt
                            maxInterval = max(maxInterval, dt)
                        }
                        s.controlLoopStats = [
                            "mean_control_loop_frequency": .number(meanFreq / Double(timestamps.count - 1)),
                            "max_control_loop_interval": .number(maxInterval),
                            "nb_error": .number(Double(s.nbError)),
                        ]
                    }
                    s.statsTimestamps.removeAll()
                    s.nbError = 0
                }
                statsRecordT0 = Date()
            }

            if Date().timeIntervalSince(lastHardwareErrorCheck) > hardwareErrorCheckPeriod {
                let errors = readHardwareErrors()
                for (motorName, motorErrors) in errors {
                    logger.error("Motor '\(motorName)' hardware errors: \(motorErrors)")
                }
                lastHardwareErrorCheck = Date()
            }
        }
    }

    public override func close() {
        controlLoop?.close()
        controlLoop = nil
        super.close()
    }

    public override func getStatus() -> BackendStatus {
        let (mode, lastAlive, stats) = robotState.withLock {
            ($0.motorControlMode, $0.lastAlive, $0.controlLoopStats)
        }
        return .robot(RobotBackendStatus(
            ready: ready.isSet,
            motorControlMode: mode,
            lastAlive: lastAlive,
            controlLoopStats: stats,
            error: error
        ))
    }

    // MARK: - Joint state

    public func getAllJointPositions() -> (head: [Double], antennas: [Double]) {
        guard let c = controlLoop, let positions = try? c.getLastPosition() else {
            return ([Double](repeating: 0, count: 7), [0, 0])
        }
        return ([positions.bodyYaw] + positions.stewart, positions.antennas)
    }

    public override func getPresentHeadJointPositions() -> [Double] {
        getAllJointPositions().head
    }

    public override func getPresentAntennaJointPositions() -> [Double] {
        getAllJointPositions().antennas
    }

    // MARK: - Torque / modes (the anti-snap sequencing lives here)

    /// Enable motor torque; PINS ALL TARGETS TO THE PRESENT POSE FIRST so
    /// torque-on cannot snap the head to a stale target. Order (enforced by
    /// tests): write present positions as goals, then enable torque.
    public func enableMotors() {
        guard let c = controlLoop, let motorPos = try? c.getLastPosition() else { return }
        let presentHeadJoints = [motorPos.bodyYaw] + motorPos.stewart
        let presentAntennas = motorPos.antennas

        // Setter clears ikRequired so the next IK tick can't overwrite the pin.
        setTargetHeadJointPositions(presentHeadJoints)
        setTargetAntennaJointPositions(presentAntennas)
        // Keep the Cartesian target consistent so a later body_yaw-only
        // setTarget can't re-arm IK against a stale pose.
        alignCartesianTarget(bodyYaw: motorPos.bodyYaw)

        let (headOpMode, antennasOpMode) = robotState.withLock {
            ($0.currentHeadOperationMode, $0.currentAntennasOperationMode)
        }
        if headOpMode != 0 {
            c.pushCommand(.setStewartPlatformPosition(motorPos.stewart))
            c.pushCommand(.setBodyRotation(motorPos.bodyYaw))
        }
        if antennasOpMode != 0 {
            c.pushCommand(.setAntennasPositions(presentAntennas))
        }
        c.pushCommand(.enableTorque)
        robotState.withLock { $0.torqueEnabled = true }
    }

    public func disableMotors() {
        controlLoop?.pushCommand(.disableTorque)
        robotState.withLock { $0.torqueEnabled = false }
    }

    public override func getMotorControlMode() -> MotorControlMode {
        robotState.withLock { $0.motorControlMode }
    }

    public override func setMotorControlMode(_ mode: MotorControlMode) throws {
        let current = getMotorControlMode()
        guard mode != current else { return }

        switch mode {
        case .enabled:
            if current == .gravityCompensation {
                disableMotors()
                setHeadOperationMode(3)
                setAntennasOperationMode(3)
            }
            enableMotors()
        case .disabled:
            disableMotors()
        case .gravityCompensation:
            // Upstream requires the Placo engine; the analytical port rejects
            // it identically.
            throw RobotBackendError.gravityCompensationUnsupported
        }
        robotState.withLock { $0.motorControlMode = mode }
    }

    public override func setMotorTorqueIDs(_ ids: [String], on: Bool) {
        guard let c = controlLoop, !ids.isEmpty else { return }
        let intIDs = ids.compactMap { motorNameToID[$0] }
        if on {
            c.pushCommand(.enableTorqueOnIDs(intIDs))
        } else {
            c.pushCommand(.disableTorqueOnIDs(intIDs))
        }
    }

    /// Change the Stewart-platform operating mode (0 torque / 3 position /
    /// 5 current-based position), pinning positions when leaving torque mode.
    public func setHeadOperationMode(_ mode: Int) {
        guard let c = controlLoop, [0, 3, 5].contains(mode) else { return }
        let torqueEnabled = robotState.withLock { $0.torqueEnabled }
        if torqueEnabled {
            c.pushCommand(.enableStewartPlatform(false))
        }
        c.pushCommand(.setStewartPlatformOperatingMode(UInt8(mode)))
        if mode != 0 {
            if let motorPos = try? c.getLastPosition() {
                setTargetHeadJointPositions([motorPos.bodyYaw] + motorPos.stewart)
                c.pushCommand(.setStewartPlatformPosition(motorPos.stewart))
                c.pushCommand(.setBodyRotation(motorPos.bodyYaw))
            }
            c.pushCommand(.enableBodyRotation(true))
            c.pushCommand(.setBodyRotationOperatingMode(0))
        } else {
            c.pushCommand(.enableBodyRotation(false))
        }
        if torqueEnabled {
            c.pushCommand(.enableStewartPlatform(true))
        }
        robotState.withLock { $0.currentHeadOperationMode = mode }
    }

    public func setAntennasOperationMode(_ mode: Int) {
        guard let c = controlLoop, [0, 3, 5].contains(mode) else { return }
        let changed = robotState.withLock { $0.currentAntennasOperationMode != mode }
        guard changed else { return }
        if mode != 0 {
            if let motorPos = try? c.getLastPosition() {
                setTargetAntennaJointPositions(motorPos.antennas)
                c.pushCommand(.setAntennasPositions(motorPos.antennas))
            }
            c.pushCommand(.enableAntennas(true))
        } else {
            c.pushCommand(.enableAntennas(false))
        }
        robotState.withLock { $0.currentAntennasOperationMode = mode }
    }

    public override func writeRawPacket(_ packet: [UInt8]) throws -> [UInt8] {
        guard let c = controlLoop else {
            throw BackendError.notSupported("motor controller closed")
        }
        let box = RawReplyBox()
        c.pushCommand(.writeRawPacket(packet: packet) { box.deliver($0) })
        guard let reply = box.wait(timeout: 1.0) else {
            throw BackendError.notSupported("raw packet write failed")
        }
        return reply
    }

    // MARK: - Hardware errors (1 Hz checks, port of read_hardware_errors)

    public func readHardwareErrors() -> [String: [String]] {
        guard let c = controlLoop else { return [:] }
        var errors: [String: [String]] = [:]
        for (name, id) in motorNameToID {
            guard let errByte = try? c.asyncReadRawBytes(id: id, addr: 70, length: 1),
                  errByte.count == 1
            else {
                continue
            }
            var decoded = XL330HardwareError(rawValue: errByte[0]).descriptions
            if decoded.contains("Input voltage error") {
                // Verify against the live voltage; <= 7.8 V means false positive.
                if let voltBytes = try? c.asyncReadRawBytes(id: id, addr: 144, length: 2), voltBytes.count == 2 {
                    let raw = Int16(bitPattern: UInt16(voltBytes[0]) | (UInt16(voltBytes[1]) << 8))
                    if Double(raw) / 10.0 <= 7.8 {
                        decoded.removeAll { $0 == "Input voltage error" }
                    }
                }
            }
            if !decoded.isEmpty {
                errors[name] = decoded
            }
        }
        return errors
    }
}

final class RawReplyBox: @unchecked Sendable {
    private let condition = NSCondition()
    private var value: [UInt8]??

    func deliver(_ v: [UInt8]?) {
        condition.lock()
        value = .some(v)
        condition.signal()
        condition.unlock()
    }

    func wait(timeout: TimeInterval) -> [UInt8]? {
        let deadline = Date().addingTimeInterval(timeout)
        condition.lock()
        defer { condition.unlock() }
        while value == nil, Date() < deadline {
            condition.wait(until: deadline)
        }
        return value ?? nil
    }
}
