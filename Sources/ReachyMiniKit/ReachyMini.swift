import Foundation
import RMMath
import ReachyMiniProtocol
import simd

// Port of reachy_mini.py @ 03fc795 (the public SDK class). Media (camera,
// local sound) arrives with the media subsystem; sounds are requested via the
// daemon's play_sound command meanwhile.

/// `create_head_pose` from utils/__init__.py.
public func createHeadPose(
    x: Double = 0, y: Double = 0, z: Double = 0,
    roll: Double = 0, pitch: Double = 0, yaw: Double = 0,
    mm: Bool = false, degrees: Bool = false
) -> Matrix4 {
    let scale = degrees ? Double.pi / 180 : 1.0
    var pose = Matrix4.identity
    pose.rotation = Rotation3.fromEulerXYZ(roll: roll * scale, pitch: pitch * scale, yaw: yaw * scale)
    pose.translation = mm ? Vector3(x, y, z) / 1000 : Vector3(x, y, z)
    return pose
}

public final class ReachyMini: @unchecked Sendable {
    // Constants from reachy_mini.py.
    public static let initHeadPose = Matrix4.identity
    public static let initAntennasJointPositions: [Double] = [-0.1745, 0.1745]
    public static let sleepAntennasJointPositions: [Double] = [-3.05, 3.05]
    public static let sleepHeadPose = Matrix4(rowMajor: [
        [0.911, 0.004, 0.413, -0.021],
        [-0.004, 1.0, -0.001, 0.001],
        [-0.413, -0.001, 0.911, -0.044],
        [0.0, 0.0, 0.0, 1.0],
    ])
    /// Joint positions at INIT_HEAD_POSE (hardcoded upstream in goto_sleep).
    static let initHeadJointPositions: [Double] = [
        6.959852054044218e-07,
        0.5251518455536499,
        -0.668710345667336,
        0.6067086443974802,
        -0.606711497194891,
        0.6687148024583701,
        -0.5251586523105128,
    ]

    public let client: ReachyMiniClient
    private let recordingState = LockedBox(false)
    private let moveCancelled = LockedBox(false)

    public enum SDKError: Error, Equatable {
        case invalidArgument(String)
    }

    /// Connect to a daemon and wait for the state stream.
    public init(
        host: String = "localhost",
        port: Int = 8000,
        automaticBodyYaw: Bool = true,
        timeout: TimeInterval = 5.0
    ) async throws {
        self.client = try ReachyMiniClient(host: host, port: port)
        try await client.waitForConnection(timeout: timeout)
        try await client.sendCommand(.setAutomaticBodyYaw(SetAutomaticBodyYawCmd(enabled: automaticBodyYaw)))
    }

    public func disconnect() {
        client.disconnect()
    }

    // MARK: - Motion

    /// Set targets immediately (no interpolation).
    public func setTarget(
        head: Matrix4? = nil,
        antennas: [Double]? = nil,
        bodyYaw: Double? = nil
    ) async throws {
        guard head != nil || antennas != nil || bodyYaw != nil else {
            throw SDKError.invalidArgument("At least one of head, antennas or body_yaw must be provided.")
        }
        if let antennas, antennas.count != 2 {
            throw SDKError.invalidArgument("Antennas must have two elements.")
        }
        try await client.sendCommand(.setFullTarget(SetFullTargetCmd(
            head: head?.rowMajorFlat,
            antennas: antennas,
            bodyYaw: bodyYaw
        )))
        recordTargetIfRecording(head: head, antennas: antennas, bodyYaw: bodyYaw)
    }

    /// Smooth interpolated move; waits for completion (upstream blocks too).
    public func gotoTarget(
        head: Matrix4? = nil,
        antennas: [Double]? = nil,
        duration: Double = 0.5,
        method: InterpolationTechnique = .minJerk,
        bodyYaw: Double? = 0.0
    ) async throws {
        guard head != nil || antennas != nil || bodyYaw != nil else {
            throw SDKError.invalidArgument("At least one of head, antennas or body_yaw must be provided.")
        }
        guard duration > 0 else {
            throw SDKError.invalidArgument("Duration must be positive and non-zero. Use setTarget for immediate position setting.")
        }
        let taskUUID = try await client.sendTaskRequest(.goto(GotoTaskRequest(
            head: head?.rowMajorFlat,
            antennas: antennas,
            duration: duration,
            method: method,
            bodyYaw: bodyYaw
        )))
        try await client.waitForTaskCompletion(taskUUID, timeout: duration + 1.0)
    }

    public func wakeUp() async throws {
        try await gotoTarget(head: Self.initHeadPose, antennas: Self.initAntennasJointPositions, duration: 2)
        try await Task.sleep(for: .seconds(0.1))

        // Toudoum
        try await client.sendCommand(.playSound(PlaySoundCmd(file: "wake_up.wav")))

        // Roll 20 deg to the left, then back.
        var pose = Self.initHeadPose
        pose.rotation = Rotation3.fromEulerXYZ(roll: 20 * .pi / 180, pitch: 0, yaw: 0)
        try await gotoTarget(head: pose, duration: 0.2)
        try await gotoTarget(head: Self.initHeadPose, duration: 0.2)
    }

    public func gotoSleep() async throws {
        let (currentPositions, _) = try client.currentJoints()
        let dist = zip(currentPositions, Self.initHeadJointPositions)
            .map { ($0 - $1) * ($0 - $1) }
            .reduce(0, +)
            .squareRoot()
        if dist > 0.2 {
            try await gotoTarget(head: Self.initHeadPose, antennas: Self.initAntennasJointPositions, duration: 1)
            try await Task.sleep(for: .seconds(0.2))
        }

        // Pfiou
        try await client.sendCommand(.playSound(PlaySoundCmd(file: "go_sleep.wav")))

        try await gotoTarget(head: Self.sleepHeadPose, antennas: Self.sleepAntennasJointPositions, duration: 2)
        try await Task.sleep(for: .seconds(2))
    }

    /// Look at a 3D point in the robot frame; returns the computed pose.
    @discardableResult
    public func lookAtWorld(
        x: Double, y: Double, z: Double,
        duration: Double = 1.0,
        performMovement: Bool = true
    ) async throws -> Matrix4 {
        guard duration >= 0 else {
            throw SDKError.invalidArgument("Duration can't be negative.")
        }
        let target = Vector3(x, y, z)
        let targetVector = target / simd_length(target)
        let straight = Vector3(1, 0, 0)

        var rotation: simd_double3x3
        let axis = simd_cross(straight, targetVector)
        let axisNorm = simd_length(axis)
        if axisNorm < 1e-8 {
            if simd_dot(straight, targetVector) > 0 {
                rotation = matrix_identity_double3x3
            } else {
                let perp = abs(straight.x) < 0.9 ? Vector3(0, 1, 0) : Vector3(0, 0, 1)
                var flipAxis = simd_cross(straight, perp)
                flipAxis /= simd_length(flipAxis)
                rotation = Rotation3.fromRotvec(flipAxis * .pi)
            }
        } else {
            let angle = acos(min(1, max(-1, simd_dot(straight, targetVector))))
            rotation = Rotation3.fromRotvec(axis / axisNorm * angle)
        }

        var pose = Matrix4.identity
        pose.rotation = rotation

        if performMovement {
            if duration > 0 {
                try await gotoTarget(head: pose, duration: duration)
            } else {
                try await setTarget(head: pose)
            }
        }
        return pose
    }

    // MARK: - State

    public func getCurrentJointPositions() throws -> (head: [Double], antennas: [Double]) {
        try client.currentJoints()
    }

    public func getCurrentHeadPose() throws -> Matrix4 {
        try client.currentHeadPose()
    }

    public var imu: ImuDataMsg? {
        client.currentIMUData()
    }

    // MARK: - Motors

    /// Enable torque. The daemon pins targets to the present pose before
    /// flipping torque on, so call setTarget AFTER this, never before.
    public func enableMotors(ids: [String]? = nil) async throws {
        try await setTorque(on: true, ids: ids)
    }

    public func disableMotors(ids: [String]? = nil) async throws {
        try await setTorque(on: false, ids: ids)
    }

    private func setTorque(on: Bool, ids: [String]?) async throws {
        try await client.sendCommand(.setTorque(SetTorqueCmd(on: on, ids: ids)))
    }

    public func enableGravityCompensation() async throws {
        try await client.sendCommand(.setGravityCompensation(SetGravityCompensationCmd(enabled: true)))
    }

    public func disableGravityCompensation() async throws {
        try await client.sendCommand(.setGravityCompensation(SetGravityCompensationCmd(enabled: false)))
    }

    public func setAutomaticBodyYaw(_ enabled: Bool) async throws {
        try await client.sendCommand(.setAutomaticBodyYaw(SetAutomaticBodyYawCmd(enabled: enabled)))
    }

    // MARK: - Recording

    public func startRecording() async throws {
        recordingState.withLock { $0 = true }
        try await client.sendCommand(.startRecording)
    }

    /// Stop recording and return the daemon-side buffer.
    public func stopRecording(timeout: TimeInterval = 5.0) async throws -> [[String: JSONValue]]? {
        recordingState.withLock { $0 = false }
        try await client.sendCommand(.stopRecording)
        return try await client.recordedData(wait: true, timeout: timeout)
    }

    private func recordTargetIfRecording(head: Matrix4?, antennas: [Double]?, bodyYaw: Double?) {
        guard recordingState.withLock({ $0 }) else { return }
        var record: [String: JSONValue] = [
            "time": .number(Date().timeIntervalSince1970),
            "body_yaw": .number(bodyYaw ?? 0.0),
        ]
        if let head {
            record["head"] = .array(head.rowMajor.map { .array($0.map { .number($0) }) })
        }
        if let antennas {
            record["antennas"] = .array(antennas.map { .number($0) })
        }
        Task { [client] in
            try? await client.sendCommand(.appendRecord(AppendRecordCmd(record: record)))
        }
    }

    // MARK: - Move playback (client-side streaming, port of async_play_move)

    public func cancelMove() {
        moveCancelled.withLock { $0 = true }
    }

    public func playMove(
        _ move: any ClientMove,
        playFrequency: Double = 100.0,
        initialGotoDuration: Double = 0.0,
        sound: Bool = true
    ) async throws {
        moveCancelled.withLock { $0 = false }

        if initialGotoDuration > 0.0 {
            let (head, antennas, bodyYaw) = try move.evaluate(t: 0.0)
            try await gotoTarget(head: head, antennas: antennas, duration: initialGotoDuration, bodyYaw: bodyYaw)
        }

        let sleepPeriod = 1.0 / playFrequency
        if sound, move.soundPath != nil {
            try await client.sendCommand(.playSound(PlaySoundCmd(file: move.soundPath!.lastPathComponent)))
        }

        let t0 = Date()
        while Date().timeIntervalSince(t0) < move.duration {
            if moveCancelled.withLock({ $0 }) {
                break
            }
            let t = min(Date().timeIntervalSince(t0), move.duration - 1e-2)
            let (head, antennas, bodyYaw) = try move.evaluate(t: t)
            try await setTargetParts(head: head, antennas: antennas, bodyYaw: bodyYaw)

            let elapsed = Date().timeIntervalSince(t0) - t
            if elapsed < sleepPeriod {
                try await Task.sleep(for: .seconds(sleepPeriod - elapsed))
            } else {
                try await Task.sleep(for: .seconds(0.001))
            }
        }
    }

    private func setTargetParts(head: Matrix4?, antennas: [Double]?, bodyYaw: Double?) async throws {
        guard head != nil || antennas != nil || bodyYaw != nil else { return }
        try await client.sendCommand(.setFullTarget(SetFullTargetCmd(
            head: head?.rowMajorFlat,
            antennas: antennas,
            bodyYaw: bodyYaw
        )))
    }
}

/// Client-side move (same shape as the daemon's MoveProtocol, declared here
/// so ReachyMiniKit doesn't depend on the daemon module).
public protocol ClientMove: Sendable {
    var soundPath: URL? { get }
    var duration: Double { get }
    func evaluate(t: Double) throws -> (head: Matrix4?, antennas: [Double]?, bodyYaw: Double?)
}
