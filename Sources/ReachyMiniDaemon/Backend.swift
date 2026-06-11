import Foundation
import RMMath
import ReachyMiniAssets
import ReachyMiniKinematics
import ReachyMiniMotion
import ReachyMiniProtocol

// Port of daemon/backend/abstract.py @ 03fc795 (Backend base class:
// target pipeline, IK with speech offsets, play_move/goto, wake/sleep,
// recording, uploads, command dispatch). Media-server-dependent paths
// (sound, wobbling, volume, ReSpeaker) delegate to a MediaServing hook;
// without one they answer with the same error/no-op shapes upstream
// produces when the corresponding facility is unavailable.

/// Per-run cancellation handle for `Backend.playMove`
/// (port of `_PlaybackCancelToken`).
public final class PlaybackCancelToken: @unchecked Sendable {
    let uploadID: String
    private let lock = NSLock()
    private var _cancelled = false

    var cancelled: Bool {
        lock.withLock { _cancelled }
    }

    func cancel() {
        lock.withLock { _cancelled = true }
    }

    init(uploadID: String) {
        self.uploadID = uploadID
    }
}

/// Minimal media-server interface the backend needs (full media server lands
/// in the media phases; the daemon runs fine without one).
public protocol MediaServing: AnyObject, Sendable {
    func playSound(_ file: String)
    func stopSound()
    func clearIncomingAudio()
    func enableWobbling(_ offsetsCallback: @escaping @Sendable (SpeechOffsets) -> Void)
    func disableWobbling()
}

/// System volume control (port of the VolumeControl singleton contract:
/// 0-100 scale, getters return -1 on failure, setters return success).
public protocol VolumeControlling: AnyObject, Sendable {
    func getOutputVolume() -> Int
    @discardableResult func setOutputVolume(_ volume: Int) -> Bool
    func getInputVolume() -> Int
    @discardableResult func setInputVolume(_ volume: Int) -> Bool
}

public typealias SpeechOffsets = (x: Double, y: Double, z: Double, roll: Double, pitch: Double, yaw: Double)

public typealias SendResponse = @Sendable ([String: JSONValue]) -> Void

open class Backend: @unchecked Sendable {
    // Basic move definitions (class constants upstream).
    public static let initHeadPose = Matrix4.identity
    public static let sleepHeadJointPositions: [Double] = [
        0,
        -0.9848156658225817,
        1.2624661884298831,
        -0.24390294527381684,
        0.20555342557667577,
        -1.2363885150358267,
        1.0032234352772091,
    ]
    public static let initAntennasJointPositions: [Double] = [-0.1745, 0.1745]
    public static let sleepAntennasJointPositions: [Double] = [-3.05, 3.05]
    public static let sleepHeadPose = Matrix4(rowMajor: [
        [0.911, 0.004, 0.413, -0.021],
        [-0.004, 1.0, -0.001, 0.001],
        [-0.413, -0.001, 0.911, -0.044],
        [0.0, 0.0, 0.0, 1.0],
    ])

    /// Version string reported by get_version.
    public static let daemonVersion = "0.1.0-swift"

    public let logger = Log(category: "backend")

    public let headKinematics: AnalyticalKinematics

    // Lifecycle flags (threading.Event equivalents).
    public let shouldStop = AtomicFlag()
    public let ready = AtomicFlag()
    public var isShuttingDown: Bool {
        get { state.withLock { $0.isShuttingDown } }
        set { state.withLock { $0.isShuttingDown = newValue } }
    }

    // All target/current state guarded by one lock (the GIL equivalent).
    struct MutableState {
        var currentHeadPose: Matrix4?
        var targetHeadPose: Matrix4?
        var targetBodyYaw: Double?
        var targetHeadJointPositions: [Double]?
        var currentHeadJointPositions: [Double]?
        var targetAntennaJointPositions: [Double]?
        var currentAntennaJointPositions: [Double]?
        var ikRequired = false
        var isShuttingDown = false
        var speechOffsets: SpeechOffsets = (0, 0, 0, 0, 0, 0)
        var lastTargetHeadPose: Matrix4?
        var lastTargetBodyYaw: Double?
        var error: String?
    }

    let state = Mutex(MutableState())

    // Publishers.
    var jointPositionsPublisher: Publisher?
    var posePublisher: Publisher?
    var recordingPublisher: Publisher?
    var imuPublisher: Publisher?

    public var error: String? {
        get { state.withLock { $0.error } }
        set { state.withLock { $0.error = newValue } }
    }

    // Recording (guarded by its own lock like upstream `_rec_lock`).
    private let recLock = NSLock()
    private var _isRecording = false
    private var recordedData: [[String: JSONValue]] = []
    public var isRecording: Bool {
        recLock.withLock { _isRecording }
    }

    // Move guard. Upstream uses a re-entrant RLock (safe there because
    // asyncio is single-threaded); Swift async hops threads across awaits,
    // so thread-affine locks cannot be held across the play loop. The port
    // uses a plain state lock for the flag/token plus a task-local
    // "ownership" marker for the legitimate nested case (play_move's
    // initial goto re-enters play_move from the same logical task).
    let moveStateLock = NSLock()
    private var moveActive = false  // guarded by moveStateLock
    var activeMoveToken: PlaybackCancelToken?  // guarded by moveStateLock

    @TaskLocal static var taskOwnsMoveGuard = false

    // Upload slots (single-threaded upstream via asyncio; we guard with a lock).
    let uploadsLock = NSLock()
    var uploadChunks: [String: [String]] = [:]
    var uploadMeta: [String: (totalChunks: Int, description: String, encoding: MoveUploadEncoding)] = [:]
    var uploadTimestamps: [String: Date] = [:]
    var uploadedMoves: [String: RecordedMove] = [:]
    var audioChunks: [String: [String]] = [:]
    var audioMeta: [String: (totalChunks: Int, encoding: String, description: String)] = [:]
    var audioTimestamps: [String: Date] = [:]
    var uploadedAudios: [String: String] = [:]
    var activeAudioUploadID: String?
    let uploadTTL: TimeInterval = 300.0
    let uploadMaxActiveSlots = 4
    let audioTempDir = FileManager.default.temporaryDirectory
        .appending(path: "reachy-mini-uploads/audio").path

    // Media + broadcast hooks.
    public weak var mediaServer: (any MediaServing)?
    public var volumeControl: (any VolumeControlling)?
    var wsBroadcastCallback: (@Sendable (String) -> Void)?
    public var restartDaemonCallback: (@Sendable () -> Void)?

    public init(kinematicsData: KinematicsData? = nil) throws {
        let data: KinematicsData
        if let kinematicsData {
            data = kinematicsData
        } else {
            data = try KinematicsData.load(from: ReachyMiniAssets.kinematicsDataURL)
        }
        self.headKinematics = AnalyticalKinematics(automaticBodyYaw: true, data: data)
    }

    // MARK: - Life cycle

    /// Run the backend loop, storing any error (port of `wrapped_run`).
    public func wrappedRun() {
        do {
            try run()
        } catch {
            self.error = String(describing: error)
            close()
        }
    }

    open func run() throws {
        preconditionFailure("The method run should be overridden by subclasses.")
    }

    open func close() {
        logger.debug("Backend.close() - cleaning up resources")
        mediaServer = nil
    }

    public func requestStop() {
        shouldStop.set()
    }

    open func getStatus() -> BackendStatus {
        preconditionFailure("The method getStatus should be overridden by subclasses.")
    }

    // MARK: - Move guard

    public var isMoveRunning: Bool {
        moveStateLock.withLock { moveActive }
    }

    func tryStartMove() -> Bool {
        moveStateLock.withLock {
            guard !moveActive else { return false }
            moveActive = true
            return true
        }
    }

    func endMove() {
        moveStateLock.withLock { moveActive = false }
    }

    // MARK: - Publishers

    public func setJointPositionsPublisher(_ publisher: Publisher) {
        jointPositionsPublisher = publisher
    }

    public func setPosePublisher(_ publisher: Publisher) {
        posePublisher = publisher
    }

    public func setIMUPublisher(_ publisher: Publisher) {
        imuPublisher = publisher
    }

    public func setRecordingPublisher(_ publisher: Publisher) {
        recordingPublisher = publisher
    }

    public func setWSBroadcastCallback(_ cb: @escaping @Sendable (String) -> Void) {
        wsBroadcastCallback = cb
    }

    // MARK: - Targets

    public enum BackendError: Error, Equatable {
        case poseNotAchievable
        case notSupported(String)
    }

    /// Update target head joints from IK (composing speech offsets first).
    /// Port of `update_target_head_joints_from_ik`.
    public func updateTargetHeadJointsFromIK(pose: Matrix4? = nil, bodyYaw: Double? = nil) throws {
        var (pose, bodyYaw, offsets): (Matrix4, Double, SpeechOffsets) = state.withLock { s in
            (
                pose ?? s.targetHeadPose ?? .identity,
                bodyYaw ?? s.targetBodyYaw ?? 0.0,
                s.speechOffsets
            )
        }

        if offsets.x != 0 || offsets.y != 0 || offsets.z != 0
            || offsets.roll != 0 || offsets.pitch != 0 || offsets.yaw != 0
        {
            var offsetPose = Matrix4.identity
            offsetPose.rotation = Rotation3.fromEulerXYZ(roll: offsets.roll, pitch: offsets.pitch, yaw: offsets.yaw)
            offsetPose.translation = Vector3(offsets.x, offsets.y, offsets.z)
            pose = Interpolation.composeWorldOffset(pose, offsetPose)
        }

        let joints = headKinematics.ik(pose: pose, bodyYaw: bodyYaw)
        if joints.contains(where: { $0.isNaN }) {
            throw BackendError.poseNotAchievable
        }

        state.withLock { s in
            s.lastTargetHeadPose = pose
            s.lastTargetBodyYaw = bodyYaw
            s.targetHeadJointPositions = joints
        }
        _ = bodyYaw  // silence unused warning paths
    }

    public func setTargetHeadPose(_ pose: Matrix4) {
        state.withLock { s in
            s.targetHeadPose = pose
            s.ikRequired = true
        }
    }

    public func setTargetBodyYaw(_ bodyYaw: Double) {
        state.withLock { s in
            s.targetBodyYaw = bodyYaw
            s.ikRequired = true
        }
    }

    public func setTargetHeadJointPositions(_ positions: [Double]?) {
        state.withLock { s in
            s.targetHeadJointPositions = positions
            s.ikRequired = false
        }
    }

    public func setTargetAntennaJointPositions(_ positions: [Double]) {
        state.withLock { s in
            s.targetAntennaJointPositions = positions
        }
    }

    public func setTarget(head: Matrix4? = nil, antennas: [Double]? = nil, bodyYaw: Double? = nil) {
        if let head {
            setTargetHeadPose(head)
        }
        if let bodyYaw {
            setTargetBodyYaw(bodyYaw)
        }
        if let antennas {
            setTargetAntennaJointPositions(antennas)
        }
    }

    public func setSpeechOffsets(_ offsets: SpeechOffsets) {
        state.withLock { s in
            s.speechOffsets = offsets
            s.ikRequired = true
        }
    }

    // MARK: - Present state accessors

    open func getPresentHeadJointPositions() -> [Double] {
        preconditionFailure("must be overridden by subclasses")
    }

    open func getPresentAntennaJointPositions() -> [Double] {
        preconditionFailure("must be overridden by subclasses")
    }

    public func getPresentBodyYaw() -> Double {
        getPresentHeadJointPositions()[0]
    }

    public func getPresentHeadPose() -> Matrix4 {
        guard let pose = state.withLock({ $0.currentHeadPose }) else {
            preconditionFailure("current head pose not set; call updateHeadKinematicsModel first")
        }
        return pose
    }

    public var currentHeadPoseIfSet: Matrix4? {
        state.withLock { $0.currentHeadPose }
    }

    public var currentAntennaPositionsIfSet: [Double]? {
        state.withLock { $0.currentAntennaJointPositions }
    }

    // MARK: - Cross-module subclass support (MuJoCo backend lives in its own
    // target so the base library builds without libmujoco)

    /// Current target joint commands (head 7, antennas 2), as set by the
    /// command pipeline / IK.
    public func targetJointSnapshot() -> (head: [Double]?, antennas: [Double]?) {
        state.withLock { ($0.targetHeadJointPositions, $0.targetAntennaJointPositions) }
    }

    /// Whether a new pose target is waiting for IK this tick.
    public var isIKRequired: Bool {
        state.withLock { $0.ikRequired }
    }

    /// Replace the FK-computed current pose with backend ground truth
    /// (the MuJoCo backend publishes the sim's site pose, like upstream).
    public func overrideCurrentHeadPose(_ pose: Matrix4) {
        state.withLock { $0.currentHeadPose = pose }
    }

    /// Whether the daemon wired the 50 Hz state publishers yet.
    public var hasStatePublishers: Bool {
        jointPositionsPublisher != nil && posePublisher != nil
    }

    /// Align the Cartesian target with the given pose/body yaw — used when
    /// pinning targets before torque enable, so a later partial setTarget
    /// can't re-arm IK against a stale pose.
    public func alignCartesianTarget(bodyYaw: Double) {
        state.withLock { s in
            if let current = s.currentHeadPose {
                s.targetHeadPose = current
            }
            s.targetBodyYaw = bodyYaw
        }
    }

    /// Publish the 50 Hz state pair (joints + head pose) and mark ready —
    /// the shared tail of every backend's control tick.
    public func publishStateTick(headJoints: [Double], antennas: [Double]) {
        if let jointsPub = jointPositionsPublisher, let posePub = posePublisher {
            if !isShuttingDown {
                jointsPub.put(.jointPositions(JointPositionsMsg(
                    headJointPositions: headJoints,
                    antennasJointPositions: antennas
                )))
                posePub.put(.headPose(HeadPoseMsg(headPose: getPresentHeadPose().rowMajor)))
            }
        }
        ready.set()
    }

    /// Port of `update_head_kinematics_model`: FK from joints to head pose.
    public func updateHeadKinematicsModel(
        headJointPositions: [Double]? = nil,
        antennasJointPositions: [Double]? = nil
    ) {
        let joints = headJointPositions ?? getPresentHeadJointPositions()
        let pose = headKinematics.fk(jointAngles: joints)
        state.withLock { s in
            s.currentHeadPose = pose
            s.currentHeadJointPositions = joints
            if let antennasJointPositions {
                s.currentAntennaJointPositions = antennasJointPositions
            }
        }
    }

    public func setAutomaticBodyYaw(_ enabled: Bool) {
        headKinematics.automaticBodyYaw = enabled
    }

    // MARK: - Sound delegation

    public func playSound(_ file: String) {
        mediaServer?.playSound(file)
    }

    public func stopSound() {
        mediaServer?.stopSound()
    }

    public func clearIncomingAudio() {
        mediaServer?.clearIncomingAudio()
    }

    // MARK: - Motor control (abstract)

    open func getMotorControlMode() -> MotorControlMode {
        preconditionFailure("must be overridden by subclasses")
    }

    open func setMotorControlMode(_ mode: MotorControlMode) throws {
        preconditionFailure("must be overridden by subclasses")
    }

    open func setMotorTorqueIDs(_ ids: [String], on: Bool) {
        preconditionFailure("must be overridden by subclasses")
    }

    open func writeRawPacket(_ packet: [UInt8]) throws -> [UInt8] {
        throw BackendError.notSupported("write_raw_packet is only available for the real robot backend")
    }

    // MARK: - Recording

    public func appendRecord(_ record: [String: JSONValue]) {
        guard isRecording else { return }
        recLock.withLock {
            if _isRecording {
                recordedData.append(record)
            }
        }
    }

    public func startRecording() {
        recLock.withLock {
            recordedData = []
            _isRecording = true
        }
    }

    public func stopRecording() {
        let data: [[String: JSONValue]] = recLock.withLock {
            _isRecording = false
            let d = recordedData
            recordedData = []
            return d
        }
        if let publisher = recordingPublisher {
            publisher.put(.recordedData(RecordedDataMsg(data: data)))
        } else {
            logger.warning("stop_recording called but recording_publisher is not set; dropping data.")
        }
    }

    // MARK: - play_move / goto (port of the async methods)

    public func playMove(
        _ move: any MoveProtocol,
        playFrequency: Double = 100.0,
        initialGotoDuration: Double = 0.0,
        audioLeadS: Double = 0.0,
        cancelToken: PlaybackCancelToken? = nil
    ) async {
        // Nested call (initial goto re-entering from the same task tree):
        // the guard is already ours, run directly — upstream RLock semantics.
        if Self.taskOwnsMoveGuard {
            await playMoveBody(
                move, playFrequency: playFrequency,
                initialGotoDuration: initialGotoDuration,
                audioLeadS: audioLeadS, cancelToken: cancelToken)
            return
        }
        guard tryStartMove() else {
            logger.warning("Ignoring play_move request: another move is running.")
            return
        }
        defer { endMove() }
        await Self.$taskOwnsMoveGuard.withValue(true) {
            await playMoveBody(
                move, playFrequency: playFrequency,
                initialGotoDuration: initialGotoDuration,
                audioLeadS: audioLeadS, cancelToken: cancelToken)
        }
    }

    private func playMoveBody(
        _ move: any MoveProtocol,
        playFrequency: Double,
        initialGotoDuration: Double,
        audioLeadS: Double,
        cancelToken: PlaybackCancelToken?
    ) async {
        do {
            if initialGotoDuration > 0.0 {
                let (startHead, startAntennas, startBodyYaw) = try move.evaluate(t: 0.0)
                await gotoTarget(
                    head: startHead,
                    antennas: startAntennas,
                    duration: initialGotoDuration,
                    bodyYaw: startBodyYaw
                )
            }
            let sleepPeriod = 1.0 / playFrequency

            // Sound handoff: positive lead plays audio first, then waits.
            if let sound = move.soundPath, audioLeadS > 0 {
                playSound(sound.path)
                try? await Task.sleep(for: .seconds(audioLeadS))
            } else if let sound = move.soundPath, audioLeadS == 0 {
                playSound(sound.path)
            }

            let t0 = Date()
            var delayedSoundTask: Task<Void, Never>?
            if let sound = move.soundPath, audioLeadS < 0 {
                let path = sound.path
                delayedSoundTask = Task { [weak self] in
                    do {
                        try await Task.sleep(for: .seconds(-audioLeadS))
                    } catch {
                        return
                    }
                    if let cancelToken, cancelToken.cancelled {
                        return
                    }
                    self?.playSound(path)
                }
            }
            defer {
                delayedSoundTask?.cancel()
            }

            while Date().timeIntervalSince(t0) < move.duration {
                if let cancelToken, cancelToken.cancelled {
                    logger.info("play_move cancelled, exiting playback loop")
                    break
                }
                let t = Date().timeIntervalSince(t0)

                let (head, antennas, bodyYaw) = try move.evaluate(t: t)
                if let head {
                    setTargetHeadPose(head)
                }
                if let bodyYaw {
                    setTargetBodyYaw(bodyYaw)
                }
                if let antennas {
                    setTargetAntennaJointPositions(antennas)
                }

                let elapsed = Date().timeIntervalSince(t0) - t
                if elapsed < sleepPeriod {
                    try? await Task.sleep(for: .seconds(sleepPeriod - elapsed))
                } else {
                    try? await Task.sleep(for: .seconds(0.001))
                }
            }
        } catch {
            logger.warning("play_move evaluate failed: \(error)")
        }
    }

    public func gotoTarget(
        head: Matrix4? = nil,
        antennas: [Double]? = nil,
        duration: Double = 0.5,
        method: InterpolationTechnique = .minJerk,
        bodyYaw: Double? = 0.0
    ) async {
        await playMove(GotoMove(
            startHeadPose: getPresentHeadPose(),
            targetHeadPose: head,
            startAntennas: getPresentAntennaJointPositions(),
            targetAntennas: antennas,
            startBodyYaw: getPresentBodyYaw(),
            targetBodyYaw: bodyYaw,
            duration: duration,
            method: method
        ))
    }

    // MARK: - wake_up / goto_sleep

    public func wakeUp() async {
        try? await Task.sleep(for: .seconds(0.1))

        let (_, _, magicDistance) = Interpolation.distanceBetweenPoses(
            getPresentHeadPose(), Self.initHeadPose)

        await gotoTarget(
            head: Self.initHeadPose,
            antennas: Self.initAntennasJointPositions,
            duration: magicDistance * 20 / 1000
        )
        try? await Task.sleep(for: .seconds(0.1))

        // Toudoum
        playSound("wake_up.wav")

        // Roll 20 deg to the left, then back.
        var pose = Self.initHeadPose
        pose.rotation = Rotation3.fromEulerXYZ(roll: 20 * .pi / 180, pitch: 0, yaw: 0)
        await gotoTarget(head: pose, duration: 0.2)
        await gotoTarget(head: Self.initHeadPose, duration: 0.2)
    }

    public func gotoSleep() async {
        // Stop wobbling so leftover speech offsets don't fight the sleep pose.
        mediaServer?.disableWobbling()
        setSpeechOffsets((0, 0, 0, 0, 0, 0))

        let (_, _, distToSleep) = Interpolation.distanceBetweenPoses(
            getPresentHeadPose(), Self.sleepHeadPose)
        let (_, _, distToInit) = Interpolation.distanceBetweenPoses(
            getPresentHeadPose(), Self.initHeadPose)
        var sleepTime = 2.0

        // Thresholds found empirically (upstream).
        if distToSleep > 10 {
            if distToInit > 30 {
                await gotoTarget(
                    head: Self.initHeadPose,
                    antennas: Self.initAntennasJointPositions,
                    duration: 1
                )
                try? await Task.sleep(for: .seconds(0.2))
            }
            playSound("go_sleep.wav")
            await gotoTarget(
                head: Self.sleepHeadPose,
                antennas: Self.sleepAntennasJointPositions,
                duration: 2
            )
        } else {
            // The sound doesn't play fully if we don't wait enough.
            playSound("go_sleep.wav")
            sleepTime += 3
        }
        try? await Task.sleep(for: .seconds(sleepTime))
    }
}

// MARK: - Small concurrency utilities

/// threading.Event equivalent.
public final class AtomicFlag: @unchecked Sendable {
    private let lock = NSLock()
    private var value = false

    public init() {}

    public func set() {
        lock.withLock { value = true }
    }

    public func clear() {
        lock.withLock { value = false }
    }

    public var isSet: Bool {
        lock.withLock { value }
    }
}

/// Minimal lock-guarded box (OSAllocatedUnfairLock has a similar API but this
/// keeps the dependency surface small and the semantics obvious).
public final class Mutex<State>: @unchecked Sendable {
    private let lock = NSLock()
    private var state: State

    public init(_ initial: State) {
        self.state = initial
    }

    public func withLock<R>(_ body: (inout State) throws -> R) rethrows -> R {
        lock.lock()
        defer { lock.unlock() }
        return try body(&state)
    }
}

public struct Log: Sendable {
    public let category: String

    public init(category: String) {
        self.category = category
    }

    public func debug(_ message: String) {
        log("DEBUG", message)
    }

    public func info(_ message: String) {
        log("INFO", message)
    }

    public func warning(_ message: String) {
        log("WARNING", message)
    }

    public func error(_ message: String) {
        log("ERROR", message)
    }

    private func log(_ level: String, _ message: String) {
        FileHandle.standardError.write(Data("[\(level)] \(category): \(message)\n".utf8))
    }
}
