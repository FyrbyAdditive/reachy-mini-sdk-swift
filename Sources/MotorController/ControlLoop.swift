import DynamixelProtocol
import Foundation

// Port of reachy-mini-motor-controller src/control_loop.rs @ f6d19d5:
// dedicated loop thread reading positions at a fixed period and executing
// queued commands between reads, with the startup safety sequence
// (port check, missing-motor scan, voltage rampup gate >= 4.5 V,
// reboot-on-error, initial state reads).

public struct FullBodyPosition: Sendable, Equatable {
    public var bodyYaw: Double
    public var stewart: [Double]  // 6
    public var antennas: [Double]  // 2 (right, left)
    /// Seconds since UNIX epoch.
    public var timestamp: Double

    public init(bodyYaw: Double, stewart: [Double], antennas: [Double], timestamp: Double = Date().timeIntervalSince1970) {
        precondition(stewart.count == 6 && antennas.count == 2,
                     "Stewart platform must have 6 positions and antennas must have 2 positions.")
        self.bodyYaw = bodyYaw
        self.stewart = stewart
        self.antennas = antennas
        self.timestamp = timestamp
    }
}

public struct ControlLoopStats: Sendable {
    public var period: [Double] = []
    public var readDt: [Double] = []
    public var writeDt: [Double] = []
}

public enum MotorCommand: Sendable {
    case setAllGoalPositions(FullBodyPosition)
    case setStewartPlatformPosition([Double])
    case setBodyRotation(Double)
    case setAntennasPositions([Double])
    case enableTorque
    case enableTorqueOnIDs([UInt8])
    case disableTorque
    case disableTorqueOnIDs([UInt8])
    case setStewartPlatformGoalCurrent([Int16])
    case setStewartPlatformOperatingMode(UInt8)
    case setAntennasOperatingMode(UInt8)
    case setBodyRotationOperatingMode(UInt8)
    case enableStewartPlatform(Bool)
    case enableBodyRotation(Bool)
    case enableAntennas(Bool)
    case readRawBytes(id: UInt8, addr: UInt8, length: UInt8, reply: @Sendable ([UInt8]?) -> Void)
    case writeRawBytes(id: UInt8, addr: UInt8, data: [UInt8])
    case writeRawPacket(packet: [UInt8], reply: @Sendable ([UInt8]?) -> Void)
}

public final class ReachyMiniControlLoop: @unchecked Sendable {
    let controller: ReachyMiniMotorController
    let readPositionLoopPeriod: TimeInterval
    let readAllowedRetries: Int
    let statsPubPeriod: TimeInterval?

    private let stateLock = NSLock()
    private var lastPosition: Result<FullBodyPosition, MotorError>
    private var lastTorque: Result<Bool, MotorError>
    private var lastControlMode: Result<UInt8, MotorError>
    private var stats = ControlLoopStats()
    private var stopped = false

    private let queueCondition = NSCondition()
    private var commandQueue: [MotorCommand] = []
    private var loopThread: Thread?

    public let motorNameID = motorNameToID

    /// Initialize against an already-open transport (tests inject a mock;
    /// production uses `init(serialPort:...)`). Runs the upstream startup
    /// sequence synchronously, then starts the loop thread.
    public init(
        transport: SerialTransport,
        readPositionLoopPeriod: TimeInterval = 0.02,
        statsPubPeriod: TimeInterval? = nil,
        readAllowedRetries: Int = 5,
        voltageRampupTimeout: TimeInterval = 30.0
    ) throws {
        // Local controller during the startup sequence (self isn't fully
        // initialized yet, so closures must not capture it).
        let controller = ReachyMiniMotorController(transport: transport)

        // --- Startup sequence (control_loop.rs new()) ---
        let missingIDs = controller.checkMissingIDs()
        if missingIDs.count == 9 {
            throw MotorError.noPowerError
        }
        if !missingIDs.isEmpty {
            let idToName = Dictionary(uniqueKeysWithValues: motorNameToID.map { ($1, $0) })
            throw MotorError.missingMotors(missingIDs.map { idToName[$0] ?? "Unknown(\($0))" })
        }

        // Voltage rampup gate: do not proceed until every servo reports
        // >= 45 raw (4.5 V) or the timeout elapses.
        let log = MotorLog(category: "control-loop")
        log.info("Waiting for voltage to be stable at 5V...")
        var currentVoltage: [UInt16]
        do {
            currentVoltage = try withRetry(attempts: readAllowedRetries) {
                try controller.readAllVoltages()
            }
        } catch {
            throw MotorError.communicationError
        }
        let rampupStart = Date()
        while currentVoltage.contains(where: { $0 < 45 }),
              Date().timeIntervalSince(rampupStart) < voltageRampupTimeout
        {
            Thread.sleep(forTimeInterval: 0.1)
            do {
                currentVoltage = try withRetry(attempts: readAllowedRetries) {
                    try controller.readAllVoltages()
                }
            } catch {
                throw MotorError.communicationError
            }
        }
        if currentVoltage.contains(where: { $0 < 45 }) {
            throw MotorError.voltageRampUpTimeout(currentVoltage.min() ?? 0, voltageRampupTimeout)
        }
        log.info("Voltage is stable at ~5V: \(currentVoltage)")

        // Reboot motors that report a (non input-voltage) hardware error.
        do {
            try controller.reboot(onErrorStatusOnly: true, rebootTimeout: 1.0)
        } catch {
            throw MotorError.communicationError
        }

        // Initial state reads (failure here means a hardware issue: fail).
        do {
            let position = try withRetry(attempts: readAllowedRetries) {
                try controller.readAllPositions()
            }
            lastPosition = .success(Self.fullBody(from: position))
            let torque = try withRetry(attempts: readAllowedRetries) {
                try controller.isTorqueEnabled()
            }
            lastTorque = .success(torque)
            let modes = try withRetry(attempts: readAllowedRetries) {
                try controller.readStewartPlatformOperatingMode()
            }
            lastControlMode = .success(modes[0])
        } catch {
            throw MotorError.communicationError
        }

        self.controller = controller
        self.readPositionLoopPeriod = readPositionLoopPeriod
        self.readAllowedRetries = readAllowedRetries
        self.statsPubPeriod = statsPubPeriod

        let thread = Thread { [weak self] in
            self?.runLoop()
        }
        thread.name = "motor-control-loop"
        thread.qualityOfService = .userInteractive
        thread.start()
        loopThread = thread
    }

    /// Open the real serial port (1 Mbps, 10 ms timeout) and start the loop.
    public convenience init(
        serialPort path: String,
        readPositionLoopPeriod: TimeInterval = 0.02,
        statsPubPeriod: TimeInterval? = nil,
        readAllowedRetries: Int = 5,
        voltageRampupTimeout: TimeInterval = 30.0
    ) throws {
        guard FileManager.default.fileExists(atPath: path) else {
            throw MotorError.portNotFound(path)
        }
        let transport: PosixSerialPort
        do {
            transport = try PosixSerialPort(path: path, baudRate: 1_000_000, timeout: 0.010)
        } catch {
            throw MotorError.couldNotOpenPort(path)
        }
        try self.init(
            transport: transport,
            readPositionLoopPeriod: readPositionLoopPeriod,
            statsPubPeriod: statsPubPeriod,
            readAllowedRetries: readAllowedRetries,
            voltageRampupTimeout: voltageRampupTimeout
        )
    }

    deinit {
        close()
    }

    public func close() {
        stateLock.withLock { stopped = true }
        queueCondition.lock()
        queueCondition.signal()
        queueCondition.unlock()
        // The loop drains remaining commands before exiting (upstream
        // semantics: a final torque-off pushed before close still lands).
        loopThread = nil
        controller.close()
    }

    public func pushCommand(_ command: MotorCommand) {
        queueCondition.lock()
        commandQueue.append(command)
        queueCondition.signal()
        queueCondition.unlock()
    }

    public func getLastPosition() throws -> FullBodyPosition {
        switch stateLock.withLock({ lastPosition }) {
        case .success(let position): return position
        case .failure(let error): throw error
        }
    }

    public func isTorqueEnabled() throws -> Bool {
        switch stateLock.withLock({ lastTorque }) {
        case .success(let enabled): return enabled
        case .failure(let error): throw error
        }
    }

    public func getControlMode() throws -> UInt8 {
        switch stateLock.withLock({ lastControlMode }) {
        case .success(let mode): return mode
        case .failure(let error): throw error
        }
    }

    public func getStats() -> ControlLoopStats? {
        guard statsPubPeriod != nil else { return nil }
        return stateLock.withLock { stats }
    }

    // MARK: - Async raw access (mailbox through the loop thread)

    public func asyncReadRawBytes(id: UInt8, addr: UInt8, length: UInt8, timeout: TimeInterval = 1.0) throws -> [UInt8] {
        let box = ReplyBox<[UInt8]>()
        pushCommand(.readRawBytes(id: id, addr: addr, length: length) { box.deliver($0) })
        guard let data = box.wait(timeout: timeout) else {
            throw MotorError.communicationError
        }
        return data
    }

    public func asyncWriteRawBytes(id: UInt8, addr: UInt8, data: [UInt8]) {
        pushCommand(.writeRawBytes(id: id, addr: addr, data: data))
    }

    /// PID gains live at D=80, I=82, P=84 (returned as (P, I, D)).
    public func asyncReadPIDGains(id: UInt8) throws -> (p: UInt16, i: UInt16, d: UInt16) {
        let data = try asyncReadRawBytes(id: id, addr: 80, length: 6)
        guard data.count == 6 else { throw MotorError.communicationError }
        let d = UInt16(data[0]) | (UInt16(data[1]) << 8)
        let i = UInt16(data[2]) | (UInt16(data[3]) << 8)
        let p = UInt16(data[4]) | (UInt16(data[5]) << 8)
        return (p, i, d)
    }

    public func asyncWritePIDGains(id: UInt8, p: UInt16, i: UInt16, d: UInt16) {
        var data: [UInt8] = []
        data.append(contentsOf: [UInt8(d & 0xFF), UInt8(d >> 8)])
        data.append(contentsOf: [UInt8(i & 0xFF), UInt8(i >> 8)])
        data.append(contentsOf: [UInt8(p & 0xFF), UInt8(p >> 8)])
        asyncWriteRawBytes(id: id, addr: 80, data: data)
    }

    // MARK: - Loop thread

    private var isStopped: Bool {
        stateLock.withLock { stopped }
    }

    private func runLoop() {
        var nextTick = Date()
        var statsT0 = Date()
        var lastReadTick = Date()
        var readDt: [Double] = []
        var writeDt: [Double] = []

        while true {
            // Wait until a command arrives or the next read tick is due.
            queueCondition.lock()
            while commandQueue.isEmpty && Date() < nextTick && !isStopped {
                queueCondition.wait(until: nextTick)
            }
            let commands = commandQueue
            commandQueue.removeAll()
            queueCondition.unlock()

            for command in commands {
                let writeTick = Date()
                if handleCommand(command) {
                    if statsPubPeriod != nil {
                        writeDt.append(Date().timeIntervalSince(writeTick))
                    }
                }
            }

            if Date() >= nextTick {
                let readTick = Date()
                if statsPubPeriod != nil {
                    stateLock.withLock {
                        stats.period.append(readTick.timeIntervalSince(lastReadTick))
                    }
                    lastReadTick = readTick
                }

                do {
                    let positions = try withRetry(attempts: readAllowedRetries) {
                        try controller.readAllPositions()
                    }
                    let full = Self.fullBody(from: positions)
                    stateLock.withLock { lastPosition = .success(full) }
                } catch {
                    stateLock.withLock { lastPosition = .failure(.communicationError) }
                }
                if statsPubPeriod != nil {
                    readDt.append(Date().timeIntervalSince(readTick))
                }

                if let period = statsPubPeriod, Date().timeIntervalSince(statsT0) > period {
                    stateLock.withLock {
                        stats.readDt.append(contentsOf: readDt)
                        stats.writeDt.append(contentsOf: writeDt)
                    }
                    readDt.removeAll()
                    writeDt.removeAll()
                    statsT0 = Date()
                }

                nextTick = nextTick.addingTimeInterval(readPositionLoopPeriod)
                if nextTick < Date() {
                    nextTick = Date().addingTimeInterval(readPositionLoopPeriod)
                }
            }

            if isStopped {
                // Drain the command channel before exiting.
                queueCondition.lock()
                let remaining = commandQueue
                commandQueue.removeAll()
                queueCondition.unlock()
                for command in remaining {
                    _ = handleCommand(command)
                }
                break
            }
        }
    }

    @discardableResult
    private func handleCommand(_ command: MotorCommand) -> Bool {
        do {
            switch command {
            case .setAllGoalPositions(let positions):
                try controller.setAllGoalPositions(
                    [positions.bodyYaw] + positions.stewart + positions.antennas)
            case .setStewartPlatformPosition(let position):
                try controller.setStewartPlatformPosition(position)
            case .setBodyRotation(let position):
                try controller.setBodyRotation(position)
            case .setAntennasPositions(let positions):
                try controller.setAntennasPositions(positions)
            case .enableTorque:
                try controller.enableTorque()
                stateLock.withLock { lastTorque = .success(true) }
            case .enableTorqueOnIDs(let ids):
                try controller.enableTorque(onIDs: ids)
                stateLock.withLock { lastTorque = .success(true) }
            case .disableTorque:
                try controller.disableTorque()
                stateLock.withLock { lastTorque = .success(false) }
            case .disableTorqueOnIDs(let ids):
                try controller.disableTorque(onIDs: ids)
                stateLock.withLock { lastTorque = .success(false) }
            case .setStewartPlatformGoalCurrent(let current):
                try controller.setStewartPlatformGoalCurrent(current)
            case .setStewartPlatformOperatingMode(let mode):
                try controller.setStewartPlatformOperatingMode(mode)
                stateLock.withLock { lastControlMode = .success(mode) }
            case .setAntennasOperatingMode(let mode):
                try controller.setAntennasOperatingMode(mode)
            case .setBodyRotationOperatingMode(let mode):
                try controller.setBodyRotationOperatingMode(mode)
            case .enableStewartPlatform(let enable):
                try controller.enableStewartPlatform(enable)
            case .enableBodyRotation(let enable):
                try controller.enableBodyRotation(enable)
            case .enableAntennas(let enable):
                try controller.enableAntennas(enable)
            case .readRawBytes(let id, let addr, let length, let reply):
                let data = try withRetry(attempts: readAllowedRetries) {
                    try controller.readRawBytes(id: id, address: addr, length: length)
                }
                reply(data)
            case .writeRawBytes(let id, let addr, let data):
                try controller.writeRawBytes(id: id, address: addr, data: data)
            case .writeRawPacket(let packet, let reply):
                reply(try controller.writeRawPacket(packet))
            }
            return true
        } catch {
            MotorLog(category: "control-loop").warning("command failed: \(error)")
            if case .readRawBytes(_, _, _, let reply) = command {
                reply(nil)
            }
            if case .writeRawPacket(_, let reply) = command {
                reply(nil)
            }
            return false
        }
    }

    static func fullBody(from positions: [Double]) -> FullBodyPosition {
        FullBodyPosition(
            bodyYaw: positions[0],
            stewart: Array(positions[1...6]),
            antennas: Array(positions[7...8])
        )
    }
}

final class ReplyBox<T>: @unchecked Sendable {
    private let condition = NSCondition()
    private var value: T??

    func deliver(_ v: T?) {
        condition.lock()
        value = .some(v)
        condition.signal()
        condition.unlock()
    }

    func wait(timeout: TimeInterval) -> T? {
        let deadline = Date().addingTimeInterval(timeout)
        condition.lock()
        defer { condition.unlock() }
        while value == nil, Date() < deadline {
            condition.wait(until: deadline)
        }
        return value ?? nil
    }
}
