import DynamixelProtocol
import Foundation

// Port of reachy-mini-motor-controller src/controller.rs @ f6d19d5.

public let bodyRotationID: UInt8 = 10
public let stewartPlatformIDs: [UInt8] = [11, 12, 13, 14, 15, 16]
public let antennasIDs: [UInt8] = [17, 18]  // right, left
public let allMotorIDs: [UInt8] = [10, 11, 12, 13, 14, 15, 16, 17, 18]

public let motorNameToID: [String: UInt8] = [
    "body_rotation": 10,
    "stewart_1": 11, "stewart_2": 12, "stewart_3": 13,
    "stewart_4": 14, "stewart_5": 15, "stewart_6": 16,
    "right_antenna": 17, "left_antenna": 18,
]

public enum MotorError: Error, Equatable, CustomStringConvertible {
    case missingMotors([String])
    case communicationError
    case noPowerError
    case voltageRampUpTimeout(UInt16, TimeInterval)
    case portNotFound(String)
    case couldNotOpenPort(String)

    public var description: String {
        switch self {
        case .missingMotors(let names):
            return "Missing motors: \(names)!"
        case .communicationError:
            return "Motor communication error! Check connections and power supply."
        case .noPowerError:
            return "No motors detected. Check if the power supply is connected and turned on!"
        case .portNotFound(let port):
            return "Check if your USB cable is connected. Could not find port: \(port)!"
        case .couldNotOpenPort(let port):
            return "Could not open serial port: \(port)! Check permissions and if the port is already in use."
        case .voltageRampUpTimeout(let voltage, let duration):
            return "Voltage did not ramp up to 5V (\(voltage)V) within \(duration)s!"
        }
    }
}

/// Low-level synchronous motor controller (all 9 XL330s on one bus).
public final class ReachyMiniMotorController {
    let bus: DynamixelBus
    let logger = MotorLog(category: "motor-controller")

    public init(transport: SerialTransport) {
        self.bus = DynamixelBus(transport: transport)
    }

    public func close() {
        bus.close()
    }

    /// Read the ID register of each motor individually; collect non-responders.
    public func checkMissingIDs() -> [UInt8] {
        allMotorIDs.filter { id in
            (try? bus.read(XL330.id, id: id)) == nil
        }
    }

    /// Sync read present input voltage (0.1 V/LSB) for all 9 motors.
    public func readAllVoltages() throws -> [UInt16] {
        try bus.syncRead(XL330.presentInputVoltage, ids: allMotorIDs)
    }

    /// Sync read positions (rad) for all 9: [body, stewart x6, right, left].
    public func readAllPositions() throws -> [Double] {
        try XL330.syncReadPresentPosition(bus, ids: allMotorIDs)
    }

    public func setAllGoalPositions(_ positions: [Double]) throws {
        precondition(positions.count == 9)
        try XL330.syncWriteGoalPosition(bus, ids: allMotorIDs, positions: positions)
    }

    public func setStewartPlatformPosition(_ position: [Double]) throws {
        precondition(position.count == 6)
        try XL330.syncWriteGoalPosition(bus, ids: stewartPlatformIDs, positions: position)
    }

    public func setBodyRotation(_ position: Double) throws {
        try XL330.syncWriteGoalPosition(bus, ids: [bodyRotationID], positions: [position])
    }

    public func setAntennasPositions(_ positions: [Double]) throws {
        precondition(positions.count == 2)
        try XL330.syncWriteGoalPosition(bus, ids: antennasIDs, positions: positions)
    }

    public func isTorqueEnabled() throws -> Bool {
        try XL330.syncReadTorqueEnable(bus, ids: allMotorIDs).allSatisfy { $0 }
    }

    public func enableTorque() throws {
        try setTorque(true)
    }

    public func disableTorque() throws {
        try setTorque(false)
    }

    public func enableTorque(onIDs ids: [UInt8]) throws {
        try XL330.syncWriteTorqueEnable(bus, ids: ids, enables: ids.map { _ in true })
    }

    public func disableTorque(onIDs ids: [UInt8]) throws {
        try XL330.syncWriteTorqueEnable(bus, ids: ids, enables: ids.map { _ in false })
    }

    private func setTorque(_ enable: Bool) throws {
        try XL330.syncWriteTorqueEnable(bus, ids: allMotorIDs, enables: allMotorIDs.map { _ in enable })
    }

    public func setStewartPlatformGoalCurrent(_ current: [Int16]) throws {
        precondition(current.count == 6)
        try bus.syncWrite(XL330.goalCurrent, ids: stewartPlatformIDs, values: current)
    }

    public func readStewartPlatformCurrent() throws -> [Int16] {
        try bus.syncRead(XL330.presentCurrent, ids: stewartPlatformIDs)
    }

    public func setStewartPlatformOperatingMode(_ mode: UInt8) throws {
        try bus.syncWrite(XL330.operatingMode, ids: stewartPlatformIDs, values: [UInt8](repeating: mode, count: 6))
    }

    public func readStewartPlatformOperatingMode() throws -> [UInt8] {
        try bus.syncRead(XL330.operatingMode, ids: stewartPlatformIDs)
    }

    public func setAntennasOperatingMode(_ mode: UInt8) throws {
        try bus.syncWrite(XL330.operatingMode, ids: antennasIDs, values: [mode, mode])
    }

    public func setBodyRotationOperatingMode(_ mode: UInt8) throws {
        try bus.syncWrite(XL330.operatingMode, ids: [bodyRotationID], values: [mode])
    }

    public func enableStewartPlatform(_ enable: Bool) throws {
        try XL330.syncWriteTorqueEnable(bus, ids: stewartPlatformIDs, enables: [Bool](repeating: enable, count: 6))
    }

    public func enableBodyRotation(_ enable: Bool) throws {
        try XL330.syncWriteTorqueEnable(bus, ids: [bodyRotationID], enables: [enable])
    }

    public func enableAntennas(_ enable: Bool) throws {
        try XL330.syncWriteTorqueEnable(bus, ids: antennasIDs, enables: [enable, enable])
    }

    public func readRawBytes(id: UInt8, address: UInt8, length: UInt8) throws -> [UInt8] {
        try bus.read(id: id, address: address, length: length)
    }

    public func writeRawBytes(id: UInt8, address: UInt8, data: [UInt8]) throws {
        try bus.write(id: id, address: address, data: data)
    }

    public func writeRawPacket(_ data: [UInt8]) throws -> [UInt8] {
        try bus.writeRawPacket(data)
    }

    public func readHardwareErrorStatus() throws -> [UInt8] {
        try bus.syncRead(XL330.hardwareErrorStatus, ids: allMotorIDs)
    }

    public func ping(id: UInt8) throws -> Bool {
        try bus.ping(id: id)
    }

    /// Reboot motors (all, or only those with a non-voltage hardware error),
    /// then ping until they come back or `timeout` elapses.
    /// Port of controller.rs `reboot`.
    public func reboot(onErrorStatusOnly: Bool, rebootTimeout: TimeInterval) throws {
        var faultyIDs: [UInt8]
        if onErrorStatusOnly {
            let errorStatus = try readHardwareErrorStatus()
            // Ignore input voltage error (status == 1) for the reboot decision.
            faultyIDs = zip(allMotorIDs, errorStatus).compactMap { id, status in
                (status != 0 && status != 1) ? id : nil
            }
        } else {
            faultyIDs = allMotorIDs
        }

        let idToName = Dictionary(uniqueKeysWithValues: motorNameToID.map { ($1, $0) })
        for id in faultyIDs {
            logger.warning("Rebooting motor \(idToName[id] ?? "?") (id=\(id))")
            _ = try bus.reboot(id: id)
        }

        var missingIDs = faultyIDs
        let start = Date()
        while !missingIDs.isEmpty, Date().timeIntervalSince(start) < rebootTimeout {
            Thread.sleep(forTimeInterval: 0.1)
            missingIDs = missingIDs.filter { id in
                !((try? bus.ping(id: id)) ?? false)
            }
        }
        guard missingIDs.isEmpty else {
            let names = missingIDs.map { idToName[$0] ?? "Unknown(\($0))" }
            throw MotorError.missingMotors(names)
        }
    }
}

/// Execute an operation with automatic retry on transient failures (timeouts/
/// interrupts only — non-transient errors fail immediately).
/// Port of control_loop.rs `with_retry` (20 ms delay between attempts).
public func withRetry<T>(attempts: Int, _ op: () throws -> T) throws -> T {
    let retryDelay: TimeInterval = 0.020
    var lastError: Error = MotorError.communicationError
    for attempt in 0..<attempts {
        do {
            let value = try op()
            if attempt > 0 {
                MotorLog(category: "retry").info("Serial I/O recovered after \(attempt) retries")
            }
            return value
        } catch let error as DynamixelCommunicationError where attempt < attempts - 1 {
            switch error {
            case .timeout, .interrupted:
                lastError = error
                Thread.sleep(forTimeInterval: retryDelay)
            default:
                throw error
            }
        } catch {
            throw error
        }
    }
    throw lastError
}

struct MotorLog {
    let category: String

    func info(_ message: String) {
        FileHandle.standardError.write(Data("[INFO] \(category): \(message)\n".utf8))
    }

    func warning(_ message: String) {
        FileHandle.standardError.write(Data("[WARNING] \(category): \(message)\n".utf8))
    }

    func error(_ message: String) {
        FileHandle.standardError.write(Data("[ERROR] \(category): \(message)\n".utf8))
    }
}
