import Foundation

// Port of rustypot src/servo/dynamixel/xl330.rs @ 953e9be (register table,
// AnglePosition conversion) and the parts of the generate_servo! macro the
// Reachy Mini stack uses.

/// Fixed-width raw register value with little-endian wire encoding.
public protocol DynamixelRaw: Sendable, Equatable {
    static var byteCount: UInt8 { get }
    init(dynamixelLEBytes: [UInt8]) throws
    var dynamixelLEBytes: [UInt8] { get }
}

extension UInt8: DynamixelRaw {
    public static var byteCount: UInt8 { 1 }
    public init(dynamixelLEBytes bytes: [UInt8]) throws {
        guard bytes.count == 1 else { throw DynamixelCommunicationError.parsing }
        self = bytes[0]
    }
    public var dynamixelLEBytes: [UInt8] { [self] }
}

extension UInt16: DynamixelRaw {
    public static var byteCount: UInt8 { 2 }
    public init(dynamixelLEBytes bytes: [UInt8]) throws {
        guard bytes.count == 2 else { throw DynamixelCommunicationError.parsing }
        self = UInt16(bytes[0]) | (UInt16(bytes[1]) << 8)
    }
    public var dynamixelLEBytes: [UInt8] { [UInt8(self & 0xFF), UInt8(self >> 8)] }
}

extension Int16: DynamixelRaw {
    public static var byteCount: UInt8 { 2 }
    public init(dynamixelLEBytes bytes: [UInt8]) throws {
        self = Int16(bitPattern: try UInt16(dynamixelLEBytes: bytes))
    }
    public var dynamixelLEBytes: [UInt8] { UInt16(bitPattern: self).dynamixelLEBytes }
}

extension UInt32: DynamixelRaw {
    public static var byteCount: UInt8 { 4 }
    public init(dynamixelLEBytes bytes: [UInt8]) throws {
        guard bytes.count == 4 else { throw DynamixelCommunicationError.parsing }
        self = UInt32(bytes[0]) | (UInt32(bytes[1]) << 8) | (UInt32(bytes[2]) << 16) | (UInt32(bytes[3]) << 24)
    }
    public var dynamixelLEBytes: [UInt8] {
        [UInt8(self & 0xFF), UInt8((self >> 8) & 0xFF), UInt8((self >> 16) & 0xFF), UInt8((self >> 24) & 0xFF)]
    }
}

extension Int32: DynamixelRaw {
    public static var byteCount: UInt8 { 4 }
    public init(dynamixelLEBytes bytes: [UInt8]) throws {
        self = Int32(bitPattern: try UInt32(dynamixelLEBytes: bytes))
    }
    public var dynamixelLEBytes: [UInt8] { UInt32(bitPattern: self).dynamixelLEBytes }
}

/// A typed register address on the control table.
public struct DynamixelRegister<Raw: DynamixelRaw>: Sendable {
    public let address: UInt8
    public init(_ address: UInt8) { self.address = address }
}

// MARK: - Typed bus operations

extension DynamixelBus {
    public func read<R: DynamixelRaw>(_ register: DynamixelRegister<R>, id: UInt8) throws -> R {
        let bytes = try read(id: id, address: register.address, length: R.byteCount)
        return try R(dynamixelLEBytes: bytes)
    }

    public func write<R: DynamixelRaw>(_ register: DynamixelRegister<R>, id: UInt8, value: R) throws {
        try write(id: id, address: register.address, data: value.dynamixelLEBytes)
    }

    public func syncRead<R: DynamixelRaw>(_ register: DynamixelRegister<R>, ids: [UInt8]) throws -> [R] {
        let raw = try syncRead(ids: ids, address: register.address, length: R.byteCount)
        return try raw.map { try R(dynamixelLEBytes: $0) }
    }

    public func syncWrite<R: DynamixelRaw>(_ register: DynamixelRegister<R>, ids: [UInt8], values: [R]) throws {
        try syncWrite(ids: ids, address: register.address, data: values.map(\.dynamixelLEBytes))
    }
}

// MARK: - XL330 control table

public enum XL330 {
    // EEPROM
    public static let modelNumber = DynamixelRegister<UInt16>(0)
    public static let modelInformation = DynamixelRegister<UInt32>(2)
    public static let firmwareVersion = DynamixelRegister<UInt8>(6)
    public static let id = DynamixelRegister<UInt8>(7)
    public static let baudRate = DynamixelRegister<UInt8>(8)
    public static let returnDelayTime = DynamixelRegister<UInt8>(9)
    public static let driveMode = DynamixelRegister<UInt8>(10)
    public static let operatingMode = DynamixelRegister<UInt8>(11)
    public static let secondaryID = DynamixelRegister<UInt8>(12)
    public static let protocolType = DynamixelRegister<UInt8>(13)
    public static let homingOffset = DynamixelRegister<Int32>(20)
    public static let movingThreshold = DynamixelRegister<UInt32>(24)
    public static let temperatureLimit = DynamixelRegister<UInt8>(31)
    public static let maxVoltageLimit = DynamixelRegister<UInt16>(32)
    public static let minVoltageLimit = DynamixelRegister<UInt16>(34)
    public static let pwmLimit = DynamixelRegister<UInt16>(36)
    public static let currentLimit = DynamixelRegister<UInt16>(38)
    public static let accelerationLimit = DynamixelRegister<UInt32>(40)
    public static let velocityLimit = DynamixelRegister<UInt32>(44)
    /// NOTE: on the XL330 control table, *max* position limit is at 48 and
    /// *min* at 52 (in that order) — matches rustypot and the e-manual.
    public static let maxPositionLimit = DynamixelRegister<Int32>(48)
    public static let minPositionLimit = DynamixelRegister<Int32>(52)
    public static let startupConfiguration = DynamixelRegister<UInt8>(60)
    public static let pwmSlope = DynamixelRegister<UInt8>(62)
    public static let shutdown = DynamixelRegister<UInt8>(63)
    // RAM
    public static let torqueEnable = DynamixelRegister<UInt8>(64)
    public static let led = DynamixelRegister<UInt8>(65)
    public static let statusReturnLevel = DynamixelRegister<UInt8>(68)
    public static let registeredInstruction = DynamixelRegister<UInt8>(69)
    public static let hardwareErrorStatus = DynamixelRegister<UInt8>(70)
    public static let velocityIGain = DynamixelRegister<UInt16>(76)
    public static let velocityPGain = DynamixelRegister<UInt16>(78)
    public static let positionDGain = DynamixelRegister<UInt16>(80)
    public static let positionIGain = DynamixelRegister<UInt16>(82)
    public static let positionPGain = DynamixelRegister<UInt16>(84)
    public static let feedforward2ndGain = DynamixelRegister<UInt16>(88)
    public static let feedforward1stGain = DynamixelRegister<UInt16>(90)
    public static let busWatchdog = DynamixelRegister<UInt8>(98)
    public static let goalPWM = DynamixelRegister<UInt16>(100)
    /// 1 mA per LSB.
    public static let goalCurrent = DynamixelRegister<Int16>(102)
    public static let goalVelocity = DynamixelRegister<Int32>(104)
    public static let profileAcceleration = DynamixelRegister<UInt32>(108)
    public static let profileVelocity = DynamixelRegister<UInt32>(112)
    public static let goalPosition = DynamixelRegister<Int32>(116)
    public static let realtimeTick = DynamixelRegister<UInt16>(120)
    public static let moving = DynamixelRegister<UInt8>(122)
    public static let movingStatus = DynamixelRegister<UInt8>(123)
    public static let presentPWM = DynamixelRegister<UInt16>(124)
    /// 1 mA per LSB.
    public static let presentCurrent = DynamixelRegister<Int16>(126)
    public static let presentVelocity = DynamixelRegister<Int32>(128)
    public static let presentPosition = DynamixelRegister<Int32>(132)
    public static let velocityTrajectory = DynamixelRegister<UInt32>(136)
    public static let positionTrajectory = DynamixelRegister<UInt32>(140)
    /// 0.1 V per LSB.
    public static let presentInputVoltage = DynamixelRegister<UInt16>(144)
    /// 1 degC per LSB.
    public static let presentTemperature = DynamixelRegister<UInt8>(146)
    public static let backupReady = DynamixelRegister<UInt8>(147)

    /// Operating modes (register 11).
    public enum OperatingMode: UInt8, Sendable {
        case currentControl = 0
        case velocityControl = 1
        case positionControl = 3
        case extendedPositionControl = 4
        case currentBasedPositionControl = 5
        case pwmControl = 16
    }

    /// Position <-> radians conversion (rustypot `AnglePosition`):
    /// `rad = 2*pi*raw/4096 - pi`; the reverse TRUNCATES toward zero exactly
    /// like Rust's `as i32` — do not "fix" this to rounding, parity matters.
    public enum AnglePosition {
        public static func fromRaw(_ raw: Int32) -> Double {
            (2.0 * Double.pi * Double(raw) / 4096.0) - Double.pi
        }
        public static func toRaw(_ value: Double) -> Int32 {
            Int32(4096.0 * (Double.pi + value) / (2.0 * Double.pi))
        }
    }

    // MARK: Semantic accessors (units converted, matching rustypot wrappers)

    public static func syncReadPresentPosition(_ bus: DynamixelBus, ids: [UInt8]) throws -> [Double] {
        try bus.syncRead(presentPosition, ids: ids).map(AnglePosition.fromRaw)
    }

    public static func syncWriteGoalPosition(_ bus: DynamixelBus, ids: [UInt8], positions: [Double]) throws {
        try bus.syncWrite(goalPosition, ids: ids, values: positions.map(AnglePosition.toRaw))
    }

    public static func readPresentPosition(_ bus: DynamixelBus, id: UInt8) throws -> Double {
        AnglePosition.fromRaw(try bus.read(presentPosition, id: id))
    }

    public static func writeGoalPosition(_ bus: DynamixelBus, id: UInt8, position: Double) throws {
        try bus.write(goalPosition, id: id, value: AnglePosition.toRaw(position))
    }

    public static func syncWriteTorqueEnable(_ bus: DynamixelBus, ids: [UInt8], enables: [Bool]) throws {
        try bus.syncWrite(torqueEnable, ids: ids, values: enables.map { $0 ? UInt8(1) : UInt8(0) })
    }

    public static func syncReadTorqueEnable(_ bus: DynamixelBus, ids: [UInt8]) throws -> [Bool] {
        try bus.syncRead(torqueEnable, ids: ids).map { $0 != 0 }
    }

    /// Register-table snapshot used by the parity test against rustypot's
    /// generate_servo! declaration: (name, address, byte size).
    public static let registerTable: [(name: String, address: UInt8, size: UInt8)] = [
        ("model_number", 0, 2), ("model_information", 2, 4), ("firmware_version", 6, 1),
        ("id", 7, 1), ("baud_rate", 8, 1), ("return_delay_time", 9, 1), ("drive_mode", 10, 1),
        ("operating_mode", 11, 1), ("secondary_id", 12, 1), ("protocol_type", 13, 1),
        ("homing_offset", 20, 4), ("moving_threshold", 24, 4), ("temperature_limit", 31, 1),
        ("max_voltage_limit", 32, 2), ("min_voltage_limit", 34, 2), ("pwm_limit", 36, 2),
        ("current_limit", 38, 2), ("acceleration_limit", 40, 4), ("velocity_limit", 44, 4),
        ("max_position_limit", 48, 4), ("min_position_limit", 52, 4),
        ("startup_configuration", 60, 1), ("pwm_slope", 62, 1), ("shutdown", 63, 1),
        ("torque_enable", 64, 1), ("led", 65, 1), ("status_return_level", 68, 1),
        ("registered_instruction", 69, 1), ("hardware_error_status", 70, 1),
        ("velocity_i_gain", 76, 2), ("velocity_p_gain", 78, 2), ("position_d_gain", 80, 2),
        ("position_i_gain", 82, 2), ("position_p_gain", 84, 2), ("feedforward_2nd_gain", 88, 2),
        ("feedforward_1st_gain", 90, 2), ("bus_watchdog", 98, 1), ("goal_pwm", 100, 2),
        ("goal_current", 102, 2), ("goal_velocity", 104, 4), ("profile_acceleration", 108, 4),
        ("profile_velocity", 112, 4), ("goal_position", 116, 4), ("realtime_tick", 120, 2),
        ("moving", 122, 1), ("moving_status", 123, 1), ("present_pwm", 124, 2),
        ("present_current", 126, 2), ("present_velocity", 128, 4), ("present_position", 132, 4),
        ("velocity_trajectory", 136, 4), ("position_trajectory", 140, 4),
        ("present_input_voltage", 144, 2), ("present_temperature", 146, 1), ("backup_ready", 147, 1),
    ]
}

/// Hardware error status bits (register 70), per the XL330 e-manual.
/// The Reachy Mini servos are configured with shutdown = 52 =
/// overload (0x20) | electrical shock (0x10) | overheating (0x04).
public struct XL330HardwareError: OptionSet, Sendable {
    public let rawValue: UInt8
    public init(rawValue: UInt8) { self.rawValue = rawValue }

    public static let inputVoltage = XL330HardwareError(rawValue: 1 << 0)
    public static let overheating = XL330HardwareError(rawValue: 1 << 2)
    public static let motorEncoder = XL330HardwareError(rawValue: 1 << 3)
    public static let electricalShock = XL330HardwareError(rawValue: 1 << 4)
    public static let overload = XL330HardwareError(rawValue: 1 << 5)

    public var descriptions: [String] {
        var out: [String] = []
        if contains(.inputVoltage) { out.append("Input voltage error") }
        if contains(.overheating) { out.append("Overheating error") }
        if contains(.motorEncoder) { out.append("Motor encoder error") }
        if contains(.electricalShock) { out.append("Electrical shock error") }
        if contains(.overload) { out.append("Overload error") }
        return out
    }
}
