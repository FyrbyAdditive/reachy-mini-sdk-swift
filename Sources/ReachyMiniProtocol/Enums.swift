// Port of the shared enums in reachy_mini io/protocol.py and
// utils/interpolation.py @ 03fc795. String raw values are wire format.

public enum MotorControlMode: String, Codable, Sendable, Equatable {
    case enabled
    case disabled
    case gravityCompensation = "gravity_compensation"
}

public enum DaemonState: String, Codable, Sendable, Equatable {
    case notInitialized = "not_initialized"
    case starting
    case running
    case stopping
    case stopped
    case error
}

public enum InterpolationTechnique: String, Codable, Sendable, Equatable {
    case linear
    case minJerk = "minjerk"
    case easeInOut = "ease_in_out"
    case cartoon
}
