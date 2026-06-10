import Foundation

// Daemon -> client messages and status models, port of io/protocol.py @ 03fc795.

public struct RobotBackendStatus: Codable, Equatable, Sendable {
    public var ready: Bool
    public var motorControlMode: MotorControlMode
    public var lastAlive: Double?
    public var controlLoopStats: [String: JSONValue]
    public var error: String?

    public init(
        ready: Bool,
        motorControlMode: MotorControlMode,
        lastAlive: Double?,
        controlLoopStats: [String: JSONValue] = [:],
        error: String? = nil
    ) {
        self.ready = ready
        self.motorControlMode = motorControlMode
        self.lastAlive = lastAlive
        self.controlLoopStats = controlLoopStats
        self.error = error
    }

    enum CodingKeys: String, CodingKey {
        case ready
        case motorControlMode = "motor_control_mode"
        case lastAlive = "last_alive"
        case controlLoopStats = "control_loop_stats"
        case error
    }

    public func encode(to encoder: Encoder) throws {
        var c = encoder.container(keyedBy: CodingKeys.self)
        try c.encode(ready, forKey: .ready)
        try c.encode(motorControlMode, forKey: .motorControlMode)
        try c.encode(lastAlive, forKey: .lastAlive)
        try c.encode(controlLoopStats, forKey: .controlLoopStats)
        try c.encode(error, forKey: .error)
    }
}

/// MujocoBackendStatus and MockupSimBackendStatus are wire-identical
/// ({motor_control_mode, error}); a single struct models both.
public struct SimBackendStatus: Codable, Equatable, Sendable {
    public var motorControlMode: MotorControlMode
    public var error: String?

    public init(motorControlMode: MotorControlMode, error: String? = nil) {
        self.motorControlMode = motorControlMode
        self.error = error
    }

    enum CodingKeys: String, CodingKey {
        case motorControlMode = "motor_control_mode"
        case error
    }

    public func encode(to encoder: Encoder) throws {
        var c = encoder.container(keyedBy: CodingKeys.self)
        try c.encode(motorControlMode, forKey: .motorControlMode)
        try c.encode(error, forKey: .error)
    }
}

public enum BackendStatus: Codable, Equatable, Sendable {
    case robot(RobotBackendStatus)
    case sim(SimBackendStatus)

    public init(from decoder: Decoder) throws {
        // Like Pydantic's union resolution: RobotBackendStatus is the only
        // member with a `ready` field.
        if let robot = try? RobotBackendStatus(from: decoder) {
            self = .robot(robot)
        } else {
            self = .sim(try SimBackendStatus(from: decoder))
        }
    }

    public func encode(to encoder: Encoder) throws {
        switch self {
        case .robot(let s): try s.encode(to: encoder)
        case .sim(let s): try s.encode(to: encoder)
        }
    }

    public var motorControlMode: MotorControlMode {
        switch self {
        case .robot(let s): return s.motorControlMode
        case .sim(let s): return s.motorControlMode
        }
    }

    public var error: String? {
        switch self {
        case .robot(let s): return s.error
        case .sim(let s): return s.error
        }
    }
}

public struct DaemonStatus: Codable, Equatable, Sendable {
    public var robotName: String
    public var state: DaemonState
    public var wirelessVersion: Bool
    public var desktopAppDaemon: Bool
    public var simulationEnabled: Bool?
    public var mockupSimEnabled: Bool?
    public var noMedia: Bool
    public var mediaReleased: Bool
    public var cameraSpecsName: String
    public var backendStatus: BackendStatus?
    public var error: String?
    public var wlanIP: String?
    public var version: String?
    public var hardwareID: String?

    public init(
        robotName: String,
        state: DaemonState,
        wirelessVersion: Bool,
        desktopAppDaemon: Bool,
        simulationEnabled: Bool?,
        mockupSimEnabled: Bool?,
        noMedia: Bool = false,
        mediaReleased: Bool = false,
        cameraSpecsName: String = "",
        backendStatus: BackendStatus?,
        error: String? = nil,
        wlanIP: String? = nil,
        version: String? = nil,
        hardwareID: String? = nil
    ) {
        self.robotName = robotName
        self.state = state
        self.wirelessVersion = wirelessVersion
        self.desktopAppDaemon = desktopAppDaemon
        self.simulationEnabled = simulationEnabled
        self.mockupSimEnabled = mockupSimEnabled
        self.noMedia = noMedia
        self.mediaReleased = mediaReleased
        self.cameraSpecsName = cameraSpecsName
        self.backendStatus = backendStatus
        self.error = error
        self.wlanIP = wlanIP
        self.version = version
        self.hardwareID = hardwareID
    }

    enum CodingKeys: String, CodingKey {
        case robotName = "robot_name"
        case state
        case wirelessVersion = "wireless_version"
        case desktopAppDaemon = "desktop_app_daemon"
        case simulationEnabled = "simulation_enabled"
        case mockupSimEnabled = "mockup_sim_enabled"
        case noMedia = "no_media"
        case mediaReleased = "media_released"
        case cameraSpecsName = "camera_specs_name"
        case backendStatus = "backend_status"
        case error
        case wlanIP = "wlan_ip"
        case version
        case hardwareID = "hardware_id"
    }

    public init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        robotName = try c.decode(String.self, forKey: .robotName)
        state = try c.decode(DaemonState.self, forKey: .state)
        wirelessVersion = try c.decode(Bool.self, forKey: .wirelessVersion)
        desktopAppDaemon = try c.decode(Bool.self, forKey: .desktopAppDaemon)
        simulationEnabled = try c.decodeIfPresent(Bool.self, forKey: .simulationEnabled)
        mockupSimEnabled = try c.decodeIfPresent(Bool.self, forKey: .mockupSimEnabled)
        noMedia = try c.decodeIfPresent(Bool.self, forKey: .noMedia) ?? false
        mediaReleased = try c.decodeIfPresent(Bool.self, forKey: .mediaReleased) ?? false
        cameraSpecsName = try c.decodeIfPresent(String.self, forKey: .cameraSpecsName) ?? ""
        backendStatus = try c.decodeIfPresent(BackendStatus.self, forKey: .backendStatus)
        error = try c.decodeIfPresent(String.self, forKey: .error)
        wlanIP = try c.decodeIfPresent(String.self, forKey: .wlanIP)
        version = try c.decodeIfPresent(String.self, forKey: .version)
        hardwareID = try c.decodeIfPresent(String.self, forKey: .hardwareID)
    }

    public func encode(to encoder: Encoder) throws {
        var c = encoder.container(keyedBy: CodingKeys.self)
        try c.encode(robotName, forKey: .robotName)
        try c.encode(state, forKey: .state)
        try c.encode(wirelessVersion, forKey: .wirelessVersion)
        try c.encode(desktopAppDaemon, forKey: .desktopAppDaemon)
        try c.encode(simulationEnabled, forKey: .simulationEnabled)
        try c.encode(mockupSimEnabled, forKey: .mockupSimEnabled)
        try c.encode(noMedia, forKey: .noMedia)
        try c.encode(mediaReleased, forKey: .mediaReleased)
        try c.encode(cameraSpecsName, forKey: .cameraSpecsName)
        try c.encode(backendStatus, forKey: .backendStatus)
        try c.encode(error, forKey: .error)
        try c.encode(wlanIP, forKey: .wlanIP)
        try c.encode(version, forKey: .version)
        try c.encode(hardwareID, forKey: .hardwareID)
    }
}

public struct JointPositionsMsg: Codable, Equatable, Sendable {
    public var headJointPositions: [Double]
    public var antennasJointPositions: [Double]

    public init(headJointPositions: [Double], antennasJointPositions: [Double]) {
        self.headJointPositions = headJointPositions
        self.antennasJointPositions = antennasJointPositions
    }

    enum CodingKeys: String, CodingKey {
        case headJointPositions = "head_joint_positions"
        case antennasJointPositions = "antennas_joint_positions"
    }
}

public struct HeadPoseMsg: Codable, Equatable, Sendable {
    /// 4x4 nested (row-major rows).
    public var headPose: [[Double]]

    public init(headPose: [[Double]]) { self.headPose = headPose }

    enum CodingKeys: String, CodingKey { case headPose = "head_pose" }
}

public struct ImuDataMsg: Codable, Equatable, Sendable {
    public var accelerometer: [Double]
    public var gyroscope: [Double]
    public var quaternion: [Double]
    public var temperature: Double

    public init(accelerometer: [Double], gyroscope: [Double], quaternion: [Double], temperature: Double) {
        self.accelerometer = accelerometer
        self.gyroscope = gyroscope
        self.quaternion = quaternion
        self.temperature = temperature
    }
}

public struct RecordedDataMsg: Codable, Equatable, Sendable {
    public var data: [[String: JSONValue]]
    public init(data: [[String: JSONValue]]) { self.data = data }
}

public struct LogLineMsg: Codable, Equatable, Sendable {
    public var timestamp: String
    public var line: String
    public init(timestamp: String, line: String) {
        self.timestamp = timestamp
        self.line = line
    }
}

public struct LogStreamErrorMsg: Codable, Equatable, Sendable {
    public var error: String
    public init(error: String) { self.error = error }
}
