import Foundation

// Task protocol, port of io/protocol.py @ 03fc795.
//
// Timestamps are kept as opaque ISO-8601 strings: pydantic serializes naive
// datetimes without a timezone suffix ("2026-06-11T01:02:03.456789"), which
// Foundation date strategies don't round-trip cleanly, and no consumer
// computes with them across the wire boundary.

public enum ISOTimestamp {
    /// Format `Date()` the way pydantic formats a naive `datetime.now()`.
    public static func now() -> String {
        format(Date())
    }

    public static func format(_ date: Date) -> String {
        let formatter = DateFormatter()
        formatter.locale = Locale(identifier: "en_US_POSIX")
        formatter.timeZone = TimeZone.current
        formatter.dateFormat = "yyyy-MM-dd'T'HH:mm:ss.SSSSSS"
        return formatter.string(from: date)
    }
}

public struct GotoTaskRequest: Codable, Equatable, Sendable {
    /// 4x4 flattened pose matrix, or nil.
    public var head: [Double]?
    /// [right, left] radians, or nil.
    public var antennas: [Double]?
    public var duration: Double
    public var method: InterpolationTechnique
    public var bodyYaw: Double?

    public init(
        head: [Double]?,
        antennas: [Double]?,
        duration: Double,
        method: InterpolationTechnique,
        bodyYaw: Double?
    ) {
        self.head = head
        self.antennas = antennas
        self.duration = duration
        self.method = method
        self.bodyYaw = bodyYaw
    }

    enum CodingKeys: String, CodingKey {
        case head, antennas, duration, method
        case bodyYaw = "body_yaw"
    }

    public func encode(to encoder: Encoder) throws {
        var c = encoder.container(keyedBy: CodingKeys.self)
        try c.encode(head, forKey: .head)
        try c.encode(antennas, forKey: .antennas)
        try c.encode(duration, forKey: .duration)
        try c.encode(method, forKey: .method)
        try c.encode(bodyYaw, forKey: .bodyYaw)
    }
}

public struct PlayMoveTaskRequest: Codable, Equatable, Sendable {
    public var moveName: String
    public init(moveName: String) { self.moveName = moveName }
    enum CodingKeys: String, CodingKey { case moveName = "move_name" }
}

/// `AnyTaskRequest` is a non-discriminated Pydantic union; resolution is by
/// shape (PlayMoveTaskRequest is the only member with `move_name`).
public enum TaskRequestBody: Codable, Equatable, Sendable {
    case goto(GotoTaskRequest)
    case playMove(PlayMoveTaskRequest)

    public init(from decoder: Decoder) throws {
        enum Probe: String, CodingKey { case moveName = "move_name" }
        let probe = try decoder.container(keyedBy: Probe.self)
        if probe.contains(.moveName) {
            self = .playMove(try PlayMoveTaskRequest(from: decoder))
        } else {
            self = .goto(try GotoTaskRequest(from: decoder))
        }
    }

    public func encode(to encoder: Encoder) throws {
        switch self {
        case .goto(let r): try r.encode(to: encoder)
        case .playMove(let r): try r.encode(to: encoder)
        }
    }
}

public struct TaskRequest: Codable, Equatable, Sendable {
    /// Lowercase UUID string (pydantic str(uuid) form).
    public var uuid: String
    public var req: TaskRequestBody
    public var timestamp: String

    public init(uuid: String = UUID().uuidString.lowercased(), req: TaskRequestBody, timestamp: String = ISOTimestamp.now()) {
        self.uuid = uuid
        self.req = req
        self.timestamp = timestamp
    }
}

public struct TaskProgress: Codable, Equatable, Sendable {
    public var uuid: String
    public var finished: Bool
    public var error: String?
    public var timestamp: String

    public init(uuid: String, finished: Bool = false, error: String? = nil, timestamp: String = ISOTimestamp.now()) {
        self.uuid = uuid
        self.finished = finished
        self.error = error
        self.timestamp = timestamp
    }

    enum CodingKeys: String, CodingKey { case uuid, finished, error, timestamp }

    public init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        uuid = try c.decode(String.self, forKey: .uuid)
        finished = try c.decodeIfPresent(Bool.self, forKey: .finished) ?? false
        error = try c.decodeIfPresent(String.self, forKey: .error)
        timestamp = try c.decode(String.self, forKey: .timestamp)
    }

    public func encode(to encoder: Encoder) throws {
        var c = encoder.container(keyedBy: CodingKeys.self)
        try c.encode(uuid, forKey: .uuid)
        try c.encode(finished, forKey: .finished)
        try c.encode(error, forKey: .error)
        try c.encode(timestamp, forKey: .timestamp)
    }
}
