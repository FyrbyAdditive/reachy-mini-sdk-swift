import Foundation

// Client -> daemon commands, port of io/protocol.py @ 03fc795.
//
// Wire-format notes (pinned by Pydantic-generated fixtures):
// - Optional fields serialize as explicit JSON nulls (pydantic
//   model_dump_json default); custom encode(to:) below replicates that.
// - Defaults match the Pydantic field defaults exactly.

public struct SetTargetCmd: Codable, Equatable, Sendable {
    /// 4x4 head pose, row-major flattened (16 values).
    public var head: [Double]
    public init(head: [Double]) { self.head = head }
}

public struct SetHeadJointsCmd: Codable, Equatable, Sendable {
    /// 7 values: [bodyYaw, stewart1...6].
    public var joints: [Double]
    public init(joints: [Double]) { self.joints = joints }
}

public struct SetBodyYawCmd: Codable, Equatable, Sendable {
    public var bodyYaw: Double
    public init(bodyYaw: Double) { self.bodyYaw = bodyYaw }
    enum CodingKeys: String, CodingKey { case bodyYaw = "body_yaw" }
}

public struct SetAntennasCmd: Codable, Equatable, Sendable {
    /// [right, left] in radians.
    public var antennas: [Double]
    public init(antennas: [Double]) { self.antennas = antennas }
}

public struct SetFullTargetCmd: Codable, Equatable, Sendable {
    public var head: [Double]?
    public var antennas: [Double]?
    public var bodyYaw: Double?

    public init(head: [Double]? = nil, antennas: [Double]? = nil, bodyYaw: Double? = nil) {
        self.head = head
        self.antennas = antennas
        self.bodyYaw = bodyYaw
    }

    enum CodingKeys: String, CodingKey {
        case head, antennas
        case bodyYaw = "body_yaw"
    }

    public func encode(to encoder: Encoder) throws {
        var c = encoder.container(keyedBy: CodingKeys.self)
        try c.encode(head, forKey: .head)
        try c.encode(antennas, forKey: .antennas)
        try c.encode(bodyYaw, forKey: .bodyYaw)
    }
}

public struct GotoTargetCmd: Codable, Equatable, Sendable {
    public var head: [Double]?
    public var antennas: [Double]?
    public var duration: Double
    public var bodyYaw: Double?

    public init(head: [Double]? = nil, antennas: [Double]? = nil, duration: Double = 0.5, bodyYaw: Double? = nil) {
        self.head = head
        self.antennas = antennas
        self.duration = duration
        self.bodyYaw = bodyYaw
    }

    enum CodingKeys: String, CodingKey {
        case head, antennas, duration
        case bodyYaw = "body_yaw"
    }

    public init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        head = try c.decodeIfPresent([Double].self, forKey: .head)
        antennas = try c.decodeIfPresent([Double].self, forKey: .antennas)
        duration = try c.decodeIfPresent(Double.self, forKey: .duration) ?? 0.5
        bodyYaw = try c.decodeIfPresent(Double.self, forKey: .bodyYaw)
    }

    public func encode(to encoder: Encoder) throws {
        var c = encoder.container(keyedBy: CodingKeys.self)
        try c.encode(head, forKey: .head)
        try c.encode(antennas, forKey: .antennas)
        try c.encode(duration, forKey: .duration)
        try c.encode(bodyYaw, forKey: .bodyYaw)
    }
}

public struct PlaySoundCmd: Codable, Equatable, Sendable {
    public var file: String
    public init(file: String) { self.file = file }
}

public struct SetMotorModeCmd: Codable, Equatable, Sendable {
    /// "enabled" | "disabled" | "gravity_compensation" (kept as a free string
    /// like upstream; parse with MotorControlMode where needed).
    public var mode: String
    public init(mode: String) { self.mode = mode }
    public init(mode: MotorControlMode) { self.mode = mode.rawValue }
}

public struct SetTorqueCmd: Codable, Equatable, Sendable {
    public var on: Bool
    /// Motor names (e.g. "stewart_1"), or nil for all.
    public var ids: [String]?

    public init(on: Bool, ids: [String]? = nil) {
        self.on = on
        self.ids = ids
    }

    public func encode(to encoder: Encoder) throws {
        var c = encoder.container(keyedBy: CodingKeys.self)
        try c.encode(on, forKey: .on)
        try c.encode(ids, forKey: .ids)
    }

    enum CodingKeys: String, CodingKey { case on, ids }
}

public struct SetGravityCompensationCmd: Codable, Equatable, Sendable {
    public var enabled: Bool
    public init(enabled: Bool) { self.enabled = enabled }
}

public struct SetAutomaticBodyYawCmd: Codable, Equatable, Sendable {
    public var enabled: Bool
    public init(enabled: Bool) { self.enabled = enabled }
}

public struct AppendRecordCmd: Codable, Equatable, Sendable {
    public var record: [String: JSONValue]
    public init(record: [String: JSONValue]) { self.record = record }
}

public struct SetVolumeCmd: Codable, Equatable, Sendable {
    /// 0-100.
    public var volume: Int
    public init(volume: Int) { self.volume = volume }
}

public struct SetMicrophoneVolumeCmd: Codable, Equatable, Sendable {
    /// 0-100.
    public var volume: Int
    public init(volume: Int) { self.volume = volume }
}

public struct SetSpeechOffsetsCmd: Codable, Equatable, Sendable {
    /// [x_m, y_m, z_m, roll_rad, pitch_rad, yaw_rad].
    public var offsets: [Double]
    public init(offsets: [Double]) { self.offsets = offsets }
}

public struct SetWobblingCmd: Codable, Equatable, Sendable {
    public var enabled: Bool
    public init(enabled: Bool) { self.enabled = enabled }
}

public struct AudioParamPair: Codable, Equatable, Sendable {
    public var name: String
    public var values: [Double]
    public init(name: String, values: [Double]) {
        self.name = name
        self.values = values
    }
}

public struct ApplyAudioConfigCmd: Codable, Equatable, Sendable {
    public var config: [AudioParamPair]
    public var verify: Bool

    public init(config: [AudioParamPair], verify: Bool = true) {
        self.config = config
        self.verify = verify
    }

    public init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        config = try c.decode([AudioParamPair].self, forKey: .config)
        verify = try c.decodeIfPresent(Bool.self, forKey: .verify) ?? true
    }

    enum CodingKeys: String, CodingKey { case config, verify }
}

public struct ReadAudioParameterCmd: Codable, Equatable, Sendable {
    public var name: String
    public init(name: String) { self.name = name }
}

// MARK: - Uploaded moves / audio

public enum MoveUploadEncoding: String, Codable, Sendable, Equatable {
    case json
    case gzipBase64 = "gzip+base64"
}

public struct UploadMoveStartCmd: Codable, Equatable, Sendable {
    public var uploadID: String
    /// 1...4096 (~64 MB max wire payload).
    public var totalChunks: Int
    public var description: String
    public var estimatedDurationS: Double
    public var encoding: MoveUploadEncoding

    public init(
        uploadID: String,
        totalChunks: Int,
        description: String = "",
        estimatedDurationS: Double = 0.0,
        encoding: MoveUploadEncoding = .json
    ) {
        self.uploadID = uploadID
        self.totalChunks = totalChunks
        self.description = description
        self.estimatedDurationS = estimatedDurationS
        self.encoding = encoding
    }

    enum CodingKeys: String, CodingKey {
        case uploadID = "upload_id"
        case totalChunks = "total_chunks"
        case description
        case estimatedDurationS = "estimated_duration_s"
        case encoding
    }

    public init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        uploadID = try c.decode(String.self, forKey: .uploadID)
        totalChunks = try c.decode(Int.self, forKey: .totalChunks)
        description = try c.decodeIfPresent(String.self, forKey: .description) ?? ""
        estimatedDurationS = try c.decodeIfPresent(Double.self, forKey: .estimatedDurationS) ?? 0.0
        encoding = try c.decodeIfPresent(MoveUploadEncoding.self, forKey: .encoding) ?? .json
    }
}

public struct UploadMoveChunkCmd: Codable, Equatable, Sendable {
    public var uploadID: String
    public var chunkIndex: Int
    /// Max 16 KB per chunk.
    public var chunk: String

    public init(uploadID: String, chunkIndex: Int, chunk: String) {
        self.uploadID = uploadID
        self.chunkIndex = chunkIndex
        self.chunk = chunk
    }

    enum CodingKeys: String, CodingKey {
        case uploadID = "upload_id"
        case chunkIndex = "chunk_index"
        case chunk
    }
}

public struct UploadMoveFinishCmd: Codable, Equatable, Sendable {
    public var uploadID: String
    public init(uploadID: String) { self.uploadID = uploadID }
    enum CodingKeys: String, CodingKey { case uploadID = "upload_id" }
}

public struct UploadAudioStartCmd: Codable, Equatable, Sendable {
    public var uploadID: String
    /// 1...16384 (~256 MB max wire payload).
    public var totalChunks: Int
    public var encoding: String
    public var description: String

    public init(uploadID: String, totalChunks: Int, encoding: String = "wav-base64", description: String = "") {
        self.uploadID = uploadID
        self.totalChunks = totalChunks
        self.encoding = encoding
        self.description = description
    }

    enum CodingKeys: String, CodingKey {
        case uploadID = "upload_id"
        case totalChunks = "total_chunks"
        case encoding
        case description
    }

    public init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        uploadID = try c.decode(String.self, forKey: .uploadID)
        totalChunks = try c.decode(Int.self, forKey: .totalChunks)
        encoding = try c.decodeIfPresent(String.self, forKey: .encoding) ?? "wav-base64"
        description = try c.decodeIfPresent(String.self, forKey: .description) ?? ""
    }
}

public struct UploadAudioChunkCmd: Codable, Equatable, Sendable {
    public var uploadID: String
    public var chunkIndex: Int
    public var chunk: String

    public init(uploadID: String, chunkIndex: Int, chunk: String) {
        self.uploadID = uploadID
        self.chunkIndex = chunkIndex
        self.chunk = chunk
    }

    enum CodingKeys: String, CodingKey {
        case uploadID = "upload_id"
        case chunkIndex = "chunk_index"
        case chunk
    }
}

public struct UploadAudioFinishCmd: Codable, Equatable, Sendable {
    public var uploadID: String
    public init(uploadID: String) { self.uploadID = uploadID }
    enum CodingKeys: String, CodingKey { case uploadID = "upload_id" }
}

public struct PlayUploadedMoveCmd: Codable, Equatable, Sendable {
    public var uploadID: String
    /// Hz, (0, 200].
    public var playFrequency: Double
    public var initialGotoDuration: Double
    /// Positive: audio starts N ms before motion. [-2000, 2000].
    public var audioLeadMs: Double

    public init(
        uploadID: String,
        playFrequency: Double = 100.0,
        initialGotoDuration: Double = 0.0,
        audioLeadMs: Double = 0.0
    ) {
        self.uploadID = uploadID
        self.playFrequency = playFrequency
        self.initialGotoDuration = initialGotoDuration
        self.audioLeadMs = audioLeadMs
    }

    enum CodingKeys: String, CodingKey {
        case uploadID = "upload_id"
        case playFrequency = "play_frequency"
        case initialGotoDuration = "initial_goto_duration"
        case audioLeadMs = "audio_lead_ms"
    }

    public init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        uploadID = try c.decode(String.self, forKey: .uploadID)
        playFrequency = try c.decodeIfPresent(Double.self, forKey: .playFrequency) ?? 100.0
        initialGotoDuration = try c.decodeIfPresent(Double.self, forKey: .initialGotoDuration) ?? 0.0
        audioLeadMs = try c.decodeIfPresent(Double.self, forKey: .audioLeadMs) ?? 0.0
    }
}

public struct CancelMoveCmd: Codable, Equatable, Sendable {
    public var uploadID: String
    public init(uploadID: String) { self.uploadID = uploadID }
    enum CodingKeys: String, CodingKey { case uploadID = "upload_id" }
}

public struct PlayUploadedAudioCmd: Codable, Equatable, Sendable {
    public var uploadID: String
    public init(uploadID: String) { self.uploadID = uploadID }
    enum CodingKeys: String, CodingKey { case uploadID = "upload_id" }
}

public struct CancelAudioCmd: Codable, Equatable, Sendable {
    public var uploadID: String
    public init(uploadID: String) { self.uploadID = uploadID }
    enum CodingKeys: String, CodingKey { case uploadID = "upload_id" }
}
