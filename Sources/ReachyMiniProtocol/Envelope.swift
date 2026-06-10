import Foundation

// The {"type": ...} discriminated envelopes, port of io/protocol.py's
// AnyCommand / AnyMessage / AnyServerMsg TypeAdapters @ 03fc795.

public enum ProtocolError: Error, Equatable {
    case unknownType(String)
    case missingType
}

/// Client -> daemon message (any command, or a task request).
/// Mirrors `message_adapter` (AnyCommand | TaskRequest).
public enum ClientMessage: Codable, Equatable, Sendable {
    case setTarget(SetTargetCmd)
    case setHeadJoints(SetHeadJointsCmd)
    case setBodyYaw(SetBodyYawCmd)
    case setAntennas(SetAntennasCmd)
    case setFullTarget(SetFullTargetCmd)
    case gotoTarget(GotoTargetCmd)
    case wakeUp
    case gotoSleep
    case playSound(PlaySoundCmd)
    case setMotorMode(SetMotorModeCmd)
    case setTorque(SetTorqueCmd)
    case getMotorMode
    case setGravityCompensation(SetGravityCompensationCmd)
    case setAutomaticBodyYaw(SetAutomaticBodyYawCmd)
    case getState
    case getVersion
    case getHardwareID
    case startRecording
    case stopRecording
    case appendRecord(AppendRecordCmd)
    case setSpeechOffsets(SetSpeechOffsetsCmd)
    case setWobbling(SetWobblingCmd)
    case setVolume(SetVolumeCmd)
    case getVolume
    case setMicrophoneVolume(SetMicrophoneVolumeCmd)
    case getMicrophoneVolume
    case subscribeLogs
    case unsubscribeLogs
    case restartDaemon
    case uploadMoveStart(UploadMoveStartCmd)
    case uploadMoveChunk(UploadMoveChunkCmd)
    case uploadMoveFinish(UploadMoveFinishCmd)
    case uploadAudioStart(UploadAudioStartCmd)
    case uploadAudioChunk(UploadAudioChunkCmd)
    case uploadAudioFinish(UploadAudioFinishCmd)
    case playUploadedMove(PlayUploadedMoveCmd)
    case cancelMove(CancelMoveCmd)
    case playUploadedAudio(PlayUploadedAudioCmd)
    case cancelAudio(CancelAudioCmd)
    case clearIncomingAudio
    case applyAudioConfig(ApplyAudioConfigCmd)
    case readAudioParameter(ReadAudioParameterCmd)
    case task(TaskRequest)

    public var typeName: String {
        switch self {
        case .setTarget: return "set_target"
        case .setHeadJoints: return "set_head_joints"
        case .setBodyYaw: return "set_body_yaw"
        case .setAntennas: return "set_antennas"
        case .setFullTarget: return "set_full_target"
        case .gotoTarget: return "goto_target"
        case .wakeUp: return "wake_up"
        case .gotoSleep: return "goto_sleep"
        case .playSound: return "play_sound"
        case .setMotorMode: return "set_motor_mode"
        case .setTorque: return "set_torque"
        case .getMotorMode: return "get_motor_mode"
        case .setGravityCompensation: return "set_gravity_compensation"
        case .setAutomaticBodyYaw: return "set_automatic_body_yaw"
        case .getState: return "get_state"
        case .getVersion: return "get_version"
        case .getHardwareID: return "get_hardware_id"
        case .startRecording: return "start_recording"
        case .stopRecording: return "stop_recording"
        case .appendRecord: return "append_record"
        case .setSpeechOffsets: return "set_speech_offsets"
        case .setWobbling: return "set_wobbling"
        case .setVolume: return "set_volume"
        case .getVolume: return "get_volume"
        case .setMicrophoneVolume: return "set_microphone_volume"
        case .getMicrophoneVolume: return "get_microphone_volume"
        case .subscribeLogs: return "subscribe_logs"
        case .unsubscribeLogs: return "unsubscribe_logs"
        case .restartDaemon: return "restart_daemon"
        case .uploadMoveStart: return "upload_move_start"
        case .uploadMoveChunk: return "upload_move_chunk"
        case .uploadMoveFinish: return "upload_move_finish"
        case .uploadAudioStart: return "upload_audio_start"
        case .uploadAudioChunk: return "upload_audio_chunk"
        case .uploadAudioFinish: return "upload_audio_finish"
        case .playUploadedMove: return "play_uploaded_move"
        case .cancelMove: return "cancel_move"
        case .playUploadedAudio: return "play_uploaded_audio"
        case .cancelAudio: return "cancel_audio"
        case .clearIncomingAudio: return "clear_incoming_audio"
        case .applyAudioConfig: return "apply_audio_config"
        case .readAudioParameter: return "read_audio_parameter"
        case .task: return "task"
        }
    }

    private enum TypeKey: String, CodingKey { case type }

    public init(from decoder: Decoder) throws {
        let typeContainer = try decoder.container(keyedBy: TypeKey.self)
        guard let type = try typeContainer.decodeIfPresent(String.self, forKey: .type) else {
            throw ProtocolError.missingType
        }
        switch type {
        case "set_target": self = .setTarget(try SetTargetCmd(from: decoder))
        case "set_head_joints": self = .setHeadJoints(try SetHeadJointsCmd(from: decoder))
        case "set_body_yaw": self = .setBodyYaw(try SetBodyYawCmd(from: decoder))
        case "set_antennas": self = .setAntennas(try SetAntennasCmd(from: decoder))
        case "set_full_target": self = .setFullTarget(try SetFullTargetCmd(from: decoder))
        case "goto_target": self = .gotoTarget(try GotoTargetCmd(from: decoder))
        case "wake_up": self = .wakeUp
        case "goto_sleep": self = .gotoSleep
        case "play_sound": self = .playSound(try PlaySoundCmd(from: decoder))
        case "set_motor_mode": self = .setMotorMode(try SetMotorModeCmd(from: decoder))
        case "set_torque": self = .setTorque(try SetTorqueCmd(from: decoder))
        case "get_motor_mode": self = .getMotorMode
        case "set_gravity_compensation": self = .setGravityCompensation(try SetGravityCompensationCmd(from: decoder))
        case "set_automatic_body_yaw": self = .setAutomaticBodyYaw(try SetAutomaticBodyYawCmd(from: decoder))
        case "get_state": self = .getState
        case "get_version": self = .getVersion
        case "get_hardware_id": self = .getHardwareID
        case "start_recording": self = .startRecording
        case "stop_recording": self = .stopRecording
        case "append_record": self = .appendRecord(try AppendRecordCmd(from: decoder))
        case "set_speech_offsets": self = .setSpeechOffsets(try SetSpeechOffsetsCmd(from: decoder))
        case "set_wobbling": self = .setWobbling(try SetWobblingCmd(from: decoder))
        case "set_volume": self = .setVolume(try SetVolumeCmd(from: decoder))
        case "get_volume": self = .getVolume
        case "set_microphone_volume": self = .setMicrophoneVolume(try SetMicrophoneVolumeCmd(from: decoder))
        case "get_microphone_volume": self = .getMicrophoneVolume
        case "subscribe_logs": self = .subscribeLogs
        case "unsubscribe_logs": self = .unsubscribeLogs
        case "restart_daemon": self = .restartDaemon
        case "upload_move_start": self = .uploadMoveStart(try UploadMoveStartCmd(from: decoder))
        case "upload_move_chunk": self = .uploadMoveChunk(try UploadMoveChunkCmd(from: decoder))
        case "upload_move_finish": self = .uploadMoveFinish(try UploadMoveFinishCmd(from: decoder))
        case "upload_audio_start": self = .uploadAudioStart(try UploadAudioStartCmd(from: decoder))
        case "upload_audio_chunk": self = .uploadAudioChunk(try UploadAudioChunkCmd(from: decoder))
        case "upload_audio_finish": self = .uploadAudioFinish(try UploadAudioFinishCmd(from: decoder))
        case "play_uploaded_move": self = .playUploadedMove(try PlayUploadedMoveCmd(from: decoder))
        case "cancel_move": self = .cancelMove(try CancelMoveCmd(from: decoder))
        case "play_uploaded_audio": self = .playUploadedAudio(try PlayUploadedAudioCmd(from: decoder))
        case "cancel_audio": self = .cancelAudio(try CancelAudioCmd(from: decoder))
        case "clear_incoming_audio": self = .clearIncomingAudio
        case "apply_audio_config": self = .applyAudioConfig(try ApplyAudioConfigCmd(from: decoder))
        case "read_audio_parameter": self = .readAudioParameter(try ReadAudioParameterCmd(from: decoder))
        case "task": self = .task(try TaskRequest(from: decoder))
        default: throw ProtocolError.unknownType(type)
        }
    }

    public func encode(to encoder: Encoder) throws {
        var typeContainer = encoder.container(keyedBy: TypeKey.self)
        try typeContainer.encode(typeName, forKey: .type)
        switch self {
        case .setTarget(let c): try c.encode(to: encoder)
        case .setHeadJoints(let c): try c.encode(to: encoder)
        case .setBodyYaw(let c): try c.encode(to: encoder)
        case .setAntennas(let c): try c.encode(to: encoder)
        case .setFullTarget(let c): try c.encode(to: encoder)
        case .gotoTarget(let c): try c.encode(to: encoder)
        case .playSound(let c): try c.encode(to: encoder)
        case .setMotorMode(let c): try c.encode(to: encoder)
        case .setTorque(let c): try c.encode(to: encoder)
        case .setGravityCompensation(let c): try c.encode(to: encoder)
        case .setAutomaticBodyYaw(let c): try c.encode(to: encoder)
        case .appendRecord(let c): try c.encode(to: encoder)
        case .setSpeechOffsets(let c): try c.encode(to: encoder)
        case .setWobbling(let c): try c.encode(to: encoder)
        case .setVolume(let c): try c.encode(to: encoder)
        case .setMicrophoneVolume(let c): try c.encode(to: encoder)
        case .uploadMoveStart(let c): try c.encode(to: encoder)
        case .uploadMoveChunk(let c): try c.encode(to: encoder)
        case .uploadMoveFinish(let c): try c.encode(to: encoder)
        case .uploadAudioStart(let c): try c.encode(to: encoder)
        case .uploadAudioChunk(let c): try c.encode(to: encoder)
        case .uploadAudioFinish(let c): try c.encode(to: encoder)
        case .playUploadedMove(let c): try c.encode(to: encoder)
        case .cancelMove(let c): try c.encode(to: encoder)
        case .playUploadedAudio(let c): try c.encode(to: encoder)
        case .cancelAudio(let c): try c.encode(to: encoder)
        case .applyAudioConfig(let c): try c.encode(to: encoder)
        case .readAudioParameter(let c): try c.encode(to: encoder)
        case .task(let t): try t.encode(to: encoder)
        case .wakeUp, .gotoSleep, .getMotorMode, .getState, .getVersion, .getHardwareID,
             .startRecording, .stopRecording, .getVolume, .getMicrophoneVolume,
             .subscribeLogs, .unsubscribeLogs, .restartDaemon, .clearIncomingAudio:
            break  // type-only commands
        }
    }
}

/// Daemon -> client message. Mirrors `server_msg_adapter`.
public enum ServerMessage: Codable, Equatable, Sendable {
    case jointPositions(JointPositionsMsg)
    case headPose(HeadPoseMsg)
    case imuData(ImuDataMsg)
    case recordedData(RecordedDataMsg)
    case daemonStatus(DaemonStatus)
    case taskProgress(TaskProgress)
    case logLine(LogLineMsg)
    case logStreamError(LogStreamErrorMsg)

    public var typeName: String {
        switch self {
        case .jointPositions: return "joint_positions"
        case .headPose: return "head_pose"
        case .imuData: return "imu_data"
        case .recordedData: return "recorded_data"
        case .daemonStatus: return "daemon_status"
        case .taskProgress: return "task_progress"
        case .logLine: return "log_line"
        case .logStreamError: return "log_stream_error"
        }
    }

    private enum TypeKey: String, CodingKey { case type }

    public init(from decoder: Decoder) throws {
        let typeContainer = try decoder.container(keyedBy: TypeKey.self)
        guard let type = try typeContainer.decodeIfPresent(String.self, forKey: .type) else {
            throw ProtocolError.missingType
        }
        switch type {
        case "joint_positions": self = .jointPositions(try JointPositionsMsg(from: decoder))
        case "head_pose": self = .headPose(try HeadPoseMsg(from: decoder))
        case "imu_data": self = .imuData(try ImuDataMsg(from: decoder))
        case "recorded_data": self = .recordedData(try RecordedDataMsg(from: decoder))
        case "daemon_status": self = .daemonStatus(try DaemonStatus(from: decoder))
        case "task_progress": self = .taskProgress(try TaskProgress(from: decoder))
        case "log_line": self = .logLine(try LogLineMsg(from: decoder))
        case "log_stream_error": self = .logStreamError(try LogStreamErrorMsg(from: decoder))
        default: throw ProtocolError.unknownType(type)
        }
    }

    public func encode(to encoder: Encoder) throws {
        var typeContainer = encoder.container(keyedBy: TypeKey.self)
        try typeContainer.encode(typeName, forKey: .type)
        switch self {
        case .jointPositions(let m): try m.encode(to: encoder)
        case .headPose(let m): try m.encode(to: encoder)
        case .imuData(let m): try m.encode(to: encoder)
        case .recordedData(let m): try m.encode(to: encoder)
        case .daemonStatus(let m): try m.encode(to: encoder)
        case .taskProgress(let m): try m.encode(to: encoder)
        case .logLine(let m): try m.encode(to: encoder)
        case .logStreamError(let m): try m.encode(to: encoder)
        }
    }
}

public enum ProtocolJSON {
    /// Decode a client message from wire bytes.
    public static func decodeClientMessage(_ data: Data) throws -> ClientMessage {
        try JSONDecoder().decode(ClientMessage.self, from: data)
    }

    /// Decode a server message from wire bytes.
    public static func decodeServerMessage(_ data: Data) throws -> ServerMessage {
        try JSONDecoder().decode(ServerMessage.self, from: data)
    }

    public static func encode<T: Encodable>(_ value: T) throws -> Data {
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.withoutEscapingSlashes]
        return try encoder.encode(value)
    }

    public static func encodeString<T: Encodable>(_ value: T) throws -> String {
        String(decoding: try encode(value), as: UTF8.self)
    }
}
