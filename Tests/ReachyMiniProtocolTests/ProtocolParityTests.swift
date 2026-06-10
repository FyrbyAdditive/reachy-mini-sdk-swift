import Foundation
import Testing
@testable import ReachyMiniProtocol

/// Round-trip parity against Pydantic-serialized fixtures: every message type
/// as emitted by the Python implementation must decode, re-encode, and match
/// structurally (pins field names, null-vs-omitted policy, and defaults).
@Suite struct ProtocolParityTests {
    struct Fixture: Decodable {
        let direction: String
        let json: String
    }

    static func loadFixtures() throws -> [Fixture] {
        let url = try #require(Bundle.module.url(forResource: "protocol_fixtures", withExtension: "jsonl"))
        let text = try String(contentsOf: url, encoding: .utf8)
        return try text.split(separator: "\n").dropFirst().map {
            try JSONDecoder().decode(Fixture.self, from: Data($0.utf8))
        }
    }

    static func canonical(_ jsonString: String) throws -> JSONValue {
        try JSONDecoder().decode(JSONValue.self, from: Data(jsonString.utf8))
    }

    @Test func clientMessagesRoundTrip() throws {
        let fixtures = try Self.loadFixtures().filter { $0.direction == "client" }
        #expect(fixtures.count >= 49)
        for f in fixtures {
            let decoded: ClientMessage
            do {
                decoded = try ProtocolJSON.decodeClientMessage(Data(f.json.utf8))
            } catch {
                Issue.record("failed to decode \(f.json): \(error)")
                continue
            }
            let reencoded = try ProtocolJSON.encodeString(decoded)
            let original = try Self.canonical(f.json)
            let roundTripped = try Self.canonical(reencoded)
            #expect(roundTripped == original, "round trip mismatch for \(decoded.typeName):\n  py: \(f.json)\n  sw: \(reencoded)")
        }
    }

    @Test func serverMessagesRoundTrip() throws {
        let fixtures = try Self.loadFixtures().filter { $0.direction == "server" }
        #expect(fixtures.count >= 10)
        for f in fixtures {
            let decoded: ServerMessage
            do {
                decoded = try ProtocolJSON.decodeServerMessage(Data(f.json.utf8))
            } catch {
                Issue.record("failed to decode \(f.json): \(error)")
                continue
            }
            let reencoded = try ProtocolJSON.encodeString(decoded)
            let original = try Self.canonical(f.json)
            let roundTripped = try Self.canonical(reencoded)
            #expect(roundTripped == original, "round trip mismatch for \(decoded.typeName):\n  py: \(f.json)\n  sw: \(reencoded)")
        }
    }

    @Test func allCommandTypesCovered() throws {
        // Every type name in the AnyCommand union (plus task) appears in the
        // fixtures, so adding an upstream command without regenerating the
        // fixtures fails loudly here once the Swift side adds it.
        let fixtures = try Self.loadFixtures().filter { $0.direction == "client" }
        var seen: Set<String> = []
        for f in fixtures {
            let decoded = try ProtocolJSON.decodeClientMessage(Data(f.json.utf8))
            seen.insert(decoded.typeName)
        }
        let expected: Set<String> = [
            "set_target", "set_head_joints", "set_body_yaw", "set_antennas", "set_full_target",
            "goto_target", "wake_up", "goto_sleep", "play_sound", "set_motor_mode", "set_torque",
            "get_motor_mode", "set_gravity_compensation", "set_automatic_body_yaw", "get_state",
            "get_version", "get_hardware_id", "start_recording", "stop_recording", "append_record",
            "set_speech_offsets", "set_wobbling", "set_volume", "get_volume",
            "set_microphone_volume", "get_microphone_volume", "subscribe_logs", "unsubscribe_logs",
            "restart_daemon", "upload_move_start", "upload_move_chunk", "upload_move_finish",
            "upload_audio_start", "upload_audio_chunk", "upload_audio_finish", "play_uploaded_move",
            "cancel_move", "play_uploaded_audio", "cancel_audio", "clear_incoming_audio",
            "apply_audio_config", "read_audio_parameter", "task",
        ]
        #expect(seen == expected, "missing: \(expected.subtracting(seen)), extra: \(seen.subtracting(expected))")
    }

    @Test func unknownTypeRejected() {
        let bad = #"{"type": "not_a_command"}"#
        #expect(throws: ProtocolError.unknownType("not_a_command")) {
            _ = try ProtocolJSON.decodeClientMessage(Data(bad.utf8))
        }
    }

    @Test func defaultsAppliedOnMissingFields() throws {
        // goto_target with only the type field: duration defaults to 0.5.
        let msg = try ProtocolJSON.decodeClientMessage(Data(#"{"type": "goto_target"}"#.utf8))
        guard case .gotoTarget(let cmd) = msg else {
            Issue.record("wrong case")
            return
        }
        #expect(cmd.duration == 0.5)
        #expect(cmd.head == nil && cmd.antennas == nil && cmd.bodyYaw == nil)
    }

    @Test func taskRequestUnionDiscrimination() throws {
        let gotoJSON = #"{"type":"task","uuid":"12345678-1234-5678-1234-567812345678","req":{"head":null,"antennas":null,"duration":1.0,"method":"linear","body_yaw":0.1},"timestamp":"2026-06-11T01:02:03.456789"}"#
        guard case .task(let t1) = try ProtocolJSON.decodeClientMessage(Data(gotoJSON.utf8)),
              case .goto(let g) = t1.req else {
            Issue.record("goto task not decoded")
            return
        }
        #expect(g.method == .linear && g.bodyYaw == 0.1)

        let playJSON = #"{"type":"task","uuid":"12345678-1234-5678-1234-567812345678","req":{"move_name":"hello"},"timestamp":"2026-06-11T01:02:03.456789"}"#
        guard case .task(let t2) = try ProtocolJSON.decodeClientMessage(Data(playJSON.utf8)),
              case .playMove(let m) = t2.req else {
            Issue.record("play task not decoded")
            return
        }
        #expect(m.moveName == "hello")
    }
}
