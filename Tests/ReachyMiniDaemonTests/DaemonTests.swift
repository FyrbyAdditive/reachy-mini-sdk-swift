import Foundation
import Testing
import RMMath
import ReachyMiniProtocol
@testable import ReachyMiniDaemon

private func startedMockupDaemon() async throws -> ReachyMiniDaemon {
    let backend = try MockupSimBackend()
    let daemon = ReachyMiniDaemon(backend: backend, simulationEnabled: false, mockupSimEnabled: true)
    try await daemon.start()
    return daemon
}

@Suite(.serialized) struct MockupBackendTests {
    @Test func startsAtSleepPoseAndTracksTargets() async throws {
        let daemon = try await startedMockupDaemon()
        defer { Task { await daemon.stop(gotoSleepOnStop: false) } }
        let backend = daemon.backend

        // Starts at the sleep joint configuration.
        let joints = backend.getPresentHeadJointPositions()
        #expect(joints.count == 7)
        for (a, b) in zip(joints, Backend.sleepHeadJointPositions) {
            #expect(abs(a - b) < 1e-12)
        }

        // Set a head pose target; mockup applies IK on the next tick.
        backend.setTarget(head: .identity, antennas: [0.1, -0.1], bodyYaw: 0.0)
        try await Task.sleep(for: .milliseconds(150))

        let antennas = backend.getPresentAntennaJointPositions()
        #expect(abs(antennas[0] - 0.1) < 1e-9 && abs(antennas[1] - (-0.1)) < 1e-9)
        // Head pose tracked to identity (FK of IK of identity).
        let pose = backend.getPresentHeadPose()
        #expect(pose.maxAbsDifference(to: .identity) < 1e-3)
        await daemon.stop(gotoSleepOnStop: false)
    }

    @Test func gotoTargetInterpolatesAndCompletes() async throws {
        let daemon = try await startedMockupDaemon()
        let backend = daemon.backend

        backend.setTarget(head: .identity, antennas: [0, 0], bodyYaw: 0)
        try await Task.sleep(for: .milliseconds(100))

        let target = Matrix4.translation(Vector3(0.01, 0, 0.005))
        await backend.gotoTarget(head: target, antennas: [0.3, -0.3], duration: 0.3)
        try await Task.sleep(for: .milliseconds(100))

        // The play loop's last tick lands just before t == duration (upstream
        // behavior: no snap-to-final), so allow the sub-count residual.
        let pose = backend.getPresentHeadPose()
        #expect(pose.maxAbsDifference(to: target) < 2e-3)
        let antennas = backend.getPresentAntennaJointPositions()
        #expect(abs(antennas[0] - 0.3) < 1e-3)
        await daemon.stop(gotoSleepOnStop: false)
    }

    @Test func commandResponsesMatchUpstreamShapes() async throws {
        let daemon = try await startedMockupDaemon()
        let backend = daemon.backend
        let collected = Mutex([[String: JSONValue]]())

        func send(_ cmd: ClientMessage) {
            backend.processCommand(cmd) { resp in
                collected.withLock { $0.append(resp) }
            }
        }

        send(.setTarget(SetTargetCmd(head: Matrix4.identity.rowMajorFlat)))
        send(.getMotorMode)
        send(.setMotorMode(SetMotorModeCmd(mode: "disabled")))
        send(.getState)
        send(.getVersion)
        send(.startRecording)
        send(.appendRecord(AppendRecordCmd(record: ["time": .number(0.5)])))
        send(.stopRecording)
        try await Task.sleep(for: .milliseconds(100))

        let responses = collected.withLock { $0 }
        #expect(responses.count == 8)
        #expect(responses[0]["status"]?.stringValue == "ok")
        #expect(responses[0]["command"]?.stringValue == "set_target")
        #expect(responses[1]["motor_mode"]?.stringValue == "enabled")
        #expect(responses[2]["status"]?.stringValue == "ok")
        let state = responses[3]["state"]?.objectValue
        #expect(state?["motor_mode"]?.stringValue == "disabled")
        #expect(state?["is_recording"] == .bool(false))
        #expect(state?["head_pose"]?.arrayValue?.count == 4)
        #expect(responses[4]["version"]?.stringValue == Backend.daemonVersion)
        #expect(responses[5]["is_recording"] == .bool(true))
        #expect(responses[6]["command"]?.stringValue == "append_record")
        #expect(responses[7]["is_recording"] == .bool(false))
        await daemon.stop(gotoSleepOnStop: false)
    }

    @Test func recordingPublishesData() async throws {
        let daemon = try await startedMockupDaemon()
        let backend = daemon.backend
        let published = Mutex([String]())
        backend.setRecordingPublisher(Publisher { msg in
            published.withLock { $0.append(msg) }
        })

        backend.startRecording()
        backend.appendRecord(["time": .number(0.0), "x": .number(1)])
        backend.appendRecord(["time": .number(0.01), "x": .number(2)])
        backend.stopRecording()

        let messages = published.withLock { $0 }
        #expect(messages.count == 1)
        let decoded = try ProtocolJSON.decodeServerMessage(Data(messages[0].utf8))
        guard case .recordedData(let msg) = decoded else {
            Issue.record("expected recorded_data")
            return
        }
        #expect(msg.data.count == 2)
        #expect(msg.data[1]["x"] == .number(2))
        await daemon.stop(gotoSleepOnStop: false)
    }

    @Test func uploadedMovePlaysAndBroadcasts() async throws {
        let daemon = try await startedMockupDaemon()
        let backend = daemon.backend
        let broadcasts = Mutex([String]())
        backend.setWSBroadcastCallback { msg in
            broadcasts.withLock { $0.append(msg) }
        }

        backend.setTarget(head: .identity, antennas: [0, 0], bodyYaw: 0)
        try await Task.sleep(for: .milliseconds(100))

        // Build a short move JSON (0.3 s, two keyframes).
        let pose1 = Matrix4.identity.rowMajor
        let pose2 = Matrix4.translation(Vector3(0.005, 0, 0)).rowMajor
        let move: [String: Any] = [
            "description": "test",
            "time": [0.0, 0.15, 0.3],
            "set_target_data": [
                ["head": pose1, "antennas": [0.0, 0.0], "body_yaw": 0.0],
                ["head": pose2, "antennas": [0.1, -0.1], "body_yaw": 0.0],
                ["head": pose1, "antennas": [0.0, 0.0], "body_yaw": 0.0],
            ],
        ]
        let moveJSON = String(decoding: try JSONSerialization.data(withJSONObject: move), as: UTF8.self)

        func send(_ cmd: ClientMessage) {
            backend.processCommand(cmd) { _ in }
        }
        send(.uploadMoveStart(UploadMoveStartCmd(uploadID: "test-1", totalChunks: 2)))
        let mid = moveJSON.index(moveJSON.startIndex, offsetBy: moveJSON.count / 2)
        send(.uploadMoveChunk(UploadMoveChunkCmd(uploadID: "test-1", chunkIndex: 0, chunk: String(moveJSON[..<mid]))))
        send(.uploadMoveChunk(UploadMoveChunkCmd(uploadID: "test-1", chunkIndex: 1, chunk: String(moveJSON[mid...]))))
        send(.uploadMoveFinish(UploadMoveFinishCmd(uploadID: "test-1")))
        send(.playUploadedMove(PlayUploadedMoveCmd(uploadID: "test-1")))

        try await Task.sleep(for: .seconds(0.8))

        let messages = broadcasts.withLock { $0 }
        let started = messages.contains { $0.contains("\"started\":true") && $0.contains("test-1") }
        let finished = messages.contains { $0.contains("\"finished\":true") && $0.contains("test-1") }
        #expect(started, "missing started broadcast: \(messages)")
        #expect(finished, "missing finished broadcast: \(messages)")
        await daemon.stop(gotoSleepOnStop: false)
    }

    @Test func gzipUploadDecodes() async throws {
        // gzip member produced by Python: gzip.compress(b'{"hello": "world"}', mtime=0)
        let gzipBase64 = "H4sIAAAAAAACE6tWykjNyclXslJQKs8vyklRqgUAIq6jhhIAAAA="
        let data = Data(base64Encoded: gzipBase64)!
        let decoded = try Gzip.decompress(data, maxDecodedBytes: 1024)
        #expect(String(decoding: decoded, as: UTF8.self) == #"{"hello": "world"}"#)
    }
}

@Suite(.serialized) struct DaemonWSEndToEndTests {
    /// Full loop: Swift daemon + Hummingbird server + URLSession WS client
    /// speaking the exact upstream JSON protocol.
    @Test func wsClientReceivesStateAndDrivesGoto() async throws {
        let port = Int.random(in: 18100...18999)
        let daemon = try await startedMockupDaemon()
        let server = DaemonServer(daemon: daemon, host: "127.0.0.1", port: port)
        let serverTask = Task {
            try await server.run()
        }
        defer {
            serverTask.cancel()
            Task { await daemon.stop(gotoSleepOnStop: false) }
        }
        // Give the listener a moment.
        try await Task.sleep(for: .milliseconds(300))

        let ws = URLSession.shared.webSocketTask(with: URL(string: "ws://127.0.0.1:\(port)/ws/sdk")!)
        ws.resume()

        // Receive until we have seen joint_positions, head_pose and daemon_status.
        var seenTypes: Set<String> = []
        var taskFinished = false
        let taskUUID = UUID().uuidString.lowercased()

        // Send a goto task request like the Python SDK does.
        let goto = ClientMessage.task(TaskRequest(
            uuid: taskUUID,
            req: .goto(GotoTaskRequest(
                head: Matrix4.translation(Vector3(0.005, 0, 0)).rowMajorFlat,
                antennas: [0.2, -0.2],
                duration: 0.2,
                method: .minJerk,
                bodyYaw: nil
            ))
        ))
        try await ws.send(.string(ProtocolJSON.encodeString(goto)))

        let deadline = Date().addingTimeInterval(5)
        while Date() < deadline {
            guard case .string(let text) = try await ws.receive() else { continue }
            guard let obj = try? JSONDecoder().decode(JSONValue.self, from: Data(text.utf8)),
                  let type = obj["type"]?.stringValue
            else { continue }
            seenTypes.insert(type)
            if type == "task_progress",
               obj["uuid"]?.stringValue == taskUUID,
               obj["finished"] == .bool(true)
            {
                taskFinished = true
            }
            if taskFinished && seenTypes.isSuperset(of: ["joint_positions", "head_pose", "daemon_status"]) {
                break
            }
        }
        ws.cancel(with: .normalClosure, reason: nil)

        #expect(seenTypes.contains("joint_positions"), "seen: \(seenTypes)")
        #expect(seenTypes.contains("head_pose"))
        #expect(seenTypes.contains("daemon_status"))
        #expect(taskFinished, "goto task did not complete")
        await daemon.stop(gotoSleepOnStop: false)
    }
}
