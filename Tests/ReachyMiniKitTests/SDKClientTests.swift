import Foundation
import Testing
import RMMath
import ReachyMiniProtocol
import ReachyMiniDaemon
import ReachyMiniMotion
@testable import ReachyMiniKit

/// Swift SDK driving an in-process Swift daemon over a real WebSocket —
/// the same session shape the Python SDK test exercised against this daemon.
@Suite(.serialized) struct SDKEndToEndTests {
    static func launchDaemon() async throws -> (ReachyMiniDaemon, Task<Void, Error>, Int) {
        let port = Int.random(in: 19100...19999)
        let backend = try MockupSimBackend()
        let daemon = ReachyMiniDaemon(backend: backend, simulationEnabled: false, mockupSimEnabled: true)
        try await daemon.start()
        let server = DaemonServer(daemon: daemon, host: "127.0.0.1", port: port)
        let serverTask = Task {
            try await server.run()
        }
        try await Task.sleep(for: .milliseconds(300))
        return (daemon, serverTask, port)
    }

    @Test func fullSessionAgainstSwiftDaemon() async throws {
        let (daemon, serverTask, port) = try await Self.launchDaemon()
        defer {
            serverTask.cancel()
            Task { await daemon.stop(gotoSleepOnStop: false) }
        }

        let mini = try await ReachyMini(host: "127.0.0.1", port: port)
        defer { mini.disconnect() }

        // Status reflects the running mockup daemon.
        let status = try await mini.client.status()
        #expect(status.state == .running)
        #expect(status.mockupSimEnabled == true)

        // State stream: starts at the sleep configuration.
        let (joints, antennas) = try mini.getCurrentJointPositions()
        #expect(joints.count == 7 && antennas.count == 2)

        // Immediate target.
        try await mini.setTarget(head: .identity, antennas: [0.1, -0.1], bodyYaw: 0)
        try await Task.sleep(for: .milliseconds(200))
        let pose = try mini.getCurrentHeadPose()
        #expect(pose.maxAbsDifference(to: .identity) < 2e-3)

        // Smooth goto (task request round trip).
        let target = Matrix4.translation(Vector3(0.01, 0, 0.005))
        try await mini.gotoTarget(head: target, antennas: [0.3, -0.3], duration: 0.3)
        try await Task.sleep(for: .milliseconds(150))
        let poseAfter = try mini.getCurrentHeadPose()
        #expect(poseAfter.maxAbsDifference(to: target) < 2e-3)

        // lookAtWorld produces a pure rotation that the daemon accepts.
        let lookPose = try await mini.lookAtWorld(x: 0.5, y: 0.2, z: 0.1, duration: 0.2)
        #expect(abs(simd_determinant(lookPose.rotation) - 1) < 1e-9)

        // Recording round trip.
        try await mini.startRecording()
        try await mini.setTarget(head: .identity, bodyYaw: 0)
        try await Task.sleep(for: .milliseconds(100))
        let recorded = try await mini.stopRecording()
        let frames = try #require(recorded)
        #expect(!frames.isEmpty)
        #expect(frames[0]["head"] != nil)

        // Motor mode commands round-trip without error.
        try await mini.disableMotors()
        try await Task.sleep(for: .milliseconds(50))
        try await mini.enableMotors()

        await daemon.stop(gotoSleepOnStop: false)
    }

    @Test func clientSidePlayMoveStreams() async throws {
        let (daemon, serverTask, port) = try await Self.launchDaemon()
        defer {
            serverTask.cancel()
            Task { await daemon.stop(gotoSleepOnStop: false) }
        }

        let mini = try await ReachyMini(host: "127.0.0.1", port: port)
        defer { mini.disconnect() }
        try await mini.setTarget(head: .identity, antennas: [0, 0], bodyYaw: 0)
        try await Task.sleep(for: .milliseconds(150))

        // GotoMove from the Motion module conforms structurally; adapt it.
        struct MoveAdapter: ClientMove {
            let move: GotoMove
            var soundPath: URL? { nil }
            var duration: Double { move.duration }
            func evaluate(t: Double) throws -> (head: Matrix4?, antennas: [Double]?, bodyYaw: Double?) {
                try move.evaluate(t: t)
            }
        }
        let move = MoveAdapter(move: GotoMove(
            startHeadPose: .identity,
            targetHeadPose: Matrix4.translation(Vector3(0.008, 0, 0)),
            startAntennas: [0, 0],
            targetAntennas: [0.2, -0.2],
            startBodyYaw: 0,
            targetBodyYaw: 0,
            duration: 0.3,
            method: .minJerk
        ))
        try await mini.playMove(move, playFrequency: 50.0)
        try await Task.sleep(for: .milliseconds(150))

        let antennas = try mini.getCurrentJointPositions().antennas
        #expect(abs(antennas[0] - 0.2) < 5e-2)
        await daemon.stop(gotoSleepOnStop: false)
    }
}

import simd
