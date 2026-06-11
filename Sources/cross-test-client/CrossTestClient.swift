import ArgumentParser
import Foundation
import RMMath
import ReachyMiniKit
import ReachyMiniProtocol

/// Deterministic cross-implementation session, Swift-SDK side. Mirrors
/// Scripts/cross_test/session.py exactly; compare.py checks all four
/// {client} x {daemon} cells agree.
@main
struct CrossTestClient: AsyncParsableCommand {
    @Argument var host: String
    @Argument var port: Int
    @Argument var outputPath: String

    func run() async throws {
        let mini = try await ReachyMini(host: host, port: port, timeout: 10.0)
        let status = try await mini.client.status()

        var result: [String: JSONValue] = [
            "client": .string("swift"),
            "daemon_version": status.version.map { .string($0) } ?? .null,
            "daemon_state": .string(status.state.rawValue),
        ]

        func flat(_ m: Matrix4) -> JSONValue {
            .array(m.rowMajorFlat.map { .number($0) })
        }

        // Step 0: normalize state — sessions may start from the sleep pose
        // (fresh daemon) or wherever the previous session ended; a completed
        // goto makes every cell sample from the same settled configuration.
        try await mini.gotoTarget(head: .identity, antennas: [0.1, -0.1], duration: 1.5, bodyYaw: 0.0)
        try await Task.sleep(for: .seconds(0.5))

        // Step 1: neutral pose.
        try await mini.setTarget(head: .identity, antennas: [0.1, -0.1], bodyYaw: 0.0)
        try await Task.sleep(for: .seconds(1.0))
        result["pose_a"] = flat(try mini.getCurrentHeadPose())

        // Step 2: goto task.
        var target = Matrix4.identity
        target[0, 3] = 0.01
        target[2, 3] = 0.005
        try await mini.gotoTarget(head: target, antennas: [0.3, -0.3], duration: 0.5, bodyYaw: nil)
        try await Task.sleep(for: .seconds(0.5))
        result["pose_b"] = flat(try mini.getCurrentHeadPose())

        // Step 3: 50 Hz yaw-sine streaming for 2 s.
        for k in 0..<100 {
            let yaw = 0.8 * sin(2.0 * Double.pi * Double(k) / 100.0)
            var pose = Matrix4.identity
            pose.rotation = Rotation3.fromEulerXYZ(roll: 0, pitch: 0, yaw: yaw)
            try await mini.setTarget(head: pose)
            try await Task.sleep(for: .seconds(0.02))
        }
        try await Task.sleep(for: .seconds(0.5))
        let (joints, antennas) = try mini.getCurrentJointPositions()
        result["final_joints"] = .array(joints.map { .number($0) })
        result["final_antennas"] = .array(antennas.map { .number($0) })

        // Step 4: back to neutral.
        try await mini.gotoTarget(head: .identity, antennas: [0, 0], duration: 0.5, bodyYaw: 0.0)
        try await Task.sleep(for: .seconds(0.5))
        result["pose_final"] = flat(try mini.getCurrentHeadPose())

        mini.disconnect()
        let data = try JSONEncoder().encode(JSONValue.object(result))
        try data.write(to: URL(fileURLWithPath: outputPath))
        print("wrote \(outputPath)")
    }
}
