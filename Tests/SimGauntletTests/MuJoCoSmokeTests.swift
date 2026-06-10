import Foundation
import Testing
import RMMath
import ReachyMiniAssets
import ReachyMiniDaemon
import ReachyMiniProtocol
@testable import MuJoCoBackend

/// Gate: heavier physics tests run when REACHY_SIM_TESTS=1 (the target itself
/// only builds when .mujoco is staged). The cheap smoke tests always run.
var simGateEnabled: Bool {
    ProcessInfo.processInfo.environment["REACHY_SIM_TESTS"] == "1"
}

func launchMuJoCoDaemon(scene: String = "empty") async throws -> ReachyMiniDaemon {
    let backend = try MuJoCoBackend(scene: scene)
    let daemon = ReachyMiniDaemon(backend: backend, simulationEnabled: true, mockupSimEnabled: false)
    try await daemon.start()
    return daemon
}

@Suite(.serialized) struct MuJoCoSmokeTests {
    @Test func modelLoadsAndSettles() async throws {
        let daemon = try await launchMuJoCoDaemon()
        let backend = daemon.backend as! MuJoCoBackend

        #expect(backend.jointNames == [
            "yaw_body", "stewart_1", "stewart_2", "stewart_3",
            "stewart_4", "stewart_5", "stewart_6", "right_antenna", "left_antenna",
        ])

        // After settling, the robot is at (or near) the sleep configuration.
        try await Task.sleep(for: .milliseconds(500))
        let joints = backend.getPresentHeadJointPositions()
        #expect(joints.count == 7)
        let hasNaN = joints.contains { $0.isNaN }
        #expect(!hasNaN)
        // Physics settles close to the commanded sleep configuration.
        for (measured, commanded) in zip(joints, Backend.sleepHeadJointPositions) {
            #expect(abs(measured - commanded) < 0.25, "\(measured) vs \(commanded)")
        }
        await daemon.stop(gotoSleepOnStop: false)
    }

    @Test func wakeGotoSleepCycleAndFKParity() async throws {
        let daemon = try await launchMuJoCoDaemon()
        let backend = daemon.backend as! MuJoCoBackend
        defer { Task { await daemon.stop(gotoSleepOnStop: false) } }

        // Wake up: full upstream sequence (goto init + emote rolls).
        await backend.wakeUp()
        try await Task.sleep(for: .milliseconds(300))

        // The head should now be near the init pose (physics tracking the
        // commanded targets; tolerance covers servo dynamics in sim).
        let pose = backend.getPresentHeadPose()
        let (translationDistance, angle, _) = Interpolation.distanceBetweenPoses(pose, .identity)
        #expect(translationDistance < 0.01, "translation distance \(translationDistance)")
        #expect(angle < 0.15, "angular distance \(angle)")

        // FK parity: the analytical FK from measured joints agrees with the
        // sim's ground-truth site pose.
        let data = try KinematicsData.load(from: ReachyMiniAssets.kinematicsDataURL)
        let kinematics = AnalyticalKinematics(automaticBodyYaw: true, data: data)
        kinematics.resetForwardKinematics(headPose: backend.getMJPresentHeadPose())
        let joints = backend.getPresentHeadJointPositions()
        let fkPose = kinematics.fk(jointAngles: joints, noIterations: 20)
        let mjPose = backend.getMJPresentHeadPose()
        let diff = fkPose.maxAbsDifference(to: mjPose)
        #expect(diff < 5e-3, "FK vs MuJoCo site pose diff \(diff)")

        // Goto a target and verify the sim tracked it.
        let target = Matrix4.translation(Vector3(0.01, 0.0, 0.005))
        await backend.gotoTarget(head: target, antennas: [0.2, -0.2], duration: 0.5)
        try await Task.sleep(for: .milliseconds(400))
        let after = backend.getPresentHeadPose()
        let (dt2, _, _) = Interpolation.distanceBetweenPoses(after, target)
        #expect(dt2 < 0.01, "after goto, translation distance \(dt2)")
        let antennas = backend.getPresentAntennaJointPositions()
        #expect(abs(antennas[0] - 0.2) < 0.1 && abs(antennas[1] + 0.2) < 0.1, "\(antennas)")

        // Sleep sequence completes without faulting.
        await backend.gotoSleep()
        await daemon.stop(gotoSleepOnStop: false)
    }
}

import ReachyMiniKinematics
import ReachyMiniMotion
