import Foundation
import Testing
import RMMath
@testable import ReachyMiniKinematics

// The four tests from reachy_mini_rust_kinematics src/lib.rs @ c76e0d6,
// ported verbatim. They use the rmkin test geometry (motors.json:
// motor_arm_length 0.038, rod_length 0.09), not the production robot's.

private func initializeKinematics() throws -> StewartKinematics {
    let url = try #require(Bundle.module.url(forResource: "motors", withExtension: "json"))
    struct Motor: Decodable {
        let branch_position: [Double]
        let T_motor_world: [[Double]]
        let solution: Double
    }
    let motors = try JSONDecoder().decode([Motor].self, from: Data(contentsOf: url))
    let kinematics = StewartKinematics(motorArmLength: 0.038, rodLength: 0.09)
    for motor in motors {
        kinematics.addBranch(
            branchPlatform: Vector3(motor.branch_position[0], motor.branch_position[1], motor.branch_position[2]),
            tWorldMotor: Matrix4(rowMajor: motor.T_motor_world).inverse(),
            solution: motor.solution != 0.0 ? 1.0 : -1.0
        )
    }
    kinematics.resetForwardKinematics(
        tWorldPlatform: .translation(Vector3(0, 0, headZOffsetConstant)))
    return kinematics
}

@Suite struct RmkinPortedTests {
    @Test func inverseKinematics() throws {
        let kinematics = try initializeKinematics()
        let tWorldPlatform = Matrix4.translation(Vector3(0, 0, headZOffsetConstant))
        let r = kinematics.inverseKinematics(tWorldPlatform: tWorldPlatform)
        let expected: [Double] = [
            0.5469084013213722,
            -0.6911929467384811,
            0.6290593106168814,
            -0.6290625053607944,
            0.6911968541984359,
            -0.5469156644896231,
        ]
        for (a, b) in zip(r, expected) {
            #expect(abs(a - b) < 1e-6, "\(a) vs \(b)")
        }
    }

    @Test func forwardKinematics() throws {
        let kinematics = try initializeKinematics()
        let joints: [Double] = [0.3, 0, 0, 0, 0, 0]
        var t = kinematics.forwardKinematics(jointAngles: joints)
        t[2, 3] -= headZOffsetConstant
        // NOTE: the Rust test compares t.as_slice(), which is COLUMN-major;
        // expected_res rows there are columns of t.
        let expectedColumns: [[Double]] = [
            [0.9500544312762279, 0.2784767970164817, 0.14088027234444309, 0.0],
            [-0.303810126556134, 0.928527235235177, 0.21339301869663957, 0.0],
            [-0.07138616542684614, -0.24553583638638127, 0.9667554853403684, 0.0],
            [-0.032726798589555045, 0.01043105987061096, -0.04973316892312707, 1.0],
        ]
        for c in 0..<4 {
            for r in 0..<4 {
                #expect(abs(t[r, c] - expectedColumns[c][r]) < 1e-6, "(\(r),\(c))")
            }
        }
    }

    @Test func ikFkConsistency() throws {
        let kinematics = try initializeKinematics()
        let tWorldPlatform = Matrix4.translation(Vector3(0, 0, headZOffsetConstant))
        let r = kinematics.inverseKinematics(tWorldPlatform: tWorldPlatform)
        kinematics.resetForwardKinematics(tWorldPlatform: tWorldPlatform)
        var t = kinematics.forwardKinematics(jointAngles: r)
        for _ in 0..<100 {
            t = kinematics.forwardKinematics(jointAngles: r)
        }
        #expect(t.maxAbsDifference(to: tWorldPlatform) < 1e-6)
    }

    @Test func ikFkConsistencyBodyYaw() throws {
        let bodyYaw = 0.1
        let kinematics = try initializeKinematics()
        let tWorldPlatform = Matrix4.translation(Vector3(0, 0, headZOffsetConstant))
        let r = kinematics.inverseKinematics(tWorldPlatform: tWorldPlatform, bodyYaw: bodyYaw)
        kinematics.resetForwardKinematics(tWorldPlatform: tWorldPlatform)
        var t = kinematics.forwardKinematics(jointAngles: r, bodyYaw: bodyYaw)
        for _ in 0..<100 {
            t = kinematics.forwardKinematics(jointAngles: r, bodyYaw: bodyYaw)
        }
        #expect(t.maxAbsDifference(to: tWorldPlatform) < 1e-4)
    }
}

@Suite struct SafeIKClampTests {
    @Test func relativeYawClampIsContinuous() throws {
        // Stream yaw targets across the 65 deg relative-yaw boundary with the
        // production geometry; the clamped output must vary continuously.
        let data = try KinematicsData.load(from: ReachyMiniAssets.kinematicsDataURL)
        let ak = AnalyticalKinematics(automaticBodyYaw: true, data: data)
        var previous: [Double]?
        for i in 0...200 {
            let yaw = -2.0 + Double(i) * 0.02  // -2 rad ... +2 rad body yaw request
            let joints = ak.ik(pose: .identity, bodyYaw: yaw)
            #expect(joints.count == 7)
            let hasNaN = joints.contains { $0.isNaN }
            #expect(!hasNaN, "NaN at yaw \(yaw)")
            // Clamps: |bodyYaw| <= 160 deg and relative yaw within 65 deg of 0.
            #expect(abs(joints[0]) <= AnalyticalKinematics.maxBodyYaw + 1e-12)
            if let previous {
                for k in 0..<7 {
                    #expect(abs(joints[k] - previous[k]) < 0.05, "jump at yaw \(yaw) joint \(k)")
                }
            }
            previous = joints
        }
    }

    @Test func unreachablePoseYieldsNaN() throws {
        let data = try KinematicsData.load(from: ReachyMiniAssets.kinematicsDataURL)
        let ak = AnalyticalKinematics(automaticBodyYaw: false, data: data)
        // 30 cm above the workspace is far outside rod reach.
        let joints = ak.ik(pose: .translation(Vector3(0, 0, 0.3)))
        let allNaN = joints.dropFirst().allSatisfy { $0.isNaN }
        #expect(allNaN)
    }
}

import ReachyMiniAssets
