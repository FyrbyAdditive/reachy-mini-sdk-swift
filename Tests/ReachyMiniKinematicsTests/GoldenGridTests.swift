import Foundation
import Testing
import RMMath
import ReachyMiniAssets
@testable import ReachyMiniKinematics

/// Parity tests against golden vectors generated from the upstream compiled
/// rmkin wheel + production kinematics_data.json (see
/// Fixtures/generators/gen_kinematics.py for provenance and call sequences).
///
/// IK is closed-form and stateless: strict 1e-9 parity, including which poses
/// are rejected (NaN). FK is a stateful Newton solver whose stopping criterion
/// (residual norm < 1e-6) defines a basin, not a unique point, so it is
/// compared on a *tracking* trajectory (one persistent instance, warm-started
/// each step — exactly how the daemon uses it at 50 Hz).
@Suite struct GoldenGridTests {
    struct GoldenCase: Decodable {
        let kind: String
        let pose: [Double]
        let bodyYaw: Double
        let auto: Bool?
        let joints: [Double?]
        let fk: [Double]?

        enum CodingKeys: String, CodingKey {
            case kind
            case pose
            case bodyYaw = "body_yaw"
            case auto
            case joints
            case fk
        }
    }

    static let ikTolerance = 1e-9
    /// FK tracking parity: both implementations take near-identical
    /// warm-started Newton paths along the trajectory. Accept/reject flips at
    /// the line-search residual boundary (norm ~1e-6) cause bounded transient
    /// pose differences; measured worst over the 500-step trajectory is
    /// 5.3e-5 with no growth (and IK along the same trajectory agrees to
    /// 6e-15 — see worstJoint assert). 1e-4 is the guard; for scale, one
    /// servo count is 1.5e-3 rad, so this is ~15x below the robot's
    /// mechanical resolution. IK (the commanding/safety direction) is exact.
    static let fkTrackingTolerance = 1e-4

    static func loadCases() throws -> [GoldenCase] {
        let url = try #require(Bundle.module.url(forResource: "kinematics_goldens", withExtension: "jsonl"))
        let text = try String(contentsOf: url, encoding: .utf8)
        let decoder = JSONDecoder()
        return try text.split(separator: "\n").dropFirst().map {
            try decoder.decode(GoldenCase.self, from: Data($0.utf8))
        }
    }

    @Test func ikGridMatchesUpstreamBinary() throws {
        let cases = try Self.loadCases().filter { $0.kind == "ik" }
        #expect(cases.count > 3900)
        let data = try KinematicsData.load(from: ReachyMiniAssets.kinematicsDataURL)

        var reachable = 0
        var unreachable = 0
        var worst = 0.0

        for (index, c) in cases.enumerated() {
            let pose = Matrix4(rowMajorFlat: c.pose)
            // Fresh instance per case, mirroring the generator exactly.
            let ak = AnalyticalKinematics(automaticBodyYaw: c.auto ?? true, data: data)
            let joints = ak.ik(pose: pose, bodyYaw: c.bodyYaw)
            #expect(joints.count == 7)

            var caseReachable = true
            for (k, expected) in c.joints.enumerated() {
                if let expected {
                    let diff = abs(joints[k] - expected)
                    worst = max(worst, diff)
                    if diff > Self.ikTolerance {
                        Issue.record("case \(index) joint \(k): \(joints[k]) vs \(expected) (diff \(diff))")
                        return
                    }
                } else {
                    caseReachable = false
                    if !joints[k].isNaN {
                        Issue.record("case \(index) joint \(k): expected NaN (unreachable), got \(joints[k])")
                        return
                    }
                }
            }
            if caseReachable { reachable += 1 } else { unreachable += 1 }
        }

        #expect(reachable > 2000 && unreachable > 1000)
        print("IK golden grid: \(reachable) reachable, \(unreachable) unreachable, worst diff \(worst)")
    }

    @Test func fkTrackingMatchesUpstreamBinary() throws {
        let steps = try Self.loadCases().filter { $0.kind == "fk_track" }
        #expect(steps.count == 500)
        let data = try KinematicsData.load(from: ReachyMiniAssets.kinematicsDataURL)
        // One persistent instance for the whole trajectory (warm-started FK).
        let ak = AnalyticalKinematics(automaticBodyYaw: true, data: data)

        var worstJoint = 0.0
        var worstFK = 0.0
        for (i, step) in steps.enumerated() {
            let pose = Matrix4(rowMajorFlat: step.pose)
            let joints = ak.ik(pose: pose, bodyYaw: step.bodyYaw)
            for (k, expected) in step.joints.enumerated() {
                let e = try #require(expected, "trajectory joints must be reachable")
                worstJoint = max(worstJoint, abs(joints[k] - e))
            }
            let fk = ak.fk(jointAngles: joints, noIterations: 3)
            let expected = Matrix4(rowMajorFlat: try #require(step.fk))
            let diff = fk.maxAbsDifference(to: expected)
            worstFK = max(worstFK, diff)
            if diff > Self.fkTrackingTolerance {
                Issue.record("step \(i): FK diff \(diff)")
                return
            }
        }
        #expect(worstJoint < Self.ikTolerance)
        print("FK tracking: worst joint diff \(worstJoint), worst FK diff \(worstFK)")
    }

    @Test func fkConvergesToTruePoseWhenWarmStarted() throws {
        // Swift-internal correctness: seed FK at the true pose, then verify
        // the converged fixed point for IK(pose) stays at that pose. This
        // validates FK as a residual solver without cross-impl path effects.
        let data = try KinematicsData.load(from: ReachyMiniAssets.kinematicsDataURL)
        let poses: [(Vector3, Double, Double, Double)] = [
            (Vector3(0, 0, 0), 0, 0, 0),
            (Vector3(0.01, -0.005, 0.005), 0.2, -0.1, 0.5),
            (Vector3(-0.008, 0.008, -0.008), -0.2, 0.15, -0.6),
            (Vector3(0, 0.01, 0.005), 0.1, 0.2, 0.8),
        ]
        for (t, roll, pitch, yaw) in poses {
            var pose = Matrix4.identity
            pose.rotation = Rotation3.fromEulerXYZ(roll: roll, pitch: pitch, yaw: yaw)
            pose.translation = t
            let ak = AnalyticalKinematics(automaticBodyYaw: false, data: data)
            let joints = ak.ik(pose: pose, bodyYaw: 0.0)
            let hasNaN = joints.contains { $0.isNaN }
            #expect(!hasNaN)
            ak.resetForwardKinematics(headPose: pose)
            let fk = ak.fk(jointAngles: joints, noIterations: 10)
            #expect(fk.maxAbsDifference(to: pose) < 1e-6, "pose \(t) rpy(\(roll),\(pitch),\(yaw))")
        }
    }
}
