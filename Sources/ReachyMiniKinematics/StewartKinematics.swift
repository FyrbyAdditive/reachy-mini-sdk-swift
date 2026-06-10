import Foundation
import RMMath
import simd

// Faithful port of reachy_mini_rust_kinematics src/lib.rs @ c76e0d6.
//
// Closed-form per-branch inverse kinematics and a stateful Newton-iteration
// forward kinematics for the 6-branch Stewart platform. Algorithm, constants
// and even quirks are preserved exactly; numeric parity is pinned by the
// ported rmkin tests and the golden-grid fixtures.

/// `HEAD_Z_OFFSET` in rmkin lib.rs.
public let headZOffsetConstant = 0.177

public struct StewartBranch: Sendable {
    public let branchPlatform: Vector3
    public let tWorldMotor: Matrix4
    /// +1.0 or -1.0: selects which of the two closed-form solutions to use.
    public let solution: Double
    /// 3x6 Jacobian relating platform velocity to branch anchor linear velocity.
    let jacobian: MatrixXd
}

public final class StewartKinematics {
    public let motorArmLength: Double
    public let rodLength: Double
    /// Persistent FK state: one Newton step per `forwardKinematics` call
    /// refines this estimate (callers iterate, like the Python wrapper does).
    public private(set) var tWorldPlatform: Matrix4
    let lineSearchMaximumIterations = 16
    public private(set) var branches: [StewartBranch] = []

    public init(motorArmLength: Double, rodLength: Double) {
        self.motorArmLength = motorArmLength
        self.rodLength = rodLength
        self.tWorldPlatform = .identity
    }

    public func addBranch(branchPlatform: Vector3, tWorldMotor: Matrix4, solution: Double) {
        // 3x6 jacobian: linear velocity block is identity; angular block uses
        // Varignon's formula w x p, anti-symmetric -p x w in matrix form [-p].
        var jacobian = MatrixXd(rows: 3, cols: 6)
        for i in 0..<3 {
            jacobian[i, i] = 1.0
        }
        let p = -branchPlatform
        jacobian[0, 4] = -p.z
        jacobian[0, 5] = p.y
        jacobian[1, 3] = p.z
        jacobian[1, 5] = -p.x
        jacobian[2, 3] = -p.y
        jacobian[2, 4] = p.x

        branches.append(StewartBranch(
            branchPlatform: branchPlatform,
            tWorldMotor: tWorldMotor,
            solution: solution,
            jacobian: jacobian
        ))
    }

    static func wrapAngle(_ angle: Double) -> Double {
        angle - (2.0 * Double.pi) * ((angle + Double.pi) * (1.0 / (2.0 * Double.pi))).rounded(.down)
    }

    /// IK that clamps the body yaw and head-relative yaw to mechanical limits.
    /// Returns 7 values: [bodyYaw, theta1...theta6].
    public func inverseKinematicsSafe(
        tWorldPlatform: Matrix4,
        bodyYaw: Double? = nil,
        maxRelativeYaw: Double? = nil,
        maxBodyYaw: Double? = nil
    ) -> [Double] {
        var jointAngles = [Double](repeating: 0.0, count: branches.count + 1)
        var bodyYawTarget = 0.0
        if let bodyYaw {
            bodyYawTarget = -bodyYaw
            // Relative yaw (between current platform yaw and body yaw) stays
            // within +/- maxRelativeYaw.
            if let maxRelativeYaw {
                let currentYaw = atan2(tWorldPlatform[0, 1], tWorldPlatform[0, 0])
                let relativeYaw = bodyYawTarget - currentYaw
                bodyYawTarget = currentYaw + min(max(relativeYaw, -maxRelativeYaw), maxRelativeYaw)
            }
            // Then clamp the body yaw itself (mechanical limit).
            if let maxBodyYaw {
                bodyYawTarget = min(max(bodyYawTarget, -maxBodyYaw), maxBodyYaw)
            }
            bodyYawTarget = -bodyYawTarget
        }

        jointAngles[0] = bodyYawTarget
        let stewart = inverseKinematics(tWorldPlatform: tWorldPlatform, bodyYaw: bodyYawTarget)
        for k in 0..<branches.count {
            jointAngles[k + 1] = stewart[k]
        }
        return jointAngles
    }

    /// Closed-form IK. Unreachable poses yield NaN joint angles (the sqrt
    /// discriminant goes negative) — exactly like the Rust implementation;
    /// callers upstream treat that as "pose rejected".
    public func inverseKinematics(tWorldPlatform: Matrix4, bodyYaw: Double? = nil) -> [Double] {
        var jointAngles = [Double](repeating: 0.0, count: branches.count)
        let rs = motorArmLength
        let rp = rodLength

        var tWorldPlatformTarget = tWorldPlatform
        if let yaw = bodyYaw {
            let tYaw = Matrix4.rotation(axis: Vector3(0, 0, 1), angle: -yaw)
            tWorldPlatformTarget = tYaw * tWorldPlatform
        }

        for (k, branch) in branches.enumerated() {
            let tWorldMotorInv = branch.tWorldMotor.inverse()
            let branchMotor = tWorldMotorInv * tWorldPlatformTarget * Matrix4.translation(branch.branchPlatform)
            let px = branchMotor[0, 3]
            let py = branchMotor[1, 3]
            let pz = branchMotor[2, 3]

            let px2 = px * px
            let py2 = py * py
            let pz2 = pz * pz
            let rs2 = rs * rs
            let rp2 = rp * rp

            let x = px2 + 2.0 * px * rs + py2 + pz2 - rp2 + rs2
            let discriminant =
                -(px2 * px2)
                - 2.0 * px2 * py2
                - 2.0 * px2 * pz2
                + 2.0 * px2 * rp2
                + 2.0 * px2 * rs2
                - py2 * py2
                - 2.0 * py2 * pz2
                + 2.0 * py2 * rp2
                + 2.0 * py2 * rs2
                - pz2 * pz2
                + 2.0 * pz2 * rp2
                - 2.0 * pz2 * rs2
                - rp2 * rp2
                + 2.0 * rp2 * rs2
                - rs2 * rs2
            let y = 2.0 * py * rs + branch.solution * discriminant.squareRoot()

            jointAngles[k] = Self.wrapAngle(2.0 * atan2(y, x))
        }
        return jointAngles
    }

    public func resetForwardKinematics(tWorldPlatform: Matrix4) {
        self.tWorldPlatform = tWorldPlatform
    }

    /// One Newton refinement step (with line search) of the platform pose
    /// estimate for the given joint angles; returns the current estimate with
    /// the optional body yaw applied. Iterate to converge (upstream default:
    /// 3 calls; tests use up to 100).
    public func forwardKinematics(jointAngles: [Double], bodyYaw: Double? = nil) -> Matrix4 {
        precondition(branches.count == 6, "Forward kinematics requires exactly 6 joint angles")

        var J = MatrixXd(rows: 6, cols: 6)
        var errors = [Double](repeating: 0.0, count: 6)
        var armsMotor: [Vector3] = []

        for k in 0..<branches.count {
            let branch = branches[k]

            // Tip of the motor arm in the motor frame...
            let armMotor = motorArmLength * Vector3(cos(jointAngles[k]), sin(jointAngles[k]), 0.0)
            armsMotor.append(armMotor)

            // ...expressed in the platform frame.
            let armPlatform = (tWorldPlatform.inverse() * branch.tWorldMotor).transformPoint(armMotor)

            let currentDistance = simd_length(armPlatform - branch.branchPlatform)
            let armBranchPlatform = branch.branchPlatform - armPlatform

            // Row k of the distance Jacobian: (branch - arm)^T * branchJacobian.
            for c in 0..<6 {
                var acc = 0.0
                acc += armBranchPlatform.x * branch.jacobian[0, c]
                acc += armBranchPlatform.y * branch.jacobian[1, c]
                acc += armBranchPlatform.z * branch.jacobian[2, c]
                J[k, c] = acc
            }
            errors[k] = rodLength - currentDistance
        }

        // If the error is sufficiently high, line-search along the direction
        // given by the Jacobian pseudo-inverse.
        if norm(errors) > 1e-6 {
            var V = LinearAlgebra.pseudoInverse(J, epsilon: 1e-6).multiply(vector: errors)
            for _ in 0..<lineSearchMaximumIterations {
                var T = Matrix4.identity
                T[0, 3] = V[0]
                T[1, 3] = V[1]
                T[2, 3] = V[2]

                let tail = Vector3(V[3], V[4], V[5])
                let tailNorm = simd_length(tail)
                if abs(tailNorm) > 1e-6 {
                    T.rotation = Rotation3.fromAxisAngle(axis: tail / tailNorm, angle: tailNorm)
                }
                let tWorldPlatform2 = tWorldPlatform * T

                var newErrors = [Double](repeating: 0.0, count: branches.count)
                for k in 0..<branches.count {
                    let branch = branches[k]
                    let armPlatform = (tWorldPlatform2.inverse() * branch.tWorldMotor)
                        .transformPoint(armsMotor[k])
                    let currentDistance = simd_length(armPlatform - branch.branchPlatform)
                    newErrors[k] = rodLength - currentDistance
                }

                if norm(newErrors) < norm(errors) {
                    tWorldPlatform = tWorldPlatform2
                    break
                } else {
                    for j in 0..<V.count {
                        V[j] *= 0.5
                    }
                }
            }
        }

        var result = tWorldPlatform
        if let yaw = bodyYaw {
            // Rotate about Z around the head origin: remove the z offset,
            // rotate, re-apply.
            result[2, 3] -= headZOffsetConstant
            result = Matrix4.rotationZ(yaw) * result
            result[2, 3] += headZOffsetConstant
        }
        return result
    }
}

@inline(__always)
private func norm(_ v: [Double]) -> Double {
    var acc = 0.0
    for x in v {
        acc += x * x
    }
    return acc.squareRoot()
}
