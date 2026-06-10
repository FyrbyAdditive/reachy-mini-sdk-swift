import Foundation
import RMMath
import ReachyMiniProtocol
import simd

// Port of utils/interpolation.py @ 03fc795.

public enum InterpolationError: Error, Equatable {
    case timeOutOfRange(Double)
    case singularSystem
}

public enum Interpolation {
    /// Minimum-jerk trajectory: returns `f(t)` interpolating element-wise from
    /// `start` to `goal` over `duration` with the given boundary conditions
    /// (5th-order polynomial; `f(t > duration) == goal`).
    public static func minimumJerk(
        start: [Double],
        goal: [Double],
        duration: Double,
        startVelocity: [Double]? = nil,
        startAcceleration: [Double]? = nil,
        finalVelocity: [Double]? = nil,
        finalAcceleration: [Double]? = nil
    ) throws -> @Sendable (Double) -> [Double] {
        let n = start.count
        precondition(goal.count == n, "start/goal dimension mismatch")
        let v0 = startVelocity ?? [Double](repeating: 0, count: n)
        let a0v = startAcceleration ?? [Double](repeating: 0, count: n)
        let vf = finalVelocity ?? [Double](repeating: 0, count: n)
        let af = finalAcceleration ?? [Double](repeating: 0, count: n)

        let a0 = start
        let a1 = v0
        let a2 = a0v.map { $0 / 2 }

        let d1 = duration
        let d2 = d1 * d1
        let d3 = d2 * d1
        let d4 = d3 * d1
        let d5 = d4 * d1

        let A = MatrixXd(rows: 3, cols: 3, values: [
            d3, d4, d5,
            3 * d2, 4 * d3, 5 * d4,
            6 * d1, 12 * d2, 20 * d3,
        ])

        // numpy solves with a (3 x n) right-hand side; solve per dimension.
        var a3 = [Double](repeating: 0, count: n)
        var a4 = [Double](repeating: 0, count: n)
        var a5 = [Double](repeating: 0, count: n)
        for k in 0..<n {
            let b = [
                goal[k] - a0[k] - a1[k] * d1 - a2[k] * d2,
                vf[k] - a1[k] - 2 * a2[k] * d1,
                af[k] - 2 * a2[k],
            ]
            guard let x = LinearAlgebra.solve(A, b) else {
                throw InterpolationError.singularSystem
            }
            a3[k] = x[0]
            a4[k] = x[1]
            a5[k] = x[2]
        }

        let coeffs = [a0, a1, a2, a3, a4, a5]
        let goalCopy = goal
        return { t in
            if t > duration {
                return goalCopy
            }
            var out = [Double](repeating: 0, count: n)
            var tPow = 1.0
            for c in coeffs {
                for k in 0..<n {
                    out[k] += c[k] * tPow
                }
                tPow *= t
            }
            return out
        }
    }

    /// Linearly interpolate between two poses in 6D space: SLERP-via-rotvec on
    /// rotation, linear on translation. `t` outside [0, 1] extrapolates
    /// (deliberate upstream behavior, used for overshoot).
    public static func linearPoseInterpolation(start: Matrix4, target: Matrix4, t: Double) -> Matrix4 {
        let rotStart = start.rotation
        let rotEnd = target.rotation
        let qRel = rotStart.transpose * rotEnd  // rot_start.inv() * rot_end
        let rotvecRel = Rotation3.rotvec(from: qRel)
        let rotInterp = rotStart * Rotation3.fromRotvec(rotvecRel * t)

        let posInterp = start.translation + (target.translation - start.translation) * t

        var out = Matrix4.identity
        out.rotation = rotInterp
        out.translation = posInterp
        return out
    }

    /// S-curve time scaling on normalized time t in [0, 1].
    public static func timeTrajectory(_ t: Double, method: InterpolationTechnique = .minJerk) throws -> Double {
        guard t >= 0, t <= 1 else {
            throw InterpolationError.timeOutOfRange(t)
        }
        switch method {
        case .linear:
            return t
        case .minJerk:
            return 10 * pow(t, 3) - 15 * pow(t, 4) + 6 * pow(t, 5)
        case .easeInOut:
            if t < 0.5 {
                return 2 * t * t
            } else {
                let u = -2 * t + 2
                return 1 - (u * u) / 2
            }
        case .cartoon:
            let c1 = 1.70158
            let c2 = c1 * 1.525
            if t < 0.5 {
                return ((2 * t) * (2 * t) * ((c2 + 1) * 2 * t - c2)) / 2
            } else {
                let u = 2 * t - 2
                return ((u * u * ((c2 + 1) * u + c2)) + 2) / 2
            }
        }
    }

    /// Angle (radians) between two rotation matrices via the trace formula.
    public static func deltaAngleBetweenRotations(_ P: simd_double3x3, _ Q: simd_double3x3) -> Double {
        let R = P * Q.transpose
        var tr = (R[0][0] + R[1][1] + R[2][2] - 1) / 2
        tr = min(1.0, max(-1.0, tr))
        return acos(tr)
    }

    /// (translation m, rotation rad, "magic" distance = mm + degrees).
    public static func distanceBetweenPoses(_ pose1: Matrix4, _ pose2: Matrix4)
        -> (translation: Double, angle: Double, magic: Double)
    {
        let dt = simd_length(pose1.translation - pose2.translation)
        let da = deltaAngleBetweenRotations(pose1.rotation, pose2.rotation)
        return (dt, da, dt * 1000 + da * 180 / .pi)
    }

    /// Compose an absolute world-frame pose with a world-frame offset:
    /// translations add, rotations compose in world (R_final = R_off * R_abs).
    public static func composeWorldOffset(_ tAbs: Matrix4, _ tOffWorld: Matrix4) -> Matrix4 {
        var out = Matrix4.identity
        out.rotation = tOffWorld.rotation * tAbs.rotation
        out.translation = tAbs.translation + tOffWorld.translation
        return out
    }
}
