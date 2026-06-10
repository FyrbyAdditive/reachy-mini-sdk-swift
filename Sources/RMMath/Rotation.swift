import Foundation
import simd

/// Rotation conversions matching the scipy conventions used upstream
/// (`Rotation.from_euler("xyz", ...)`, `as_euler("xyz")`, `from_rotvec`,
/// `as_rotvec`). Lowercase "xyz" in scipy is *extrinsic*: rotations about the
/// fixed x, then y, then z axes, i.e. `R = Rz(yaw) * Ry(pitch) * Rx(roll)`.
public enum Rotation3 {
    /// Rodrigues rotation about `axis` (normalized internally) by `angle` (radians).
    public static func fromAxisAngle(axis: Vector3, angle: Double) -> simd_double3x3 {
        let n = simd_length(axis)
        guard n > 0 else { return matrix_identity_double3x3 }
        let q = simd_quatd(angle: angle, axis: axis / n)
        return simd_double3x3(q)
    }

    /// scipy `Rotation.from_rotvec(v).as_matrix()`.
    public static func fromRotvec(_ v: Vector3) -> simd_double3x3 {
        let angle = simd_length(v)
        guard angle > 1e-300 else { return matrix_identity_double3x3 }
        return fromAxisAngle(axis: v, angle: angle)
    }

    /// scipy `Rotation.from_matrix(R).as_rotvec()`.
    public static func rotvec(from R: simd_double3x3) -> Vector3 {
        var q = simd_quatd(R)
        // scipy canonicalizes quaternions to non-negative scalar part.
        if q.real < 0 {
            q = simd_quatd(real: -q.real, imag: -q.imag)
        }
        let n = simd_length(q.imag)
        guard n > 1e-15 else { return .zero }
        let angle = 2.0 * atan2(n, q.real)
        return q.imag * (angle / n)
    }

    /// scipy `Rotation.from_euler("xyz", [roll, pitch, yaw]).as_matrix()`.
    public static func fromEulerXYZ(roll: Double, pitch: Double, yaw: Double) -> simd_double3x3 {
        let rx = fromAxisAngle(axis: Vector3(1, 0, 0), angle: roll)
        let ry = fromAxisAngle(axis: Vector3(0, 1, 0), angle: pitch)
        let rz = fromAxisAngle(axis: Vector3(0, 0, 1), angle: yaw)
        return rz * ry * rx
    }

    /// scipy `Rotation.from_matrix(R).as_euler("xyz")` -> (roll, pitch, yaw).
    ///
    /// For `R = Rz(yaw)·Ry(pitch)·Rx(roll)`: `R[2,0] = -sin(pitch)`,
    /// `roll = atan2(R[2,1], R[2,2])`, `yaw = atan2(R[1,0], R[0,0])`.
    /// At gimbal lock (|pitch| = pi/2) the split between roll and yaw is
    /// degenerate; like scipy, the third angle is set to 0 and the remaining
    /// rotation is attributed to roll.
    public static func eulerXYZ(from R: simd_double3x3) -> (roll: Double, pitch: Double, yaw: Double) {
        // R[c][r] in simd column-major: element (row r, col c) is R[c][r].
        let r20 = R[0][2]
        let pitch = asin(min(1.0, max(-1.0, -r20)))
        if abs(r20) < 1.0 - 1e-12 {
            let roll = atan2(R[1][2], R[2][2])  // R[2,1], R[2,2]
            let yaw = atan2(R[0][1], R[0][0])   // R[1,0], R[0,0]
            return (roll, pitch, yaw)
        } else {
            // Gimbal lock: R reduces to a single combined rotation; put it all in roll.
            let roll = atan2(-R[2][1], R[1][1])  // -R[1,2], R[1,1]
            return (roll, pitch, 0.0)
        }
    }

    /// Angle (radians) of the relative rotation between two rotation matrices.
    public static func angleBetween(_ a: simd_double3x3, _ b: simd_double3x3) -> Double {
        simd_length(rotvec(from: a.transpose * b))
    }
}
