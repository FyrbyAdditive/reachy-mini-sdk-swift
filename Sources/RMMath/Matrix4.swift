import simd

public typealias Vector3 = SIMD3<Double>

/// 4x4 double-precision homogeneous transform with row-major construction and
/// accessors, backed by `simd_double4x4` (column-major storage).
///
/// Row-major is the interchange layout: numpy's `tolist()`, the WebSocket
/// protocol's nested pose arrays, and `kinematics_data.json` are all
/// row-major. Conversion happens here, once, so the rest of the port can
/// index `m[row, col]` exactly like the upstream Rust/Python code.
public struct Matrix4: Sendable, Equatable {
    /// Column-major storage.
    public var columns: simd_double4x4

    public init(columnMajor: simd_double4x4) {
        self.columns = columnMajor
    }

    /// Build from row-major nested arrays (numpy `tolist()` layout).
    public init(rowMajor rows: [[Double]]) {
        precondition(rows.count == 4 && rows.allSatisfy { $0.count == 4 }, "expected 4x4 nested array")
        self.columns = simd_double4x4(rows: rows.map { SIMD4($0[0], $0[1], $0[2], $0[3]) })
    }

    /// Build from 16 row-major values (flattened 4x4).
    public init(rowMajorFlat v: [Double]) {
        precondition(v.count == 16, "expected 16 values")
        self.columns = simd_double4x4(rows: [
            SIMD4(v[0], v[1], v[2], v[3]),
            SIMD4(v[4], v[5], v[6], v[7]),
            SIMD4(v[8], v[9], v[10], v[11]),
            SIMD4(v[12], v[13], v[14], v[15]),
        ])
    }

    public static let identity = Matrix4(columnMajor: matrix_identity_double4x4)

    public static func translation(_ t: Vector3) -> Matrix4 {
        var m = Matrix4.identity
        m.translation = t
        return m
    }

    /// Homogeneous rotation about Z by `angle` (radians).
    public static func rotationZ(_ angle: Double) -> Matrix4 {
        var m = Matrix4.identity
        m.rotation = Rotation3.fromAxisAngle(axis: Vector3(0, 0, 1), angle: angle)
        return m
    }

    /// Homogeneous rotation about `axis` (need not be normalized) by `angle` (radians).
    public static func rotation(axis: Vector3, angle: Double) -> Matrix4 {
        var m = Matrix4.identity
        m.rotation = Rotation3.fromAxisAngle(axis: axis, angle: angle)
        return m
    }

    public subscript(row: Int, col: Int) -> Double {
        get { columns[col][row] }
        set { columns[col][row] = newValue }
    }

    public var rowMajor: [[Double]] {
        (0..<4).map { r in (0..<4).map { c in self[r, c] } }
    }

    public var rowMajorFlat: [Double] {
        (0..<4).flatMap { r in (0..<4).map { c in self[r, c] } }
    }

    /// Translation part (last column, first three rows).
    public var translation: Vector3 {
        get { Vector3(columns.columns.3.x, columns.columns.3.y, columns.columns.3.z) }
        set {
            columns.columns.3.x = newValue.x
            columns.columns.3.y = newValue.y
            columns.columns.3.z = newValue.z
        }
    }

    /// Upper-left 3x3 rotation block.
    public var rotation: simd_double3x3 {
        get {
            simd_double3x3(
                Vector3(columns.columns.0.x, columns.columns.0.y, columns.columns.0.z),
                Vector3(columns.columns.1.x, columns.columns.1.y, columns.columns.1.z),
                Vector3(columns.columns.2.x, columns.columns.2.y, columns.columns.2.z)
            )
        }
        set {
            for c in 0..<3 {
                for r in 0..<3 {
                    self[r, c] = newValue[c][r]
                }
            }
        }
    }

    /// General 4x4 inverse (matches `numpy.linalg.inv` / nalgebra `try_inverse`
    /// for the invertible transforms used in this stack).
    public func inverse() -> Matrix4 {
        Matrix4(columnMajor: columns.inverse)
    }

    public static func * (a: Matrix4, b: Matrix4) -> Matrix4 {
        Matrix4(columnMajor: a.columns * b.columns)
    }

    /// Apply the homogeneous transform to a 3D point.
    public func transformPoint(_ p: Vector3) -> Vector3 {
        let v = columns * SIMD4(p.x, p.y, p.z, 1.0)
        return Vector3(v.x, v.y, v.z)
    }

    /// Maximum absolute element-wise difference; convenient for tolerance checks.
    public func maxAbsDifference(to other: Matrix4) -> Double {
        var worst = 0.0
        for r in 0..<4 {
            for c in 0..<4 {
                worst = max(worst, abs(self[r, c] - other[r, c]))
            }
        }
        return worst
    }
}
