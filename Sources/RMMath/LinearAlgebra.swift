import Foundation

/// Small dense row-major matrix for the few variable-size problems in this
/// stack (the FK Jacobian is 6x6; minimum-jerk solves a 6x6 system).
public struct MatrixXd: Sendable, Equatable {
    public var rows: Int
    public var cols: Int
    /// Row-major values, `rows * cols` entries.
    public var values: [Double]

    public init(rows: Int, cols: Int, values: [Double]) {
        precondition(values.count == rows * cols, "value count mismatch")
        self.rows = rows
        self.cols = cols
        self.values = values
    }

    public init(rows: Int, cols: Int, repeating value: Double = 0.0) {
        self.rows = rows
        self.cols = cols
        self.values = [Double](repeating: value, count: rows * cols)
    }

    public subscript(r: Int, c: Int) -> Double {
        get { values[r * cols + c] }
        set { values[r * cols + c] = newValue }
    }

    public var transposed: MatrixXd {
        var t = MatrixXd(rows: cols, cols: rows)
        for r in 0..<rows {
            for c in 0..<cols {
                t[c, r] = self[r, c]
            }
        }
        return t
    }

    public static func * (a: MatrixXd, b: MatrixXd) -> MatrixXd {
        precondition(a.cols == b.rows, "dimension mismatch")
        var out = MatrixXd(rows: a.rows, cols: b.cols)
        for r in 0..<a.rows {
            for k in 0..<a.cols {
                let v = a[r, k]
                if v == 0 { continue }
                for c in 0..<b.cols {
                    out[r, c] += v * b[k, c]
                }
            }
        }
        return out
    }

    public func multiply(vector v: [Double]) -> [Double] {
        precondition(v.count == cols, "dimension mismatch")
        var out = [Double](repeating: 0, count: rows)
        for r in 0..<rows {
            var acc = 0.0
            for c in 0..<cols {
                acc += self[r, c] * v[c]
            }
            out[r] = acc
        }
        return out
    }
}

public enum LinearAlgebra {
    /// Thin SVD `A = U * diag(sigma) * V^T` via one-sided Jacobi (Hestenes).
    ///
    /// Deterministic and accurate for the small matrices used here. Returns
    /// `U` (m x n), `sigma` (n, descending), `V` (n x n) for m >= n; for
    /// m < n the problem is transposed internally.
    public static func svd(_ A: MatrixXd) -> (U: MatrixXd, sigma: [Double], V: MatrixXd) {
        if A.rows < A.cols {
            let (U, s, V) = svd(A.transposed)
            return (V, s, U)
        }
        let m = A.rows
        let n = A.cols
        // Work on columns of A; accumulate right rotations into V.
        var a = A
        var v = MatrixXd(rows: n, cols: n)
        for i in 0..<n { v[i, i] = 1.0 }

        let maxSweeps = 60
        let tol = 1e-15
        for _ in 0..<maxSweeps {
            var offDiagonal = false
            for p in 0..<(n - 1) {
                for q in (p + 1)..<n {
                    var alpha = 0.0
                    var beta = 0.0
                    var gamma = 0.0
                    for i in 0..<m {
                        let ap = a[i, p]
                        let aq = a[i, q]
                        alpha += ap * ap
                        beta += aq * aq
                        gamma += ap * aq
                    }
                    if abs(gamma) <= tol * (alpha.squareRoot() * beta.squareRoot()) { continue }
                    offDiagonal = true
                    let zeta = (beta - alpha) / (2.0 * gamma)
                    let t = (zeta >= 0 ? 1.0 : -1.0) / (abs(zeta) + (1.0 + zeta * zeta).squareRoot())
                    let c = 1.0 / (1.0 + t * t).squareRoot()
                    let s = c * t
                    for i in 0..<m {
                        let ap = a[i, p]
                        let aq = a[i, q]
                        a[i, p] = c * ap - s * aq
                        a[i, q] = s * ap + c * aq
                    }
                    for i in 0..<n {
                        let vp = v[i, p]
                        let vq = v[i, q]
                        v[i, p] = c * vp - s * vq
                        v[i, q] = s * vp + c * vq
                    }
                }
            }
            if !offDiagonal { break }
        }

        // Column norms are the singular values; normalize columns into U.
        var sigma = [Double](repeating: 0, count: n)
        var u = MatrixXd(rows: m, cols: n)
        for j in 0..<n {
            var norm = 0.0
            for i in 0..<m {
                norm += a[i, j] * a[i, j]
            }
            norm = norm.squareRoot()
            sigma[j] = norm
            if norm > 0 {
                for i in 0..<m {
                    u[i, j] = a[i, j] / norm
                }
            }
        }
        // Sort descending (insertion sort keeps U/V columns paired).
        for j in 1..<n {
            var k = j
            while k > 0 && sigma[k - 1] < sigma[k] {
                sigma.swapAt(k - 1, k)
                for i in 0..<m { u.values.swapAt(i * n + (k - 1), i * n + k) }
                for i in 0..<n { v.values.swapAt(i * n + (k - 1), i * n + k) }
                k -= 1
            }
        }
        return (u, sigma, v)
    }

    /// Moore-Penrose pseudo-inverse with nalgebra's `pseudo_inverse(eps)`
    /// semantics: singular values `> eps` are inverted, the rest are zeroed.
    /// (rmkin's Newton FK uses `eps = 1e-6`; keep that value at the call site.)
    public static func pseudoInverse(_ A: MatrixXd, epsilon: Double) -> MatrixXd {
        let (u, sigma, v) = svd(A)
        let n = sigma.count
        // pinv = V * diag(1/sigma) * U^T  -> (cols x rows)
        var out = MatrixXd(rows: A.cols, cols: A.rows)
        for k in 0..<n {
            guard sigma[k] > epsilon else { continue }
            let inv = 1.0 / sigma[k]
            for r in 0..<A.cols {
                let vk = v[r, k] * inv
                if vk == 0 { continue }
                for c in 0..<A.rows {
                    out[r, c] += vk * u[c, k]
                }
            }
        }
        return out
    }

    /// Solve `A x = b` by Gaussian elimination with partial pivoting
    /// (matches `numpy.linalg.solve` behavior for well-conditioned systems).
    /// Returns nil if the matrix is singular.
    public static func solve(_ A: MatrixXd, _ b: [Double]) -> [Double]? {
        precondition(A.rows == A.cols && b.count == A.rows, "expected square system")
        let n = A.rows
        var a = A
        var x = b
        for col in 0..<n {
            // Partial pivot.
            var pivotRow = col
            var best = abs(a[col, col])
            for r in (col + 1)..<n where abs(a[r, col]) > best {
                best = abs(a[r, col])
                pivotRow = r
            }
            guard best > 0 else { return nil }
            if pivotRow != col {
                for c in 0..<n {
                    let tmp = a[col, c]
                    a[col, c] = a[pivotRow, c]
                    a[pivotRow, c] = tmp
                }
                x.swapAt(col, pivotRow)
            }
            let pivot = a[col, col]
            for r in (col + 1)..<n {
                let factor = a[r, col] / pivot
                if factor == 0 { continue }
                for c in col..<n {
                    a[r, c] -= factor * a[col, c]
                }
                x[r] -= factor * x[col]
            }
        }
        // Back substitution.
        for col in stride(from: n - 1, through: 0, by: -1) {
            var acc = x[col]
            for c in (col + 1)..<n {
                acc -= a[col, c] * x[c]
            }
            x[col] = acc / a[col, col]
        }
        return x
    }
}
