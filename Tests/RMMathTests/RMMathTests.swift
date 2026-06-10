import Foundation
import Testing
import simd
@testable import RMMath

private func expectClose(_ a: Double, _ b: Double, atol: Double, _ label: @autoclosure () -> String = "") {
    #expect(abs(a - b) <= atol, "\(label()) \(a) vs \(b) (diff \(abs(a - b)))")
}

@Suite struct Matrix4Tests {
    @Test func rowMajorRoundTrip() {
        let rows: [[Double]] = [
            [1, 2, 3, 4],
            [5, 6, 7, 8],
            [9, 10, 11, 12],
            [13, 14, 15, 16],
        ]
        let m = Matrix4(rowMajor: rows)
        #expect(m.rowMajor == rows)
        #expect(m[0, 3] == 4)
        #expect(m[3, 0] == 13)
        #expect(Matrix4(rowMajorFlat: rows.flatMap { $0 }) == m)
    }

    @Test func inverseAndComposition() {
        var m = Matrix4.rotationZ(0.7)
        m.translation = Vector3(0.1, -0.2, 0.3)
        let prod = m * m.inverse()
        #expect(prod.maxAbsDifference(to: .identity) < 1e-14)
    }

    @Test func transformPoint() {
        let m = Matrix4.translation(Vector3(1, 2, 3))
        #expect(m.transformPoint(Vector3(1, 1, 1)) == Vector3(2, 3, 4))
        let rz = Matrix4.rotationZ(.pi / 2)
        let p = rz.transformPoint(Vector3(1, 0, 0))
        expectClose(p.x, 0, atol: 1e-15)
        expectClose(p.y, 1, atol: 1e-15)
    }
}

@Suite struct RotationScipyParityTests {
    // Reference values generated with scipy 1.17.1:
    //   R.from_euler("xyz", [roll, pitch, yaw]) -> as_matrix / as_euler / as_rotvec
    struct Case {
        let rpy: (Double, Double, Double)
        let matrix: [[Double]]
        let rotvec: [Double]
    }

    static let cases: [Case] = [
        Case(
            rpy: (0.3, -0.4, 0.5),
            matrix: [
                [0.8083070667743448, -0.5590057799959539, -0.1848032027151299],
                [0.4415801631371557, 0.7832138784613231, -0.43770193066667434],
                [0.3894183423086504, 0.27219213529543135, 0.8799231762812568],
            ],
            rotvec: [0.3899450237666364, -0.315420067243618, 0.5496221592538715]
        ),
        Case(
            rpy: (1.2, 0.1, -2.8),
            matrix: [
                [-0.9375151535833259, 0.03371304045926388, -0.34630733128916746],
                [-0.3333146047239064, -0.37259176551466316, 0.8660697146006276],
                [-0.0998334166468282, 0.9273827727393144, 0.3605474750250825],
            ],
            rotvec: [0.4006405437058636, -1.6105450644503554, -2.39828447292024]
        ),
        Case(
            rpy: (-0.7, 1.5, 0.2),
            matrix: [
                [0.06932716716453141, -0.7817453037281917, 0.619732219585087],
                [0.014053312517637861, 0.6219305756586706, 0.7829462711247537],
                [-0.9974949866040543, -0.04557015646003376, 0.054102796045909896],
            ],
            rotvec: [-0.7093751602220655, 1.3846687528576531, 0.6813621940478813]
        ),
        Case(
            rpy: (0, 0, 0),
            matrix: [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
            rotvec: [0, 0, 0]
        ),
    ]

    private func matrix3(fromRows rows: [[Double]]) -> simd_double3x3 {
        simd_double3x3(rows: rows.map { SIMD3($0[0], $0[1], $0[2]) })
    }

    @Test(arguments: 0..<4) func fromEulerMatchesScipy(i: Int) {
        let c = Self.cases[i]
        let m = Rotation3.fromEulerXYZ(roll: c.rpy.0, pitch: c.rpy.1, yaw: c.rpy.2)
        let expected = matrix3(fromRows: c.matrix)
        for col in 0..<3 {
            for row in 0..<3 {
                expectClose(m[col][row], expected[col][row], atol: 1e-14, "(\(row),\(col))")
            }
        }
    }

    @Test(arguments: 0..<4) func eulerRoundTripMatchesScipy(i: Int) {
        let c = Self.cases[i]
        let (roll, pitch, yaw) = Rotation3.eulerXYZ(from: matrix3(fromRows: c.matrix))
        expectClose(roll, c.rpy.0, atol: 1e-12, "roll")
        expectClose(pitch, c.rpy.1, atol: 1e-12, "pitch")
        expectClose(yaw, c.rpy.2, atol: 1e-12, "yaw")
    }

    @Test(arguments: 0..<4) func rotvecMatchesScipy(i: Int) {
        let c = Self.cases[i]
        let rv = Rotation3.rotvec(from: matrix3(fromRows: c.matrix))
        for k in 0..<3 {
            expectClose(rv[k], c.rotvec[k], atol: 1e-12, "rotvec[\(k)]")
        }
        // And the inverse direction.
        let m = Rotation3.fromRotvec(Vector3(c.rotvec[0], c.rotvec[1], c.rotvec[2]))
        let expected = matrix3(fromRows: c.matrix)
        for col in 0..<3 {
            for row in 0..<3 {
                expectClose(m[col][row], expected[col][row], atol: 1e-13)
            }
        }
    }

    @Test func gimbalLockNearPiOver2() {
        // scipy(1.5707963267948966, 0.3, -0.3): euler round trip stays stable near lock.
        let m = Rotation3.fromEulerXYZ(roll: .pi / 2, pitch: 0.3, yaw: -0.3)
        let (roll, pitch, yaw) = Rotation3.eulerXYZ(from: m)
        let rebuilt = Rotation3.fromEulerXYZ(roll: roll, pitch: pitch, yaw: yaw)
        for col in 0..<3 {
            for row in 0..<3 {
                expectClose(rebuilt[col][row], m[col][row], atol: 1e-9)
            }
        }
    }
}

@Suite struct LinearAlgebraTests {
    @Test func svdReconstructs() {
        // A deliberately non-symmetric 6x6.
        var a = MatrixXd(rows: 6, cols: 6)
        var seed: UInt64 = 0x9E3779B97F4A7C15
        func nextDouble() -> Double {
            seed = seed &* 6364136223846793005 &+ 1442695040888963407
            return Double(seed >> 11) / Double(1 << 53) * 2.0 - 1.0
        }
        for r in 0..<6 {
            for c in 0..<6 {
                a[r, c] = nextDouble()
            }
        }
        let (u, s, v) = LinearAlgebra.svd(a)
        // U * diag(s) * V^T == A
        var us = u
        for r in 0..<6 {
            for c in 0..<6 {
                us[r, c] *= s[c]
            }
        }
        let rebuilt = us * v.transposed
        for i in 0..<36 {
            expectClose(rebuilt.values[i], a.values[i], atol: 1e-12)
        }
        // Singular values descending and non-negative.
        for k in 1..<6 {
            #expect(s[k - 1] >= s[k] && s[k] >= 0)
        }
    }

    @Test func pseudoInverseMoorePenrose() {
        // Rank-deficient 6x6 (last row duplicates the first).
        var a = MatrixXd(rows: 6, cols: 6)
        let base: [[Double]] = [
            [2, 1, 0, 0, 3, -1],
            [0, 1, 4, -2, 0, 1],
            [1, 0, 2, 5, 1, 0],
            [3, -1, 0, 1, 2, 2],
            [0, 2, 1, 0, -3, 1],
            [2, 1, 0, 0, 3, -1],
        ]
        for r in 0..<6 {
            for c in 0..<6 {
                a[r, c] = base[r][c]
            }
        }
        let p = LinearAlgebra.pseudoInverse(a, epsilon: 1e-9)
        let apa = a * p * a
        let pap = p * a * p
        for i in 0..<36 {
            expectClose(apa.values[i], a.values[i], atol: 1e-10, "A·P·A")
            expectClose(pap.values[i], p.values[i], atol: 1e-10, "P·A·P")
        }
        // Symmetry of A·P and P·A.
        let ap = a * p
        let pa = p * a
        for r in 0..<6 {
            for c in 0..<6 {
                expectClose(ap[r, c], ap[c, r], atol: 1e-10, "AP symmetric")
                expectClose(pa[r, c], pa[c, r], atol: 1e-10, "PA symmetric")
            }
        }
    }

    @Test func pseudoInverseOfInvertibleEqualsInverse() {
        // For a well-conditioned square matrix, pinv == inv: check P·A == I.
        var a = MatrixXd(rows: 4, cols: 4)
        let vals: [[Double]] = [
            [4, 1, 0, 2],
            [1, 5, 1, 0],
            [0, 1, 6, 1],
            [2, 0, 1, 7],
        ]
        for r in 0..<4 {
            for c in 0..<4 {
                a[r, c] = vals[r][c]
            }
        }
        let p = LinearAlgebra.pseudoInverse(a, epsilon: 1e-9)
        let prod = p * a
        for r in 0..<4 {
            for c in 0..<4 {
                expectClose(prod[r, c], r == c ? 1 : 0, atol: 1e-12)
            }
        }
    }

    @Test func solveLinearSystem() {
        var a = MatrixXd(rows: 3, cols: 3)
        let vals: [[Double]] = [[2, 1, -1], [-3, -1, 2], [-2, 1, 2]]
        for r in 0..<3 {
            for c in 0..<3 {
                a[r, c] = vals[r][c]
            }
        }
        let x = LinearAlgebra.solve(a, [8, -11, -3])
        let expected: [Double] = [2, 3, -1]
        let solved = try! #require(x)
        for k in 0..<3 {
            expectClose(solved[k], expected[k], atol: 1e-12)
        }
        // Singular system returns nil.
        var s = MatrixXd(rows: 2, cols: 2)
        s[0, 0] = 1
        s[0, 1] = 2
        s[1, 0] = 2
        s[1, 1] = 4
        #expect(LinearAlgebra.solve(s, [1, 2]) == nil)
    }
}
