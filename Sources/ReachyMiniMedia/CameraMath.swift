import Foundation

// Port of media/camera_utils.py @ 03fc795 — pure camera geometry, no OpenCV.

public enum CameraMath {
    /// Undistort a pixel to normalized camera coordinates (z=1 plane).
    /// OpenCV rational+thin-prism model, damped fixed-point iteration —
    /// ported exactly (including the adaptive alpha and pinhole fallback).
    public static func undistortPoints(
        u: Double, v: Double,
        K: [Double],  // 3x3 row-major
        D: [Double],  // 0/4/5/8/12/14 coefficients
        maxIterations: Int = 20,
        epsilon: Double = 0.01
    ) -> (x: Double, y: Double) {
        let fx = K[0]
        let fy = K[4]
        let cx = K[2]
        let cy = K[5]

        let x0 = (u - cx) / fx
        let y0 = (v - cy) / fy

        var d = [Double](repeating: 0, count: 14)
        for (i, value) in D.prefix(14).enumerated() {
            d[i] = value
        }

        var x = x0
        var y = y0
        var alpha = 1.0
        var prevError = Double.infinity

        for _ in 0..<maxIterations {
            let r2 = x * x + y * y

            // icdist = (1 + k4 r2 + k5 r4 + k6 r6) / (1 + k1 r2 + k2 r4 + k3 r6)
            let numerator = 1.0 + ((d[7] * r2 + d[6]) * r2 + d[5]) * r2
            let denominator = 1.0 + ((d[4] * r2 + d[1]) * r2 + d[0]) * r2
            let icdist = denominator == 0.0 ? 1.0 : numerator / denominator

            if icdist < 0 {
                // Distortion model invalid at this radius: pinhole fallback.
                return (x0, y0)
            }

            let deltaX = 2.0 * d[2] * x * y + d[3] * (r2 + 2.0 * x * x) + d[8] * r2 + d[9] * r2 * r2
            let deltaY = d[2] * (r2 + 2.0 * y * y) + 2.0 * d[3] * x * y + d[10] * r2 + d[11] * r2 * r2

            let newX = (1.0 - alpha) * x + alpha * (x0 - deltaX) * icdist
            let newY = (1.0 - alpha) * y + alpha * (y0 - deltaY) * icdist

            // Reprojection error check (forward distortion).
            let nr2 = newX * newX + newY * newY
            let nr4 = nr2 * nr2
            let nr6 = nr4 * nr2
            let cdist = 1.0 + d[0] * nr2 + d[1] * nr4 + d[4] * nr6
            let icdist2Den = 1.0 + d[5] * nr2 + d[6] * nr4 + d[7] * nr6
            let icdist2 = icdist2Den != 0.0 ? 1.0 / icdist2Den : 1.0

            let a1 = 2.0 * newX * newY
            let a2 = nr2 + 2.0 * newX * newX
            let a3 = nr2 + 2.0 * newY * newY

            let xd = newX * cdist * icdist2 + d[2] * a1 + d[3] * a2 + d[8] * nr2 + d[9] * nr4
            let yd = newY * cdist * icdist2 + d[2] * a3 + d[3] * a1 + d[10] * nr2 + d[11] * nr4

            let xProj = xd * fx + cx
            let yProj = yd * fy + cy
            let error = ((xProj - u) * (xProj - u) + (yProj - v) * (yProj - v)).squareRoot()

            if error < epsilon {
                return (newX, newY)
            }
            if error > prevError {
                alpha *= 0.5
            } else {
                x = newX
                y = newY
            }
            prevError = error
        }
        return (x, y)
    }

    /// Scale a 3x3 intrinsic matrix (row-major) for a different resolution
    /// with centered crop/zoom.
    public static func scaleIntrinsics(
        K: [Double],
        originalSize: (width: Int, height: Int),
        targetSize: (width: Int, height: Int),
        cropScale: Double
    ) -> [Double] {
        var scaled = K
        let resolutionScaleX = Double(targetSize.width) / Double(originalSize.width)
        let resolutionScaleY = Double(targetSize.height) / Double(originalSize.height)
        scaled[0] = K[0] * resolutionScaleX * cropScale  // fx
        scaled[4] = K[4] * resolutionScaleY * cropScale  // fy
        scaled[2] = K[2] / Double(originalSize.width) * Double(targetSize.width)  // cx
        scaled[5] = K[5] / Double(originalSize.height) * Double(targetSize.height)  // cy
        return scaled
    }
}

/// Camera specs (port of media/camera_constants.py, the variants relevant on
/// macOS for the Lite robot).
public struct CameraSpecs: Sendable {
    public let name: String
    public let vid: Int
    public let pid: Int
    public let defaultResolution: (width: Int, height: Int, fps: Int)
    /// 3x3 row-major intrinsics from calibration.
    public let K: [Double]
    /// Distortion coefficients (rational + thin-prism, 12 values for Lite).
    public let D: [Double]

    public static let lite = CameraSpecs(
        name: "lite",
        vid: 0x38FB,
        pid: 0x1002,
        defaultResolution: (1920, 1080, 60),
        K: [
            2001.8076426486707, 0.0, 1905.876059826701,
            0.0, 2003.0778885944105, 1328.3239717935594,
            0.0, 0.0, 1.0,
        ],
        D: [
            -1.4652320301298614,
            0.6542714131667414,
            0.012147809271745049,
            -0.002677286460143648,
            0.3035939941825349,
            -1.4300809080461876,
            0.570024082887235,
            0.3567299243352951,
            0.003057363348400015,
            0.0003357614008682464,
            -0.009897126394310923,
            -0.002050919484589521,
        ]
    )

    public static let generic = CameraSpecs(
        name: "generic",
        vid: 0,
        pid: 0,
        defaultResolution: (1280, 720, 30),
        K: [1000.0, 0.0, 640.0, 0.0, 1000.0, 360.0, 0.0, 0.0, 1.0],
        D: [0, 0, 0, 0, 0]
    )

    public static func byName(_ name: String) -> CameraSpecs? {
        switch name {
        case "lite": return .lite
        case "generic": return .generic
        default: return nil
        }
    }
}
