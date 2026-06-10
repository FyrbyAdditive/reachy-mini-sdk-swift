import Foundation
import RMMath
import ReachyMiniProtocol

// Port of motion/move.py and motion/goto.py @ 03fc795.

/// A move evaluated at high frequency (typically 100 Hz) by the backend's
/// play loop. `t` is always within [0, duration].
public protocol MoveProtocol: Sendable {
    /// Associated sound file, if any.
    var soundPath: URL? { get }
    /// Duration in seconds.
    var duration: Double { get }
    /// Evaluate at time `t`: (head pose, antennas [right, left], body yaw).
    /// Each part may be nil to leave the current target unchanged.
    func evaluate(t: Double) throws -> (head: Matrix4?, antennas: [Double]?, bodyYaw: Double?)
}

extension MoveProtocol {
    public var soundPath: URL? { nil }
}

/// Smooth interpolated move to a target head pose / antennas / body yaw.
public struct GotoMove: MoveProtocol {
    public let startHeadPose: Matrix4
    public let targetHeadPose: Matrix4
    public let startAntennas: [Double]
    public let targetAntennas: [Double]
    public let startBodyYaw: Double
    public let targetBodyYaw: Double
    public let duration: Double
    public let method: InterpolationTechnique

    public init(
        startHeadPose: Matrix4,
        targetHeadPose: Matrix4?,
        startAntennas: [Double],
        targetAntennas: [Double]?,
        startBodyYaw: Double,
        targetBodyYaw: Double?,
        duration: Double,
        method: InterpolationTechnique
    ) {
        self.startHeadPose = startHeadPose
        self.targetHeadPose = targetHeadPose ?? startHeadPose
        self.startAntennas = startAntennas
        self.targetAntennas = targetAntennas ?? startAntennas
        self.startBodyYaw = startBodyYaw
        self.targetBodyYaw = targetBodyYaw ?? startBodyYaw
        self.duration = duration
        self.method = method
    }

    public func evaluate(t: Double) throws -> (head: Matrix4?, antennas: [Double]?, bodyYaw: Double?) {
        let interpTime = try Interpolation.timeTrajectory(t / duration, method: method)

        let head = Interpolation.linearPoseInterpolation(
            start: startHeadPose, target: targetHeadPose, t: interpTime)
        let antennas = zip(startAntennas, targetAntennas).map { s, e in
            s + (e - s) * interpTime
        }
        let bodyYaw = startBodyYaw + (targetBodyYaw - startBodyYaw) * interpTime
        return (head, antennas, bodyYaw)
    }
}
