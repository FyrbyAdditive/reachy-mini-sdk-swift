import Foundation

/// Safety monitor sampled alongside a running backend: asserts every observed
/// tick keeps joints inside the URDF limits, free of NaN, and commanded
/// targets free of discontinuities. Used by the simulator gauntlet and reused
/// during hardware bring-up (replaying sim scenarios on the robot).
public struct TrajectoryMonitor: Sendable {
    public struct Violation: CustomStringConvertible, Sendable {
        public let tick: Int
        public let message: String
        public var description: String { "tick \(tick): \(message)" }
    }

    /// URDF limits (radians) for [yaw_body, stewart_1...6], from the vendored
    /// robot.urdf @ reachy_mini 03fc795. The servos' EEPROM limits are the
    /// hardware-side net; these are the model-side bounds.
    public static let headJointLimits: [(lower: Double, upper: Double)] = [
        (-2.79253, 2.79253),       // yaw_body
        (-0.837758, 1.39626),      // stewart_1
        (-1.39626, 1.22173),       // stewart_2
        (-0.837758, 1.39626),      // stewart_3
        (-1.39626, 0.837758),      // stewart_4
        (-1.22173, 1.39626),       // stewart_5
        (-1.39626, 0.837758),      // stewart_6
    ]
    public static let antennaJointLimits: (lower: Double, upper: Double) = (-.pi, .pi)

    /// Max commanded-target change per observed tick. Note two legitimate
    /// upstream sources of command steps: (a) every goto starts from the
    /// MEASURED pose, so at move boundaries the command jumps back by the
    /// tracking error; (b) short gotos over large distances have high minjerk
    /// peak velocity. 0.25 rad/tick accommodates both while still catching
    /// clamp discontinuities and runaway trajectories; streaming scenarios
    /// use a tighter bound.
    public let maxCommandDeltaPerTick: Double

    /// Tolerance added outside the URDF limits for *measured* positions
    /// (physics overshoot in sim can transiently exceed the commanded range).
    public let measurementSlack: Double

    /// Whether commanded targets outside the URDF limits count as violations.
    /// Upstream's analytical IK deliberately does NOT clamp per-joint limits:
    /// at workspace edges it emits out-of-range joint targets and relies on
    /// the downstream clamp (servo EEPROM limits on hardware; actuator
    /// inheritrange in MuJoCo). Keep this true for nominal scenarios
    /// (wake/sleep, recorded moves) and false for deliberate edge probing.
    public let enforceCommandedLimits: Bool

    private var lastCommandedHead: [Double]?
    private var lastCommandedAntennas: [Double]?
    public private(set) var violations: [Violation] = []
    public private(set) var ticks = 0

    public init(
        maxCommandDeltaPerTick: Double = 0.25,
        measurementSlack: Double = 0.05,
        enforceCommandedLimits: Bool = true
    ) {
        self.maxCommandDeltaPerTick = maxCommandDeltaPerTick
        self.measurementSlack = measurementSlack
        self.enforceCommandedLimits = enforceCommandedLimits
    }

    /// Feed one observation; returns the violations found this tick.
    @discardableResult
    public mutating func observe(
        measuredHead: [Double],
        measuredAntennas: [Double],
        commandedHead: [Double]?,
        commandedAntennas: [Double]?
    ) -> [Violation] {
        var found: [Violation] = []

        func record(_ message: String) {
            found.append(Violation(tick: ticks, message: message))
        }

        for (k, value) in measuredHead.enumerated() {
            if value.isNaN || value.isInfinite {
                record("measured head joint \(k) is \(value)")
            } else if k < Self.headJointLimits.count {
                let limit = Self.headJointLimits[k]
                if value < limit.lower - measurementSlack || value > limit.upper + measurementSlack {
                    record("measured head joint \(k) = \(value) outside [\(limit.lower), \(limit.upper)]")
                }
            }
        }
        for (k, value) in measuredAntennas.enumerated() {
            if value.isNaN || value.isInfinite {
                record("measured antenna \(k) is \(value)")
            }
        }

        if let commandedHead {
            for (k, value) in commandedHead.enumerated() {
                if value.isNaN || value.isInfinite {
                    record("commanded head joint \(k) is \(value)")
                } else if enforceCommandedLimits, k < Self.headJointLimits.count {
                    let limit = Self.headJointLimits[k]
                    if value < limit.lower || value > limit.upper {
                        record("commanded head joint \(k) = \(value) outside [\(limit.lower), \(limit.upper)]")
                    }
                }
            }
            if let last = lastCommandedHead, last.count == commandedHead.count {
                for (k, (now, before)) in zip(commandedHead, last).enumerated() {
                    let delta = abs(now - before)
                    if delta > maxCommandDeltaPerTick {
                        record("commanded head joint \(k) jumped \(delta) rad in one tick")
                    }
                }
            }
            lastCommandedHead = commandedHead
        }

        if let commandedAntennas {
            for (k, value) in commandedAntennas.enumerated() where value.isNaN || value.isInfinite {
                record("commanded antenna \(k) is \(value)")
            }
            lastCommandedAntennas = commandedAntennas
        }

        violations.append(contentsOf: found)
        ticks += 1
        return found
    }

    /// Sample directly from a backend.
    @discardableResult
    public mutating func observe(_ backend: Backend) -> [Violation] {
        let (commandedHead, commandedAntennas) = backend.targetJointSnapshot()
        return observe(
            measuredHead: backend.getPresentHeadJointPositions(),
            measuredAntennas: backend.getPresentAntennaJointPositions(),
            commandedHead: commandedHead,
            commandedAntennas: commandedAntennas
        )
    }
}
