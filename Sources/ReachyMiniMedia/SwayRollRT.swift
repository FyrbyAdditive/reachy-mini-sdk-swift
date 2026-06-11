import Foundation

// Port of motion/speech_tapper.py @ 03fc795: audio-reactive sway/roll
// generator. Feed float32 mono PCM, get per-50ms-hop movement offsets driven
// by VAD + loudness.

public struct SwayOutput: Sendable, Equatable {
    public var pitchRad: Double
    public var yawRad: Double
    public var rollRad: Double
    public var xMm: Double
    public var yMm: Double
    public var zMm: Double
}

public final class SwayRollRT {
    // Tunables (upstream constants).
    static let frameMs = 20.0
    static let hopMs = 50.0
    static let swayMaster = 1.5
    static let sensDbOffset = 4.0
    static let vadDbOn = -35.0
    static let vadDbOff = -45.0
    static let envFollowGain = 0.65
    static let swayFPitch = 2.2, swayAPitchDeg = 4.5
    static let swayFYaw = 0.6, swayAYawDeg = 7.5
    static let swayFRoll = 1.3, swayARollDeg = 2.25
    static let swayFX = 0.35, swayAXMm = 4.5
    static let swayFY = 0.45, swayAYMm = 3.75
    static let swayFZ = 0.25, swayAZMm = 2.25
    static let swayDbLow = -46.0
    static let swayDbHigh = -18.0
    static let loudnessGamma = 0.9
    // Derived: VAD_ATTACK 40ms / VAD_RELEASE 250ms / SWAY 50ms,250ms over 50ms hops.
    static let attackFr = 1
    static let releaseFr = 5
    static let swayAttackFr = 1
    static let swayReleaseFr = 5

    /// Oscillator phases. Upstream draws them from numpy default_rng(seed=7);
    /// the defaults here ARE those values (pinned by the golden fixture) so
    /// behavior matches the Python wobbler exactly.
    public struct Phases: Sendable {
        public var pitch, yaw, roll, x, y, z: Double

        public static let numpySeed7 = Phases(
            pitch: 3.927590651355011,
            yaw: 5.637360571650786,
            roll: 4.873776931938056,
            x: 1.4150185072200883,
            y: 1.8860003910648933,
            z: 5.488698173149897
        )
    }

    public let sampleRate: Int
    let frame: Int
    let hop: Int
    let phases: Phases

    private var samples: [Float] = []  // bounded ring (upstream: 10 s deque)
    private var carry: [Float] = []
    private var vadOn = false
    private var vadAbove = 0
    private var vadBelow = 0
    private var swayEnv = 0.0
    private var swayUp = 0
    private var swayDown = 0
    private var t = 0.0

    public init(sampleRate: Int = 16_000, phases: Phases = .numpySeed7) {
        self.sampleRate = sampleRate
        self.frame = Int(Double(sampleRate) * Self.frameMs / 1000)
        self.hop = Int(Double(sampleRate) * Self.hopMs / 1000)
        self.phases = phases
    }

    public func reset() {
        samples.removeAll()
        carry.removeAll()
        vadOn = false
        vadAbove = 0
        vadBelow = 0
        swayEnv = 0.0
        swayUp = 0
        swayDown = 0
        t = 0.0
    }

    static func rmsDbfs(_ x: ArraySlice<Float>) -> Double {
        var acc: Float = 0
        for v in x {
            acc += v * v
        }
        let mean = acc / Float(x.count)
        let rms = (mean + 1e-12).squareRoot()
        return 20.0 * log10(Double(rms) + 1e-12)
    }

    static func loudnessGain(_ db: Double) -> Double {
        var t = (db + sensDbOffset - swayDbLow) / (swayDbHigh - swayDbLow)
        t = min(1.0, max(0.0, t))
        return pow(t, loudnessGamma)
    }

    /// Stream a float32 mono PCM chunk in [-1, 1]; returns one output per hop.
    public func feed(_ pcm: [Float]) -> [SwayOutput] {
        guard !pcm.isEmpty else { return [] }
        carry.append(contentsOf: pcm)

        var out: [SwayOutput] = []
        while carry.count >= hop {
            let hopSamples = Array(carry.prefix(hop))
            carry.removeFirst(hop)

            samples.append(contentsOf: hopSamples)
            let maxBuffer = 10 * sampleRate
            if samples.count > maxBuffer {
                samples.removeFirst(samples.count - maxBuffer)
            }
            if samples.count < frame {
                t += Self.hopMs / 1000.0
                continue
            }

            let db = Self.rmsDbfs(samples[(samples.count - frame)...])

            // VAD with hysteresis + attack/release.
            if db >= Self.vadDbOn {
                vadAbove += 1
                vadBelow = 0
                if !vadOn && vadAbove >= Self.attackFr {
                    vadOn = true
                }
            } else if db <= Self.vadDbOff {
                vadBelow += 1
                vadAbove = 0
                if vadOn && vadBelow >= Self.releaseFr {
                    vadOn = false
                }
            }

            if vadOn {
                swayUp = min(Self.swayAttackFr, swayUp + 1)
                swayDown = 0
            } else {
                swayDown = min(Self.swayReleaseFr, swayDown + 1)
                swayUp = 0
            }

            let up = Double(swayUp) / Double(Self.swayAttackFr)
            let down = 1.0 - Double(swayDown) / Double(Self.swayReleaseFr)
            let target = vadOn ? up : down
            swayEnv += Self.envFollowGain * (target - swayEnv)
            swayEnv = min(1.0, max(0.0, swayEnv))

            let loud = Self.loudnessGain(db) * Self.swayMaster
            let env = swayEnv
            t += Self.hopMs / 1000.0

            func deg(_ d: Double) -> Double { d * .pi / 180 }
            let twoPi = 2 * Double.pi
            out.append(SwayOutput(
                pitchRad: deg(Self.swayAPitchDeg) * loud * env * sin(twoPi * Self.swayFPitch * t + phases.pitch),
                yawRad: deg(Self.swayAYawDeg) * loud * env * sin(twoPi * Self.swayFYaw * t + phases.yaw),
                rollRad: deg(Self.swayARollDeg) * loud * env * sin(twoPi * Self.swayFRoll * t + phases.roll),
                xMm: Self.swayAXMm * loud * env * sin(twoPi * Self.swayFX * t + phases.x),
                yMm: Self.swayAYMm * loud * env * sin(twoPi * Self.swayFY * t + phases.y),
                zMm: Self.swayAZMm * loud * env * sin(twoPi * Self.swayFZ * t + phases.z)
            ))
        }
        return out
    }
}
