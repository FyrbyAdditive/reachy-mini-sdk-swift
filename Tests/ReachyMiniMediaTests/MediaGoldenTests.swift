import Foundation
import Testing
import ReachyMiniProtocol
@testable import ReachyMiniMedia

@Suite struct MediaGoldenTests {
    static let goldens: JSONValue = {
        let url = Bundle.module.url(forResource: "media_goldens", withExtension: "json")!
        return try! JSONDecoder().decode(JSONValue.self, from: Data(contentsOf: url))
    }()

    static func doubles(_ v: JSONValue?) -> [Double] {
        v?.arrayValue?.compactMap(\.doubleValue) ?? []
    }

    @Test func liteSpecsMatchUpstream() throws {
        let specs = try #require(Self.goldens["lite_specs"]?.objectValue)
        let K = Self.doubles(specs["K"])
        let D = Self.doubles(specs["D"])
        for (a, b) in zip(CameraSpecs.lite.K, K) {
            #expect(a == b)
        }
        for (a, b) in zip(CameraSpecs.lite.D, D) {
            #expect(a == b)
        }
        #expect(CameraSpecs.lite.D.count == 12)
        #expect(CameraSpecs.lite.vid == Int(specs["vid"]!.doubleValue!))
        #expect(CameraSpecs.lite.pid == Int(specs["pid"]!.doubleValue!))
    }

    @Test func undistortMatchesUpstream() throws {
        let cases = try #require(Self.goldens["undistort"]?.arrayValue)
        #expect(cases.count >= 30)
        let K5: [Double] = [800.0, 0, 640.0, 0, 600.0, 360.0, 0, 0, 1.0]
        let D5: [Double] = [-0.3, 0.1, 0.001, -0.002, 0.05]
        for c in cases {
            let u = c["u"]!.doubleValue!
            let v = c["v"]!.doubleValue!
            let model = c["model"]?.stringValue
            let (K, D): ([Double], [Double])
            switch model {
            case "k5": (K, D) = (K5, D5)
            case "none": (K, D) = (K5, [0, 0, 0, 0, 0])
            default: (K, D) = (CameraSpecs.lite.K, CameraSpecs.lite.D)
            }
            let (xn, yn) = CameraMath.undistortPoints(u: u, v: v, K: K, D: D)
            #expect(abs(xn - c["xn"]!.doubleValue!) < 1e-12, "u=\(u) v=\(v)")
            #expect(abs(yn - c["yn"]!.doubleValue!) < 1e-12, "u=\(u) v=\(v)")
        }
    }

    @Test func scaleIntrinsicsMatchesUpstream() throws {
        let block = try #require(Self.goldens["scale_intrinsics"]?.objectValue)
        let scaled = CameraMath.scaleIntrinsics(
            K: Self.doubles(block["K"]),
            originalSize: (3840, 2592),
            targetSize: (1920, 1080),
            cropScale: 1.25
        )
        for (a, b) in zip(scaled, Self.doubles(block["result"])) {
            #expect(abs(a - b) < 1e-12)
        }
    }

    @Test func swayRollMatchesUpstream() throws {
        // Same deterministic PCM as the generator: 220 Hz sine burst in
        // (0.5 s, 1.8 s) of a 3 s clip at 16 kHz, fed in uneven chunks.
        let phasesBlock = try #require(Self.goldens["sway_phases"]?.objectValue)
        let phases = SwayRollRT.Phases(
            pitch: phasesBlock["pitch"]!.doubleValue!,
            yaw: phasesBlock["yaw"]!.doubleValue!,
            roll: phasesBlock["roll"]!.doubleValue!,
            x: phasesBlock["x"]!.doubleValue!,
            y: phasesBlock["y"]!.doubleValue!,
            z: phasesBlock["z"]!.doubleValue!
        )
        // Pinned defaults must equal the numpy seed-7 draw.
        #expect(abs(SwayRollRT.Phases.numpySeed7.pitch - phases.pitch) < 1e-12)

        let n = 16_000 * 3
        var signal = [Float](repeating: 0, count: n)
        for i in 0..<n {
            let t = Double(i) / 16_000.0
            if t > 0.5 && t < 1.8 {
                signal[i] = Float(0.3 * sin(2 * Double.pi * 220 * t))
            }
        }

        let sway = SwayRollRT(sampleRate: 16_000, phases: phases)
        var outputs: [SwayOutput] = []
        var idx = 0
        for chunkLen in [700, 1500, 333, 4096, 2048, 48000] {
            let end = min(idx + chunkLen, n)
            guard idx < end else { break }
            outputs.append(contentsOf: sway.feed(Array(signal[idx..<end])))
            idx = end
        }

        let expected = try #require(Self.goldens["sway_outputs"]?.arrayValue)
        #expect(outputs.count == expected.count, "\(outputs.count) vs \(expected.count) hops")
        var worst = 0.0
        for (got, want) in zip(outputs, expected) {
            for (g, w) in [
                (got.pitchRad, want["pitch_rad"]!.doubleValue!),
                (got.yawRad, want["yaw_rad"]!.doubleValue!),
                (got.rollRad, want["roll_rad"]!.doubleValue!),
                (got.xMm, want["x_mm"]!.doubleValue!),
                (got.yMm, want["y_mm"]!.doubleValue!),
                (got.zMm, want["z_mm"]!.doubleValue!),
            ] {
                worst = max(worst, abs(g - w))
            }
        }
        // float32 RMS accumulation order differs from numpy's pairwise sum;
        // outputs are mm/rad-scale, so 1e-5 is far below perceptible.
        #expect(worst < 1e-5, "worst sway diff \(worst)")
        print("sway parity: \(outputs.count) hops, worst diff \(worst)")
    }

    @Test func volumeControlDoesNotCrash() {
        // System-dependent: just exercise lookup paths (the value depends on
        // the machine; -1 is legal when no settable device exists).
        let vc = MacVolumeControl()
        let output = vc.getOutputVolume()
        let input = vc.getInputVolume()
        #expect(output >= -1 && output <= 100)
        #expect(input >= -1 && input <= 100)
    }
}
