import Foundation
import Testing
@testable import ReachyMiniAssets

@Suite struct AssetsTests {
    @Test func kinematicsDataParsesAndMatchesKnownConstants() throws {
        let data = try Data(contentsOf: ReachyMiniAssets.kinematicsDataURL)
        let json = try #require(try JSONSerialization.jsonObject(with: data) as? [String: Any])
        let armLength = try #require(json["motor_arm_length"] as? Double)
        let rodLength = try #require(json["rod_length"] as? Double)
        let headZOffset = try #require(json["head_z_offset"] as? Double)
        #expect(abs(armLength - 0.04) < 1e-9)
        #expect(abs(rodLength - 0.085) < 1e-9)
        #expect(abs(headZOffset - 0.177) < 1e-12)
        let motors = try #require(json["motors"] as? [[String: Any]])
        #expect(motors.count == 6)
        #expect(motors.map { $0["name"] as? String } == (1...6).map { "stewart_\($0)" })
    }

    @Test func hardwareConfigPresent() throws {
        let text = try String(contentsOf: ReachyMiniAssets.hardwareConfigURL, encoding: .utf8)
        #expect(text.contains("baudrate: 1000000"))
        // All nine motors, IDs 10-18.
        for name in ["body_rotation", "stewart_1", "stewart_6", "right_antenna", "left_antenna"] {
            #expect(text.contains(name), "missing motor \(name)")
        }
    }

    @Test func soundsAndDescriptionsPresent() throws {
        for sound in ["wake_up", "go_sleep"] {
            #expect(ReachyMiniAssets.soundURL(named: sound) != nil, "missing \(sound).wav")
        }
        #expect(FileManager.default.fileExists(atPath: ReachyMiniAssets.mjcfSceneURL.path))
        let urdf = ReachyMiniAssets.descriptionsURL.appending(path: "reachy_mini/urdf/robot.urdf")
        #expect(FileManager.default.fileExists(atPath: urdf.path))
    }
}
