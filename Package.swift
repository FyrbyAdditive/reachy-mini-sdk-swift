// swift-tools-version: 6.0
import Foundation
import PackageDescription

// MuJoCo targets are enabled when Scripts/setup_mujoco.sh has staged the
// library (gives the Swift sim the exact libmujoco 3.3.0 the Python daemon
// uses). Without it, the base package still builds and tests green.
let mujocoDir = "\(Context.packageDirectory)/.mujoco"
let hasMuJoCo = FileManager.default.fileExists(atPath: "\(mujocoDir)/libmujoco.3.3.0.dylib")

let package = Package(
    name: "reachy-mini-sdk-swift",
    platforms: [
        .macOS(.v14)
    ],
    products: [
        .library(name: "RMMath", targets: ["RMMath"]),
        .library(name: "ReachyMiniAssets", targets: ["ReachyMiniAssets"]),
        .library(name: "ReachyMiniDaemon", targets: ["ReachyMiniDaemon"]),
        .executable(name: "reachy-mini-daemon", targets: ["reachy-mini-daemon"]),
    ],
    dependencies: [
        .package(url: "https://github.com/hummingbird-project/hummingbird.git", from: "2.5.0"),
        .package(url: "https://github.com/hummingbird-project/hummingbird-websocket.git", from: "2.2.0"),
        .package(url: "https://github.com/apple/swift-argument-parser.git", from: "1.5.0"),
    ],
    targets: [
        // MARK: - Pure math (SE(3), quaternions, least squares)
        .target(name: "RMMath"),
        .testTarget(
            name: "RMMathTests",
            dependencies: ["RMMath"]
        ),

        // MARK: - Dynamixel Protocol 2.0 wire codec + XL330 (port of rustypot)
        .target(name: "DynamixelProtocol"),
        .target(
            name: "DynamixelTestSupport",
            dependencies: ["DynamixelProtocol"]
        ),
        .testTarget(
            name: "DynamixelProtocolTests",
            dependencies: ["DynamixelProtocol", "DynamixelTestSupport"]
        ),

        // MARK: - Serial transport + 50 Hz control loop (port of rmmc)
        .target(
            name: "MotorController",
            dependencies: ["DynamixelProtocol"]
        ),
        .testTarget(
            name: "MotorControllerTests",
            dependencies: ["MotorController", "DynamixelTestSupport"]
        ),
        // MARK: - Real-hardware backend (port of backend/robot/backend.py)
        .target(
            name: "RobotBackend",
            dependencies: ["MotorController", "DynamixelProtocol", "RMMath", "ReachyMiniDaemon", "ReachyMiniProtocol"]
        ),
        .testTarget(
            name: "RobotBackendTests",
            dependencies: ["RobotBackend", "DynamixelTestSupport"]
        ),

        .executableTarget(
            name: "reachy-mini-tools",
            dependencies: [
                "DynamixelProtocol",
                "MotorController",
                .product(name: "ArgumentParser", package: "swift-argument-parser"),
            ]
        ),

        // MARK: - Analytical Stewart-platform kinematics (port of rmkin)
        .target(
            name: "ReachyMiniKinematics",
            dependencies: ["RMMath"]
        ),
        .testTarget(
            name: "ReachyMiniKinematicsTests",
            dependencies: ["ReachyMiniKinematics", "ReachyMiniAssets"],
            resources: [
                .copy("Resources/motors.json"),
                .copy("Resources/kinematics_goldens.jsonl"),
            ]
        ),

        // MARK: - WS protocol messages (port of io/protocol.py)
        .target(name: "ReachyMiniProtocol"),
        .testTarget(
            name: "ReachyMiniProtocolTests",
            dependencies: ["ReachyMiniProtocol"],
            resources: [
                .copy("Resources/protocol_fixtures.jsonl")
            ]
        ),

        // MARK: - Motion primitives (port of motion/ + utils/interpolation.py)
        .target(
            name: "ReachyMiniMotion",
            dependencies: ["RMMath", "ReachyMiniProtocol"]
        ),
        .testTarget(
            name: "ReachyMiniMotionTests",
            dependencies: ["ReachyMiniMotion"],
            resources: [
                .copy("Resources/motion_goldens.json")
            ]
        ),

        // MARK: - Daemon core (port of daemon/ + io/ws_server.py)
        .target(
            name: "ReachyMiniDaemon",
            dependencies: [
                "RMMath",
                "ReachyMiniAssets",
                "ReachyMiniKinematics",
                "ReachyMiniMotion",
                "ReachyMiniProtocol",
                .product(name: "Hummingbird", package: "hummingbird"),
                .product(name: "HummingbirdWebSocket", package: "hummingbird-websocket"),
            ]
        ),
        .testTarget(
            name: "ReachyMiniDaemonTests",
            dependencies: ["ReachyMiniDaemon"]
        ),
        .executableTarget(
            name: "reachy-mini-daemon",
            dependencies: [
                "ReachyMiniDaemon",
                "ReachyMiniMedia",
                "RobotBackend",
                "MotorController",
                .product(name: "ArgumentParser", package: "swift-argument-parser"),
            ] + (hasMuJoCo ? ["MuJoCoBackend"] : []),
            swiftSettings: hasMuJoCo ? [.define("HAS_MUJOCO")] : []
        ),

        // MARK: - Media: sound, volume, camera, wobbler DSP, signaling
        .target(
            name: "ReachyMiniMedia",
            dependencies: [
                "ReachyMiniAssets",
                "ReachyMiniDaemon",
                "ReachyMiniProtocol",
                .product(name: "Hummingbird", package: "hummingbird"),
                .product(name: "HummingbirdWebSocket", package: "hummingbird-websocket"),
            ]
        ),
        .testTarget(
            name: "ReachyMiniMediaTests",
            dependencies: ["ReachyMiniMedia", "ReachyMiniProtocol"],
            resources: [
                .copy("Resources/media_goldens.json")
            ]
        ),

        .executableTarget(
            name: "cross-test-client",
            dependencies: [
                "ReachyMiniKit", "RMMath", "ReachyMiniProtocol",
                .product(name: "ArgumentParser", package: "swift-argument-parser"),
            ]
        ),

        // MARK: - SDK client (port of reachy_mini.py + io/ws_client.py)
        .target(
            name: "ReachyMiniKit",
            dependencies: ["RMMath", "ReachyMiniProtocol"]
        ),
        .testTarget(
            name: "ReachyMiniKitTests",
            dependencies: ["ReachyMiniKit", "ReachyMiniDaemon", "ReachyMiniMotion"]
        ),

        // MARK: - Vendored upstream assets (see VENDORED.md)
        .target(
            name: "ReachyMiniAssets",
            resources: [
                .copy("Resources/kinematics_data.json"),
                .copy("Resources/config"),
                .copy("Resources/sounds"),
                .copy("Resources/descriptions"),
            ]
        ),
        .testTarget(
            name: "ReachyMiniAssetsTests",
            dependencies: ["ReachyMiniAssets"]
        ),
    ] + mujocoTargets
)

var mujocoTargets: [Target] {
    guard hasMuJoCo else { return [] }
    return [
        .systemLibrary(name: "CMuJoCo", path: "Sources/CMuJoCo"),
        .target(
            name: "MuJoCoBackend",
            dependencies: ["CMuJoCo", "RMMath", "ReachyMiniAssets", "ReachyMiniDaemon", "ReachyMiniProtocol"],
            swiftSettings: [
                .unsafeFlags(["-Xcc", "-I\(mujocoDir)/include"])
            ],
            linkerSettings: [
                .unsafeFlags(["-L\(mujocoDir)", "-Xlinker", "-rpath", "-Xlinker", mujocoDir])
            ]
        ),
        .testTarget(
            name: "SimGauntletTests",
            dependencies: [
                "MuJoCoBackend", "ReachyMiniKit", "ReachyMiniKinematics",
                "ReachyMiniMotion", "ReachyMiniAssets",
            ],
            resources: [
                .copy("Resources/amazed1.json"),
                .copy("Resources/attentive1.json"),
            ],
            swiftSettings: [
                .unsafeFlags(["-Xcc", "-I\(mujocoDir)/include"])
            ],
            linkerSettings: [
                .unsafeFlags(["-L\(mujocoDir)", "-Xlinker", "-rpath", "-Xlinker", mujocoDir])
            ]
        ),
    ]
}
