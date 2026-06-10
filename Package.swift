// swift-tools-version: 6.0
import PackageDescription

let package = Package(
    name: "reachy-mini-sdk-swift",
    platforms: [
        .macOS(.v14)
    ],
    products: [
        .library(name: "RMMath", targets: ["RMMath"]),
        .library(name: "ReachyMiniAssets", targets: ["ReachyMiniAssets"]),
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
        .testTarget(
            name: "DynamixelProtocolTests",
            dependencies: ["DynamixelProtocol"]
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
    ]
)
