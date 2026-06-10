# Reachy Mini SDK — Swift

A full Swift port of the [Pollen Robotics Reachy Mini](https://github.com/pollen-robotics/reachy_mini)
robot stack for macOS 14+: client SDK, daemon (50 Hz control loop, analytical
Stewart-platform kinematics, Dynamixel Protocol 2.0 serial driver), MuJoCo
simulation backend, and media subsystem.

The architecture and the JSON-over-WebSocket wire protocol are kept identical
to upstream, so the unmodified Python SDK can drive the Swift daemon and the
Swift SDK can drive the Python daemon — that interchangeability is the primary
correctness oracle for the port.

**Safety note:** this stack commands real servo hardware. The port follows a
layered verification plan (golden-vector parity tests against the upstream
Rust/Python implementations, mock-serial behavioral tests, a MuJoCo simulator
gauntlet, and cross-implementation tests) before any hardware step. Hardware
bring-up is a scripted runbook executed last. See `VENDORED.md` for the pinned
upstream revisions everything is validated against.

## Layout

- `Sources/RMMath` — SE(3)/quaternion math, least-squares (Accelerate)
- `Sources/DynamixelProtocol` — Dynamixel Protocol 2.0 codec + XL330 register map
- `Sources/ReachyMiniKinematics` — analytical Stewart IK / Newton FK (port of `reachy_mini_rust_kinematics`)
- `Sources/ReachyMiniProtocol` — WebSocket message types (port of `io/protocol.py`)
- `Sources/ReachyMiniMotion` — interpolation, gotos, recorded moves
- `Sources/MotorController` — serial transport + 50 Hz control loop (port of `reachy-mini-motor-controller`)
- `Sources/ReachyMiniDaemon` — daemon core + backends + WS server
- `Sources/ReachyMiniKit` — the client SDK (`ReachyMini` API)
- `Sources/ReachyMiniAssets` — vendored upstream assets (kinematics data, config, sounds, robot descriptions)

## Building

```sh
swift build
swift test                      # unit suites (no hardware, no simulator needed)
REACHY_SIM_TESTS=1 swift test   # + MuJoCo simulator gauntlet (needs `brew install mujoco`)
```
