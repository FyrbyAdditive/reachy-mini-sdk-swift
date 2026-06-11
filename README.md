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
# one-time setup (Python reference env for golden generation + cross-tests, MuJoCo staging)
uv venv .venv -p 3.12
uv pip install -p .venv/bin/python -e /path/to/reachy_mini 'mujoco==3.3.0'
Scripts/setup_mujoco.sh

swift build
swift test                            # unit suites (no hardware, no simulator needed)
REACHY_SIM_TESTS=1 swift test         # + MuJoCo simulator gauntlet
Scripts/cross_test/run_matrix.sh      # 4-cell cross-validation vs the Python implementation
```

## Running

```sh
swift run reachy-mini-daemon --mockup          # lightweight sim (no physics)
swift run reachy-mini-daemon --sim             # MuJoCo physics sim (headless)
swift run reachy-mini-daemon -p auto           # REAL ROBOT — only after BRINGUP.md
swift run reachy-mini-tools scan               # read-only motor bus survey
swift run reachy-mini-tools estop              # emergency torque-off
```

## Status

- Done and cross-validated against the Python implementation: kinematics
  (IK exact to 1e-9 over a 4003-case grid), Dynamixel Protocol 2.0 (byte-exact
  vs rustypot's vectors), WS protocol (Pydantic-fixture parity), motion,
  daemon + SDK (each interoperates with the Python counterpart), MuJoCo
  backend (same libmujoco 3.3.0; behavior matrix agrees within ~1 mm),
  motor controller with the startup safety gates, hardware backend with the
  anti-snap and watchdog invariants, sound/volume/camera/wobbler (DSP
  bit-identical), gst-signaling server.
- Pending: WebRTC peer connection + central relay (needs browser interop
  testing), HF dataset auto-download, app manager/dashboard.
- Hardware bring-up: follow `BRINGUP.md` step by step (requires a person at
  the robot; software e-stop is `reachy-mini-tools estop`).
