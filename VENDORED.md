# Vendored upstream material

This package is a faithful Swift port of the Pollen Robotics Reachy Mini stack.
Ported source code and vendored assets are pinned to the following upstream
commits. When regenerating golden fixtures or re-vendoring assets, use exactly
these revisions (or update this file and the fixtures together).

| Upstream repo | Commit | Date | Role |
|---|---|---|---|
| https://github.com/pollen-robotics/reachy_mini | `03fc795` | 2026-06-10 | Python SDK + daemon (architecture, WS protocol, motion, media, assets) |
| https://github.com/pollen-robotics/reachy-mini-motor-controller | `f6d19d5` | 2026-02-25 | 50 Hz control loop, XL330 bus controller (`ReachyMiniPyControlLoop`) |
| https://github.com/pollen-robotics/reachy_mini_rust_kinematics | `c76e0d6` | 2026-04-07 | Analytical Stewart-platform IK / Newton FK |
| https://github.com/pollen-robotics/rustypot | `953e9be` | 2026-06-09 | Dynamixel Protocol 2.0 wire codec, XL330 register map |

## Vendored files (copied verbatim, no reformatting)

Copied 2026-06-11 from `reachy_mini@03fc795`, path prefix `src/reachy_mini/`:

| Destination | Source |
|---|---|
| `Sources/ReachyMiniAssets/Resources/kinematics_data.json` | `assets/kinematics_data.json` |
| `Sources/ReachyMiniAssets/Resources/config/hardware_config.yaml` | `assets/config/hardware_config.yaml` |
| `Sources/ReachyMiniAssets/Resources/sounds/*.wav` | `assets/*.wav` |
| `Sources/ReachyMiniAssets/Resources/descriptions/reachy_mini/mjcf/` | `descriptions/reachy_mini/mjcf/` (minus `*.bak`) |
| `Sources/ReachyMiniAssets/Resources/descriptions/reachy_mini/urdf/` | `descriptions/reachy_mini/urdf/` (minus `*.bak`) |
| `Fixtures/rmkin/motors.json` | `reachy_mini_rust_kinematics@c76e0d6` `motors.json` |

Deliberately NOT vendored:
- `assets/models/*.onnx` — NN kinematics engine is descoped (analytical engine only).
- `assets/firmware/` — only needed by a future motor-reflash tool; vendor with the
  same procedure if/when that lands.

## Golden fixtures

`Fixtures/*.jsonl` are generated artifacts. Each generator lives in
`Fixtures/generators/` and must be run against the pinned upstream revisions
above (see the header line inside each fixture file for the recorded source
SHA and generation parameters).
