# Hardware bring-up runbook — Reachy Mini Lite over USB

Execute these steps **in order**, on the real robot, only after all software
gates are green. Every step is scripted; nothing is typed ad hoc. Abort the
runbook (and investigate) on any unexpected reading.

## Preconditions — all must be true before plugging in the robot

- [ ] `swift test` green (always-on suites).
- [ ] `REACHY_SIM_TESTS=1 swift test` green (simulator gauntlet).
- [ ] `Scripts/cross_test/run_matrix.sh` reports ALL CELLS AGREE.
- [ ] Build current binaries: `swift build` (tools + daemon in `.build/debug/`).
- [ ] **Know your physical e-stop**: the robot's power switch / supply plug.
      Unplugging USB does NOT drop torque — the servos hold position as long
      as they have power. Rehearse reaching the power switch before step 1.
- [ ] Software e-stop at hand in a second terminal, ready to run:
      `.build/debug/reachy-mini-tools estop`
      (broadcast torque-off to IDs 10–18, retried 3x, verified by readback).

Between EVERY step below: run
`.build/debug/reachy-mini-tools read-state`
and check **temperature < 50 °C on all motors and zero hardware-error flags**.
Abort if violated.

## Step 1 — Read-only bus survey (torque stays off)

```sh
.build/debug/reachy-mini-tools scan          # expect EXACTLY ids 10-18
.build/debug/reachy-mini-tools read-state    # positions/voltage/temp/torque
.build/debug/reachy-mini-tools verify-eeprom # MUST print "verification passed"
```

- `scan` must find exactly IDs 10–18 (9 motors). More/fewer → stop.
- `read-state`: voltage ≈ 5 V on every servo, torque=0 everywhere.
- **`verify-eeprom` is a hard gate**: it compares each servo's EEPROM
  min/max position limits, homing offset, shutdown mask (52) and return
  delay (0) against `hardware_config.yaml`. These EEPROM limits are the
  hardware-side safety net that clamps any out-of-range command. If this
  fails, the net is not in place — do NOT proceed; reflash the motors with
  the official Pollen tooling first.

## Step 2 — Hand-move sign verification (torque off)

Run `read-state` repeatedly (or in a watch loop) while gently moving the head
by hand:

- Tilt head left/right/up/down; rotate the body; move each antenna.
- Confirm positions change smoothly, signs/orders match expectations
  (body_yaw=id 10, stewart 11–16, right antenna 17, left 18), and no value
  jumps or sticks.

## Step 3 — Torque-hold (no motion commanded)

1. Start the daemon against the robot, no client connected:
   `.build/debug/reachy-mini-daemon -p auto --no-goto-sleep-on-stop`
   The backend infers mode (expect `disabled`) and streams state at 50 Hz.
2. From a Python or Swift client, enable torque on the **antennas only**:
   ids `["right_antenna", "left_antenna"]`. The robot must NOT move
   (the daemon pins goals to present positions before enabling torque —
   verified by `enableMotorsPinsTargetsBeforeTorque` in the test suite).
3. Watch `read-state`-equivalent positions: drift < 5 counts.
4. Enable torque on all motors (`enable_motors()` with no ids). No movement.
5. **Verify the e-stop while torque is on**: Ctrl-C the daemon (it goes to
   sleep mode only if asked; we started with --no-goto-sleep-on-stop), then
   run `estop`, then `read-state` → torque_enable must read 0 on all 9.

## Step 4 — Antenna micro-motions (cheapest part, mechanically isolated)

With the daemon running and motors enabled, from the SDK:

- `goto_target(antennas: [-0.05, 0.05], duration: 2.0)` then back.
- Then ±0.3 rad with duration 1.0.
- Compare commanded vs measured (the state stream): tracking error < 0.05 rad.

## Step 5 — Body yaw micro-motion

- `goto_target(body_yaw: 0.05, duration: 2.0)` then back; then ±0.2 rad.
- Confirm the base rotates the expected direction and magnitude.

## Step 6 — Stewart platform: pure heave via safe IK only

Never command individual stewart joints directly on hardware — always go
through head poses (safe IK).

- `goto_target(head: translation(0, 0, -0.002), duration: 3.0)` (2 mm down,
  all legs together — the smallest-risk Stewart motion), then back, then
  +2 mm.
- Watch for smooth motion, no buzzing/stalling, temperatures steady.

## Step 7 — Gradual workspace expansion

Replay sim-gauntlet-style poses at increasing amplitude, pausing for
temp/error reads between stages:

- 25% amplitude: x,y ±4 mm; z ±2.5 mm; roll/pitch ±7°; yaw ±30°; 2 s gotos.
- 50%, then 75%, then 100% (±15 mm / ±30° / ±120° with body yaw assist).
- Abort threshold: commanded-vs-measured error > 0.15 rad on any stewart
  joint (indicates obstruction or miscalibration).

## Step 8 — Full sequences

- `wake_up()` (plays the full emote).
- One recorded move (e.g. amazed1) at `play_frequency: 50`, then at 100.
- `goto_sleep()`.
- 10-minute soak: gentle continuous motion (e.g. slow yaw sine via
  set_target at 10 Hz), logging temperature every 5 s. Plateau < 60 °C,
  zero hardware-error flags.

## Step 9 — Watchdog on hardware

- Start a long goto, then kill the client process mid-motion: the daemon
  keeps running (commands stop arriving; the robot holds its last target).
- Kill -9 the daemon mid-motion: confirm the robot HOLDS position (torque
  stays on — this is upstream behavior; torque is only dropped by an
  explicit disable or estop). Run `estop` to release.
- Unplug the serial cable (robot powered) while the daemon runs: within
  ~1 s the daemon's backend must stop with "No response from the robot's
  motor for the last second" (the communication watchdog), and the daemon
  status must report the error.

## Sign-off

When all steps pass, record here: date, robot serial/hardware id, firmware
versions (`read-state` output), and any thresholds observed.
