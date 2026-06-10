# Reachy Mini Swift port — working notes

This is a safety-critical port of the Reachy Mini robot stack. Read
`VENDORED.md` for the pinned upstream revisions; the upstream clones live in
`/tmp/reachy_mini`, `/tmp/rmmc`, `/tmp/rmkin`, `/tmp/rustypot` during
development.

Rules:
- Port faithfully. When upstream behavior looks odd, replicate it and leave a
  comment citing the upstream file/line; do not "improve" safety-relevant code.
- Numeric parity over elegance: golden-vector tests pin IK/FK to atol 1e-9 vs
  upstream; packet encoding is byte-exact vs rustypot's test vectors.
- Safety invariants that must never regress (tests enforce them):
  pin-targets-to-present-pose before torque enable; 1 s communication
  watchdog; voltage rampup gate (raw >= 45) before the control loop starts;
  `inverseKinematicsSafe` yaw clamps (relative 65 deg, body 160 deg);
  retry only on timeout/interrupted.
- Every commit builds and passes `swift test`. Conventional commits with
  module scope, citing the upstream file ported (e.g. "ports rmkin
  src/lib.rs inverse_kinematics @ c76e0d6").
- `kinematics_data.json` matrices are row-major; simd is column-major —
  transpose on load.
- Never command individual Stewart joints directly on hardware; always go
  through safe IK. Hardware tests are gated behind REACHY_HW_TESTS=1 and are
  run only via the bring-up runbook in order.
