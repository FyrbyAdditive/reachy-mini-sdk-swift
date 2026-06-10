#!/usr/bin/env python3
"""Generate kinematics golden vectors for the Swift port parity tests.

Runs the *upstream compiled* reachy_mini_rust_kinematics wheel (the exact
binary the Python daemon uses) over a deterministic pose grid, replicating the
AnalyticalKinematics wrapper logic from
reachy_mini/kinematics/analytical_kinematics.py @ 03fc795 (z offset, safe-IK
clamps, iterated stateful FK with upright recompute loop).

Usage (from the repo root):
    .venv/bin/python Fixtures/generators/gen_kinematics.py

Writes Tests/ReachyMiniKinematicsTests/Resources/kinematics_goldens.jsonl
"""

import json
import math
import random
from pathlib import Path

import numpy as np
from reachy_mini_rust_kinematics import ReachyMiniRustKinematics
from scipy.spatial.transform import Rotation as R

REPO = Path(__file__).resolve().parents[2]
DATA_PATH = REPO / "Sources/ReachyMiniAssets/Resources/kinematics_data.json"
OUT_PATH = REPO / "Tests/ReachyMiniKinematicsTests/Resources/kinematics_goldens.jsonl"

UPSTREAM = "reachy_mini@03fc795 rmkin@c76e0d6 (PyPI wheel reachy-mini-rust-kinematics)"
SEED = 20260611
FK_ITERATIONS = 10

SLEEP_HEAD_POSE = np.array(
    [
        [0.911, 0.004, 0.413, -0.021],
        [-0.004, 1.0, -0.001, 0.001],
        [-0.413, -0.001, 0.911, -0.044],
        [0.0, 0.0, 0.0, 1.0],
    ]
)

data = json.load(open(DATA_PATH, "rb"))
HEAD_Z = data["head_z_offset"]


def fresh_kin() -> ReachyMiniRustKinematics:
    kin = ReachyMiniRustKinematics(data["motor_arm_length"], data["rod_length"])
    for motor in data["motors"]:
        kin.add_branch(
            motor["branch_position"],
            np.linalg.inv(motor["T_motor_world"]).tolist(),
            1 if motor["solution"] else -1,
        )
    seed = SLEEP_HEAD_POSE.copy()
    seed[2, 3] += HEAD_Z
    kin.reset_forward_kinematics(seed.tolist())
    return kin


def wrapper_ik(kin, pose: np.ndarray, body_yaw: float, auto: bool) -> list[float]:
    p = pose.copy()
    p[2, 3] += HEAD_Z
    if auto:
        return list(
            kin.inverse_kinematics_safe(
                p.tolist(),
                body_yaw=body_yaw,
                max_relative_yaw=np.deg2rad(65),
                max_body_yaw=np.deg2rad(160),
            )
        )
    return [body_yaw] + list(kin.inverse_kinematics(p.tolist(), body_yaw))


def wrapper_fk(kin, joints: list[float], no_iterations: int) -> np.ndarray:
    body_yaw = joints[0]
    angles = list(joints[1:])
    t = None
    ok = False
    while not ok:
        for _ in range(no_iterations):
            t = np.array(kin.forward_kinematics(angles, body_yaw))
        euler = R.from_matrix(t[:3, :3]).as_euler("xyz", degrees=True)
        if not (euler[0] > 90 or euler[0] < -90 or euler[1] > 90 or euler[1] < -90):
            ok = True
        else:
            body_yaw += 0.001
            angles = list(np.array(angles) + 0.001)
            tmp = np.eye(4)
            tmp[2, 3] += HEAD_Z
            kin.reset_forward_kinematics(tmp.tolist())
    t[2, 3] -= HEAD_Z
    return t


def make_pose(x, y, z, roll, pitch, yaw) -> np.ndarray:
    pose = np.eye(4)
    pose[:3, :3] = R.from_euler("xyz", [roll, pitch, yaw]).as_matrix()
    pose[:3, 3] = [x, y, z]
    return pose


def clean(values):
    return [None if (isinstance(v, float) and math.isnan(v)) else float(v) for v in values]


def main():
    rng = random.Random(SEED)
    xs = [-0.015, -0.0075, 0.0, 0.0075, 0.015]
    ys = xs
    zs = [-0.015, -0.005, 0.0, 0.005, 0.01]
    rolls = [math.radians(d) for d in (-30, -15, 0, 15, 30)]
    pitches = rolls
    yaws = [math.radians(d) for d in (-120, -60, 0, 60, 120)]
    body_yaws = [0.0, -0.5, 0.5, -1.5, 1.5]
    autos = [True, False]

    cases = []
    # Systematic anchors: vary one dimension at a time from neutral.
    for x in xs:
        cases.append((x, 0, 0, 0, 0, 0, 0.0, True))
    for z in zs:
        cases.append((0, 0, z, 0, 0, 0, 0.0, True))
    for r_ in rolls:
        cases.append((0, 0, 0, r_, 0, 0, 0.0, True))
    for yw in yaws:
        for by in body_yaws:
            for auto in autos:
                cases.append((0, 0, 0, 0, 0, yw, by, auto))
    # Random combos.
    while len(cases) < 4000:
        cases.append(
            (
                rng.choice(xs),
                rng.choice(ys),
                rng.choice(zs),
                rng.choice(rolls),
                rng.choice(pitches),
                rng.choice(yaws),
                rng.choice(body_yaws),
                rng.choice(autos),
            )
        )
    # Deliberately unreachable poses (NaN parity).
    for z in (0.05, 0.1, 0.3):
        cases.append((0, 0, z, 0, 0, 0, 0.0, False))

    n_unreachable = 0
    with open(OUT_PATH, "w") as f:
        header = {
            "source": UPSTREAM,
            "seed": SEED,
            "fk_iterations": FK_ITERATIONS,
            "count": len(cases),
            "note": "IK grid: fresh kinematics instance per case. FK: tracking trajectory "
            "with one persistent instance (matches the daemon's 50 Hz usage; cold-start FK on "
            "far targets is basin-dependent and not comparable across implementations).",
        }
        f.write(json.dumps(header) + "\n")

        # --- IK grid (stateless, strict parity incl. NaN/unreachable) ---
        for x, y, z, roll, pitch, yaw, body_yaw, auto in cases:
            pose = make_pose(x, y, z, roll, pitch, yaw)
            kin = fresh_kin()
            joints = wrapper_ik(kin, pose, body_yaw, auto)
            if any(math.isnan(j) for j in joints):
                n_unreachable += 1
            record = {
                "kind": "ik",
                "pose": [round(v, 17) for v in pose.flatten().tolist()],
                "body_yaw": body_yaw,
                "auto": auto,
                "joints": clean(joints),
            }
            f.write(json.dumps(record) + "\n")

        # --- FK tracking trajectory (stateful, warm-started like the daemon) ---
        kin = fresh_kin()
        steps = 500
        for i in range(steps):
            t = i / (steps - 1)
            pose = make_pose(
                0.010 * math.sin(2 * math.pi * t),
                0.010 * math.sin(2 * math.pi * t * 0.7 + 1.0),
                0.005 * math.sin(2 * math.pi * t * 1.3 + 2.0),
                math.radians(15) * math.sin(2 * math.pi * t * 0.9),
                math.radians(15) * math.sin(2 * math.pi * t * 1.1 + 0.5),
                math.radians(60) * math.sin(2 * math.pi * t * 0.5 + 1.7),
            )
            body_yaw = 0.3 * math.sin(2 * math.pi * t * 0.8)
            joints = wrapper_ik(kin, pose, body_yaw, True)
            assert not any(math.isnan(j) for j in joints), f"trajectory step {i} unreachable"
            fk = wrapper_fk(kin, joints, 3)
            record = {
                "kind": "fk_track",
                "pose": [round(v, 17) for v in pose.flatten().tolist()],
                "body_yaw": body_yaw,
                "joints": clean(joints),
                "fk": fk.flatten().tolist(),
            }
            f.write(json.dumps(record) + "\n")

    print(f"wrote {len(cases)} IK cases ({n_unreachable} unreachable) + {steps} FK tracking steps to {OUT_PATH}")


if __name__ == "__main__":
    main()
