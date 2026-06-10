#!/usr/bin/env python3
"""Generate motion golden vectors (interpolation curves, goto, recorded move).

Runs the upstream code from reachy_mini @ 03fc795 (utils/interpolation.py,
motion/goto.py, motion/recorded_move.py) via the /tmp/rm_proto_stub package
(see gen_protocol_fixtures.py for the stub layout; motion/ modules added).

Usage (from the repo root):
    PYTHONPATH=/tmp/rm_proto_stub .venv/bin/python Fixtures/generators/gen_motion_fixtures.py
"""

import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as R

from reachy_mini.motion.goto import GotoMove
from reachy_mini.motion.recorded_move import RecordedMove
from reachy_mini.utils.interpolation import (
    InterpolationTechnique,
    distance_between_poses,
    linear_pose_interpolation,
    minimum_jerk,
    time_trajectory,
)

REPO = Path(__file__).resolve().parents[2]
OUT_PATH = REPO / "Tests/ReachyMiniMotionTests/Resources/motion_goldens.json"


def make_pose(x, y, z, roll, pitch, yaw):
    pose = np.eye(4)
    pose[:3, :3] = R.from_euler("xyz", [roll, pitch, yaw]).as_matrix()
    pose[:3, 3] = [x, y, z]
    return pose


POSE_A = make_pose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
POSE_B = make_pose(0.012, -0.008, 0.005, 0.3, -0.2, 0.9)

out = {"source": "reachy_mini@03fc795 utils/interpolation.py + motion/"}

# --- time_trajectory curves ---
ts = [i / 100 for i in range(101)]
out["time_trajectory"] = {
    method.value: [time_trajectory(t, method) for t in ts]
    for method in InterpolationTechnique
}

# --- minimum_jerk, incl. nonzero boundary conditions ---
mj_cases = []
specs = [
    dict(start=[0.0, 1.0, -2.0], goal=[1.0, -1.0, 3.0], duration=2.0),
    dict(
        start=[0.5], goal=[-0.5], duration=0.8,
        starting_velocity=[0.3], starting_acceleration=[-0.1],
        final_velocity=[-0.2], final_acceleration=[0.05],
    ),
]
for spec in specs:
    f = minimum_jerk(
        np.array(spec["start"]),
        np.array(spec["goal"]),
        spec["duration"],
        np.array(spec["starting_velocity"]) if "starting_velocity" in spec else None,
        np.array(spec["starting_acceleration"]) if "starting_acceleration" in spec else None,
        np.array(spec["final_velocity"]) if "final_velocity" in spec else None,
        np.array(spec["final_acceleration"]) if "final_acceleration" in spec else None,
    )
    sample_ts = [spec["duration"] * i / 20 for i in range(21)] + [spec["duration"] * 1.5]
    mj_cases.append({
        "spec": spec,
        "ts": sample_ts,
        "values": [list(np.atleast_1d(f(t))) for t in sample_ts],
    })
out["minimum_jerk"] = mj_cases

# --- linear_pose_interpolation incl. extrapolation ---
lp_ts = [-0.25, 0.0, 0.1, 0.33, 0.5, 0.77, 1.0, 1.3]
out["linear_pose_interpolation"] = {
    "start": POSE_A.flatten().tolist(),
    "target": POSE_B.flatten().tolist(),
    "ts": lp_ts,
    "poses": [linear_pose_interpolation(POSE_A, POSE_B, t).flatten().tolist() for t in lp_ts],
}

# --- distance_between_poses ---
d = distance_between_poses(POSE_A, POSE_B)
out["distance_between_poses"] = {"translation": d[0], "angle": d[1], "magic": d[2]}

# --- GotoMove evaluated over its duration, all methods ---
goto_cases = []
for method in InterpolationTechnique:
    move = GotoMove(
        start_head_pose=POSE_A,
        target_head_pose=POSE_B,
        start_antennas=np.array([-0.1745, 0.1745]),
        target_antennas=np.array([0.5, -0.5]),
        start_body_yaw=0.0,
        target_body_yaw=0.6,
        duration=1.2,
        method=method,
    )
    sample_ts = [1.2 * i / 10 for i in range(11)]
    frames = []
    for t in sample_ts:
        head, antennas, body_yaw = move.evaluate(t)
        frames.append({
            "t": t,
            "head": head.flatten().tolist(),
            "antennas": list(antennas),
            "body_yaw": float(body_yaw),
        })
    goto_cases.append({"method": method.value, "frames": frames})
out["goto"] = goto_cases

# --- RecordedMove: synthetic move, evaluate at irregular times ---
times = [0.0, 0.1, 0.2, 0.35, 0.5, 0.65, 0.8]  # deliberately non-uniform
frames = []
for i, t in enumerate(times):
    pose = make_pose(
        0.01 * math.sin(t * 3), 0.005 * math.cos(t * 2), 0.002 * t,
        0.2 * math.sin(t), -0.1 * t, 0.5 * math.sin(t * 1.5),
    )
    frames.append({
        "head": pose.tolist(),
        "antennas": [0.1 * i, -0.1 * i],
        "body_yaw": 0.05 * i,
    })
move_dict = {"description": "synthetic test move", "time": times, "set_target_data": frames}
rm = RecordedMove(move_dict)
eval_ts = [0.0, 0.05, 0.1, 0.17, 0.3, 0.42, 0.55, 0.72, 0.799]
evals = []
for t in eval_ts:
    head, antennas, body_yaw = rm.evaluate(t)
    evals.append({
        "t": t,
        "head": head.flatten().tolist(),
        "antennas": list(antennas),
        "body_yaw": float(body_yaw),
    })
out["recorded_move"] = {
    "move": move_dict,
    "dt": rm.dt,
    "duration": rm.duration,
    "evals": evals,
}

OUT_PATH.parent.mkdir(parents=True, exist_ok=True)
with open(OUT_PATH, "w") as f:
    json.dump(out, f)
print(f"wrote motion goldens to {OUT_PATH}")
