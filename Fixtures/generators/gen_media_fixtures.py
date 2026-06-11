#!/usr/bin/env python3
"""Generate media golden vectors: camera math + wobbler DSP.

Runs the upstream code (media/camera_utils.py, media/camera_constants.py,
motion/speech_tapper.py @ 03fc795) from the installed reachy_mini package.

Usage: .venv/bin/python Fixtures/generators/gen_media_fixtures.py
"""

import json
import math
from pathlib import Path

import numpy as np
from reachy_mini.media.camera_constants import ReachyMiniLiteCamSpecs
from reachy_mini.media.camera_utils import scale_intrinsics, undistort_points
from reachy_mini.motion.speech_tapper import SwayRollRT

REPO = Path(__file__).resolve().parents[2]
OUT_PATH = REPO / "Tests/ReachyMiniMediaTests/Resources/media_goldens.json"

out = {"source": "reachy_mini@03fc795 media/camera_utils.py + motion/speech_tapper.py"}

# --- Lite camera constants (so the Swift copies are pinned) ---
out["lite_specs"] = {
    "K": ReachyMiniLiteCamSpecs.K.flatten().tolist(),
    "D": ReachyMiniLiteCamSpecs.D.tolist(),
    "vid": ReachyMiniLiteCamSpecs.vid,
    "pid": ReachyMiniLiteCamSpecs.pid,
    "default_resolution": list(ReachyMiniLiteCamSpecs.default_resolution.value[:3]),
}

# --- undistort_points over a pixel grid (lite K/D, 12-coefficient model) ---
K = ReachyMiniLiteCamSpecs.K
D = ReachyMiniLiteCamSpecs.D
cases = []
for u in (0.0, 500.0, 960.0, 1905.876059826701, 2500.0, 3700.0):
    for v in (0.0, 400.0, 1328.3239717935594, 2000.0, 2500.0):
        xn, yn = undistort_points(u, v, K, D)
        cases.append({"u": u, "v": v, "xn": xn, "yn": yn})
# Also a 5-coefficient model and zero distortion.
K5 = np.array([[800.0, 0, 640.0], [0, 600.0, 360.0], [0, 0, 1.0]])
D5 = np.array([-0.3, 0.1, 0.001, -0.002, 0.05])
for u, v in [(100.0, 100.0), (640.0, 360.0), (1200.0, 700.0)]:
    xn, yn = undistort_points(u, v, K5, D5)
    cases.append({"u": u, "v": v, "xn": xn, "yn": yn, "model": "k5"})
xn, yn = undistort_points(800.0, 480.0, K5, np.zeros(5))
cases.append({"u": 800.0, "v": 480.0, "xn": xn, "yn": yn, "model": "none"})
out["undistort"] = cases

# --- scale_intrinsics ---
out["scale_intrinsics"] = {
    "K": K.flatten().tolist(),
    "original_size": [3840, 2592],
    "target_size": [1920, 1080],
    "crop_scale": 1.25,
    "result": scale_intrinsics(K, (3840, 2592), (1920, 1080), 1.25).flatten().tolist(),
}

# --- SwayRollRT: deterministic PCM (sine bursts + silence), seed 7 ---
rt = SwayRollRT(rng_seed=7, sample_rate=16_000)
out["sway_phases"] = {
    "pitch": rt.phase_pitch, "yaw": rt.phase_yaw, "roll": rt.phase_roll,
    "x": rt.phase_x, "y": rt.phase_y, "z": rt.phase_z,
}
t = np.arange(16_000 * 3) / 16_000.0  # 3 s
signal = np.zeros_like(t, dtype=np.float32)
burst = (t > 0.5) & (t < 1.8)
signal[burst] = (0.3 * np.sin(2 * np.pi * 220 * t[burst])).astype(np.float32)
# Feed in uneven chunks to exercise the carry buffer.
outputs = []
idx = 0
for chunk_len in [700, 1500, 333, 4096, 2048, 16_000 * 3]:
    chunk = signal[idx:idx + chunk_len]
    idx += chunk_len
    if chunk.size == 0:
        break
    outputs.extend(rt.feed(chunk.astype(np.float32)))
out["sway_input"] = {
    "description": "0.3 * sin(2pi*220*t) for t in (0.5, 1.8), 3 s total at 16 kHz",
    "chunks": [700, 1500, 333, 4096, 2048, 48000],
}
out["sway_outputs"] = outputs

OUT_PATH.parent.mkdir(parents=True, exist_ok=True)
with open(OUT_PATH, "w") as f:
    json.dump(out, f)
print(f"wrote {len(cases)} undistort cases, {len(outputs)} sway hops to {OUT_PATH}")
