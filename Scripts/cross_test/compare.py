#!/usr/bin/env python3
"""Compare cross-implementation session results.

All four {python,swift client} x {python,swift daemon} cells ran the same
deterministic session against MuJoCo daemons stepping the same MJCF on the
same libmujoco 3.3.0. Behavior must agree within physical tolerances.

Usage: compare.py <artifacts-dir>  (expects {py,sw}-client_{py,sw}-daemon.json)
"""

import json
import math
import sys
from pathlib import Path

POSE_ATOL = 5e-3   # m / rotation entries: physics + sampling-phase differences
JOINT_ATOL = 0.02  # rad


def load(path: Path) -> dict:
    with open(path) as f:
        return json.load(f)


def max_diff(a: list[float], b: list[float]) -> float:
    return max(abs(x - y) for x, y in zip(a, b))


def main() -> None:
    artifacts = Path(sys.argv[1])
    cells = {}
    for client in ("py", "sw"):
        for daemon in ("py", "sw"):
            path = artifacts / f"{client}-client_{daemon}-daemon.json"
            if not path.exists():
                print(f"MISSING: {path}")
                sys.exit(1)
            cells[(client, daemon)] = load(path)

    reference = cells[("py", "py")]
    failures = []
    for key, result in cells.items():
        if key == ("py", "py"):
            continue
        for field, atol in [
            ("pose_a", POSE_ATOL),
            ("pose_b", POSE_ATOL),
            ("pose_final", POSE_ATOL),
            ("final_joints", JOINT_ATOL),
            ("final_antennas", JOINT_ATOL),
        ]:
            diff = max_diff(reference[field], result[field])
            status = "ok" if diff <= atol else "FAIL"
            print(f"{key[0]}-client/{key[1]}-daemon  {field:15s} max diff {diff:.6f}  [{status}]")
            if diff > atol:
                failures.append((key, field, diff))

    # Sanity: every session reached running state.
    for key, result in cells.items():
        assert result["daemon_state"] == "running", (key, result["daemon_state"])

    if failures:
        print(f"\n{len(failures)} FAILURES")
        sys.exit(1)
    print("\nCROSS-IMPLEMENTATION MATRIX: ALL CELLS AGREE")


if __name__ == "__main__":
    main()
