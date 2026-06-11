#!/usr/bin/env python3
"""Deterministic cross-implementation session, Python-SDK side.

Runs the same command sequence as the Swift client (cross-test-client) against
a daemon (Python or Swift, sim or mockup) and writes a JSON result for
compare.py. Uses the UNMODIFIED installed reachy_mini WSClient.

Usage: session.py <host> <port> <output.json>
"""

import json
import math
import sys
import time

import numpy as np
from reachy_mini.io.protocol import InterpolationTechnique, SetFullTargetCmd
from reachy_mini.io.ws_client import WSClient
from reachy_mini.io.protocol import GotoTaskRequest


def pose_with_yaw(yaw: float) -> list[float]:
    c, s = math.cos(yaw), math.sin(yaw)
    return [c, -s, 0, 0, s, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]


def main() -> None:
    host, port, out_path = sys.argv[1], int(sys.argv[2]), sys.argv[3]
    client = WSClient(host=host, port=port)
    client.wait_for_connection(timeout=10.0)

    status = client.get_status()
    result = {
        "client": "python",
        "daemon_version": status.version,
        "daemon_state": status.state.value,
    }

    # Step 0: normalize state — sessions may start from the sleep pose (fresh
    # daemon) or wherever the previous session ended; a completed goto makes
    # every cell sample from the same settled configuration.
    uid = client.send_task_request(GotoTaskRequest(
        head=np.eye(4).flatten().tolist(), antennas=[0.1, -0.1], duration=1.5,
        method=InterpolationTechnique.MIN_JERK, body_yaw=0.0))
    client.wait_for_task_completion(uid, timeout=5.0)
    time.sleep(0.5)

    # Step 1: neutral pose.
    client.send_command(SetFullTargetCmd(
        head=np.eye(4).flatten().tolist(), antennas=[0.1, -0.1], body_yaw=0.0))
    time.sleep(1.0)
    result["pose_a"] = client.get_current_head_pose().flatten().tolist()

    # Step 2: goto task.
    target = np.eye(4)
    target[0, 3], target[2, 3] = 0.01, 0.005
    uid = client.send_task_request(GotoTaskRequest(
        head=target.flatten().tolist(), antennas=[0.3, -0.3], duration=0.5,
        method=InterpolationTechnique.MIN_JERK, body_yaw=None))
    client.wait_for_task_completion(uid, timeout=5.0)
    time.sleep(0.5)
    result["pose_b"] = client.get_current_head_pose().flatten().tolist()

    # Step 3: 50 Hz yaw-sine streaming for 2 s.
    for k in range(100):
        yaw = 0.8 * math.sin(2 * math.pi * k / 100)
        client.send_command(SetFullTargetCmd(head=pose_with_yaw(yaw)))
        time.sleep(0.02)
    time.sleep(0.5)
    joints, antennas = client.get_current_joints()
    result["final_joints"] = joints
    result["final_antennas"] = antennas

    # Step 4: back to neutral.
    uid = client.send_task_request(GotoTaskRequest(
        head=np.eye(4).flatten().tolist(), antennas=[0.0, 0.0], duration=0.5,
        method=InterpolationTechnique.MIN_JERK, body_yaw=0.0))
    client.wait_for_task_completion(uid, timeout=5.0)
    time.sleep(0.5)
    result["pose_final"] = client.get_current_head_pose().flatten().tolist()

    client.disconnect()
    with open(out_path, "w") as f:
        json.dump(result, f, indent=1)
    print(f"wrote {out_path}")


if __name__ == "__main__":
    main()
