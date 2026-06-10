#!/usr/bin/env python3
"""Generate wire-format fixtures for every WS protocol message type.

Serializes one (or more) instances of each Pydantic model from
reachy_mini io/protocol.py @ 03fc795 with model_dump_json() — the exact bytes
the Python SDK/daemon put on the wire. The Swift tests decode each fixture,
re-encode it, and require structural equality (so null-vs-omitted, defaults,
and field naming are all pinned).

Setup: protocol.py is imported via a stub package (only needs pydantic +
numpy/scipy for the InterpolationTechnique import):
    mkdir -p /tmp/rm_proto_stub/reachy_mini/{utils,io}
    touch /tmp/rm_proto_stub/reachy_mini/{,utils/,io/}__init__.py
    cp $REACHY/src/reachy_mini/utils/interpolation.py /tmp/rm_proto_stub/reachy_mini/utils/
    cp $REACHY/src/reachy_mini/io/protocol.py /tmp/rm_proto_stub/reachy_mini/io/

Usage (from the repo root):
    PYTHONPATH=/tmp/rm_proto_stub .venv/bin/python Fixtures/generators/gen_protocol_fixtures.py
"""

import datetime
import json
import uuid
from pathlib import Path

from reachy_mini.io import protocol as p

REPO = Path(__file__).resolve().parents[2]
OUT_PATH = REPO / "Tests/ReachyMiniProtocolTests/Resources/protocol_fixtures.jsonl"

POSE16 = [1.0, 0.0, 0.0, 0.01, 0.0, 1.0, 0.0, -0.02, 0.0, 0.0, 1.0, 0.005, 0.0, 0.0, 0.0, 1.0]
UUID1 = uuid.UUID("12345678-1234-5678-1234-567812345678")
TS = datetime.datetime(2026, 6, 11, 1, 2, 3, 456789)

client_messages = [
    p.SetTargetCmd(head=POSE16),
    p.SetHeadJointsCmd(joints=[0.1, -0.2, 0.3, -0.4, 0.5, -0.6, 0.7]),
    p.SetBodyYawCmd(body_yaw=-0.75),
    p.SetAntennasCmd(antennas=[-0.1745, 0.1745]),
    p.SetFullTargetCmd(),
    p.SetFullTargetCmd(head=POSE16, antennas=[0.0, 0.1], body_yaw=0.2),
    p.GotoTargetCmd(),
    p.GotoTargetCmd(head=POSE16, antennas=[0.3, -0.3], duration=1.25, body_yaw=-0.5),
    p.WakeUpCmd(),
    p.GotoSleepCmd(),
    p.PlaySoundCmd(file="wake_up.wav"),
    p.SetMotorModeCmd(mode="gravity_compensation"),
    p.SetTorqueCmd(on=True),
    p.SetTorqueCmd(on=False, ids=["right_antenna", "left_antenna"]),
    p.GetMotorModeCmd(),
    p.SetGravityCompensationCmd(enabled=True),
    p.SetAutomaticBodyYawCmd(enabled=False),
    p.GetStateCmd(),
    p.GetVersionCmd(),
    p.GetHardwareIdCmd(),
    p.StartRecordingCmd(),
    p.StopRecordingCmd(),
    p.AppendRecordCmd(record={"time": 1.5, "set_target_data": {"head": POSE16, "body_yaw": 0.1}}),
    p.SetSpeechOffsetsCmd(offsets=[0.001, 0.0, -0.002, 0.01, 0.0, 0.02]),
    p.SetWobblingCmd(enabled=True),
    p.SetVolumeCmd(volume=70),
    p.GetVolumeCmd(),
    p.SetMicrophoneVolumeCmd(volume=30),
    p.GetMicrophoneVolumeCmd(),
    p.SubscribeLogsCmd(),
    p.UnsubscribeLogsCmd(),
    p.RestartDaemonCmd(),
    p.UploadMoveStartCmd(upload_id="abc-123", total_chunks=3),
    p.UploadMoveStartCmd(
        upload_id="abc-124", total_chunks=10, description="dance", estimated_duration_s=12.5,
        encoding="gzip+base64",
    ),
    p.UploadMoveChunkCmd(upload_id="abc-123", chunk_index=0, chunk='{"time": [0.0'),
    p.UploadMoveFinishCmd(upload_id="abc-123"),
    p.UploadAudioStartCmd(upload_id="abc-123", total_chunks=2),
    p.UploadAudioChunkCmd(upload_id="abc-123", chunk_index=1, chunk="UklGRg=="),
    p.UploadAudioFinishCmd(upload_id="abc-123"),
    p.PlayUploadedMoveCmd(upload_id="abc-123"),
    p.PlayUploadedMoveCmd(
        upload_id="abc-124", play_frequency=50.0, initial_goto_duration=0.5, audio_lead_ms=80.0
    ),
    p.CancelMoveCmd(upload_id="abc-123"),
    p.PlayUploadedAudioCmd(upload_id="abc-123"),
    p.CancelAudioCmd(upload_id="abc-123"),
    p.ClearIncomingAudioCmd(),
    p.ApplyAudioConfigCmd(
        config=[p.AudioParamPair(name="GAIN", values=[1.0, 2.5])], verify=False
    ),
    p.ReadAudioParameterCmd(name="DOA_VALUE"),
    p.TaskRequest(
        uuid=UUID1,
        req=p.GotoTaskRequest(
            head=POSE16, antennas=[0.1, -0.2], duration=0.5,
            method=p.InterpolationTechnique.MIN_JERK, body_yaw=None,
        ),
        timestamp=TS,
    ),
    p.TaskRequest(uuid=UUID1, req=p.PlayMoveTaskRequest(move_name="hello"), timestamp=TS),
]

server_messages = [
    p.JointPositionsMsg(
        head_joint_positions=[0.0, 0.55, -0.69, 0.63, -0.63, 0.69, -0.55],
        antennas_joint_positions=[-0.17, 0.17],
    ),
    p.HeadPoseMsg(head_pose=[POSE16[0:4], POSE16[4:8], POSE16[8:12], POSE16[12:16]]),
    p.ImuDataMsg(
        accelerometer=[0.0, 0.1, 9.81], gyroscope=[0.01, -0.02, 0.0],
        quaternion=[1.0, 0.0, 0.0, 0.0], temperature=36.5,
    ),
    p.RecordedDataMsg(data=[{"time": 0.0, "joints": [0.0] * 7}, {"time": 0.01, "joints": [0.001] * 7}]),
    p.DaemonStatus(
        robot_name="reachy_mini", state=p.DaemonState.RUNNING, wireless_version=False,
        desktop_app_daemon=False, simulation_enabled=True, mockup_sim_enabled=False,
        backend_status=p.MujocoBackendStatus(motor_control_mode=p.MotorControlMode.Enabled),
    ),
    p.DaemonStatus(
        robot_name="reachy_mini", state=p.DaemonState.RUNNING, wireless_version=False,
        desktop_app_daemon=True, simulation_enabled=None, mockup_sim_enabled=None,
        camera_specs_name="lite",
        backend_status=p.RobotBackendStatus(
            ready=True, motor_control_mode=p.MotorControlMode.Enabled, last_alive=1749600000.5,
            control_loop_stats={"mean_frequency": 50.02, "errors": 0},
        ),
        version="1.2.3", hardware_id="a1b2c3d4e5f60718",
    ),
    p.TaskProgress(uuid=UUID1, timestamp=TS),
    p.TaskProgress(uuid=UUID1, finished=True, error="cancelled", timestamp=TS),
    p.LogLineMsg(timestamp="2026-06-11T01:02:03+0200", line="daemon: started"),
    p.LogStreamErrorMsg(error="journalctl unavailable"),
]


def main():
    OUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    with open(OUT_PATH, "w") as f:
        f.write(json.dumps({"source": "reachy_mini@03fc795 io/protocol.py", "pydantic": True}) + "\n")
        for msg in client_messages:
            f.write(json.dumps({"direction": "client", "json": msg.model_dump_json()}) + "\n")
        for msg in server_messages:
            f.write(json.dumps({"direction": "server", "json": msg.model_dump_json()}) + "\n")
    print(f"wrote {len(client_messages)} client + {len(server_messages)} server fixtures to {OUT_PATH}")


if __name__ == "__main__":
    main()
