"""Success ladder D1 (real half): our driver reads a real board exactly as the vendor's own tool does.

Oracle: ``moteus_tool --dump-config`` (mjbots' tool, never this package). Skipped unless ``DRIVER_MOTEUS_REAL=1``,
with ``DRIVER_MOTEUS_CAN_ID`` and ``DRIVER_MOTEUS_FDCANUSB`` naming the board and its adapter, and nothing else
holding the adapter. Read-only: ``conf get`` and the vendor's dump, no ``conf set``, no motion.

    DRIVER_MOTEUS_REAL=1 DRIVER_MOTEUS_CAN_ID=11 DRIVER_MOTEUS_FDCANUSB=272813EF uv run pytest tests/test_d1_vendor_tool.py

The twin-side half of D1 (robot_msgs <-> the board's types and back) is tests/test_messages.py.
"""

from __future__ import annotations

import asyncio
import os
import shutil
import struct
import subprocess

import pytest

REAL = os.environ.get("DRIVER_MOTEUS_REAL") == "1"
pytestmark = [pytest.mark.real, pytest.mark.skipif(not REAL, reason="needs a real board: DRIVER_MOTEUS_REAL=1")]
# The keys a servo caller depends on, plus a few arrays and the encoder: enough to catch a units or parsing slip.
KEYS = ("servo.pid_position.kp", "servo.pid_position.kd", "servo.pid_position.ki", "servo.max_current_A",
        "servo.max_velocity", "servo.default_timeout_s", "servo.timeout_mode", "servo.pwm_rate_hz",
        "servopos.position_min", "servopos.position_max", "motor_position.rotor_to_output_ratio", "motor.Kv",
        "id.id")


def _float32(text: str) -> bytes:
    return struct.pack("<f", float(text))


def test_conf_get_equals_the_vendor_tools_dump():
    from driver_moteus import MoteusConfig, Servo
    from driver_moteus.driver import adapter_path

    can_id = int(os.environ["DRIVER_MOTEUS_CAN_ID"])
    adapter = os.environ["DRIVER_MOTEUS_FDCANUSB"]
    tool = shutil.which("moteus_tool") or os.path.expanduser("~/.local/bin/moteus_tool")
    dump = subprocess.run([tool, "--target", str(can_id), "--fdcanusb", adapter_path(adapter), "--dump-config"],
                          capture_output=True, text=True, timeout=120, check=True).stdout
    vendor = dict(line.split(" ", 1) for line in dump.splitlines() if " " in line)

    # WHY after the tool exits: the two must never hold the adapter at once.
    servo = Servo(MoteusConfig(fdcanusb=adapter), can_id, backend="real")

    async def read_all():  # one event loop: the transport opened in it serves every read
        return {key: await servo.conf_get(key) for key in KEYS if key in vendor}

    try:
        ours = asyncio.run(read_all())
    finally:
        servo.close()
    assert ours, "none of the keys are on this board"
    for key, value in ours.items():
        assert struct.pack("<f", value) == _float32(vendor[key]), (key, value, vendor[key])
