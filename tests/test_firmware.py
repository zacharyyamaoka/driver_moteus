"""The board's port of the firmware agrees with the lifted ``model.step_moteus_controller`` wherever no limit acts.

``model.py`` mirrors the no-trajectory-limits branch of moteus e158ce7 and is already proven in bam_ws (tests/lifted).
``firmware.py`` ports the whole of ``UpdateCommand`` + ``PID::Apply``; on the shared branch both must give the same
torque from the same inputs, so the port cannot drift from the reference without this failing.
"""

from __future__ import annotations

import math
import random

import pytest

from driver_moteus import MoteusBoard, MoteusCommand, MoteusFeedback, MoteusPidConfig
from driver_moteus.model import MoteusDigitalTwin

PID = MoteusPidConfig(kp=12.0, ki=3.0, kd=0.6, ilimit=0.4, iratelimit=5.0, velocity_threshold_rev_s=0.02,
                      velocity_zero_capture_threshold_rev_s=0.05)


def board_with(pid: MoteusPidConfig) -> MoteusBoard:
    board = MoteusBoard()
    for name, key in (("kp", "servo.pid_position.kp"), ("ki", "servo.pid_position.ki"),
                      ("kd", "servo.pid_position.kd"), ("ilimit", "servo.pid_position.ilimit"),
                      ("iratelimit", "servo.pid_position.iratelimit"),
                      ("velocity_threshold_rev_s", "servo.velocity_threshold"),
                      ("velocity_zero_capture_threshold_rev_s", "servo.velocity_zero_capture_threshold")):
        board.conf_set(key, getattr(pid, name))
    board.conf_set("servo.max_current_A", 1e6)  # no current limit in the comparison (clamped to the sensable max)
    board.conf_set("servo.default_timeout_s", math.nan)
    return board


@pytest.mark.parametrize("seed", range(5))
def test_the_port_matches_the_lifted_model_on_the_no_limits_branch(seed):
    rng = random.Random(seed)
    board = board_with(PID)
    # WHY the board's own (float32) gains in the reference: the board stores C floats.
    pid = MoteusPidConfig(**{k: float(v) for k, v in zip(
        ("kp", "ki", "kd", "iratelimit", "ilimit", "velocity_threshold_rev_s", "velocity_zero_capture_threshold_rev_s"),
        (board.conf_get(k) for k in ("servo.pid_position.kp", "servo.pid_position.ki", "servo.pid_position.kd",
                                     "servo.pid_position.iratelimit", "servo.pid_position.ilimit",
                                     "servo.velocity_threshold", "servo.velocity_zero_capture_threshold")))})
    reference = MoteusDigitalTwin(pid)
    dt = board.config.period_s
    compared = 0
    for step in range(600):
        if step % 50 == 0:
            command = MoteusCommand.combined(
                position_rad=rng.choice([None, rng.uniform(-1, 1)]), velocity_rad_s=rng.uniform(-2, 2),
                feedforward_torque_nm=rng.uniform(-0.2, 0.2), kp_scale=rng.uniform(0, 1.5),
                kd_scale=rng.uniform(0, 1.5), ilimit_scale=rng.uniform(0, 1))
            board.command(command)
            reference.set_command(command)
        position, velocity = rng.uniform(-1, 1), rng.uniform(-3, 3)
        tick = board.tick(position, velocity)
        expected = reference.step(MoteusFeedback(position_rad=position, velocity_rad_s=velocity), dt)
        assert tick.mode == 10
        assert board.status.unlimited_torque_nm == pytest.approx(expected.unlimited_torque_nm, rel=1e-9, abs=1e-12)
        assert tick.torque_nm == pytest.approx(expected.requested_torque_nm, rel=1e-9, abs=1e-12)
        assert tick.control_position_rad == pytest.approx(expected.control_position_rad, rel=1e-12, abs=1e-12)
        compared += 1
    assert compared == 600
