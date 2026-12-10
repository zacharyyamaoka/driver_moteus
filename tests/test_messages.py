"""robot_msgs <-> the board's types (``driver_moteus.messages``): pure, and they round-trip.

Oracle: the round trip itself (robot_msgs -> moteus -> robot_msgs gives back what went in, within float64), and the
board's own gains for the stiffness <-> kp-scale conversion.
"""

from __future__ import annotations

import math

import numpy as np
import pytest
from robot_msgs.control import ServoCommand, ServoSettings

from driver_moteus import MoteusFeedback, firmware_twin
from driver_moteus import messages
from driver_moteus.types import TAU


@pytest.fixture
def board():
    return firmware_twin.initial_state().board


def test_a_servo_command_round_trips_through_the_board_command(board):
    command = ServoCommand(name=("hinge",), position=np.array([0.4]), velocity=np.array([0.2]),
                           feedforward_effort=np.array([0.05]), stiffness=np.array([board.config.kp / TAU * 0.5]),
                           damping=np.array([board.config.kd / TAU * 2.0]), max_effort=np.array([0.7]))
    moteus = messages.to_moteus_command(command, board.config)
    assert (moteus.kp_scale, moteus.kd_scale) == pytest.approx((0.5, 2.0), rel=1e-12)
    back = messages.from_moteus_command("hinge", moteus, board.config)
    for field in ("position", "velocity", "feedforward_effort", "stiffness", "damping", "max_effort"):
        assert getattr(back, field) == pytest.approx(getattr(command, field), rel=1e-12), field


def test_a_board_reply_round_trips_through_servo_state():
    feedback = MoteusFeedback(position_rad=0.3, velocity_rad_s=-0.1, torque_nm=0.02, mode=0, fault=99,
                              voltage_v=24.1, temperature_c=31.5)
    state = messages.to_servo_state("hinge", feedback, seq=7, stamp=1.25)
    assert (state.seq, state.header.stamp) == (7, 1.25)
    assert messages.from_servo_state(state) == feedback


def test_modes_outside_the_command_set_are_refused():
    brake = ServoCommand(name=("hinge",), position=np.array([0.0]), mode=("brake",))
    with pytest.raises(ValueError, match="brake"):
        messages.command_mode(brake)
    stop = ServoCommand(name=("hinge",), position=np.array([math.nan]), mode=("stop",))
    assert messages.command_mode(stop) == "stop"


def test_settings_read_and_write_through_the_board_keys(board):
    settings = messages.servo_settings(board.conf, board.config)
    assert isinstance(settings, ServoSettings)
    writes = messages.settings_writes({"max_velocity": TAU, "watchdog_timeout": 0.2}, board.conf, board.config)
    assert writes == {"servo.max_velocity": 1.0, "servo.default_timeout_s": 0.2}
    with pytest.raises(ValueError, match="senses at most"):
        messages.settings_writes({"max_effort": 1e6}, board.conf, board.config)
