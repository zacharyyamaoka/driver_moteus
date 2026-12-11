"""A ServoState without a voltage or temperature reading converts to feedback with None there (the register was not
queried), never NaN, which MoteusFeedback refuses. Found by the D1 codec lane (2026-12-10)."""

import math

from driver_moteus import messages
from robot_msgs.control import ServoState


def test_no_voltage_or_temperature_reads_as_none():
    feedback = messages.from_servo_state(ServoState(name=["j"], position=[0.1]))
    assert feedback.voltage_v is None
    assert feedback.temperature_c is None
    assert math.isclose(feedback.position_rad, 0.1)


def test_present_readings_still_carry_through():
    feedback = messages.from_servo_state(ServoState(name=["j"], position=[0.1], voltage=[23.5], temperature=[21.0]))
    assert feedback.voltage_v == 23.5
    assert feedback.temperature_c == 21.0
