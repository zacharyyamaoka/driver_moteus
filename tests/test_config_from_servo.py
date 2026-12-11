"""MoteusConfig.from_servo: the board's limits come from a composed servo, never typed twice."""
import math
import os
import pathlib
import sys
from types import SimpleNamespace

import pytest

from driver_moteus.config import MoteusConfig
from driver_moteus.types import MoteusPidConfig


def test_limits_come_from_the_servo_and_the_rest_is_passed():
    servo = SimpleNamespace(max_phase_current=40.0, voltage_max=44.0, gear_ratio=10.0)
    pid = MoteusPidConfig(kp=4.0, ki=0.0, kd=0.2, ilimit=0.0)
    config = MoteusConfig.from_servo(servo, fdcanusb="272813EF", pid=pid)
    assert (config.max_current_a, config.max_voltage_v, config.rotor_to_output_ratio) == (40.0, 44.0, 0.1)
    assert config.fdcanusb == "272813EF" and config.pid == pid
    assert config.conf_items()["servo.max_current_A"] == 40.0


def test_an_unstated_value_stays_none():
    config = MoteusConfig.from_servo(SimpleNamespace(gear_ratio=None, max_phase_current=None, voltage_max=None))
    assert (config.max_current_a, config.max_voltage_v, config.rotor_to_output_ratio) == (None, None, None)
    assert "servo.max_current_A" not in config.conf_items()


def test_a_limit_passed_twice_refuses():
    with pytest.raises(TypeError, match="max_current_a"):
        MoteusConfig.from_servo(SimpleNamespace(max_phase_current=40.0), max_current_a=5.0)


def test_the_pendulum_servo_from_its_datasheets():
    """The real chain: robotparts datasheets -> robot_models compose_servo -> this config (skipped without them)."""
    robotparts = pathlib.Path(os.environ.get("ROBOTPARTS", "/home/bam/bam_ws/src/core/robotparts"))
    models = pathlib.Path(os.environ.get("ROBOT_MODELS_SRC", "/home/bam/robot_models/src"))
    if not (robotparts / "user").is_dir() or not models.is_dir():
        pytest.skip("robotparts user parts or robot_models not on this machine")
    sys.path[:0] = [str(robotparts / "python"), str(robotparts), str(models)]
    import user
    from robot_models.actuators.servo import BldcMotor, Gearbox
    from robot_models.actuators.servo.compose import compose_servo
    from robot_models.actuators.servo.foc_controller.foc_controller import FocController

    # each part carries its own parameter_mapping (the r4.11's peak_phase_current is the standard max_phase_current)
    motor, gearbox, drive = (user.get(i) for i in ("jmc-60asm200-5-1024c", "stepperonline-ad60-g10-d14",
                                                   "mjbots-moteus-r4-11"))
    servo = compose_servo(BldcMotor.from_part(motor), Gearbox.from_part(gearbox), FocController.from_part(drive))
    config = MoteusConfig.from_servo(servo, fdcanusb="272813EF")
    assert config.rotor_to_output_ratio == pytest.approx(0.1)
    assert config.max_current_a == servo.max_phase_current and math.isfinite(config.max_current_a)
    assert config.max_voltage_v == servo.voltage_max
    # and straight from the parts, the model never in between: the same limits
    direct = MoteusConfig.from_part(drive, motor, gearbox, fdcanusb="272813EF")
    assert direct.max_current_a == config.max_current_a and direct.max_voltage_v == config.max_voltage_v
    assert direct.rotor_to_output_ratio == pytest.approx(config.rotor_to_output_ratio)
