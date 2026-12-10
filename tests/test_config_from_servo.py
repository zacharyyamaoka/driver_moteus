"""MoteusConfig.from_servo: the board's limits come from a composed servo, never typed twice."""
import math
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
    robotparts = pathlib.Path("/home/bam/bam_ws/src/core/robotparts")
    models = pathlib.Path("/home/bam/robot_models/src")
    if not (robotparts / "user").is_dir() or not models.is_dir():
        pytest.skip("robotparts user parts or robot_models not on this machine")
    sys.path[:0] = [str(robotparts / "python"), str(robotparts), str(models)]
    import user
    from robot_models.actuators.servo import BldcMotor, Gearbox
    from robot_models.actuators.servo.compose import compose_servo
    from robot_models.actuators.servo.foc_controller.foc_controller import FocController

    servo = compose_servo(BldcMotor.from_part(user.datasheet("jmc-60asm200-5-1024c")),
                          Gearbox.from_part(user.datasheet("stepperonline-ad60-g10-d14")),
                          FocController.from_part(user.datasheet("mjbots-moteus-r4-11"),
                                                  mapping={"max_phase_current": "peak_phase_current"}))
    config = MoteusConfig.from_servo(servo, fdcanusb="272813EF")
    assert config.rotor_to_output_ratio == pytest.approx(0.1)
    assert config.max_current_a == servo.max_phase_current and math.isfinite(config.max_current_a)
    assert config.max_voltage_v == servo.voltage_max
