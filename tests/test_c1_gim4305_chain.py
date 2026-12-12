"""examples/plot_04_c1_gim4305.py, headless: one c1 station from datasheets only.

The config's limits must come from the two datasheets (current = min(c1 peak, GIM4305 max), voltage = the range both
accept, ratio = 1 / the GIM's gear), the twin must run the c1's own board image, and the robot_drivers component over
it must track a 30 degree step on every named rung. The real backend is built against a transport that refuses every
use: no serial port, no CAN. Skipped where robotparts' user parts are not on disk.
"""

from __future__ import annotations

import importlib.util
import math
import pathlib

import pytest

EXAMPLE = pathlib.Path(__file__).resolve().parents[1] / "examples" / "plot_04_c1_gim4305.py"


@pytest.fixture(scope="module")
def example():
    spec = importlib.util.spec_from_file_location("plot_04_c1_gim4305", EXAMPLE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    if not (module.ROBOTPARTS / "user" / "parts" / "actuators" / "servo" / "steadywin-gim4305-10").is_dir():
        pytest.skip("robotparts user parts not on this machine")
    return module


@pytest.fixture(scope="module")
def chain(example):
    return example.run()


def test_the_config_limits_come_from_the_datasheets(chain):
    servo, drive, wired, config, _ = chain
    assert config.max_current_a == min(drive.max_phase_current, servo.max_phase_current) == 5.6
    assert config.max_voltage_v == min(drive.voltage_max, servo.voltage_max) == 36.0
    assert wired.voltage_min == max(drive.voltage_min, servo.voltage_min) == 12.0
    assert config.rotor_to_output_ratio == pytest.approx(1.0 / servo.gear_ratio)
    assert config.pid is None  # gains are a tuning result: the c1 image's own


def test_the_output_inertia_is_derived_not_stated(chain):
    servo, _, wired, _, _ = chain
    assert servo.output_inertia is None
    assert wired.output_inertia == pytest.approx(servo.rotor_inertia * servo.gear_ratio ** 2)


def test_the_twin_runs_the_c1_image_with_those_limits(example, chain):
    _, _, wired, config, _ = chain
    part = example.servo_part(config, example.joint_model(wired, "M1.datasheet"))
    try:
        conf = part.twin.board.conf
        assert conf["servo.max_current_A"] == pytest.approx(5.6)
        assert conf["servo.max_voltage"] == pytest.approx(36.0)
        assert conf["motor_position.rotor_to_output_ratio"] == pytest.approx(0.1)
    finally:
        part.close()


@pytest.mark.parametrize("rung", ["M0.ideal", "M1.datasheet", "M2.coulomb_viscous"])
def test_the_component_tracks_the_step(chain, rung):
    rows = chain[4][rung]
    final = math.degrees(rows[-1][1])
    assert abs(final - 30.0) < 0.5, f"{rung}: final {final:.2f} deg"
    assert max(math.degrees(q) for _, q in rows) < 40.0  # overshoot bounded


def test_real_is_one_word_and_opens_nothing(example, chain):
    from driver_moteus.part import RealMoteusServoPart

    part = example.servo_part(chain[3], None, backend="real")
    try:
        assert isinstance(part, RealMoteusServoPart) and part.read_only
    finally:
        part.close()
