"""examples/plot_05: both pendulum station types from datasheets, every backend name, and feedforward from the same
models. Headless, no hardware (the "real" backend is built on a transport that refuses every use)."""

from __future__ import annotations

import importlib.util
import math
import os
import pathlib
import sys

import pytest

EXAMPLE = pathlib.Path(__file__).parents[1] / "examples" / "plot_05_pendulum_end_to_end.py"
if not (pathlib.Path(os.environ.get("ROBOTPARTS", "/home/bam/bam_ws/src/core/robotparts")) / "user").is_dir():
    pytest.skip("robotparts' user parts are not on this machine (CI)", allow_module_level=True)


@pytest.fixture(scope="module")
def example():
    spec = importlib.util.spec_from_file_location("plot_05", EXAMPLE)
    module = importlib.util.module_from_spec(spec)
    sys.modules["plot_05"] = module   # WHY: @dataclass looks its module up in sys.modules
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def result(example):
    return example.run()


def test_both_stations_take_their_limits_from_the_datasheets(result):
    _, (can11, can1), *_ = result
    assert can11.config.max_current_a == pytest.approx(20.0)    # the JMC's, below the r4.11's 100 A
    assert can1.config.max_current_a == pytest.approx(5.6)      # the GIM4305's, below the c1's 20 A
    assert can11.config.rotor_to_output_ratio == can1.config.rotor_to_output_ratio == pytest.approx(0.1)


def test_every_twin_backend_tracks_or_says_what_it_needs(result):
    _, _, switching, *_ = result
    for (station, backend), outcome in switching.items():
        if isinstance(outcome, str):    # a rung the composed parts cannot fill names the missing parameters
            assert (station, backend) == ("can11_hinge", "twin:M2.coulomb_viscous") and "coulomb_friction" in outcome
        else:
            assert outcome < 3.0, (station, backend, outcome)


def test_real_backend_is_built_and_never_opened(example, result):
    _, stations, *_ = result
    for station in stations:
        part = example.driver(station, "real")
        assert type(part).__name__ == "RealMoteusServoPart"
        part.close()


def test_feedforward_from_the_same_models_reaches_the_lag_floor(example, result):
    *_, with_ff, without_ff = result
    floor = math.degrees(example.SINE_AMPLITUDE_RAD * 2 * math.pi * example.SINE_HZ * 0.01 / math.sqrt(2))
    assert example.rms_error_deg(without_ff["can1_hinge"]) > floor + 0.5
    for name in ("can1_hinge", "can11_hinge"):
        assert example.rms_error_deg(with_ff[name]) < floor + 0.1
