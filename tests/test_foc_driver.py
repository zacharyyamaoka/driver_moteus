"""MoteusServoPart's firmware twin is a FOC driver: robot_drivers' shared ruler, the same model objects as
GenericFOCDriver's (robot_drivers docs/peps/0004).

Zach, 2026-12-11: "the driver moteus one needs to be updated to use the same model slot". The loop between the two
contracts stays the moteus board's own (the twin acceptance tests pin it); this ruler checks only the contracts.

    cd ~/driver_moteus && uv run --project . --group dev pytest -q tests/test_foc_driver.py
"""

from __future__ import annotations

import pytest

pytest.importorskip("robot_drivers.foc_rulers")

from robot_drivers.foc import FocDriver  # noqa: E402
from robot_drivers.foc_rulers import FocDriverRulers  # noqa: E402
from robot_msgs.control import ServoSettings  # noqa: E402

from driver_moteus.part import MoteusServoPart  # noqa: E402


class TestMoteusServoPartIsAFocDriver(FocDriverRulers):
    # WHY a float32-exact change: the board stores C floats (part.py "Float32"), so only such values read back exactly
    change = ServoSettings(watchdog_timeout=0.5)

    def make_driver(self, model):
        return MoteusServoPart("hinge", model=model)


def test_the_real_backend_answers_the_outside_but_has_no_model_slot():
    """Its inside is the metal (PEP 0004): a Servo, never a FocDriver. Built without its __init__, so nothing opens."""
    from driver_moteus.part import RealMoteusServoPart

    real = object.__new__(RealMoteusServoPart)
    assert not hasattr(real, "model") and not hasattr(real, "inner")
    assert not isinstance(real, FocDriver)
    assert isinstance(MoteusServoPart("hinge"), FocDriver)
