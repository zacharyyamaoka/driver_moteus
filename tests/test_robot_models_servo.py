"""robot_models' Servo conformance suite, run unchanged on ``MoteusServoPart`` (the twin behind the Servo outside).

The suite is robot_models' own (``robot_models.interfaces.conformance``); this file only names the case. The two
fields the case sets, and why the suite could not derive them (docs/explanation/robot-models.md):

- ``change``: the suite's default is half the first positive setting (max_effort 1.4639... N.m); the board stores it
  as a C float, which reads back ~1e-8 off, over the contract's 1e-9. A float32-exact board value reads back exactly:
  ``servo.max_velocity`` 250 rev/s, i.e. 250 x 2 pi rad/s.
- ``refused``: every ServoSettings field is supported, and the board refuses no value; this outside refuses a
  ``max_effort`` the board's current sense cannot reach (the board would clamp it silently).
"""

from __future__ import annotations

import math

import pytest

pytest.importorskip("robot_models")

from robot_models.interfaces import SERVO  # noqa: E402
from robot_models.interfaces.conformance import Case, NotApplicable, checks  # noqa: E402
from robot_msgs.control import ServoSettings  # noqa: E402

from driver_moteus import MoteusConfig, MoteusPidConfig, RigidJointModel  # noqa: E402
from driver_moteus.part import MoteusServoPart  # noqa: E402

PID = MoteusPidConfig(kp=200.0, ki=0.0, kd=4.0, ilimit=0.0)

CASE = Case(
    "moteus twin (r4.11 CAN 11 image)",
    SERVO,
    make=lambda: MoteusServoPart("hinge", MoteusConfig(pid=PID),
                                 model=RigidJointModel(inertia_kg_m2=0.01, damping_nm_s_rad=0.05)),
    change=ServoSettings(max_velocity=250.0 * 2.0 * math.pi),
    refused=ServoSettings(max_effort=1e6),
)


@pytest.mark.parametrize("check", checks(SERVO), ids=lambda check: check.name)
def test_robot_models_servo_conformance(check):
    try:
        check.fn(CASE)
    except NotApplicable as why:
        pytest.skip(f"n/a: {why}")
