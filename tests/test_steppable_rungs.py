"""The firmware twin drives any servo ladder rung's joint (robot_models PEP 0008: steppable rungs).

The same board (CAN 11's PID, kp 200 N.m/rev, kd 4, no integrator) commanded to 0.5 rad on two models:

- robot_models' ``RigidJointModel`` (viscous damping only): the position loop settles on 0.500 rad;
- the ``IntegratedServo`` M2.coulomb_viscous rung's ``.joint_model()`` with 0.3 N.m of Coulomb friction: the joint
  sticks short of the target, inside the band where the board's P term cannot beat friction.

Oracle, not this package's code: with ki = 0 and the joint at rest, the board's torque is kp x error (fw/pid.h), so a
joint that sticks must stop with |error| <= coulomb / kp (kp in N.m/rad). And the rung with zero Coulomb friction is
the rigid joint (robot_models' own claim, tests/test_servo_joint_models.py there), so the twin over it must give the
rigid joint's trajectory float for float: the model plug is the only thing that changed.
"""

from __future__ import annotations

import asyncio
import math

import pytest

pytest.importorskip("robot_models")

from robot_models import IntegratedServo  # noqa: E402
from robot_models.actuators.servo.joint_models import ServoJointModel  # noqa: E402
from robot_models.joint_model import JointModel, RigidJointModel  # noqa: E402

from driver_moteus import FirmwareTwin, MoteusCommand, MoteusConfig, MoteusPidConfig, VirtualClock  # noqa: E402

PID = MoteusPidConfig(kp=200.0, ki=0.0, kd=4.0, ilimit=0.0)
TARGET_RAD = 0.5
INERTIA_KG_M2 = 0.01
VISCOUS_NM_S_RAD = 0.05
COULOMB_NM = 0.3
PERIOD_S = 0.01


def coulomb_viscous_joint(coulomb_nm: float) -> ServoJointModel:
    rung = IntegratedServo.m2.coulomb_viscous(output_inertia=INERTIA_KG_M2, gear_ratio=1.0,
                                             coulomb_friction=coulomb_nm, viscous_friction=VISCOUS_NM_S_RAD)
    return rung.joint_model()


def run_to_target(model: JointModel, seconds: float = 1.0) -> list:
    """Command the board to TARGET_RAD every PERIOD_S; the feedback of every cycle."""

    async def run():
        clock = VirtualClock()
        twin = FirmwareTwin(MoteusConfig(pid=PID), 11, clock=clock, model=model)
        replies = []
        for _ in range(round(seconds / PERIOD_S)):
            replies.append(await twin.cycle(MoteusCommand.position(TARGET_RAD)))
            await clock.sleep(PERIOD_S)
        replies.append(await twin.query())
        return replies

    return asyncio.run(run())


def test_a_rung_joint_is_a_model_the_twin_accepts():
    joint = coulomb_viscous_joint(COULOMB_NM)
    assert isinstance(joint, JointModel)
    twin = FirmwareTwin(MoteusConfig(pid=PID), 11, clock=VirtualClock(), model=joint)
    assert type(twin.model) is ServoJointModel


def test_the_rung_with_no_coulomb_friction_drives_exactly_as_the_rigid_joint():
    rigid = run_to_target(RigidJointModel(inertia_kg_m2=INERTIA_KG_M2, damping_nm_s_rad=VISCOUS_NM_S_RAD))
    rung = run_to_target(coulomb_viscous_joint(0.0))

    def flat(replies):
        return [value for reply in replies for value in (reply.position_rad, reply.velocity_rad_s)]

    assert flat(rung) == pytest.approx(flat(rigid), abs=1e-12)


def test_coulomb_friction_makes_the_board_settle_short_of_the_target():
    rigid = run_to_target(RigidJointModel(inertia_kg_m2=INERTIA_KG_M2, damping_nm_s_rad=VISCOUS_NM_S_RAD))
    sticky = run_to_target(coulomb_viscous_joint(COULOMB_NM))

    # The rigid joint: overshoot, then settled on the target.
    assert max(reply.position_rad for reply in rigid) > TARGET_RAD + 0.01
    assert rigid[-1].position_rad == pytest.approx(TARGET_RAD, abs=1e-6)

    # The rung: stuck (velocity exactly 0, friction holds it) at a different place, inside the P band.
    stick_band_rad = COULOMB_NM / (PID.kp / (2.0 * math.pi))
    error_rad = sticky[-1].position_rad - TARGET_RAD
    assert sticky[-1].velocity_rad_s == 0.0 and sticky[-2].position_rad == sticky[-1].position_rad
    assert 1e-3 < abs(error_rad) <= stick_band_rad, (error_rad, stick_band_rad)
    assert abs(sticky[-1].position_rad - rigid[-1].position_rad) > 1e-3
