"""The firmware twin pushes on its physics model through robot_models' INNER seam, ``JOINT_MODEL`` (robot_models PEP 0011).

Zach, 2026-12-10: "just like there is the contract between the outside world and the model there is a contract between
the driver and the physics model. That allows us to just switch in and out the model and the driver doesn't care".

    your code -> SERVO (outside) -> MoteusServoPart -> FirmwareTwin (the board's software)
                                                    -> JOINT_MODEL (inside) -> RigidJointModel | servo rung | MuJoCo joint

The twin's hot loop takes the contract's documented fast path (``joint.step(torque, joint.period_s)``, the same tick as a
``JointCommand(mode="effort")``); everything else (a recorder, a viewer, the rulers) reads the contract's messages.

Oracle, not this package's code: robot_models' own JOINT_MODEL part. The efforts the twin read back across the seam,
replayed as ``JointCommand`` messages on a FRESH part over a fresh model, must land on the twin's trajectory float for
float: the twin said nothing to its model that the contract cannot carry.
"""

from __future__ import annotations

import asyncio
import copy
import math
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("robot_models")

from robot_models import IntegratedServo  # noqa: E402
from robot_models.interfaces.joint_model import (  # noqa: E402
    JOINT_MODEL,
    JointModelBehindContract,
    JointModelPart,
    joint_model_part,
)
from robot_models.joint_model import RigidJointModel  # noqa: E402
from robot_msgs.control import JointCommand  # noqa: E402
from robot_msgs.sensor import JointState  # noqa: E402

from driver_moteus import FirmwareTwin, MoteusCommand, MoteusConfig, MoteusPidConfig, VirtualClock  # noqa: E402
from driver_moteus import firmware_twin as core  # noqa: E402
from driver_moteus.part import MoteusServoPart  # noqa: E402

PID = MoteusPidConfig(kp=200.0, ki=0.0, kd=4.0, ilimit=0.0)
TARGET_RAD = 0.5
PERIOD_S = 0.01
ARM = Path(__file__).parent / "data" / "two_joint_arm.xml"
TICKS_PER_STEP = 30  # 30 ticks of the 30 kHz loop = 1 ms, the arm world's timestep


def rigid() -> RigidJointModel:
    return RigidJointModel(inertia_kg_m2=0.01, damping_nm_s_rad=0.05)


def servo_rung():
    return IntegratedServo.m2.coulomb_viscous(output_inertia=0.01, gear_ratio=1.0, coulomb_friction=0.1,
                                             viscous_friction=0.05).joint_model()


def drive(twin: FirmwareTwin, clock: VirtualClock, cycles: int) -> list[JointState]:
    """Command TARGET_RAD every PERIOD_S; what crossed the seam after every physics step."""

    async def run():
        seen = []
        for _ in range(cycles):
            await twin.cycle(MoteusCommand.position(TARGET_RAD))
            for _ in range(round(PERIOD_S / twin.physics_dt_s)):
                await clock.sleep(twin.physics_dt_s)
                await twin.query()
                seen.append(twin.joint.read())
        return seen

    return asyncio.run(run())


def test_the_twin_pushes_on_a_joint_model_part_over_the_model_it_was_handed():
    model = rigid()
    twin = FirmwareTwin(MoteusConfig(pid=PID), 11, clock=VirtualClock(), model=model)
    assert isinstance(twin.joint, JointModelBehindContract) and isinstance(twin.joint, JointModelPart)
    assert twin.joint.model is model and twin.model is model, "the float model is still the twin's .model"
    assert twin.joint.period_s == twin.physics_dt_s, "one clock across the seam: the part ticks once per physics step"
    assert isinstance(twin.joint.read(), JOINT_MODEL.read_type)


@pytest.mark.parametrize("make_model", [rigid, servo_rung], ids=["rigid", "servo M2 rung"])
def test_what_crosses_the_seam_is_a_joint_state_on_model_time_with_the_applied_effort(make_model):
    clock = VirtualClock()
    twin = FirmwareTwin(MoteusConfig(pid=PID), 11, clock=clock, model=make_model())
    seen = drive(twin, clock, cycles=20)
    last = seen[-1]
    assert isinstance(last, JointState) and last.name == ("joint",)
    assert last.header.stamp == pytest.approx(twin.state.model_time_s), "the stamp is model time"
    assert float(last.position[0]) == twin.model.position_rad
    assert any(abs(float(state.effort[0])) > 0.1 for state in seen), "the board pushed"


@pytest.mark.parametrize("make_model", [rigid, servo_rung], ids=["rigid", "servo M2 rung"])
def test_the_efforts_read_across_the_seam_replay_as_messages_onto_the_same_trajectory(make_model):
    clock = VirtualClock()
    twin = FirmwareTwin(MoteusConfig(pid=PID), 11, clock=clock, model=make_model())
    seen = drive(twin, clock, cycles=30)

    replayed = joint_model_part(make_model(), name="joint", period_s=twin.physics_dt_s)
    for state in seen:
        replayed.command(JointCommand(joint="joint", mode="effort", feedforward_effort=float(state.effort[0])))
        assert replayed.read() == state


def test_swapping_the_model_is_one_argument_and_the_twin_code_does_not_change():
    finals = {}
    for name, model in (("rigid", rigid()), ("servo M2 rung", servo_rung())):
        clock = VirtualClock()
        twin = FirmwareTwin(MoteusConfig(pid=PID), 11, clock=clock, model=model)
        finals[name] = float(drive(twin, clock, cycles=100)[-1].position[0])
    assert finals["rigid"] == pytest.approx(TARGET_RAD, abs=2e-3)
    assert abs(finals["servo M2 rung"] - TARGET_RAD) <= 0.1 / (PID.kp / (2.0 * math.pi)) + 1e-6, \
        "the rung's Coulomb friction stops it inside coulomb / kp of the target"


def test_a_shared_mujoco_world_joint_plugs_in_the_same_way():
    pytest.importorskip("mujoco")
    from robot_models.mujoco_world import MujocoWorld

    world = MujocoWorld.from_path(ARM)
    clock = VirtualClock()
    shoulder = FirmwareTwin(MoteusConfig(pid=PID), 1, clock=clock, model=world.joint("shoulder"),
                            ticks_per_step=TICKS_PER_STEP)
    elbow = FirmwareTwin(MoteusConfig(pid=PID), 2, clock=clock, model=world.joint("elbow"),
                         ticks_per_step=TICKS_PER_STEP)
    assert shoulder.joint.name == "shoulder" and elbow.joint.name == "elbow", "a MuJoCo joint keeps its own name"

    async def run():
        for _ in range(200):
            await shoulder.cycle(MoteusCommand.position(TARGET_RAD))
            await elbow.query()
            await clock.sleep(shoulder.physics_dt_s)
        await shoulder.query()
        await elbow.query()

    asyncio.run(run())
    assert shoulder.joint.model.world is world and elbow.joint.model.world is world
    assert shoulder.joint.read().position[0] > 0.1
    assert abs(elbow.joint.read().position[0]) > 1e-3, "the stopped elbow swings through the shared world"


def test_a_part_built_by_the_caller_is_pushed_as_it_is_and_its_clock_must_be_the_twins():
    clock = VirtualClock()
    probe = FirmwareTwin(MoteusConfig(pid=PID), 11, clock=VirtualClock())
    joint = joint_model_part(rigid(), name="hinge", period_s=probe.physics_dt_s)
    twin = FirmwareTwin(MoteusConfig(pid=PID), 11, clock=clock, model=joint)
    assert twin.joint is joint and twin.joint.name == "hinge"
    # WHY changed 2026-12-11 (robot_drivers docs/peps/0004, the FOC driver's one model slot): a part's own tick sets the
    # physics step in whole board ticks, as GenericFOCDriver's loop runs once per model tick; only a tick that is no
    # whole number of board ticks is refused. An explicit ticks_per_step must still match the part's clock.
    doubled = FirmwareTwin(MoteusConfig(pid=PID), 11, clock=VirtualClock(),
                           model=joint_model_part(rigid(), period_s=probe.physics_dt_s * 2.0))
    assert doubled.physics_dt_s == pytest.approx(probe.physics_dt_s * 2.0)
    with pytest.raises(ValueError, match="control ticks"):
        FirmwareTwin(MoteusConfig(pid=PID), 11, clock=VirtualClock(),
                     model=joint_model_part(rigid(), period_s=probe.physics_dt_s * 1.1))
    with pytest.raises(ValueError, match="period"):
        FirmwareTwin(MoteusConfig(pid=PID), 11, clock=VirtualClock(), ticks_per_step=5,
                     model=joint_model_part(rigid(), period_s=probe.physics_dt_s * 2.0))


def test_the_pure_core_forks_the_joint_and_never_moves_the_state_it_was_given():
    state = core.initial_state(MoteusConfig(pid=PID), model=rigid())
    state, _ = core.receive(state, MoteusCommand.position(TARGET_RAD))
    before = state.joint.read()
    after = core.advance(state, 0.05)
    assert after.joint is not state.joint and after.joint.model is not state.joint.model
    assert state.joint.read() == before and state.model.position_rad == 0.0
    assert after.joint.read().position[0] > 0.0


def test_a_new_board_rate_retimes_the_seam_with_it():
    """``conf set servo.pwm_rate_hz`` changes the board's control period, so the physics step: the part's clock follows
    (the board's update callback is firmware; the seam's period is whatever one physics step now is)."""
    state = core.initial_state(MoteusConfig(pid=PID), model=rigid())
    state, _ = core.receive(state, MoteusCommand.position(TARGET_RAD))
    state = core.conf_set(state, "servo.pwm_rate_hz", 40000)
    state = core.advance(state, 0.01)
    assert state.joint.period_s == pytest.approx(state.physics_dt_s)
    assert state.joint.read().position[0] > 0.0


def test_resetting_the_servo_part_resets_its_joint_through_the_contract():
    model = rigid()
    part = MoteusServoPart("hinge", MoteusConfig(pid=PID), model=model)
    assert part.twin.joint.name == "hinge", "the seam's joint carries the part's name"
    joint = part.twin.joint
    from robot_msgs.control import ServoCommand

    for _ in range(30):
        part.command(ServoCommand(name=("hinge",), position=np.array([TARGET_RAD])))
    assert part.run("reset").ok
    assert part.twin.joint is joint, "the same part, put back by its own reset utility"
    assert joint.read().position[0] == 0.0 and joint.read().header.stamp >= 0.0


def test_copying_a_twin_state_is_still_the_fork_the_core_takes():
    state = core.initial_state(MoteusConfig(pid=PID), model=rigid())
    fork = copy.copy(state.joint)
    fork.step(1.0, fork.period_s)
    assert state.joint.position_rad == 0.0
