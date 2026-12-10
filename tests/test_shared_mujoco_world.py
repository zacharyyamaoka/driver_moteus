"""Two moteus firmware twins drive two joints of ONE MuJoCo world (robot_models PEP 0008: one arm = one world).

``tests/data/two_joint_arm.xml``: a shoulder and an elbow hinge in series, in a horizontal plane (gravity does no work
on them), so only the links' inertia couples them. The shoulder's twin is commanded to 0.5 rad; the elbow's twin is
never commanded, so its board stays STOPPED and puts out zero torque. Through the shared world the elbow still swings.

The tick contract (``robot_models.mujoco_world``): in one tick every joint handed out calls ``step`` once; the world
steps when the last one has. Each twin integrates every whole physics step up to the shared clock's present, so the
driver loop advances the clock ONE physics step per tick and asks each twin once (``cycle`` or ``query``). A clock jump
of two steps makes a twin stage twice in one tick, which the world refuses (``TickError``): the twins must run in
lockstep, never one ahead of the other.

Oracle, not this package's code: MuJoCo's dynamics (a stopped joint moving can only come from the other joint's torque
through the shared inertia), and the control case (the same stopped elbow on its own ``RigidJointModel`` never moves).
"""

from __future__ import annotations

import asyncio
import math
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("mujoco")

from robot_models.interfaces import SERVO  # noqa: E402
from robot_models.interfaces.conformance import Case, check_reset  # noqa: E402
from robot_models.joint_model import RigidJointModel  # noqa: E402
from robot_models.mujoco_world import MujocoWorld, TickError  # noqa: E402

from robot_msgs.control import ServoCommand, ServoSettings  # noqa: E402

from driver_moteus import FirmwareTwin, MoteusCommand, MoteusConfig, MoteusPidConfig, VirtualClock  # noqa: E402
from driver_moteus.part import MoteusServoPart  # noqa: E402

ARM = Path(__file__).parent / "data" / "two_joint_arm.xml"
PID = MoteusPidConfig(kp=200.0, ki=0.0, kd=4.0, ilimit=0.0)
# WHY 30: 30 control ticks of the board's 30 kHz loop = 1 ms, the world's timestep (one physics step per world tick).
TICKS_PER_STEP = 30
SHOULDER_TARGET_RAD = 0.5
STOPPED = 0


def arm_twins(world: MujocoWorld, clock: VirtualClock, elbow_model=None) -> tuple[FirmwareTwin, FirmwareTwin]:
    shoulder = FirmwareTwin(MoteusConfig(pid=PID), 1, clock=clock, model=world.joint("shoulder"),
                            ticks_per_step=TICKS_PER_STEP)
    elbow = FirmwareTwin(MoteusConfig(pid=PID), 2, clock=clock,
                         model=elbow_model if elbow_model is not None else world.joint("elbow"),
                         ticks_per_step=TICKS_PER_STEP)
    return shoulder, elbow


def drive_shoulder(shoulder: FirmwareTwin, elbow: FirmwareTwin, clock: VirtualClock, ticks: int) -> list[tuple]:
    """One physics step per tick: the shoulder gets its command, the elbow is only read (its board stays STOPPED)."""

    async def run():
        rows = []
        for _ in range(ticks):
            clock.advance(shoulder.physics_dt_s)
            shoulder_reply = await shoulder.cycle(MoteusCommand.position(SHOULDER_TARGET_RAD))
            elbow_reply = await elbow.query()
            rows.append((shoulder_reply, elbow_reply))
        return rows

    return asyncio.run(run())


def test_driving_the_shoulder_swings_the_stopped_elbow_through_the_shared_world():
    world = MujocoWorld.from_path(ARM)
    clock = VirtualClock()
    shoulder, elbow = arm_twins(world, clock)
    assert shoulder.physics_dt_s == pytest.approx(world.timestep_s, rel=1e-9)
    ticks = 300

    rows = drive_shoulder(shoulder, elbow, clock, ticks)

    # The world stepped exactly once per tick: both twins staged, the last one closed the tick.
    assert world.time_s == pytest.approx(ticks * world.timestep_s, rel=1e-9)
    # The elbow's board never acted: STOPPED, zero torque, every tick.
    assert all(elbow_reply.mode == STOPPED and elbow_reply.torque_nm == 0.0 for _, elbow_reply in rows)
    # The shoulder's board did act, and the shoulder moved toward its target.
    assert max(shoulder_reply.position_rad for shoulder_reply, _ in rows) > 0.4
    # Yet the elbow swung, and backwards: the forearm lags the upper arm the shoulder accelerates forward.
    elbow_final = elbow.model.position_rad
    assert elbow_final < -0.5, elbow_final


def test_the_same_stopped_elbow_on_its_own_rigid_joint_never_moves():
    """Control: the elbow off the shared world, so no coupling. Same boards, same commands; the elbow sits still. (The
    world now has one registered joint, the shoulder, so the shoulder's stage alone closes each tick.)"""

    world = MujocoWorld.from_path(ARM)
    clock = VirtualClock()
    shoulder, elbow = arm_twins(world, clock, elbow_model=RigidJointModel(inertia_kg_m2=0.01))

    rows = drive_shoulder(shoulder, elbow, clock, 300)

    assert max(shoulder_reply.position_rad for shoulder_reply, _ in rows) > 0.4
    assert all(elbow_reply.position_rad == 0.0 for _, elbow_reply in rows)


def test_a_twin_running_ahead_of_the_world_tick_is_refused():
    world = MujocoWorld.from_path(ARM)
    clock = VirtualClock()
    shoulder, _elbow = arm_twins(world, clock)

    clock.advance(2 * shoulder.physics_dt_s)  # two physics steps in one go: the shoulder would stage twice
    with pytest.raises(TickError):
        asyncio.run(shoulder.query())


# ------------------------------------------------------------------------------------------------ through MoteusServoPart
#
# The same arm, now driven the way a caller drives it: two MoteusServoParts (robot_models' Servo outside), one per joint
# of the shared world. Each part runs its twin one period_s per command() on its own virtual clock, so a tick is one
# command to each part (the elbow's is a stop: its board stays STOPPED) with period_s = one physics step.


def arm_parts(world: MujocoWorld) -> tuple[MoteusServoPart, MoteusServoPart]:
    return tuple(MoteusServoPart(name, MoteusConfig(pid=PID), can_id=can_id, period_s=world.timestep_s,
                                 model=world.joint(name), ticks_per_step=TICKS_PER_STEP)
                 for can_id, name in ((1, "shoulder"), (2, "elbow")))


def drive_shoulder_part(shoulder: MoteusServoPart, elbow: MoteusServoPart, ticks: int) -> None:
    for _ in range(ticks):
        shoulder.command(ServoCommand(name=("shoulder",), position=np.array([SHOULDER_TARGET_RAD])))
        elbow.command(ServoCommand(name=("elbow",), position=np.array([0.0]), mode=("stop",)))


def test_two_parts_on_one_world_drive_the_shoulder_and_swing_the_stopped_elbow():
    world = MujocoWorld.from_path(ARM)
    shoulder, elbow = arm_parts(world)

    drive_shoulder_part(shoulder, elbow, 300)

    # One command to each part per tick steps the world once (the parts' twins run in lockstep on it). 299, not 300:
    # a command latches at the present and the step under it is integrated on the part's next call (here, the reads).
    assert world.time_s == pytest.approx(299 * world.timestep_s, rel=1e-9)
    shoulder_state, elbow_state = shoulder.read(), elbow.read()
    assert shoulder_state.position[0] > 0.4
    assert elbow_state.effort[0] == 0.0
    # The parts read the ONE world: their joints are its joints, not copies of it.
    assert shoulder.twin.model.world is world and elbow.twin.model.world is world
    assert elbow_state.position[0] == world.joint("elbow").position_rad < -0.5


def test_resetting_one_part_puts_back_only_its_own_joint_of_the_shared_world():
    world = MujocoWorld.from_path(ARM)
    shoulder, elbow = arm_parts(world)
    drive_shoulder_part(shoulder, elbow, 300)
    elbow_before = world.joint("elbow").position_rad

    assert shoulder.run("reset").ok

    # Reset brought the shoulder back to where it started (0 rad, at rest), in the shared world itself ...
    assert shoulder.twin.model.world is world
    assert world.joint("shoulder").position_rad == 0.0 and world.joint("shoulder").velocity_rad_s == 0.0
    assert shoulder.read().position[0] == 0.0
    # ... and left the elbow, which is the elbow part's to keep, where it was.
    assert world.joint("elbow").position_rad == elbow_before < -0.5
    # The arm runs on after the reset, in lockstep (no TickError): one command to each part steps the world once. 49,
    # not 50: the reset part starts on a fresh clock, so, as at power-up, its first command latches and integrates
    # nothing; the world steps when it stages on its second.
    time_before = world.time_s
    drive_shoulder_part(shoulder, elbow, 50)
    assert world.time_s == pytest.approx(time_before + 49 * world.timestep_s, rel=1e-9)
    assert shoulder.read().position[0] > 0.0


def test_resetting_a_part_on_its_own_rigid_joint_puts_the_joint_back_without_copying_it():
    model = RigidJointModel(inertia_kg_m2=0.01, damping_nm_s_rad=0.05)
    part = MoteusServoPart("hinge", MoteusConfig(pid=PID), model=model)
    for _ in range(50):
        part.command(ServoCommand(name=("hinge",), position=np.array([SHOULDER_TARGET_RAD])))
    assert part.read().position[0] > 0.1

    assert part.run("reset").ok

    assert part.read().position[0] == 0.0 and part.read().velocity[0] == 0.0
    # ... and the rebuilt twin holds the very model object handed in, put back in place, never a copy of it. (While it
    # runs, the twin's pure core forks a rigid joint per physics step, copy.copy, so before the reset `part.twin.model`
    # is a fork; a MuJoCo joint's fork is a handle on the same world.)
    assert part.twin.model is model
    assert model.position_rad == 0.0 and model.velocity_rad_s == 0.0


def test_a_part_on_a_shared_world_joint_passes_robot_models_conformance_reset_check():
    """robot_models' own reset check (settings back to the part's initial ones, operational after a read) on a part
    whose joint is one of two in a shared world."""

    def make() -> MoteusServoPart:
        shoulder, _elbow = arm_parts(MujocoWorld.from_path(ARM))
        return shoulder

    check_reset(Case("moteus twin on a shared MuJoCo world", SERVO, make,
                     change=ServoSettings(max_velocity=250.0 * 2.0 * math.pi)))
