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
from pathlib import Path

import pytest

pytest.importorskip("mujoco")

from robot_models.joint_model import RigidJointModel  # noqa: E402
from robot_models.mujoco_world import MujocoWorld, TickError  # noqa: E402

from driver_moteus import FirmwareTwin, MoteusCommand, MoteusConfig, MoteusPidConfig, VirtualClock  # noqa: E402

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
