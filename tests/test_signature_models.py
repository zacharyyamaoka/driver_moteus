"""The firmware twin pushes on a model given as the ``joint_model`` signature: stepped, or free-running.

Zach, 2026-12-10 (robot_models PEP 0013): the inside of a part is "a plain function or callable, something going in and
something coming out", either stepped (we drive dt: ``model(JointCommand, dt_s=...) -> JointState``) or free-running
(its own clock: ``write`` a command, ``read`` the latest state). The twin takes either through ``model=``, beside the
float ``JointModel`` and the ``joint_model_part`` it took before.

Oracle, not this package's code: the same twin over robot_models' float ``RigidJointModel`` with the same physics. A
``SteppedRigidJoint`` steps the same rigid joint (``step_rigid_joint``), so under the same board the trajectories must
agree float for float; a free-running one runs that model on its own clock, so it lands on the same target.
"""

from __future__ import annotations

import asyncio
import copy
import math
import warnings

import pytest

pytest.importorskip("robot_models")

from robot_models.interfaces.signatures import FreeRunning, SteppedRigidJoint, conforms, joint_model  # noqa: E402
from robot_models.joint_model import RigidJointModel  # noqa: E402
from robot_msgs.control import JointCommand, JointPhysics  # noqa: E402
from robot_msgs.sensor import JointState  # noqa: E402

from driver_moteus import FirmwareTwin, MoteusCommand, MoteusConfig, MoteusPidConfig, VirtualClock  # noqa: E402
from driver_moteus import firmware_twin as core  # noqa: E402
from driver_moteus.part import MoteusServoPart  # noqa: E402

PID = MoteusPidConfig(kp=200.0, ki=0.0, kd=4.0, ilimit=0.0)
TARGET_RAD = 0.5
PERIOD_S = 0.01
PHYSICS = JointPhysics(inertia_kg_m2=0.01, damping_nm_s_rad=0.05)


def float_model() -> RigidJointModel:
    return RigidJointModel(inertia_kg_m2=0.01, damping_nm_s_rad=0.05)


def stepped_model() -> SteppedRigidJoint:
    return SteppedRigidJoint(physics=PHYSICS)


def plain_function_model():
    """A plain function: one effort command in, the joint ``dt_s`` later out (its joint lives in the closure)."""

    joint = float_model()

    def hinge(command: JointCommand, /, *, dt_s: float) -> JointState:
        joint.step(command.feedforward_effort, dt_s)
        return JointState(name=("hinge",), position=[joint.position_rad], velocity=[joint.velocity_rad_s],
                          effort=[command.feedforward_effort])

    return hinge


def drive(twin: FirmwareTwin, clock: VirtualClock, cycles: int) -> list[float]:
    """Command TARGET_RAD every PERIOD_S; the position the board read after every cycle."""

    async def run():
        positions = []
        for _ in range(cycles):
            await twin.cycle(MoteusCommand.position(TARGET_RAD))
            await clock.sleep(PERIOD_S)
            positions.append((await twin.query()).position_rad)
        return positions

    return asyncio.run(run())


def test_a_stepped_rigid_joint_conforms_to_the_joint_model_signature():
    assert conforms(SteppedRigidJoint, joint_model)


def test_a_stepped_model_lands_on_the_float_models_trajectory_float_for_float():
    clock_a, clock_b = VirtualClock(), VirtualClock()
    float_twin = FirmwareTwin(MoteusConfig(pid=PID), 11, clock=clock_a, model=float_model())
    stepped_twin = FirmwareTwin(MoteusConfig(pid=PID), 11, clock=clock_b, model=stepped_model())
    assert stepped_twin.joint.mode == "stepped"
    assert drive(stepped_twin, clock_b, 60) == drive(float_twin, clock_a, 60)


def test_a_plain_function_is_a_model():
    clock = VirtualClock()
    twin = FirmwareTwin(MoteusConfig(pid=PID), 11, clock=clock, model=plain_function_model())
    positions = drive(twin, clock, 100)
    assert positions[-1] == pytest.approx(TARGET_RAD, abs=2e-3)
    assert twin.joint.name == "hinge", "named after the function"
    state = twin.joint.read()
    assert isinstance(state, JointState) and float(state.position[0]) == positions[-1]


def test_a_stepped_model_reads_as_at_rest_at_zero_before_its_first_step():
    twin = FirmwareTwin(MoteusConfig(pid=PID), 11, clock=VirtualClock(), model=stepped_model())
    feedback = asyncio.run(twin.query())
    assert feedback.position_rad == 0.0 and feedback.velocity_rad_s == 0.0


def test_a_free_running_model_runs_on_its_own_clock_and_the_twin_only_writes_and_reads():
    clock = VirtualClock()
    twin_clock_step = 30 / 30_000.0  # the default physics step, one free-running tick per step of model time
    free = FreeRunning(stepped_model(), dt_s=twin_clock_step, clock=clock.monotonic)
    twin = FirmwareTwin(MoteusConfig(pid=PID), 11, clock=clock, model=free)
    assert twin.joint.mode == "free_running" and twin.model is free
    positions = drive(twin, clock, 100)
    assert positions[-1] == pytest.approx(TARGET_RAD, abs=5e-3)
    assert free.ticks == pytest.approx((clock.monotonic() - free.start_s) / twin_clock_step, abs=1), "it ran on its own clock"


def test_a_forked_state_steps_a_copy_of_a_stepped_model():
    state = core.initial_state(MoteusConfig(pid=PID), model=stepped_model())
    state, _ = core.receive(state, MoteusCommand.position(TARGET_RAD))
    before = state.joint.position_rad
    after = core.advance(state, 0.05)
    assert after.joint.position_rad > before + 1e-3
    assert state.joint.position_rad == before, "the state it was handed did not move"
    again = core.advance(state, 0.05)
    assert again.joint.position_rad == after.joint.position_rad, "pure: same state, same answer"


def test_the_servo_part_resets_a_stepped_model_through_its_own_reset():
    part = MoteusServoPart("elbow", MoteusConfig(pid=PID), can_id=11, model=stepped_model())
    joint = part.twin.joint
    part.twin.state = core.advance(core.receive(part.twin.state, MoteusCommand.position(TARGET_RAD))[0], 0.05)
    assert part.twin.joint.position_rad > 1e-3
    assert part.run("reset").ok
    assert part.twin.joint.position_rad == 0.0 and part.twin.joint.velocity_rad_s == 0.0
    assert part.twin.joint.mode == "stepped"
    del joint


def test_a_stepped_model_is_pushed_in_effort_mode_only():
    twin = FirmwareTwin(MoteusConfig(pid=PID), 11, clock=VirtualClock(), model=stepped_model())
    with pytest.raises(ValueError, match="effort"):
        twin.joint.command(JointCommand(joint="joint", mode="position", position=1.0))


def test_the_twin_raises_no_deprecation_from_its_models():
    with warnings.catch_warnings():
        warnings.simplefilter("error", DeprecationWarning)
        for model in (None, float_model(), stepped_model()):
            clock = VirtualClock()
            drive(FirmwareTwin(MoteusConfig(pid=PID), 11, clock=clock, model=model), clock, 3)


def test_something_that_is_no_model_is_refused_by_name():
    with pytest.raises(TypeError, match="inner model|JointModel"):
        FirmwareTwin(MoteusConfig(pid=PID), 11, clock=VirtualClock(), model=object())


def test_the_physics_settings_are_robot_msgs_joint_physics():
    twin = FirmwareTwin(MoteusConfig(pid=PID), 11, clock=VirtualClock(), model=stepped_model())
    assert twin.joint.settings() == PHYSICS
    assert math.isfinite(copy.copy(twin.joint).position_rad)


def test_a_command_above_max_effort_reaches_the_model_clamped():
    """JOINT_MODEL: ``max_effort`` caps the torque the model is pushed with, both signs."""
    from driver_moteus.joint_model import SignatureJoint

    received = []

    def recorder(command: JointCommand, /, *, dt_s: float) -> JointState:
        received.append(command)
        return JointState(name=("joint",), position=[0.0], velocity=[0.0], effort=[command.feedforward_effort])

    joint = SignatureJoint(recorder, PERIOD_S)
    joint.command(JointCommand(joint="joint", mode="effort", feedforward_effort=5.0, max_effort=2.0))
    joint.command(JointCommand(joint="joint", mode="effort", feedforward_effort=-5.0, max_effort=2.0))
    joint.command(JointCommand(joint="joint", mode="effort", feedforward_effort=1.5, max_effort=2.0))
    assert [command.feedforward_effort for command in received] == [2.0, -2.0, 1.5]


def test_resetting_a_free_running_model_puts_the_shared_model_back_at_its_start():
    """A free-running model is shared, never deep-copied on a fork, so ``run("reset")`` must reach the model itself:
    afterwards both the adapter and the model read the start state, and a zero torque leaves it there."""
    from driver_moteus.joint_model import SignatureJoint

    clock = VirtualClock()
    dt_s = 0.001
    stepped = SteppedRigidJoint(physics=PHYSICS)
    free = FreeRunning(stepped, dt_s=dt_s, clock=clock.monotonic)
    joint = SignatureJoint(free, dt_s)
    assert joint.mode == "free_running" and joint.model is free

    async def hold(torque_nm: float, seconds: float) -> None:
        joint.step(torque_nm, dt_s)
        await clock.sleep(seconds)

    asyncio.run(hold(1.0, 0.05))
    assert joint.position_rad > 1e-3 and free.read() is not None, "it moved"
    assert joint.run("reset").ok
    assert free.read() is None, "the shared model forgot its latest state"
    assert joint.position_rad == 0.0 and joint.velocity_rad_s == 0.0
    asyncio.run(hold(0.0, 0.01))
    assert joint.position_rad == 0.0 and joint.velocity_rad_s == 0.0, "the model's own joint is back at its start"


def test_resetting_a_stepped_model_forgets_the_adapters_cached_state():
    """A stepped model's latest state is cached in the adapter; a reset must drop it, or the joint reads where it was."""
    from driver_moteus.joint_model import SignatureJoint

    joint = SignatureJoint(SteppedRigidJoint(physics=PHYSICS), PERIOD_S)
    for _ in range(50):
        joint.step(1.0, PERIOD_S)
    assert joint.position_rad > 1e-4, "it moved"
    assert joint.run("reset").ok
    assert joint.position_rad == 0.0 and joint.velocity_rad_s == 0.0
    assert float(joint.read().effort[0]) == 0.0, "no effort is reported after a reset"
