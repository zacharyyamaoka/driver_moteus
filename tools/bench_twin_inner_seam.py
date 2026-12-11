"""Time the firmware twin's physics step across the inner seam (robot_models JOINT_MODEL; docs/peps/0003, amended 2026-12-10).

    cd ~/driver_moteus && uv run python tools/bench_twin_inner_seam.py

Two loops, per model (rigid, the M2 servo rung, a MuJoCo hinge on its own world):

- ``advance 1 s``: one ``advance`` over one simulated second (the pure core's loop: board ticks + one model push per
  physics step, ONE fork of the state); microseconds per physics step.
- ``part.command``: ``MoteusServoPart.command`` every 10 ms (receive + advance + one fork per command, the outside a
  caller uses); microseconds per command.

And what the seam itself adds, on the rigid joint, isolated from the board's ticks (which dominate both loops above):

- ``seam: push``: ``joint.step(torque, period)`` through the part vs ``model.step(torque, period)`` on the bare model;
- ``seam: fork``: ``copy.copy(joint)`` (the part copies its model) vs ``copy.copy(model)``, once per ``advance``.

The current seam (robot_models PEP 0015; ``servo_model=``): ``advance 1 s`` on the torque path (the rigid joint) vs the
current path into ``servo_model_from_parts`` at the same physics, by its float fast path and by a ``JointCommand``
message per physics step; and the push alone (``model.step(torque)`` vs ``servo.step_current(current)`` vs
``servo(JointCommand.current(...))``).

Prints CPU time (``time.thread_time``) and wall time (``time.perf_counter``), each the median of REPEATS runs, and the
1-minute load average before and after. WHY both (driver_obsbot, 2026-12-10): at load 50-150 wall time measures the
other agents as much as this code; CPU time is what a speed claim stands on.
"""

from __future__ import annotations

import os
import statistics
import time

import numpy as np
from robot_msgs.control import ServoCommand

from driver_moteus import MoteusCommand, MoteusConfig, MoteusPidConfig
from driver_moteus import firmware_twin as core
from driver_moteus.part import MoteusServoPart

REPEATS = int(os.environ.get("BENCH_REPEATS", "5"))
COMMANDS = int(os.environ.get("BENCH_COMMANDS", "200"))
PID = MoteusPidConfig(kp=200.0, ki=0.0, kd=4.0, ilimit=0.0)
TICKS_PER_STEP = 30  # 30 control ticks of the 30 kHz loop = 1 ms, the hinge world's timestep
HINGE = """<mujoco><option timestep="0.001"/><worldbody><body name="link"><joint name="hinge" type="hinge" axis="0 0 1"/>
           <geom type="box" size="0.1 0.02 0.02" pos="0.1 0 0" mass="1"/></body></worldbody></mujoco>"""


def models():
    from robot_models import IntegratedServo
    from robot_models.joint_model import RigidJointModel

    yield "rigid", lambda: RigidJointModel(inertia_kg_m2=0.01, damping_nm_s_rad=0.05)
    yield "servo M2.coulomb_viscous", lambda: IntegratedServo.m2.coulomb_viscous(
        output_inertia=0.01, gear_ratio=1.0, coulomb_friction=0.05, viscous_friction=0.01).joint_model()
    try:
        from robot_models.mujoco_world import MujocoWorld
    except ImportError:
        return
    yield "mujoco hinge", lambda: MujocoWorld.from_xml(HINGE).joint("hinge")


def timed(run) -> tuple[float, float]:
    cpu, wall = time.thread_time(), time.perf_counter()
    run()
    return time.thread_time() - cpu, time.perf_counter() - wall


def advance_one_second(make_model) -> tuple[float, float]:
    """Microseconds per physics step of one ``advance`` over 1 s (CPU, wall)."""
    state = core.initial_state(MoteusConfig(pid=PID), model=make_model(), ticks_per_step=TICKS_PER_STEP)
    state, _ = core.receive(state, MoteusCommand.position(0.5))
    steps = round(1.0 / state.physics_dt_s)
    cpu, wall = timed(lambda: core.advance(state, steps * state.physics_dt_s))
    return cpu / steps * 1e6, wall / steps * 1e6


def part_commands(make_model) -> tuple[float, float]:
    """Microseconds per ``MoteusServoPart.command`` at a 10 ms period (CPU, wall)."""
    part = MoteusServoPart("hinge", MoteusConfig(pid=PID), model=make_model(), ticks_per_step=TICKS_PER_STEP)
    command = ServoCommand(name=("hinge",), position=np.array([0.5]))

    def run():
        for _ in range(COMMANDS):
            part.command(command)

    cpu, wall = timed(run)
    return cpu / COMMANDS * 1e6, wall / COMMANDS * 1e6


def seam_cost() -> list[tuple[str, float, float]]:
    """Microseconds per push and per fork, the part vs the bare rigid model (CPU, wall), median of REPEATS x 20000."""
    import copy

    from robot_models.interfaces.joint_model import joint_model_part
    from robot_models.joint_model import RigidJointModel

    period_s, count = 1.0 / 6000.0, 20000
    rows = []
    for label, make in (("bare model", RigidJointModel), ("JOINT_MODEL part", lambda: joint_model_part(
            RigidJointModel(), period_s=period_s))):
        model = make()

        def push():
            for tick in range(count):
                model.step(0.2 if tick % 200 < 100 else -0.2, period_s)
                model.position_rad, model.velocity_rad_s  # noqa: B018  what the twin's loop reads

        def fork():
            for _ in range(count):
                copy.copy(model)

        for way, run in (("seam: push", push), ("seam: fork", fork)):
            runs = [timed(run) for _ in range(REPEATS)]
            rows.append((f"{way} ({label})", statistics.median(r[0] for r in runs) / count * 1e6,
                         statistics.median(r[1] for r in runs) / count * 1e6))
    return rows


def _servo(kt: float, *, message_only: bool = False):
    from robot_msgs.control import JointPhysics

    from robot_models.actuators.servo.bldc.models import IdealMotor
    from robot_models.actuators.servo.servo_model import servo_model_from_parts

    model = servo_model_from_parts(IdealMotor(kt=kt, rotor_inertia=0.0), None,
                                   JointPhysics(inertia_kg_m2=0.01, damping_nm_s_rad=0.05))
    if not message_only:
        return model

    def by_message(current, /, *, dt_s):
        return model(current, dt_s=dt_s)

    return by_message


def current_seam() -> list[tuple[str, str, float, float]]:
    """The current path vs the torque path: us per physics step of ``advance`` over 1 s, and us per push alone."""
    from robot_msgs.control import JointCommand

    from robot_models.joint_model import RigidJointModel

    config = MoteusConfig(pid=PID)
    kt = core.initial_state(config, model=RigidJointModel()).board.config.torque_constant
    rows = []
    for label, kwargs in (("torque: rigid", lambda: {"model": RigidJointModel(inertia_kg_m2=0.01,
                                                                                damping_nm_s_rad=0.05)}),
                          ("current: servo fast path", lambda: {"servo_model": _servo(kt)}),
                          ("current: servo by message", lambda: {"servo_model": _servo(kt, message_only=True)})):
        def once():
            state = core.initial_state(config, ticks_per_step=TICKS_PER_STEP, **kwargs())
            state, _ = core.receive(state, MoteusCommand.position(0.5))
            steps = round(1.0 / state.physics_dt_s)
            cpu, wall = timed(lambda: core.advance(state, steps * state.physics_dt_s))
            return cpu / steps * 1e6, wall / steps * 1e6

        runs = [once() for _ in range(REPEATS)]
        rows.append((label, "advance 1 s/step", statistics.median(r[0] for r in runs),
                     statistics.median(r[1] for r in runs)))
    period_s, count = 1.0 / 6000.0, 20000
    rigid, fast, message = RigidJointModel(inertia_kg_m2=0.01, damping_nm_s_rad=0.05), _servo(kt), _servo(kt)
    for label, push in (("torque: model.step", lambda tick: rigid.step(0.2 if tick % 200 < 100 else -0.2, period_s)),
                        ("current: step_current", lambda tick: fast.step_current(2.0 if tick % 200 < 100 else -2.0,
                                                                                 period_s)),
                        ("current: JointCommand", lambda tick: message(JointCommand.current(
                            "joint", 2.0 if tick % 200 < 100 else -2.0), dt_s=period_s))):
        def run(push=push):
            for tick in range(count):
                push(tick)

        runs = [timed(run) for _ in range(REPEATS)]
        rows.append((label, "push", statistics.median(r[0] for r in runs) / count * 1e6,
                     statistics.median(r[1] for r in runs) / count * 1e6))
    return rows


def main() -> None:
    print(f"load average before: {os.getloadavg()[0]:.1f}")
    print(f"{'model':<26} {'way':<30} {'CPU us':>10} {'wall us':>10}")
    for name, make_model in models():
        for way, measure in (("advance 1 s", advance_one_second), ("part.command", part_commands)):
            runs = [measure(make_model) for _ in range(REPEATS)]
            cpu = statistics.median(run[0] for run in runs)
            wall = statistics.median(run[1] for run in runs)
            unit = "/step" if way.startswith("advance") else "/command"
            print(f"{name:<26} {way + unit:<30} {cpu:>10.2f} {wall:>10.2f}")
    for way, cpu, wall in seam_cost():
        print(f"{'rigid':<26} {way:<30} {cpu:>10.3f} {wall:>10.3f}")
    for label, way, cpu, wall in current_seam():
        print(f"{label:<26} {way:<30} {cpu:>10.3f} {wall:>10.3f}")
    print(f"load average after: {os.getloadavg()[0]:.1f}")


if __name__ == "__main__":
    main()
