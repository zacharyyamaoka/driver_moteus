"""Success ladder D3 for a whole arm: ``examples/plot_04_like_keras_arm.py`` runs two moteus parts as like_keras
components of ONE part tree, on ONE MuJoCo world, commanded only through the components' ports.

What it must show (the oracles are MuJoCo's dynamics and robot_models' tick contract, not this package's code):

- **Coupling.** The planner sends the shoulder to 0.5 rad and the elbow a ``stop`` for the first 0.3 s: the elbow's
  board is STOPPED and puts out zero torque, yet the elbow swings backwards, because the shoulder's torque accelerates
  the upper arm and only the shared inertia reaches the forearm. Then the planner holds the elbow at 0 through its port
  and the elbow's own board brings it back.
- **Lockstep.** ``MujocoWorld`` steps when every joint it handed out has staged once, and refuses a joint that stages
  twice in one tick (``TickError``). A part component logs a refused call instead of raising it, so "no TickError" is
  read from the components' logs and health, and the lockstep from the clock: the world stepped exactly once per arm
  tick.
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import pytest

pytest.importorskip("like_keras")
pytest.importorskip("mujoco")

ROOT = Path(__file__).resolve().parents[1]
EXAMPLE = ROOT / "examples" / "plot_04_like_keras_arm.py"
SHOULDER_TARGET_RAD = 0.5


@pytest.fixture(scope="module")
def example():
    spec = importlib.util.spec_from_file_location("example_04_like_keras_arm", EXAMPLE)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module  # WHY: its dataclasses look their module up there
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def run(example):
    return example.run(1.0)


def test_both_joints_are_components_of_one_part_tree_on_one_world(example, run):
    import like_keras as lk
    from robot_components import hardware as lkp
    from robot_models.interfaces import SERVO

    assert isinstance(run.tree, lkp.PartTree) and isinstance(run.tree, lk.System)
    assert sorted(run.tree._children) == ["elbow", "shoulder"]
    for joint in ("shoulder", "elbow"):
        component = run.tree._children[joint]
        assert type(component) is lkp.part_class(SERVO)
        assert type(component.part).__name__ == "MoteusServoPart" and component.part.name == joint
        assert component.part.twin.model.world is run.world, "a joint of the ONE world, never a copy of it"


def test_the_components_read_both_joints_for_the_whole_second(run):
    assert len(run.shoulder) >= 900 and len(run.elbow) == len(run.shoulder)
    assert run.shoulder[-1].time_s == pytest.approx(1.0, abs=0.002)


def test_the_world_stepped_once_per_arm_tick_with_no_tick_error(run):
    # Every tick both components command then read their part; the world steps when the second one stages. The first
    # tick latches the commands at time 0 and integrates nothing (as at power-up): N ticks step the world N - 1 times.
    ticks = len(run.shoulder)
    assert run.world.time_s == pytest.approx((ticks - 1) * run.world.timestep_s, rel=1e-9)
    assert not [text for text in run.logs if "TickError" in text], run.logs[:3]
    assert not [text for text in run.logs if "refused" in text], run.logs[:3]


def test_the_arm_stays_in_lockstep_on_a_realtime_deployment_too(example):
    """On wall-clock time each group runs on its own thread; the arm's one group still stages both joints once per
    tick. (A loaded machine overruns ticks; that changes how many there are, never the one-step-per-tick count.)"""
    realtime = example.run(0.3, realtime=True)
    ticks = len(realtime.shoulder)
    # WHY only 3: at load average ~135 a tick took >20 ms of wall time (9 ticks in 0.2 s); lockstep is the claim.
    assert ticks >= 3
    # WHY a window of one: on wall-clock time the stop can land after a tick stepped the world but before the recorder
    # kept that tick's reads (seen once in seven runs: 8 steps, 8 recorded ticks). A broken lockstep is a TickError.
    steps = round(realtime.world.time_s / realtime.world.timestep_s)
    assert ticks - 1 <= steps <= ticks, (steps, ticks)
    assert not [text for text in realtime.logs if "TickError" in text], realtime.logs[:3]


def test_torque_on_the_shoulder_swings_the_stopped_elbow(example, run):
    limp = [sample for sample in run.elbow if sample.time_s < example.ELBOW_HELD_FROM_S - 1e-9]
    assert limp and all(sample.effort_nm == 0.0 for sample in limp), "the elbow's board puts out no torque"
    assert max(abs(sample.effort_nm) for sample in run.shoulder[: len(limp)]) > 1.0, "the shoulder's board pushes"
    assert min(sample.position_rad for sample in limp) < -0.5, "the stopped elbow swung backwards anyway"


def test_then_the_elbow_is_held_at_zero_and_the_shoulder_settles_on_its_target(example, run):
    held = [sample for sample in run.elbow if sample.time_s >= example.ELBOW_HELD_FROM_S]
    assert any(abs(sample.effort_nm) > 0.1 for sample in held), "the elbow's own board acts once commanded"
    assert run.elbow[-1].position_rad == pytest.approx(0.0, abs=0.01)
    assert run.shoulder[-1].position_rad == pytest.approx(SHOULDER_TARGET_RAD, abs=0.01)


def test_the_example_keeps_like_keras_above_the_driver():
    """The example imports like_keras; no runtime module of this package does (tests/test_d3_like_keras.py checks
    src/), so the arm is assembled from outside the driver."""
    assert "import like_keras" in EXAMPLE.read_text(encoding="utf-8")
