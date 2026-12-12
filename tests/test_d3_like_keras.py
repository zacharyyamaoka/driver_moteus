"""Success ladder D3: ``examples/plot_02_like_keras_component.py`` runs, and the board's own loop shows through like_keras.

Oracle: the run proved before this test existed (2026-12-10, Zach's daily note, "# Robot Models" round 3: driver_moteus
5acb4df, robot_models 4754c22, like_keras main): at t = 0.08 s the joint is at +0.521 rad, past the 0.5 rad target, and
by 0.2 s it has settled on 0.500. A component that bypassed the firmware twin (a mock at the driver boundary) would
jump to 0.5 and never overshoot.
"""

from __future__ import annotations

import importlib.util
import re
from pathlib import Path

import pytest

pytest.importorskip("like_keras")

ROOT = Path(__file__).resolve().parents[1]
EXAMPLE = ROOT / "examples" / "plot_02_like_keras_component.py"
TARGET_RAD = 0.5


@pytest.fixture(scope="module")
def reads():
    spec = importlib.util.spec_from_file_location("example_03_like_keras_component", EXAMPLE)
    example = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(example)
    return [(time_s, float(state.position[0])) for time_s, state in example.run(1.0)]


def test_the_component_read_the_servo_for_the_whole_second(reads):
    assert len(reads) >= 90 and reads[-1][0] == pytest.approx(0.99, abs=0.011)


def test_the_boards_position_loop_overshoots_as_proved_before(reads):
    at_80_ms = next(position for time_s, position in reads if time_s >= 0.08 - 1e-9)
    assert at_80_ms == pytest.approx(0.521, abs=0.001)
    assert max(position for _, position in reads) > TARGET_RAD + 0.01


def test_then_it_settles_on_the_target_in_about_0_2_s(reads):
    settled = [position for time_s, position in reads if time_s >= 0.2 - 1e-9]
    assert all(abs(position - TARGET_RAD) < 0.005 for position in settled)
    assert reads[-1][1] == pytest.approx(TARGET_RAD, abs=1e-3)


def test_like_keras_stays_above_the_driver():
    """like_keras is a dev dependency: no runtime module of this package imports it."""
    importing = re.compile(r"^\s*(import|from)\s+like_keras\b", re.MULTILINE)
    offenders = [path.name for path in (ROOT / "src" / "driver_moteus").glob("*.py")
                 if importing.search(path.read_text(encoding="utf-8"))]
    assert offenders == []
