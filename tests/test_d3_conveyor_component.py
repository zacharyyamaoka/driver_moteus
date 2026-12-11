"""Success ladder D3 for the conveyor, on the standard robot ports: ConveyorPart inside robot_components' ConveyorComponent.

The same run as tests/test_d3_like_keras_conveyor.py (the generated per-contract wrapper), but the belt sits in its typed
component (robot_components.ConveyorComponent: set_state in, current_state / current_config / diagnostics / status
out), as conveyor.py's module NOTE asked for once robot_components had one. A planner asks for 40 mm/s for 1 s, then a
stop, on `set_state`. What must show (oracle: the firmware twin's own trajectory limiter, not this package's arithmetic):

- after one update the twin's JointState is on `current_state` with `diagnostics.level == "ok"`;
- in a Deployment the belt reaches 40 mm/s within 2 mm/s, is still within 0.2 s of the stop, and travelled ~40 mm;
  no command was refused (`command_errors`, the component's `state.refusal`) and the diagnostics stayed ok;
- robot_drivers' D3 ruler (`check_component`) puts it in ConveyorComponent and passes.

Twin only (BAM_LANE_NO_DEVICES=1):

    env -u VIRTUAL_ENV /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- \
        uv run --directory /home/bam/driver_moteus pytest -q tests/test_d3_conveyor_component.py
"""

from __future__ import annotations

import math

import numpy as np
import pytest

lk = pytest.importorskip("like_keras")
rc = pytest.importorskip("robot_components")

from robot_msgs.control import ServoCommand  # noqa: E402
from robot_msgs.sensor import JointState  # noqa: E402
from robot_msgs.std import DiagnosticRecord  # noqa: E402

from driver_moteus.conveyor import STILL_M_S, ConveyorPart  # noqa: E402

NAME = "belt"
SPEED_M_S = 0.04
RUN_S, STOP_AT_S = 1.5, 1.0


def commanding_belt() -> ConveyorPart:
    return ConveyorPart(NAME, read_only=False, max_speed_m_s=0.05, max_accel_m_s2=0.5, max_effort_nm=1.0)


def test_one_update_puts_the_belt_state_on_current_state_with_ok_diagnostics():
    part = ConveyorPart(NAME)  # read-only, the default
    try:
        out = rc.ConveyorComponent(driver=part).update()
        assert isinstance(out.current_state, JointState) and out.current_state.name == (NAME,)
        assert out.diagnostics.level == "ok", out.diagnostics
    finally:
        part.close()


@pytest.fixture(scope="module")
def run():
    part = commanding_belt()
    reads: list[tuple[float, JointState]] = []
    levels: list[str] = []

    class Planner(lk.Component):
        """40 mm/s, then a stop at STOP_AT_S: anything upstream (a pick loop, a person)."""

        command = lk.Out(ServoCommand)

        def forward(self):
            if self.now() >= STOP_AT_S:
                return ServoCommand(name=(NAME,), position=np.array([math.nan]), mode=("stop",))
            return ServoCommand(name=(NAME,), position=np.array([math.nan]), velocity=np.array([SPEED_M_S]))

    class Watch(lk.Component):
        state = lk.In(JointState, optional=True)
        diagnostics = lk.In(DiagnosticRecord, optional=True)

        def forward(self, state, diagnostics):
            if state is not None:
                reads.append((self.now(), state))
            if diagnostics is not None:
                levels.append(diagnostics.level)

    belt = rc.ConveyorComponent(driver=part)
    with lk.System("cell") as cell:
        planner = Planner()
        out = belt(set_state=planner.command)
        watch = Watch()
        watch(state=out.current_state, diagnostics=out.diagnostics)
    deployment = lk.Deployment(cell, realtime=False)
    # WHY the part's own rate, simulated time (realtime=False, as test_d3_like_keras_conveyor.py): the twin advances one
    # period_s per command, so a slower loop would slow the belt's clock and stretch the stop.
    for component in (planner, belt, watch):
        deployment.place(component, hz=1.0 / part.period_s)
    try:
        deployment.start(until=RUN_S)
    finally:
        deployment.stop()
        part.close()
    return belt, part, reads, levels


def test_the_belt_reaches_the_commanded_speed_through_set_state(run):
    belt, part, reads, _ = run
    assert len(reads) >= 120
    cruising = [float(state.velocity[0]) for time_s, state in reads if 0.5 <= time_s <= STOP_AT_S - 0.04]
    assert cruising and max(abs(v - SPEED_M_S) for v in cruising) <= 0.002
    assert part.command_errors == [] and belt.state.refusal == ""


def test_the_stop_brings_the_belt_to_rest_quickly(run):
    _, part, reads, _ = run
    after = [(time_s, float(state.velocity[0])) for time_s, state in reads if time_s > STOP_AT_S]
    still_at = next(time_s for time_s, velocity in after if abs(velocity) <= STILL_M_S)
    assert still_at - STOP_AT_S <= 0.2
    assert part.stop_sent >= 1
    travel = float(reads[-1][1].position[0]) - float(reads[0][1].position[0])
    assert travel == pytest.approx(SPEED_M_S * STOP_AT_S, abs=0.008)


def test_the_diagnostics_stay_ok_for_the_whole_run(run):
    _, _, _, levels = run
    assert levels and set(levels) == {"ok"}


def test_d3_ruler_puts_it_in_conveyor_component_and_passes():
    """robot_drivers' D3 ruler (the registry runs it with robot_drivers on top of this environment)."""
    ruler = pytest.importorskip("robot_drivers.component")
    from robot_drivers import CONVEYOR

    part = ConveyorPart(NAME)
    try:
        assert type(ruler.component(part, CONVEYOR)) is rc.ConveyorComponent
    finally:
        part.close()
    part = ConveyorPart(NAME)
    try:
        ruler.check_component(part, CONVEYOR)
    finally:
        part.close()
