"""Success ladder D3 for the conveyor: the cell's belt as a like_keras component, commanded only through its ports.

like_keras' ``part_component(ConveyorPart(...))`` is generated from robot_models' CONVEYOR contract (no moteus code in
it); under it the conveyor part sends velocity-mode frames to the firmware twin, whose board ramps the belt at the accel
cap. A planner component asks for 40 mm/s for 1 s, then a stop. What must show (oracle: the board's own trajectory
limiter on the reflected belt load, not this package's arithmetic):

- the read port carries the contract's ``JointState`` in belt units (m, m/s) and reaches 40 mm/s within 2 mm/s;
- after the stop the belt is still within 0.2 s (a 0.08 s ramp at 0.5 m/s^2 plus the board's stop once still);
- no command was refused (``command_errors``) and the belt travelled ~40 mm.

This is also how robot_components should wire a ConveyorComponent once A75 lands (conveyor.py's module NOTE).
"""

from __future__ import annotations

import math

import numpy as np
import pytest

lk = pytest.importorskip("like_keras")
pytest.importorskip("robot_models")

from like_keras.data_recorder import DataRecorder  # noqa: E402
from robot_components.hardware import part_class, part_component  # noqa: E402
from robot_models.interfaces import CONVEYOR  # noqa: E402
from robot_msgs.control import ServoCommand  # noqa: E402

from driver_moteus.conveyor import STILL_M_S, ConveyorPart  # noqa: E402

NAME = "belt"
SPEED_M_S = 0.04
RUN_S, STOP_AT_S = 1.5, 1.0


class Rows:
    def __init__(self):
        self.rows = []

    def open(self, *arguments, **keywords):
        pass

    def write(self, topic, value, time_s, *arguments, **keywords):
        self.rows.append((topic, value, time_s))

    def frame(self, *arguments, **keywords):
        pass

    def close(self):
        pass


@pytest.fixture(scope="module")
def run():
    part = ConveyorPart(NAME, read_only=False, max_speed_m_s=0.05, max_accel_m_s2=0.5, max_effort_nm=1.0)
    ticks: list[int] = []

    class Planner(lk.Component):
        """40 mm/s, then a stop at STOP_AT_S: anything upstream (a pick loop, a person)."""

        command = lk.Out(ServoCommand)

        def forward(self):
            ticks.append(1)  # WHY a list outside: a like_keras component's attributes are its ports and params
            if len(ticks) * part.period_s > STOP_AT_S:
                return ServoCommand(name=(NAME,), position=np.array([math.nan]), mode=("stop",))
            return ServoCommand(name=(NAME,), position=np.array([math.nan]), velocity=np.array([SPEED_M_S]))

    conveyor = part_component(part)
    rows = Rows()
    with lk.System("cell") as cell:
        planner = Planner()
        conveyor(command=planner.command)
    deployment = lk.Deployment(cell, realtime=False, recorder=DataRecorder(rows))
    deployment.place(planner, hz=1.0 / part.period_s)
    deployment.place(conveyor, hz=conveyor.params.hz)
    try:
        deployment.start(until=RUN_S)
    finally:
        deployment.stop()
        part.close()
    reads = [(time_s, state) for topic, state, time_s in rows.rows if topic.endswith(".read") and state is not None]
    return conveyor, part, reads


def test_the_component_is_generated_from_the_conveyor_contract(run):
    conveyor, part, _ = run
    assert type(conveyor) is part_class(CONVEYOR) and conveyor.part is part


def test_the_read_port_reaches_the_speed_in_belt_units(run):
    _, part, reads = run
    assert len(reads) >= 120
    cruising = [float(state.velocity[0]) for time_s, state in reads if 0.5 <= time_s <= STOP_AT_S - 0.02]
    assert cruising and max(abs(v - SPEED_M_S) for v in cruising) <= 0.002
    assert part.command_errors == []


def test_the_stop_brings_the_belt_to_rest_quickly(run):
    _, part, reads = run
    after = [(time_s, float(state.velocity[0])) for time_s, state in reads if time_s > STOP_AT_S]
    still_at = next(time_s for time_s, velocity in after if abs(velocity) <= STILL_M_S)
    assert still_at - STOP_AT_S <= 0.2
    assert all(abs(velocity) <= STILL_M_S for time_s, velocity in after if time_s >= still_at + 0.05)
    assert part.stop_sent >= 1
    travel = float(reads[-1][1].position[0]) - float(reads[0][1].position[0])
    assert travel == pytest.approx(SPEED_M_S * STOP_AT_S, abs=0.008)
