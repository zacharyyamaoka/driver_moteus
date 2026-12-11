"""S5's overvoltage fault fires mid-way through the out leg and the part raises on that reply; the replies read
before it are evidence and must survive the raise. Before the fix `rows += self._move(...)` dropped them: replies=0
and peak bus voltage None on every faulted S5, while the fault itself still went red (masking the evidence loss).
"""

from __future__ import annotations

import pytest

pytest.importorskip("robot_models")
pytest.importorskip("robot_msgs.control")

FAULT_TICK = 100  # fault_mid_run sets the overvoltage before tick 100's command; ticks 0..99 replied cleanly
FIVEBAR_FAULT_TICK = 50  # the five-bar runs 50 Hz (period 0.02 s) and faults at tick 50


def _by_name(answer: dict) -> dict:
    return {m["name"]: m for m in answer["measurements"]}


def test_rack_s5_keeps_the_replies_read_before_the_overvoltage():
    from driver_moteus.rack_acceptance import RACK_RECORD, RackTwinAcceptance
    if not RACK_RECORD.exists():
        pytest.skip(f"rack record not on this machine: {RACK_RECORD}")
    gate = "shoulder_pendulum.servo.S5"
    answer = RackTwinAcceptance(faults=(gate,)).run_gate(gate)
    m = _by_name(answer)
    assert answer["status"] == "fail"
    assert m["board_fault_code_at_end"]["value"] == 34 and m["refused_commands"]["value"] == 1
    assert m["replies"]["value"] == FAULT_TICK, answer["evidence"]
    assert answer["evidence"]["peak_bus_voltage_v"] is not None


def test_bench_servo_s5_keeps_the_replies_read_before_the_overvoltage():
    from driver_moteus.acceptance import ServoTwinAcceptance
    answer = ServoTwinAcceptance(faults=("S5",)).run_gate("S5")
    m = _by_name(answer)
    assert answer["status"] == "fail" and m["driver_error"]["value"] == 1
    assert m["replies"]["value"] == FAULT_TICK, answer["evidence"]


def test_fivebar_s5_keeps_the_replies_read_before_the_overvoltage():
    from driver_moteus.fivebar_acceptance import FiveBarTwinAcceptance
    answer = FiveBarTwinAcceptance("fivebar-bench", faults=("claw.S5",)).run_gate("servo.S5")
    m = _by_name(answer)
    assert answer["status"] == "fail" and m["claw: driver error"]["value"] == 1
    assert m["claw: replies"]["value"] == FIVEBAR_FAULT_TICK, answer["evidence"]
    assert answer["evidence"]["per_joint"]["claw"]["peak_bus_voltage_v"] is not None
