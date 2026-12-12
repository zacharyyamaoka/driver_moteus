"""North Shore M2 "Calibrated" in SIM (tools/north_shore_m2_acceptance.py), frozen before the build (2026-12-11):

- every gate that needs the arm's cold home (servo.S4, A2, ST2, ST3, sorting_row C2 / C4) reads not_run "waits on A2
  deck-safe cold home (M2 owner)" while the M2 owner's newest A2 is not green; A2 is never turned green here;
- the candidate lift's C2 / C4 are not_run citing the PFlow page's silence (no homing, home or limit switch printed),
  the baler's C4 not_run (nothing to calibrate); the baler's C2 is measured on its CANDIDATE twin from the Harmony
  page's "laser distancing, no limit switches" only, says "candidate model, assumed, not bought", and its must-fail
  control (no laser reading) turns it red;
- L2 composes the per-machine bring-ups downstream first through robot_components' ReadySignal: partial while any
  machine is not_run, never pass; "start upstream first" and a baler with no laser reading each turn it red;
- A3 / A4 come from the five-bar recipe at its pinned commit: while that commit is on no remote they are provisional
  (partial, never pass); a control that stays green, or one that moves no drive of the arm, fails or uncredits the gate;
- servo.S6 stays not_run (no unit-twin recipe for the arm's boards).

Twins only, in robot_components' environment, behind the device-free wrapper:

    env -u VIRTUAL_ENV /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- \
        uv run --no-sync --frozen --directory /home/bam/robot_components --with moteus \
        python -m pytest -q /home/bam/driver_moteus/tests/test_north_shore_m2_acceptance.py
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

pytest.importorskip("robot_components")
pytest.importorskip("like_keras")

TOOLS = Path(__file__).resolve().parents[1] / "tools"
sys.path.insert(0, str(TOOLS))

import north_shore_m2_acceptance as m2  # noqa: E402

ARM = "sorting_line.sorting_row.station.arm"
STATION = "sorting_line.sorting_row.station"
WAITS = "waits on A2 deck-safe cold home (M2 owner)"


@pytest.fixture
def red_owner(tmp_path, monkeypatch):
    """The M2 owner's newest A2 is red (as on 2026-12-12 in sim)."""
    path = tmp_path / "2026-12-12T03-47-50.000000Z.json"
    path.write_text(json.dumps({"stamp": "2026-12-12T03-47-50.000000Z", "mode": "twin",
                                "gates": [{"id": "A2", "status": "fail", "evidence": {"reason": "PreflightCheck failed"}}]}))
    monkeypatch.setattr(m2.PILOT, "A2_RESULTS", str(tmp_path / "20*.json"))
    return path


@pytest.mark.parametrize("gate", [f"{ARM}.servo.S4", f"{ARM}.A2", f"{STATION}.ST2", f"{STATION}.ST3",
                                  "sorting_line.sorting_row.C2", "sorting_line.sorting_row.C4"])
def test_arm_dependent_gates_wait_on_the_m2_owner(red_owner, gate):
    answer = m2.run_gate(gate)
    assert answer["status"] == "not_run"
    assert WAITS in answer["evidence"]["reason"]


def test_a2_reads_the_owner_and_is_never_turned_green_here(red_owner):
    answer = m2.run_gate(f"{ARM}.A2")
    assert answer["status"] == "not_run"
    assert answer["evidence"]["m2_owner_result"] == str(red_owner)
    assert answer["evidence"]["m2_owner_status"] == "fail"


def test_a2_green_without_a_caught_control_is_not_adopted(tmp_path, monkeypatch):
    path = tmp_path / "2026-12-13T00-00-00.000000Z.json"
    path.write_text(json.dumps({"stamp": "2026-12-13T00-00-00.000000Z", "mode": "twin",
                                "gates": [{"id": "A2", "status": "pass", "evidence": {}}]}))
    monkeypatch.setattr(m2.PILOT, "A2_RESULTS", str(tmp_path / "20*.json"))
    assert m2.run_gate(f"{ARM}.A2")["status"] == "not_run"


@pytest.mark.parametrize("gate", ["sorting_line.staircase_up.C2", "sorting_line.staircase_up.C4",
                                  "sorting_line.baler.C4"])
def test_candidates_with_nothing_on_their_page_are_not_run(gate):
    answer = m2.run_gate(gate)
    assert answer["status"] == "not_run"
    assert m2.CANDIDATE in answer["evidence"]["candidate"]
    assert answer["evidence"]["reason"]


def test_baler_cold_bringup_on_its_candidate_twin_and_its_control():
    answer = m2.run_gate("sorting_line.baler.C2")
    assert answer["status"] == "pass", answer
    assert m2.CANDIDATE in answer["evidence"]["candidate"]
    assert "laser distancing" in answer["evidence"]["datasheet"]
    control = answer["evidence"]["controls"]["baler.no_laser_reading"]
    assert control["caught"] and control["got"] == "fail"


def test_baler_bringup_fails_without_a_laser_reading():
    assert m2.baler_bringup(("baler.no_laser_reading",))["status"] == "fail"


def test_l2_is_partial_while_a_machine_is_not_run_and_never_pass(red_owner):
    answer = m2.run_gate("sorting_line.L2")
    assert answer["status"] == "partial", answer
    cells = answer["evidence"]["cells"]
    assert cells["baler"]["bringup"] == "pass"
    assert cells["sorting_row"]["bringup"] == "not_run" and cells["staircase_up"]["bringup"] == "not_run"
    assert cells["baler"]["ready"] is True and cells["staircase_up"]["ready"] is False
    order = answer["evidence"]["handshake_order"]
    assert order["status"] == "pass" and order["rose_at_tick"]["baler"] <= order["rose_at_tick"]["staircase_up"]
    for fault in ("line.start_upstream_first", "baler.no_laser_reading"):
        control = answer["evidence"]["controls"][fault]
        assert control["caught"] and control["got"] == "fail", (fault, control)


def test_l2_never_passes_when_every_bringup_is_forced_but_one_is_not_run():
    assert m2.compose_line({"staircase_up": "pass", "sorting_row": "not_run", "baler": "pass"})["status"] != "pass"


def _fake_pinned(nominal: str, faulted: str):
    def pinned(deployment, gate, faults=(), joint=""):
        status = faulted if faults or joint else nominal
        return {"status": status, "evidence": {"reason": "fake"},
                "measurements": [{"name": "residual", "outcome": "fail" if status == "fail" else "pass"}]}
    return pinned


@pytest.mark.parametrize("gate", [f"{ARM}.A3", f"{ARM}.A4"])
def test_arm_gates_on_an_unpublished_pin_are_provisional_never_pass(monkeypatch, gate):
    monkeypatch.setattr(m2.PILOT, "pinned_gate", _fake_pinned("pass", "fail"))
    monkeypatch.setattr(m2, "published", lambda sha: False)
    answer = m2.run_gate(gate)
    assert answer["status"] == "partial"
    assert "rests on unpublished" in answer["evidence"]["provisional"]
    assert set(answer["evidence"]["credited_drives"]) <= set(m2.ARM_DRIVES)


def test_arm_gate_on_a_published_pin_passes_with_a_caught_control_on_its_own_drives(monkeypatch):
    monkeypatch.setattr(m2.PILOT, "pinned_gate", _fake_pinned("pass", "fail"))
    monkeypatch.setattr(m2, "published", lambda sha: True)
    answer = m2.run_gate(f"{ARM}.A3")
    assert answer["status"] == "pass"
    assert "provisional" not in answer["evidence"]


def test_arm_gate_whose_control_stays_green_fails(monkeypatch):
    monkeypatch.setattr(m2.PILOT, "pinned_gate", _fake_pinned("pass", "pass"))
    monkeypatch.setattr(m2, "published", lambda sha: True)
    assert m2.run_gate(f"{ARM}.A4")["status"] == "fail"


def test_s6_has_no_unit_twin_recipe():
    answer = m2.run_gate(f"{ARM}.servo.S6")
    assert answer["status"] == "not_run" and "unit-twin" in answer["evidence"]["reason"]


def test_the_cell_file_lists_exactly_these_gates():
    cell = Path("/home/bam/bam_roadmap/cells/North Shore M2 Calibrated.md")
    if not cell.is_file():
        pytest.skip("bam_roadmap not on this machine")
    listed = {line.split(":", 1)[1].strip() for line in cell.read_text().splitlines()
              if line.strip().startswith("- north_shore_transfer_station:")}
    assert listed == set(m2.GATES)
