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
- servo.S6 is sim2real.hardware.fivebar_unit_s6's newest receipt over the arm's seven drives; a control that stays green
  fails it.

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


def _stored(**statuses):
    """robot_skills' newest recorded C2 per cell (the stored results L2 composes, robot_skills PEP 0001)."""
    return lambda: {cell: {"status": statuses.get(cell, "not_run"), "source": f"fake/{cell}"}
                    for cell in ("staircase_up", "sorting_row", "baler")}


def test_l2_composes_the_stored_c2_partial_while_a_machine_is_not_run_and_never_pass(monkeypatch):
    monkeypatch.setattr(m2, "stored_c2", _stored(baler="pass"))
    answer = m2.run_gate("sorting_line.L2")
    assert answer["status"] == "partial", answer
    cells = answer["evidence"]["cells"]
    assert cells["baler"]["bringup"] == "pass" and cells["baler"]["stored"] == "fake/baler"
    assert cells["sorting_row"]["bringup"] == "not_run" and cells["staircase_up"]["bringup"] == "not_run"
    assert cells["baler"]["ready"] is True and cells["staircase_up"]["ready"] is False
    order = answer["evidence"]["handshake_order"]
    assert order["status"] == "pass" and order["rose_at_tick"]["baler"] <= order["rose_at_tick"]["staircase_up"]
    for fault in ("line.start_upstream_first", "baler.stored_c2_red"):
        control = answer["evidence"]["controls"][fault]
        assert control["caught"] and control["got"] == "fail", (fault, control)


def test_l2_with_nothing_stored_is_not_run(monkeypatch):
    monkeypatch.setattr(m2, "stored_c2", _stored())
    assert m2.run_gate("sorting_line.L2")["status"] == "not_run"


def test_stored_c2_reads_the_newest_run_that_ran_each_cell(tmp_path, monkeypatch):
    folder = tmp_path / m2.DEPLOYMENT
    folder.mkdir()
    for stamp, status, reason in (("2026-12-12T01-00-00.000000Z", "pass", None),
                                  ("2026-12-12T02-00-00.000000Z", "not_run", "not selected in this partial run (x)")):
        gates = [{"id": "sorting_line.baler.C2", "status": status, "evidence": {"reason": reason} if reason else {}}]
        (folder / f"{stamp}.json").write_text(json.dumps({"schema": "robot_acceptance/1", "mode": "twin", "stamp": stamp,
                                                          "gates": gates}))
    monkeypatch.setattr(m2, "TWIN_ROOT", tmp_path)
    stored = m2.stored_c2()
    assert stored["baler"]["status"] == "pass" and stored["sorting_row"]["status"] == "not_run"


@pytest.mark.parametrize("cell,interlock", [("sorting_line.baler", None), ("sorting_line.staircase_up", "closed")])
def test_cell_preflight_answers_supply_identity_and_interlock_from_the_candidate_twins(cell, interlock):
    status = m2.cell_preflight(cell)
    assert status["supply_min_v"] <= status["supply_v"] <= status["supply_max_v"]
    assert status["identity_ok"] is True and status["interlock"] == interlock
    assert m2.CANDIDATE in status["candidate"]


@pytest.mark.parametrize("cell,fault", [("sorting_line.baler", "baler.controller_absent"),
                                        ("sorting_line.staircase_up", "lift.controller_absent")])
def test_cell_preflight_with_its_controller_absent_raises(cell, fault):
    with pytest.raises(ConnectionError):
        m2.cell_preflight(cell, (fault,))


def test_cell_preflight_wrong_machine_and_pressed_estop_are_seen():
    assert m2.cell_preflight("sorting_line.baler", ("baler.wrong_model",))["identity_ok"] is False
    assert m2.cell_preflight("sorting_line.staircase_up", ("lift.estop_pressed",))["interlock"] == "open"


def test_l2_never_passes_when_every_bringup_is_forced_but_one_is_not_run():
    assert m2.compose_line({"staircase_up": "pass", "sorting_row": "not_run", "baler": "pass"})["status"] != "pass"


def _fake_pinned(nominal: str, faulted: str):
    def pinned(deployment, gate, faults=(), joint="", **options):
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


def test_s6_is_the_unit_twin_receipt_over_the_arms_seven_drives(monkeypatch):
    calls = []

    def unit_s6(drives):
        calls.append(tuple(drives))
        return {"status": "pass", "evidence": {"measured_drives": list(drives),
                                               "controls": {f"{d}:T2-friction-x4": {"drives": [d], "caught": True} for d in drives}}}

    monkeypatch.setattr(m2.PILOT, "unit_s6", unit_s6)
    answer = m2.run_gate(f"{ARM}.servo.S6")
    assert calls == [m2.ARM_DRIVES] and answer["status"] == "pass"
    assert answer["evidence"]["gate"] == f"{ARM}.servo.S6" and answer["evidence"]["measured_drives"] == list(m2.ARM_DRIVES)


def test_s6_whose_control_stays_green_fails(monkeypatch):
    monkeypatch.setattr(m2.PILOT, "unit_s6", lambda drives: {"status": "pass", "evidence": {
        "measured_drives": list(drives), "controls": {"j1:T2-friction-x4": {"drives": ["j1"], "caught": False}}}})
    assert m2.run_gate(f"{ARM}.servo.S6")["status"] == "fail"


def test_the_cell_file_lists_exactly_these_gates():
    cell = Path("/home/bam/bam_roadmap/cells/North Shore M2 Calibrated.md")
    if not cell.is_file():
        pytest.skip("bam_roadmap not on this machine")
    listed = {line.split(":", 1)[1].strip() for line in cell.read_text().splitlines()
              if line.strip().startswith("- north_shore_transfer_station:")}
    assert listed == set(m2.GATES)
