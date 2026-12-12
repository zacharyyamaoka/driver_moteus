"""Pilot cell M2 in simulation: reuse the existing recipes, a must-fail control per measured gate, honest not_run."""

import importlib.util
import json
import runpy
import sys
from pathlib import Path

import pytest

TOOLS = Path(__file__).resolve().parents[1] / "tools"


def _tool():
    spec = importlib.util.spec_from_file_location("pilot_m2_acceptance", TOOLS / "pilot_m2_acceptance.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _receipt(folder: Path, stamp: str, status: str, reason: str = "r") -> None:
    folder.mkdir(parents=True, exist_ok=True)
    (folder / f"{stamp}.json").write_text(json.dumps({"stamp": stamp, "mode": "twin", "gates": [
        {"id": "A2", "status": status, "evidence": {"reason": reason}}, {"id": "A3", "status": "pass"}]}))


def test_a2_reads_the_m2_owners_newest_result_and_never_turns_red_into_green(tmp_path, monkeypatch):
    tool = _tool()
    monkeypatch.setattr(tool, "A2_RESULTS", str(tmp_path / "*" / "20*.json"))
    _receipt(tmp_path / "a", "2026-12-11T09-24-43Z", "pass")
    _receipt(tmp_path / "b", "2026-12-12T03-47-50Z", "fail", "PreflightCheck failed")
    answer = tool.a2_gate("arm")
    assert answer["status"] == "fail"
    assert tool.WAITS_ON_A2 in answer["evidence"]["reason"]
    assert answer["evidence"]["m2_owner_stamp"] == "2026-12-12T03-47-50Z"
    # a green A2 from the owner is not adopted silently: it waits for a re-record through this tree
    _receipt(tmp_path / "c", "2026-12-13T00-00-00Z", "pass")
    assert tool.a2_gate("arm")["status"] == "not_run"


def test_no_m2_owner_result_is_not_run(tmp_path, monkeypatch):
    tool = _tool()
    monkeypatch.setattr(tool, "A2_RESULTS", str(tmp_path / "none" / "*.json"))
    assert tool.a2_gate("fivebar")["status"] == "not_run"


@pytest.mark.parametrize("gate", ["arm.servo.S4", "fivebar.servo.S4", "C2", "C4"])
def test_gates_that_need_the_cold_home_wait_on_the_m2_owner(gate, monkeypatch):
    tool = _tool()
    monkeypatch.setattr(tool, "_servo_tool", lambda: type("T", (), {"slot_of_record": staticmethod(
        lambda slot: {"deployment": {"arm": "bam-fb-arm", "fivebar": "fivebar-bench"}[slot]})}))
    answer = tool.run_gate(gate)
    assert answer["status"] == "not_run"
    assert answer["evidence"]["reason"].startswith(tool.WAITS_ON_A2)


def test_a_measured_gate_whose_fault_stays_green_fails(monkeypatch):
    tool = _tool()
    monkeypatch.setattr(tool, "pinned_gate", lambda dep, gate, faults=(): {"status": "pass", "evidence": {}})
    answer = tool.measured_gate("bam-fb-arm", "A4")
    assert answer["status"] == "fail" and answer["evidence"]["controls"]["A4"]["caught"] is False


def test_a_measured_gate_passes_only_when_its_fault_turns_it_red(monkeypatch):
    tool = _tool()
    monkeypatch.setattr(tool, "pinned_gate", lambda dep, gate, faults=():
                        {"status": "fail" if faults else "pass", "evidence": {}})
    answer = tool.measured_gate("bam-fb-arm", "A3")
    assert answer["status"] == "pass" and answer["evidence"]["controls"]["A3"]["got"] == "fail"


def test_a_recipe_that_cannot_measure_stays_not_run_and_runs_no_control(monkeypatch):
    tool = _tool()
    calls = []

    def pinned(dep, gate, faults=()):
        calls.append(faults)
        return {"status": "not_run", "evidence": {"reason": "the full seven-drive pilot trace belongs to bam-fb-arm"}}

    monkeypatch.setattr(tool, "pinned_gate", pinned)
    answer = tool.measured_gate("fivebar-bench", "A4")
    assert answer["status"] == "not_run" and calls == [()]


def test_recorder_refuses_the_real_root(monkeypatch):
    monkeypatch.setenv("ROBOT_ACCEPTANCE", "/tmp/robot_acceptance")
    monkeypatch.setattr(sys, "argv", [str(TOOLS / "record_pilot_m2_acceptance.py")])
    with pytest.raises(SystemExit, match="twin run never goes in the real root"):
        runpy.run_path(str(TOOLS / "record_pilot_m2_acceptance.py"), run_name="__main__")


def test_recorder_selects_only_the_m2_tree_gates_and_never_homes():
    recorder = runpy.run_path(str(TOOLS / "record_pilot_m2_acceptance.py"))
    selected = {g for stage in recorder["STAGES"] for g in stage}
    assert selected == {"arm.servo.S4", "fivebar.servo.S4", "arm.A2", "fivebar.A2", "C2", "C4", "arm.A4", "fivebar.A4"}
    assert recorder["UNIT_GATES"] == ("A3",)
    bridge = recorder["Bridge"]("bam-fb-arm", "untagged:bam-fb-arm")
    assert bridge.home() is False and bridge.unit()["serial"] == "untagged:bam-fb-arm"
    # nothing is measured in bringup: robot_skills records not_run with this reason, never a fail
    assert bridge.motion_refused.startswith("waits on A2 deck-safe cold home (M2 owner)")
    assert "serial" not in recorder["Bridge"]().unit()  # the pilot's own run keeps Deployment DB's unit


def test_a_crashed_fault_run_is_not_a_caught_control(monkeypatch):
    tool = _tool()
    monkeypatch.setattr(tool, "pinned_gate", lambda dep, gate, faults=():
                        {"status": "fail", "evidence": {"error": "RuntimeError: "}} if faults else
                        {"status": "pass", "evidence": {}})
    answer = tool.measured_gate("bam-fb-arm", "A4")
    assert answer["status"] == "fail" and answer["evidence"]["controls"]["A4"]["caught"] is False
