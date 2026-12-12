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


def _fake_recipe(caught):
    """pinned_gate stand-in: nominal passes; a control is red when ``caught[name]`` (J2 = the recipe's fault)."""
    def pinned(dep, gate, faults=(), joint="", degrees=1.0):
        name = "J2" if faults else joint
        if not name:
            return {"status": "pass", "evidence": {}}
        return {"status": "fail" if caught[name] else "pass", "evidence": {}}
    return pinned


def test_the_seven_drive_result_names_its_drives_and_one_control_per_slot(monkeypatch):
    tool = _tool()
    monkeypatch.delenv("PILOT_M2_RUN", raising=False)
    monkeypatch.setattr(tool, "pinned_gate", _fake_recipe({"J2": True, "W2": False}))
    answer = tool.seven_drive_gate("A4")
    evidence = answer["evidence"]
    assert answer["status"] == "pass"  # the measurement itself; robot_skills judges each slot's credit
    assert set(evidence["measured_drives"]) >= {"j1", "j2", "c1", "w1", "w2", "w3"}
    assert evidence["controls"]["J2"]["drives"] == ["j2"] and evidence["controls"]["J2"]["caught"] is True
    assert evidence["controls"]["W2"]["drives"] == ["w2"] and evidence["controls"]["W2"]["caught"] is False


def test_a_measurement_no_control_can_turn_red_fails(monkeypatch):
    tool = _tool()
    monkeypatch.delenv("PILOT_M2_RUN", raising=False)
    monkeypatch.setattr(tool, "pinned_gate", _fake_recipe({"J2": False, "W2": False}))
    assert tool.seven_drive_gate("A3")["status"] == "fail"


def test_a_crashed_control_is_not_caught(monkeypatch):
    tool = _tool()
    monkeypatch.delenv("PILOT_M2_RUN", raising=False)
    monkeypatch.setattr(tool, "pinned_gate", lambda dep, gate, faults=(), joint="", degrees=1.0:
                        {"status": "fail", "evidence": {"error": "RuntimeError: "}} if (faults or joint) else
                        {"status": "pass", "evidence": {}})
    answer = tool.seven_drive_gate("A4")
    assert not any(c["caught"] for c in answer["evidence"]["controls"].values()) and answer["status"] == "fail"


def test_a_recipe_that_cannot_measure_stays_not_run_and_runs_no_control(monkeypatch):
    tool = _tool()
    monkeypatch.delenv("PILOT_M2_RUN", raising=False)
    calls = []

    def pinned(dep, gate, faults=(), joint="", degrees=1.0):
        calls.append((faults, joint))
        return {"status": "not_run", "evidence": {"reason": "inputs unavailable"}}

    monkeypatch.setattr(tool, "pinned_gate", pinned)
    answer = tool.seven_drive_gate("A4")
    assert answer["status"] == "not_run" and calls == [((), "")]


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


def test_every_control_is_a_re_simulation_and_the_result_is_provisional(monkeypatch):
    """WHY (the roadmap coordinator, 2026-12-11): no control may edit a recorded trace or perturb the result after the
    fit; and the receipts rest on unpublished df6189a."""
    tool = _tool()
    assert all(c["type"].startswith("re-simulation") for gate in tool.CONTROLS.values() for c in gate.values())
    assert not (TOOLS / "pilot_m2_controls" / "a4_joint_zero.py").exists()  # the trace-shift control is gone
    monkeypatch.delenv("PILOT_M2_RUN", raising=False)
    monkeypatch.setattr(tool, "pinned_gate", _fake_recipe({"J2": True, "W2": True}))
    assert "df6189a" in tool.seven_drive_gate("A3")["evidence"]["provisional"]


def test_arm_a4_control_is_the_smallest_caught_w2_offset_and_says_plus_one_is_blind(monkeypatch):
    """WHY (the roadmap coordinator, 2026-12-11): W2 +1 deg re-flown is NOT caught by A4 (3.81 mm <= 5 mm); the control
    is the smallest caught offset of the committed sweep, and the receipt says so, so a pass never hides the blindness."""
    tool = _tool()
    sweep = json.loads((TOOLS / "pilot_m2_controls" / "a4_w2_sweep.json").read_text())
    smallest = min(r["w2_zero_deg"] for r in sweep["sweep"] if r["caught"] and r["w2_zero_deg"] > 0)
    w2 = tool.CONTROLS["A4"]["W2"]
    assert w2["degrees"] == smallest == 1.5
    assert all(not r["caught"] for r in sweep["sweep"] if abs(r["w2_zero_deg"]) == 1)
    assert "+1.5" in w2["control"] and "NOT caught" in w2["control"] and "3.81 mm" in w2["control"]
    monkeypatch.delenv("PILOT_M2_RUN", raising=False)
    monkeypatch.setattr(tool, "pinned_gate", _fake_recipe({"J2": True, "W2": True}))
    evidence = tool.seven_drive_gate("A4")["evidence"]
    assert evidence["controls"]["W2"]["control"] == w2["control"]
    assert evidence["a4_wrist_blindness"]["smallest_caught_deg"]["plus"] == 1.5


def test_unit_s6_reads_the_newest_unit_twin_receipt_over_the_units_own_drives(tmp_path, monkeypatch):
    """servo.S6 of each slot unit = sim2real.hardware.fivebar_unit_s6 over THAT unit's boards (Deployment DB Slot.drives),
    read from the newest versioned receipt; no receipt -> not_run naming where it looked."""
    tool = _tool()
    old, new = tmp_path / "a", tmp_path / "b"
    old.mkdir(), new.mkdir()
    (old / "2026-12-12T06-00-00.000000Z.json").write_text("{}")
    (new / "2026-12-12T07-00-00.000000Z.json").write_text("{}")
    monkeypatch.setattr(tool, "UNIT_S6_RECEIPTS", f"{old}{tool.os.pathsep}{new}")
    calls = []

    def answer(receipt, drives):
        calls.append((Path(receipt).name, tuple(drives)))
        return {"status": "pass", "evidence": {"measured_drives": list(drives)}}

    monkeypatch.setattr(tool, "_s6_answer", answer)
    assert tool.unit_gate("bam-fb-arm", "S6")["status"] == "pass"
    assert tool.unit_gate("fivebar-bench", "S6")["evidence"]["unit_deployment"] == "fivebar-bench"
    assert calls == [("2026-12-12T07-00-00.000000Z.json", ("w1", "w2", "w3")),
                     ("2026-12-12T07-00-00.000000Z.json", ("j1", "j2", "c1"))]
    monkeypatch.setattr(tool, "UNIT_S6_RECEIPTS", str(tmp_path / "none"))
    missing = tool.unit_gate("bam-fb-arm", "S6")
    assert missing["status"] == "not_run" and "no unit-twin S6 receipt" in missing["evidence"]["reason"]


def test_recorder_records_each_units_servo_s6_without_the_units_serial():
    """The pilot reads arm.servo.S6 from bam-fb-arm's arm tree, which reads servo.S6 from bam-fb-arm/servo: the recorder
    ticks that servo child first, with no serial (a serial would make it the unit's newest result and hide A3)."""
    recorder = runpy.run_path(str(TOOLS / "record_pilot_m2_acceptance.py"))
    assert recorder["SERVO_GATES"] == ("S6",)
    assert "serial" not in recorder["Bridge"]("bam-fb-arm").unit()
