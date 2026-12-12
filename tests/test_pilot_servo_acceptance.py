"""Pilot cell M1's per-servo gates: each pilot slot measured on its own boards of record, controls inside the gate."""

import importlib.util
import runpy
import sys
from pathlib import Path

import pytest

TOOLS = Path(__file__).resolve().parents[1] / "tools"
LINKS = Path("/home/bam/bam_ws/src/dev/deployment-db/src/deployment_db/links.py")


def _tool():
    spec = importlib.util.spec_from_file_location("pilot_servo_acceptance", TOOLS / "pilot_servo_acceptance.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


needs_record = pytest.mark.skipif(not LINKS.is_file() or not Path("/home/bam/bam_ws/src/dev/bam_dev_pkgs").is_dir(),
                                  reason="Deployment DB links / bam_dev_pkgs not on this machine")


@needs_record
def test_each_slot_is_its_deployment_db_child_and_can_ids():
    tool = _tool()
    arm, fivebar = tool.slot_of_record("arm"), tool.slot_of_record("fivebar")
    assert (arm["deployment"], arm["can_ids"]) == ("bam-fb-arm", (14, 15, 16))
    assert (fivebar["deployment"], fivebar["can_ids"]) == ("fivebar-bench", (11, 12, 13))
    assert arm["adapter"] == fivebar["adapter"] == "0607623A"


@needs_record
def test_slot_driver_holds_only_the_slots_boards_from_its_own_record():
    tool = _tool()
    arm, fivebar = tool.SlotAcceptance("arm"), tool.SlotAcceptance("fivebar")
    assert sorted(arm.boards) == ["w1", "w2", "w3"]
    assert sorted(fivebar.boards) == ["c1", "j1", "j2"]
    assert all("bam-fb-arm/deployment.json" in b.sources["record"] for b in arm.boards.values())
    assert all("fivebar-bench/deployment.json" in b.sources["record"] for b in fivebar.boards.values())


@needs_record
def test_a_fault_outside_the_slot_is_refused():
    tool = _tool()
    with pytest.raises(ValueError):
        tool.SlotAcceptance("arm", faults=("j2.S3",))
    with pytest.raises(ValueError):
        tool.SlotAcceptance("arm", faults=("A1",))  # A1's swap is J2 <-> C1: not on the wrist


def test_a_blind_control_fails_the_gate_and_not_run_stays_not_run():
    tool = _tool()
    caught = {"x": {"caught": True}}
    blind = {"x": {"caught": False}}
    assert tool.with_controls("pass", {}, caught)["status"] == "pass"
    assert tool.with_controls("pass", {}, blind)["status"] == "fail"
    assert tool.with_controls("partial", {}, blind)["status"] == "fail"
    # WHY: an unmeasured gate stays not_run; its unmeasurable controls never turn it into a verdict
    assert tool.with_controls("not_run", {"reason": "r"}, blind)["status"] == "not_run"


def test_unknown_gate_is_not_run():
    tool = _tool()
    assert tool.run_gate("arm.servo.S9")["status"] == "not_run"
    assert tool.run_gate("belt.servo.S1")["status"] == "not_run"


def test_recorder_refuses_the_real_root(monkeypatch):
    monkeypatch.setenv("ROBOT_ACCEPTANCE", "/tmp/robot_acceptance")
    monkeypatch.setattr(sys, "argv", [str(TOOLS / "record_pilot_servo_acceptance.py")])
    with pytest.raises(SystemExit, match="twin run never goes in the real root"):
        runpy.run_path(str(TOOLS / "record_pilot_servo_acceptance.py"), run_name="__main__")


def test_recorder_runs_only_the_per_servo_gates_and_never_c1():
    recorder = runpy.run_path(str(TOOLS / "record_pilot_servo_acceptance.py"))
    selected = {g for stage in recorder["STAGES"] for g in stage}
    assert selected == {"arm.servo.S1", "fivebar.servo.S1", "fivebar.servo.S2", "fivebar.A1", "arm.servo.S3",
                        "fivebar.servo.S3", "arm.servo.S5", "fivebar.servo.S5"}
