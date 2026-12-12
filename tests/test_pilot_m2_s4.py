"""servo.S4 on the pilot five-bar in sim: 5 cold homes from the same start, sigma (ddof 1) of each joint's homing zero against the
five-bar's own allocation, each joint judged alone, one failed joint fails its unit, and a pass needs both must-fail controls caught
on every drive. WHY (the roadmap coordinator, 2026-12-12): the fixed not_run "waits on A2" is replaced by the real S4."""

import importlib.util
import json
import math
import sys
from pathlib import Path

import pytest

TOOLS = Path(__file__).resolve().parents[1] / "tools"


def _load(name):
    spec = importlib.util.spec_from_file_location(name, TOOLS / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


ALLOC = {"j1": 0.527, "j2": 0.507, "c1": 0.543, "w1": 0.776, "w2": 0.853, "w3": 4.26, "claw": 2.82}


SOURCED = {j: "test source" for j in ALLOC}


def _receipt(tool, spread_mrad, *, zero=None, stop=None, missing=(), unsourced=()):
    """A receipt whose homes put each joint's zeros at +-spread (sigma of [-a,-a/2,0,a/2,a] = a * sqrt(0.625))."""
    zero, stop = zero or {}, stop or {}
    rows = []
    for condition, spreads in (("nominal", spread_mrad), ("zero_noise", zero), ("stop_breaks_allocation", stop)):
        for k, f in enumerate((-1.0, -0.5, 0.0, 0.5, 1.0)):
            frame = {j: math.degrees(f * spreads.get(j, 0.0) / 1000.0 / math.sqrt(0.625)) for j in ALLOC}
            rows.append({"condition": condition, "repeat": k, "status": "done", "frame_error_deg": frame})
    table = {"mrad": {f"{tool.JOINT_UNIT[j]}/{j}": v for j, v in ALLOC.items() if j not in missing}, "source": "test"}
    return {"schema": tool.SCHEMA, "stamp": "t", "recipe": "r", "allocation": table, "controls": {"zero_noise": "z",
            "stop_breaks_allocation": "s"}, "draws": {}, "left_out": {}, "homes": rows,
            "lever": {"pick": {"lever_worst_m_per_rad": dict.fromkeys(ALLOC, 0.5)}},
            "sourced_noise": {j: (None if j in unsourced else v) for j, v in SOURCED.items()},
            "joints": tool.score(rows, table, {j: (None if j in unsourced else v) for j, v in SOURCED.items()})}


def test_sigma_is_ddof_1_in_mrad_and_needs_five_homes():
    tool = _load("pilot_m2_s4")
    assert tool.spread_mrad([0.0, 0.0, 0.0, 0.0]) is None
    assert tool.spread_mrad([math.degrees(v / 1000) for v in (-1, -0.5, 0, 0.5, 1)]) == pytest.approx(math.sqrt(0.625))


def test_a_unit_passes_only_within_its_allocation_with_both_controls_caught_on_every_drive():
    tool = _load("pilot_m2_s4")
    big = {j: 3 * a for j, a in ALLOC.items()}
    receipt = _receipt(tool, {j: 0.5 * a for j, a in ALLOC.items()}, zero=big, stop=big)
    answer = tool.answer_from(receipt, tool.UNIT_DRIVES["bam-fb-arm"])
    assert answer["status"] == "pass"
    assert answer["evidence"]["measured_drives"] == ["w1", "w2", "w3"]
    assert all(c["caught"] and c["drives"] == ["w1", "w2", "w3"] for c in answer["evidence"]["controls"].values())


def test_one_joint_over_its_allocation_fails_its_unit_and_only_its_unit():
    tool = _load("pilot_m2_s4")
    big = {j: 3 * a for j, a in ALLOC.items()}
    spreads = {j: 0.5 * a for j, a in ALLOC.items()} | {"j2": 2.0 * ALLOC["j2"]}
    receipt = _receipt(tool, spreads, zero=big, stop=big)
    fivebar = tool.answer_from(receipt, tool.UNIT_DRIVES["fivebar-bench"])
    assert fivebar["status"] == "fail" and "j2" in fivebar["evidence"]["reason"]
    assert tool.answer_from(receipt, tool.UNIT_DRIVES["bam-fb-arm"])["status"] == "pass"


def test_must_fail_a_control_that_does_not_turn_a_drive_red_fails_the_unit():
    tool = _load("pilot_m2_s4")
    big = {j: 3 * a for j, a in ALLOC.items()}
    receipt = _receipt(tool, {j: 0.5 * a for j, a in ALLOC.items()}, zero=big | {"w3": 0.1 * ALLOC["w3"]}, stop=big)
    answer = tool.answer_from(receipt, tool.UNIT_DRIVES["bam-fb-arm"])
    assert answer["status"] == "fail"
    assert answer["evidence"]["controls"]["zero_noise"]["missed_on"] == ["w3"]


def test_a_drive_without_an_allocation_of_record_is_not_run_never_pass():
    tool = _load("pilot_m2_s4")
    big = {j: 3 * a for j, a in ALLOC.items()}
    receipt = _receipt(tool, {j: 0.5 * a for j, a in ALLOC.items()}, zero=big, stop=big, missing=("claw",))
    assert tool.answer_from(receipt, ("j1", "j2", "c1", "w1", "w2", "w3", "claw"))["status"] == "not_run"


def test_no_receipt_is_not_run(tmp_path, monkeypatch):
    tool = _load("pilot_m2_s4")
    monkeypatch.setattr(tool, "RECEIPTS", tmp_path)
    assert tool.answer(("j1",))["status"] == "not_run"


def test_the_pilot_and_north_shore_s4_read_the_receipt_not_a_fixed_not_run(tmp_path, monkeypatch):
    tool = _load("pilot_m2_s4")
    big = {j: 3 * a for j, a in ALLOC.items()}
    (tmp_path / "20261212T000000Z.json").write_text(json.dumps(_receipt(tool, {j: 0.5 * a for j, a in ALLOC.items()},
                                                                        zero=big, stop=big)))
    monkeypatch.setenv("PILOT_M2_S4_RECEIPTS", str(tmp_path))
    for name in ("pilot_m2_s4", "pilot_m2_acceptance", "north_shore_m2_acceptance"):
        sys.modules.pop(name, None)
    pilot = _load("pilot_m2_acceptance")
    monkeypatch.setattr(pilot, "_servo_tool", lambda: type("T", (), {"slot_of_record": staticmethod(
        lambda slot: {"deployment": {"arm": "bam-fb-arm", "fivebar": "fivebar-bench"}[slot]})}))
    arm = pilot.run_gate("arm.servo.S4")
    assert arm["status"] == "pass" and arm["evidence"]["measured_drives"] == ["w1", "w2", "w3"]
    assert pilot.run_gate("fivebar.servo.S4")["evidence"]["measured_drives"] == ["j1", "j2", "c1"]
    assert pilot.unit_gate("fivebar-bench", "S4")["evidence"]["measured_drives"] == ["j1", "j2", "c1"]
    north = _load("north_shore_m2_acceptance")
    answer = north.run_gate(f"{north.ARM}.servo.S4")
    assert answer["status"] == "pass"
    assert answer["evidence"]["measured_drives"] == list(north.ARM_DRIVES)


def test_the_s4_bridge_homes_only_when_every_nominal_cold_home_passed_its_checks(tmp_path):
    tool = _load("pilot_m2_s4")
    ok = [{"condition": "nominal", "repeat": k, "status": "done", "checks": [{"name": "c", "passed": True}]} for k in range(5)]
    path = tmp_path / "r.json"
    path.write_text(json.dumps({"homes": ok}))
    assert tool.cold_home_reached(path)
    path.write_text(json.dumps({"homes": ok[:4] + [{**ok[4], "checks": [{"name": "c", "passed": False}]}]}))
    assert not tool.cold_home_reached(path)
    path.write_text(json.dumps({"homes": ok[:4] + [{"condition": "nominal", "repeat": 4, "refused": "no pose"}]}))
    assert not tool.cold_home_reached(path)
    assert not tool.cold_home_reached(None)


def test_a_joint_with_no_sourced_noise_is_not_run_never_a_pass_on_zero_sigma():
    """WHY (the roadmap coordinator, 2026-12-12): sigma ~ 0 from 'no noise modelled' is not repeatability."""
    tool = _load("pilot_m2_s4")
    big = {j: 3 * a for j, a in ALLOC.items()}
    receipt = _receipt(tool, dict.fromkeys(ALLOC, 0.0), zero=big, stop=big, unsourced=("j1",))
    assert receipt["joints"]["j1"]["status"] == "not_run"
    assert receipt["joints"]["j1"]["reason"] == "repeatability unmodelled: no sourced noise for j1"
    answer = tool.answer_from(receipt, tool.UNIT_DRIVES["fivebar-bench"])
    assert answer["status"] == "not_run"
    assert "repeatability unmodelled: no sourced noise for j1" in answer["evidence"]["reason"]
    assert answer["evidence"]["per_joint"]["j1"]["status"] == "not_run"
    assert receipt["joints"]["j2"]["status"] == "pass"  # a sourced joint is still scored


def test_a_failed_sourced_joint_still_fails_its_unit_beside_an_unmodelled_one():
    tool = _load("pilot_m2_s4")
    big = {j: 3 * a for j, a in ALLOC.items()}
    spreads = dict.fromkeys(ALLOC, 0.0) | {"j2": 2.0 * ALLOC["j2"]}
    receipt = _receipt(tool, spreads, zero=big, stop=big, unsourced=("j1",))
    answer = tool.answer_from(receipt, tool.UNIT_DRIVES["fivebar-bench"])
    assert answer["status"] == "fail" and "j2" in answer["evidence"]["reason"]
    assert "repeatability unmodelled: no sourced noise for j1" in answer["evidence"]["reason"]


def _home_module():
    return _load_controls("s4_home")


def _load_controls(name):
    spec = importlib.util.spec_from_file_location(name, TOOLS / "pilot_m2_controls" / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_repeatability_is_scored_within_one_documented_epoch_and_needs_five_homes():
    """WHY (the roadmap coordinator, 2026-12-12): one mechanical epoch; a boundary only where a documented event is; fewer than 5
    homes in the current epoch is not_run 'too few homes in the current build', never pass or fail."""
    home = _home_module()
    homes = [("2026-11-14T01:00:00Z", 0.0), ("2026-11-19T13:00:00Z", 0.4), ("2026-11-22T18:00:00Z", 240.0),
             ("2026-11-28T12:00:00Z", 237.0), ("2026-12-01T20:00:00Z", 236.0), ("2026-12-03T16:00:00Z", 237.0)]
    boundary = ("2026-11-22T17:04:48Z", "a documented reassembly")
    out = home.epoch_repeatability(homes, boundary)
    assert out["n"] == 4 and out["sigma_mrad"] is None
    assert out["not_run"].startswith("too few homes in the current build")
    assert out["boundary"] == boundary and "4" in out["not_run"]
    no_boundary = home.epoch_repeatability(homes, None)
    assert no_boundary["n"] == 6 and no_boundary["not_run"] is None and no_boundary["sigma_mrad"] > 100  # the jump stays in


def test_every_joints_epoch_boundary_cites_a_documented_event_or_none():
    home = _home_module()
    for joint, spec in home.EPOCHS.items():
        boundary = spec["boundary"]
        assert boundary is None or (boundary[0].startswith("2026-") and len(boundary[1]) > 20), joint


def test_a_too_few_homes_joint_is_not_run_with_that_reason_in_the_receipt_and_the_answer():
    tool = _load("pilot_m2_s4")
    big = {j: 3 * a for j, a in ALLOC.items()}
    receipt = _receipt(tool, dict.fromkeys(ALLOC, 0.0), zero=big, stop=big)
    rep = {j: {"source": "s", "not_run": None} for j in ALLOC} | {"j2": {"source": None,
                                                                           "not_run": "too few homes in the current build: 4"}}
    receipt["joints"] = tool.score(receipt["homes"], receipt["allocation"], rep)
    assert receipt["joints"]["j2"]["status"] == "not_run"
    assert receipt["joints"]["j2"]["reason"] == "too few homes in the current build: 4"
    answer = tool.answer_from(receipt, tool.UNIT_DRIVES["fivebar-bench"])
    assert answer["status"] == "not_run" and "too few homes in the current build" in answer["evidence"]["reason"]
