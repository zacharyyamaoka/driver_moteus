"""Five-bar M3 A5 (speed ladder) and A6 (claw cycles) read from sim2real's simulation receipts, never computed here.

The receipt's own verdict is the gate's status; a receipt that is missing or fails its own hash check reads not_run, and
a deployment with no receipt of its own (bam-fb-arm A6, fivebar-bench A5) reads not_run with the reason.
"""

from __future__ import annotations

import importlib.util
import json
import os
import shutil
from pathlib import Path

import pytest

from driver_moteus.fivebar_acceptance import main, receipt_gate

A5_ARM = Path.home() / ".local/share/sim2real/fivebar-a5/bam-fb-arm-0f59dabe9599.json"
A6_BENCH = Path.home() / ".local/share/sim2real/fivebar-a6/fivebar-bench-7b8067b02c3d.json"
needs = pytest.mark.skipif(not (A5_ARM.exists() and A6_BENCH.exists()), reason="the sim2real A5/A6 receipts are not here")


@needs
def test_a5_arm_records_fail_from_the_real_receipt(tmp_path):
    pinned = tmp_path / A5_ARM.name
    shutil.copy(A5_ARM, pinned)
    answer = receipt_gate("bam-fb-arm", "A5", folders=(tmp_path,))
    assert answer["status"] == "fail"
    ev = answer["evidence"]
    assert ev["receipt"] == str(pinned) and ev["receipt_schema"] == "sim2real/fivebar-a5/1"
    assert ev["simulated"] is True and ev["provisional"] is True and ev["receipt_stamp"]
    assert ev["recipe_sha256"].startswith("b5ba0e04") and ev["deployment_commit"].startswith("592b1f9f")
    rungs = {m["name"]: m for m in answer["measurements"]}
    assert [rungs[f"rung {f:g}: peak tracking error"]["outcome"] for f in (0.1, 0.25, 0.5, 0.75)] == \
        ["pass", "pass", "pass", "fail"]
    assert rungs["rung 0.75: peak tracking error"]["value"] == pytest.approx(3.499, abs=1e-3)
    assert rungs["rung 0.75: peak tracking error"]["high"] == pytest.approx(2.865, abs=1e-3)
    assert rungs["rung 1: peak tracking error"]["outcome"] == "not_run"
    controls = {c["name"]: c for c in ev["controls"]}
    assert controls["J2 kp halved"]["caught"] and controls["J2 kp halved"]["failed_at"] == 0.5
    assert controls["45 V source"]["caught"] and controls["45 V source"]["failed_at"] == 0.1
    assert any("1.0" in item for item in ev["not_covered"])


@needs
def test_a6_bench_records_pass_provisional_with_what_it_does_not_cover():
    answer = receipt_gate("fivebar-bench", "A6")
    assert answer["status"] == "pass"
    ev = answer["evidence"]
    assert ev["receipt"] == str(A6_BENCH) and ev["receipt_schema"] == "sim2real/fivebar-a6/1"
    assert ev["simulated"] is True and ev["provisional"] is True
    rows = {m["name"]: m for m in answer["measurements"]}
    assert rows["stops contact-confirmed (of 200)"]["value"] == 200
    assert all(c["caught"] for c in ev["controls"]) and len(ev["controls"]) == 2
    covered = " ".join(ev["not_covered"])
    assert "stale" in covered and "11-13" in covered and "5 deg" in covered


@needs
def test_a_tampered_receipt_copy_reads_not_run(tmp_path):
    copy = tmp_path / A6_BENCH.name
    shutil.copy(A6_BENCH, copy)
    raw = bytearray(copy.read_bytes())
    at = raw.index(b'"exchanges": 66000') + len(b'"exchanges": ')
    raw[at] = ord("7")  # one byte: 66000 -> 76000
    copy.write_bytes(bytes(raw))
    answer = receipt_gate("fivebar-bench", "A6", folders=(tmp_path,))
    assert answer["status"] == "not_run"
    assert "hash" in answer["evidence"]["reason"]


def test_no_receipt_of_its_own_reads_not_run(tmp_path):
    arm_a6 = receipt_gate("bam-fb-arm", "A6", folders=(tmp_path,))
    assert arm_a6["status"] == "not_run"
    assert arm_a6["evidence"]["reason"] == ("no independent full-arm A6 run; the fivebar-bench CAN17 jaw receipt does "
                                            "not cover the arm")
    assert receipt_gate("fivebar-bench", "A5", folders=(tmp_path,))["status"] == "not_run"


def test_the_recorder_runs_the_performance_stage_in_a_chosen_python():
    path = Path(__file__).resolve().parents[1] / "tools" / "record_fivebar_acceptance.py"
    spec = importlib.util.spec_from_file_location("record_fivebar_acceptance", path)
    recorder = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(recorder)
    assert recorder.STAGES["performance"] == ("A5", "A6")
    assert recorder.python_of("/x/bin/python") == Path("/x/bin/python")


@needs
def test_a_receipt_with_no_status_reads_not_run(tmp_path):
    """Even with every hash re-made to match, a receipt without its own verdict is never read as one."""
    import hashlib

    data = json.loads(A6_BENCH.read_bytes())
    del data["status"]
    raw = json.dumps(data, indent=2).encode()
    (tmp_path / f"fivebar-bench-{hashlib.sha256(raw).hexdigest()[:12]}.json").write_bytes(raw)
    answer = receipt_gate("fivebar-bench", "A6", folders=(tmp_path,))
    assert answer["status"] == "not_run" and "status" in answer["evidence"]["reason"]



A6_ARM = Path.home() / ".local/share/sim2real/fivebar-a6/bam-fb-arm-b629afc60c13.json"
DRAFT_ARM_A6 = Path.home() / ".local/share/sim2real/fivebar-a6/bam-fb-arm-41847a4505a0.json"
needs_arm = pytest.mark.skipif(not (A6_ARM.exists() and DRAFT_ARM_A6.exists()),
                               reason="the full-arm A6 receipt and its draft are not here")


@needs_arm
def test_a6_arm_records_fail_from_the_reissued_receipt(capsys):
    assert main(["gate", "bam-fb-arm", "A6"]) == 0
    answer = json.loads(capsys.readouterr().out.strip().splitlines()[-1])
    assert answer["status"] == "fail"
    ev = answer["evidence"]
    assert ev["receipt"] == str(A6_ARM) and ev["simulated"] is True and ev["provisional"] is True
    assert ev["stock_board_span_deg"] == pytest.approx(77.34, abs=0.01) and ev["reference_deg"] == pytest.approx(85.76, abs=0.01)
    assert "candidate draft 41847a4505a0 not scored" in ev["not_covered"]


@needs_arm
def test_a_draft_beside_the_real_receipt_is_ignored_even_when_newer(tmp_path):
    real, draft = tmp_path / A6_ARM.name, tmp_path / DRAFT_ARM_A6.name
    shutil.copy(A6_ARM, real)
    shutil.copy(DRAFT_ARM_A6, draft)
    os.utime(real, (1_000_000_000, 1_000_000_000))  # the draft is the newest file
    answer = receipt_gate("bam-fb-arm", "A6", folders=(tmp_path,))
    assert answer["status"] == "fail" and answer["evidence"]["receipt"] == str(real)
    assert answer["evidence"]["skipped_drafts"] == ["candidate draft 41847a4505a0 not scored"]


@needs_arm
def test_a_draft_alone_reads_not_run(tmp_path):
    shutil.copy(DRAFT_ARM_A6, tmp_path / DRAFT_ARM_A6.name)
    answer = receipt_gate("bam-fb-arm", "A6", folders=(tmp_path,))
    assert answer["status"] == "not_run" and "schema/status" in answer["evidence"]["reason"]


@pytest.mark.parametrize("mutation", ["none", "empty", "missing", "duplicate", "fault", "tracking", "voltage", "samples"])
def test_passing_a5_requires_complete_consistent_rungs(tmp_path, mutation):
    import hashlib

    trace = tmp_path / "trace"
    trace.write_bytes(b"test trace")
    rows = [dict(factor=speed, peak_deg=1.0, per_axis_deg={"j2": 1.0}, bus_model_v=36.5,
                 tracking="SUCCESS", bus="SUCCESS", fault=False, samples=2,
                 trace=str(trace), trace_sha256=hashlib.sha256(trace.read_bytes()).hexdigest())
            for speed in (0.1, 0.25, 0.5, 0.75, 1.0)]
    if mutation == "empty":
        rows.clear()
    elif mutation == "missing":
        rows.pop()
    elif mutation == "duplicate":
        rows.append(rows[-1])
    elif mutation == "fault":
        rows[-1]["fault"] = True
    elif mutation == "tracking":
        rows[-1]["peak_deg"] = 4.0
    elif mutation == "voltage":
        rows[-1]["bus"] = "FAILURE"
    elif mutation == "samples":
        rows[-1]["samples"] = 0
    data = dict(schema="sim2real/fivebar-a5/1", gate="A5", deployment="bam-fb-arm", status="pass",
                tracking_limit_rad=.05, nominal=rows)
    raw = json.dumps(data).encode()
    (tmp_path / f"bam-fb-arm-{hashlib.sha256(raw).hexdigest()[:12]}.json").write_bytes(raw)
    answer = receipt_gate("bam-fb-arm", "A5", folders=(tmp_path,))
    assert answer["status"] == ("pass" if mutation == "none" else "not_run")
