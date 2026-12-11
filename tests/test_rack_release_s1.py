"""S1 on the installed rack's GENUINE release images (rack_acceptance backend="release", rack_release_image.py).

Fast rows: the measured inputs and the absent-record control (no readback row -> erased OTP -> the uuid row can only
fail). Slow rows (Renode + both boards' platforms): nominal S1 of both slots on one simulated bus, and each S1 fault
red. Run: uv run --project /home/bam/driver_moteus --with pyelftools --with pytest pytest -q tests/test_rack_release_s1.py
"""

import importlib.util
import uuid
from pathlib import Path

import pytest

from driver_moteus import rack_release_image as rri

HAVE_READBACK = rri.READBACK.exists()
SLOW = pytest.mark.skipif(not (HAVE_READBACK and importlib.util.find_spec("elftools")
                               and Path("/archive/datasets/bam_rig/pendulum_m1_sim/renode").is_dir()
                               and "moteus-r4.11" in rri.PLATFORMS),
                          reason="needs the readback, Renode, pyelftools and the r4.11 platform")


@pytest.mark.skipif(not HAVE_READBACK, reason="needs the 2026-12-11 identity readback")
def test_measured_inputs_come_from_the_readback_not_the_record():
    wrist = rri.measured_board("272813EF", 15)
    shoulder = rri.measured_board("272813EF", 11)
    assert (wrist.model, wrist.uuid, wrist.sw_version) == ("moteus-c1", "3d5b7053-3d4b-4ec5-82a6-5e78b8e27973", "1.1.2")
    assert (shoulder.model, shoulder.hw_version) == ("moteus-r4.11", "family 0 hwrev 8")
    assert wrist.source == str(rri.READBACK) and len(wrist.source_sha256) == 64


@pytest.mark.skipif(not HAVE_READBACK, reason="needs the 2026-12-11 identity readback")
def test_absent_record_gives_an_erased_otp():
    missing = rri.measured_board("272813EF", 99)
    assert missing.uuid is None and missing.model is None
    assert rri._otp(missing.uuid) == b"\xff" * 16  # fw/uuid.cc then keeps the config's (zero) uuid: the row fails
    assert rri._otp("3d5b7053-3d4b-4ec5-82a6-5e78b8e27973") == uuid.UUID("3d5b7053-3d4b-4ec5-82a6-5e78b8e27973").bytes


@pytest.fixture(scope="module")
def acceptance():
    from driver_moteus import rack_acceptance

    return rack_acceptance


@SLOW
@pytest.mark.parametrize("slot", ["shoulder_pendulum", "wrist_pendulum"])
def test_nominal_s1_passes_on_both_release_images_on_one_bus(acceptance, slot):
    answer = acceptance.RackTwinAcceptance(backend="release").run_gate(f"{slot}.servo.S1")
    rows = {m["name"]: m["outcome"] for m in answer["measurements"]}
    assert answer["status"] == "pass", answer["evidence"]
    assert all(outcome == "pass" for outcome in rows.values())
    assert set(answer["evidence"]["boards"]) == {"shoulder_pendulum", "wrist_pendulum"}


@SLOW
@pytest.mark.parametrize("kind,row", [("S1", "answered_on_can_id"), ("S1.uuid", "board_uuid_vs_record"),
                                      ("S1.image", "firmware_of_record_1.1.2_657b5c5")])
def test_each_s1_fault_turns_its_row_red(acceptance, kind, row):
    answer = acceptance.RackTwinAcceptance(faults=(f"wrist_pendulum.servo.{kind}",), backend="release").run_gate(
        "wrist_pendulum.servo.S1")
    assert answer["status"] == "fail"
    assert {m["name"]: m["outcome"] for m in answer["measurements"]}[row] == "fail"


def test_release_backend_answers_only_s1_and_s2(acceptance):
    answer = acceptance.RackTwinAcceptance(backend="release").run_gate("wrist_pendulum.servo.S3")
    assert answer["status"] == "not_run" and "S1 and S2 only" in answer["evidence"]["reason"]


@SLOW
def test_wrong_straps_in_the_shoulder_slot_fail_the_detected_board_row(acceptance, monkeypatch):
    """Control (driver-moteus-d8): the shoulder's measured r4.11 run on the c1 platform (c1 straps) -- same image,
    same OTP and config inputs -- must read family 2 hwrev 0, not the measured family 0 hwrev 8."""
    monkeypatch.setitem(rri.PLATFORMS, "moteus-r4.11", rri.PLATFORMS["moteus-c1"])
    answer = acceptance.RackTwinAcceptance(backend="release").run_gate("shoulder_pendulum.servo.S1")
    rows = {m["name"]: (m["value"], m["outcome"]) for m in answer["measurements"]}
    assert rows["detected_board_vs_readback"] == ("family 2 hwrev 0", "fail") and answer["status"] == "fail"
