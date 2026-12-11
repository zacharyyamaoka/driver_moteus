"""Five-bar M1 gates on the firmware twin (driver_moteus.fivebar_acceptance): each deployment's boards of record (folder +
records at bam_dev_pkgs origin/main) on one shared twin bus, no nominal gate fails, every gate's own physical fault turns
it red, and what the twin cannot show (firmware of record, undeclared config keys, output_sign -1) is never a pass.
"""

from __future__ import annotations

import subprocess

import pytest

pytest.importorskip("robot_models")
pytest.importorskip("robot_msgs.control.hardware_folder")

from driver_moteus.fivebar_acceptance import (  # noqa: E402
    BAM_DEV_PKGS, REV, FiveBarTwinAcceptance, controls, read_arm,
)


def _has_rev() -> bool:
    try:
        subprocess.run(["git", "-C", str(BAM_DEV_PKGS), "rev-parse", "--verify", REV], check=True, capture_output=True)
        return True
    except (OSError, subprocess.CalledProcessError):
        return False


pytestmark = pytest.mark.skipif(not _has_rev(), reason=f"bam_dev_pkgs {REV} not on this machine")


def test_inventory_is_each_deployments_own():
    arm, _ = read_arm("bam-fb-arm")
    bench, _ = read_arm("fivebar-bench")
    assert {j: b.can_id for j, b in arm.items()} == {"j1": 11, "j2": 12, "c1": 13, "w1": 14, "w2": 15, "w3": 16,
                                                     "claw": 17}
    assert {j: b.can_id for j, b in bench.items()} == {"j1": 11, "j2": 12, "c1": 13, "claw": 17}
    assert {b.adapter_serial for b in arm.values()} == {"0607623A"}
    # the post-swap (2026-11-22) boards: J2 is d9ec7ed3, C1 is 192551cb
    assert arm["j2"].uuid.startswith("d9ec7ed3") and arm["c1"].uuid.startswith("192551cb")
    assert {j: b.image for j, b in arm.items()} == {"j1": "r4.11", "j2": "r4.11", "c1": "r4.11", "w1": "c1",
                                                    "w2": "c1", "w3": "c1", "claw": "c1"}


@pytest.mark.parametrize("gate", ["servo.S1", "servo.S2", "A1", "servo.S3", "servo.S5"])
def test_no_nominal_gate_fails_and_none_overclaims(gate):
    answer = FiveBarTwinAcceptance("fivebar-bench").run_gate(gate)
    assert answer["status"] in ("pass", "partial"), answer
    if answer["status"] == "partial":
        assert answer["evidence"].get("reason"), "a partial says why"
    names = {m["name"]: m["outcome"] for m in answer["measurements"]}
    if gate == "servo.S1":
        assert all(o == "not_run" for n, o in names.items() if "firmware of record" in n)
    if gate == "servo.S3":  # both output_sign configurations judged and passing: j1 -1, j2 +1
        assert answer["status"] == "pass"
        row = "{}: sign joint/encoder vs record output_sign"
        assert names[row.format("j1")] == "pass" and names[row.format("j2")] == "pass"
        signs = {m["name"].split(":")[0]: m["value"] for m in answer["measurements"] if "output_sign" in m["name"]}
        assert signs["j1"] == -1 and signs["j2"] == 1


def test_the_wrist_boards_undeclared_limits_read_not_run():
    answer = FiveBarTwinAcceptance("bam-fb-arm").run_gate("servo.S2")
    assert answer["status"] == "partial"
    assert set(answer["evidence"]["keys_not_declared"]) == {"w1", "w2", "w3", "claw"}


@pytest.mark.parametrize("gate", ["servo.S1", "servo.S2", "A1"])
def test_every_identity_fault_turns_its_gate_red(gate):
    result = controls("fivebar-bench", (gate,))
    assert result["rows"] and result["ok"], [r for r in result["rows"] if not r["control_red"]]


@pytest.mark.parametrize("fault", ["c1.S3", "j2.S3", "claw.S5"])  # S3 red on a -1 and a +1 board
def test_a_motion_fault_turns_its_gate_red(fault):
    gate = "servo." + fault.split(".")[1]
    answer = FiveBarTwinAcceptance("fivebar-bench", faults=(fault,)).run_gate(gate)
    assert answer["status"] == "fail"
    joint = fault.split(".")[0]
    assert any(m["outcome"] == "fail" and m["name"].startswith(joint + ":") for m in answer["measurements"])


def test_an_unknown_fault_or_joint_is_refused():
    with pytest.raises(ValueError):
        FiveBarTwinAcceptance("fivebar-bench", faults=("w1.S2",))  # w1 is not on fivebar-bench
    with pytest.raises(ValueError):
        FiveBarTwinAcceptance("bam-fb-arm", faults=("j1.S9",))
