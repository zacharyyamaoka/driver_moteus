"""Pilot cell M1 gate C1 on a whole-deployment twin (driver_moteus.pilot_cell_acceptance): every device of record of
bam_fb_pilot_nov_28_2026 in its typed robot_components component, all in ONE like_keras Deployment, each answering its
identity + one readback, matched against the identity of record.

Frozen before the implementation (2026-12-10, lane "Pilot cell M1 · gate C1 on a whole-deployment twin").

- nominal: no device fails; what the twin cannot identify (OBSBOT, FS-19S, lamps) and what has no driver or recording
  (feeder belt) is never a pass, so C1 reads partial; the mini PC has separate archived evidence;
- the required negative control: the belt unplugged (CAN 51 absent from its twin bus) turns C1 red;
- cheap controls: the belt board flashed to the wrong CAN id, the overhead D435 answering the side camera's serial.

Amended 2026-12-10 (lane "identity queries"): the OBSBOT (its USB descriptor) and the FS-19S (GetModel / GetSN) now answer
an identity, so they are judged identity + readback and pass; each gets a wrong-identity control. The lamps' path has no
identity query at all (driver_iot_relay LightPart.identity(): every field unknown), so they stay partial and C1 with them.

Twins only. Needs the other drivers' sources (~/<driver>/src) and robot_components with a robot_msgs that has
SwitchCommand, so it runs in robot_components' environment:

    env -u VIRTUAL_ENV /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- \
        uv run --no-sync --frozen --directory /home/bam/robot_components --with moteus \
        env PYTHONPATH=/home/bam/driver_moteus/src python -m pytest -q /home/bam/driver_moteus/tests/test_pilot_cell_acceptance.py
"""

from __future__ import annotations

import importlib.util
import subprocess

import pytest

pytest.importorskip("robot_components")
pytest.importorskip("like_keras")

from driver_moteus.fivebar_acceptance import BAM_DEV_PKGS, REV  # noqa: E402
from driver_moteus import pilot_cell_acceptance as pilot  # noqa: E402


def _has_rev() -> bool:
    try:
        subprocess.run(["git", "-C", str(BAM_DEV_PKGS), "rev-parse", "--verify", REV], check=True, capture_output=True)
        return True
    except (OSError, subprocess.CalledProcessError):
        return False


pilot.add_driver_sources()
MISSING = [p for p in ("driver_realsense", "driver_obsbot", "driver_hikrobot", "driver_chnspec", "driver_iot_relay")
           if importlib.util.find_spec(p) is None]
pytestmark = [pytest.mark.skipif(not _has_rev(), reason=f"bam_dev_pkgs {REV} not on this machine"),
              pytest.mark.skipif(bool(MISSING), reason=f"driver sources missing: {MISSING}")]

BOARDS = ("j1", "j2", "c1", "w1", "w2", "w3", "claw")


@pytest.fixture(scope="module")
def nominal():
    return pilot.PilotCellTwinAcceptance().run_c1()


def test_the_record_names_every_device_of_the_cell():
    devices, _ = pilot.read_record()
    assert set(devices) == {"arm_adapter", *BOARDS, "belt_adapter", "belt", "overhead_d435", "side_d435", "obsbot",
                            "hikrobot", "chnspec", "lamps", "mini_pc", "feeder_belt"}
    assert devices["arm_adapter"].identity == {"serial": "0607623A"}
    assert devices["belt_adapter"].identity == {"serial": "12038DC8"}
    assert devices["belt"].identity == {"can_id": 51, "adapter": "12038DC8"}
    assert devices["j2"].identity["can_id"] == 12 and devices["j2"].identity["uuid"].startswith("d9ec7ed3")
    assert devices["overhead_d435"].identity == {"serial": "042222070792"}
    assert devices["side_d435"].identity == {"serial": "044322072026"}
    assert devices["hikrobot"].identity == {"serial": "DA8996127"}
    assert devices["obsbot"].identity == {"model": "OBSBOT Tiny 4K", "usb_vendor": "3564", "usb_product": "fef4"}
    assert devices["chnspec"].identity == {"model": "SWIR240KMBCL960", "serial": "ZP251230251211091W"}
    assert all(d.source for d in devices.values())  # every identity of record says where it was read


def test_nominal_no_device_fails_and_c1_is_partial_never_pass(nominal):
    rows = nominal["devices"]
    assert not [n for n, r in rows.items() if r["verdict"] == "fail"], rows
    for name in ("arm_adapter", *BOARDS, "belt_adapter", "belt", "overhead_d435", "side_d435", "hikrobot", "obsbot",
                 "chnspec"):
        assert rows[name]["verdict"] == "pass", (name, rows[name])
        assert rows[name]["readback"]["status"] == "pass" and rows[name]["identity"]["status"] == "pass"
    assert rows["obsbot"]["identity"]["got"]["usb_product"] == "fef4"
    assert rows["chnspec"]["identity"]["got"]["serial"] == "ZP251230251211091W"
    lamps = rows["lamps"]  # the relay path has no identity query: unknown, said so, never a pass
    assert lamps["verdict"] == "partial" and lamps["readback"]["status"] == "pass", lamps
    assert lamps["identity"]["status"] == "not_run" and "relay_serial.ino" in lamps["identity"]["reason"], lamps
    assert rows["feeder_belt"]["verdict"] == "not_run" and rows["feeder_belt"]["reason"]
    assert nominal["status"] == "partial"


def test_every_readback_came_through_one_deployment(nominal):
    placed = nominal["deployment"]["components"]
    for name, row in nominal["devices"].items():
        if name == "mini_pc" and row["readback"]["status"] == "not_run":
            assert row["verdict"] != "pass"
            continue  # the archived identity can be judged even when the uptime sample is missing
        if row["verdict"] in ("pass", "partial"):
            assert name in placed and row["readback"]["route"].startswith("like_keras Deployment"), (name, row)
    assert placed["belt"] == "ConveyorComponent" and placed["j1"] == "ServoComponent"
    assert placed["overhead_d435"] == "RgbdCameraComponent" and placed["arm_adapter"] == "CanBusComponent"
    assert placed["chnspec"] == "HyperspectralCameraComponent" and placed["lamps"] == "SwitchComponent"


def test_unplugged_belt_turns_c1_red():
    result = pilot.PilotCellTwinAcceptance(faults=("belt.unplugged",)).run_c1()
    assert result["status"] == "fail"
    assert result["devices"]["belt"]["verdict"] == "fail"
    assert result["devices"]["belt"]["identity"]["status"] == "fail"


@pytest.mark.parametrize("fault,device", [("belt.wrong_can_id", "belt"), ("overhead.wrong_serial", "overhead_d435"),
                                          ("obsbot.wrong_model", "obsbot"), ("chnspec.wrong_serial", "chnspec")])
def test_each_cheap_control_turns_its_device_and_c1_red(fault, device):
    result = pilot.PilotCellTwinAcceptance(faults=(fault,)).run_c1()
    assert result["status"] == "fail" and result["devices"][device]["verdict"] == "fail", result["devices"][device]
    assert result["devices"][device]["identity"]["status"] == "fail", result["devices"][device]
    assert [n for n, r in result["devices"].items() if r["verdict"] == "fail"] == [device]


def test_run_gate_reports_c1_with_every_control_caught_and_the_driver_shas():
    answer = pilot.PilotCellTwinAcceptance().run_gate("C1")
    assert answer["status"] == "partial"
    evidence = answer["evidence"]
    assert evidence["receipt_schema"] == pilot.RECEIPT_SCHEMA
    assert set(evidence["controls"]) == set(pilot.CONTROLS)
    assert all(c["c1"] == "fail" and c["caught"] for c in evidence["controls"].values()), evidence["controls"]
    for repo in ("driver_moteus", "driver_realsense", "driver_obsbot", "driver_hikrobot", "driver_chnspec",
                 "driver_iot_relay", "robot_components", "like_keras"):
        assert len(evidence["drivers"][repo]["sha"]) == 40, (repo, evidence["drivers"].get(repo))
    assert evidence["partial_because"]  # names each device it does not cover


def test_unknown_gate_and_fault_are_refused():
    assert pilot.PilotCellTwinAcceptance().run_gate("C2")["status"] == "not_run"
    with pytest.raises(ValueError):
        pilot.PilotCellTwinAcceptance(faults=("belt.melted",))
