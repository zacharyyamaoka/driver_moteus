"""Wrong-adapter aliases in RobotDx: three rigs reuse the same CAN ids on different fdcanusb adapters, and a board answering an id
on one adapter must never pick up what another adapter's deployment says about that id.

    the rack           272813EF  CAN 1, 11-15   (one_dof_test_rack + pendulum_can11)
    the five-bar arm   0607623A  CAN 11-17      (bam_fb_v2)
    the pilot belt     12038DC8  CAN 51         (--conveyor 12038DC8:51)

(a) CAN 15 on 0607623A never gets the rack's wrist_pendulum rows, its uuid of record or an expected entry from the rack folder;
(b) CAN 11 on 272813EF never gets bam_fb_v2's j1 rows;
(c) CAN 51 on 0607623A or 272813EF is never taken as the conveyor;
(d) a board whose uuid does not match the folder entry its (adapter, CAN id) matched is flagged and gets none of its rows.

The folders are the REAL ones, exported read-only with ``git archive`` from bam_dev_pkgs at pinned commits (as
driver_moteus.fivebar_acceptance reads bam_fb_v2): bam_fb_v2 @ 20202ff94, one_dof_test_rack @ 8259aa9da. Fake bus of
tests/test_diagnostics_plugin.py: no test opens a real port.

    cd ~/driver_moteus
    /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- env -u VIRTUAL_ENV uv run --group dev pytest -q tests/test_diagnostics_wrong_adapter_alias.py
"""

from __future__ import annotations

import io
import json
import subprocess
import tarfile
import uuid
from pathlib import Path

import pytest

pytest.importorskip("moteus")
pytest.importorskip("robot_models")

from test_diagnostics_contract_page import motion_bus  # noqa: E402
from test_diagnostics_plugin import (  # noqa: E402, F401 - the fakes and their autouse tripwires
    SERIAL,
    by_kind,
    conform,
    contract,
    no_real_hardware,
    options_for,
    rig,
    seams_for,
    short_reply_bounds,
)

from driver_moteus import diagnostics  # noqa: E402

BAM_DEV_PKGS = Path("/home/bam/bam_ws/src/dev/bam_dev_pkgs")
HARDWARE = "src/core/bam_robot_descriptions/hardware"
FIVEBAR_REV, RACK_REV = "20202ff94", "8259aa9da"

RACK, FIVEBAR, BELT = "272813EF", "0607623A", "12038DC8"
assert SERIAL == RACK  # the shared rig fixture is the rack's adapter
WRIST_PENDULUM_UUID = uuid.UUID("3d5b7053-3d4b-4ec5-82a6-5e78b8e27973")  # rack CAN 15 (wrist_pendulum's uuid_prefix 3d5b7053)
W2_UUID = uuid.UUID("d28a8925-3400-494f-a931-5627e12d9ee4")  # bam_fb_v2 w2 (CAN 15 on 0607623A), uuid_prefix d28a8925
J1_UUID_PREFIX = "e00da862"  # bam_fb_v2 j1 (CAN 11 on 0607623A)


def _has(rev: str) -> bool:
    try:
        subprocess.run(["git", "-C", str(BAM_DEV_PKGS), "rev-parse", "--verify", f"{rev}^{{commit}}"], check=True,
                       capture_output=True)
    except (OSError, subprocess.CalledProcessError):
        return False
    return True


pytestmark = pytest.mark.skipif(not (_has(FIVEBAR_REV) and _has(RACK_REV)),
                                reason="needs bam_dev_pkgs with the pinned hardware-folder commits")


def export(rev: str, name: str, out: Path) -> Path:
    """``hardware/<name>`` at ``rev``, read with git archive (the local checkout may be a peer's: never touched)."""

    blob = subprocess.run(["git", "-C", str(BAM_DEV_PKGS), "archive", "--format=tar", rev, f"{HARDWARE}/{name}"],
                          check=True, capture_output=True).stdout
    with tarfile.open(fileobj=io.BytesIO(blob)) as tar:
        tar.extractall(out, filter="data")
    return out / HARDWARE / name


@pytest.fixture
def folders(tmp_path):
    """(rack folder, five-bar folder), both as RobotDx gets them: ``--hardware-folder`` repeated."""

    return export(RACK_REV, "one_dof_test_rack", tmp_path / "rack"), export(FIVEBAR_REV, "bam_fb_v2", tmp_path / "fivebar")


def as_adapter(rig, serial: str) -> str:
    """Re-label the rig's one fdcanusb as ``serial`` (by-id link, sysfs serial, udev record); returns its bus path."""

    link = Path(rig.by_id)
    renamed = link.with_name(f"usb-mjbots_fdcanusb_{serial}-if00")
    target = link.readlink()
    link.unlink()
    renamed.symlink_to(target)
    (rig.sysfs_root / "devices" / "pci0000:00" / "usb1" / "1-3" / "serial").write_text(serial + "\n")
    udev = rig.udev_data / "c166:0"
    udev.write_text(udev.read_text().replace(SERIAL, serial))
    rig.by_id = str(renamed)
    return f"fdcanusb-{serial}/can"


def other_adapter(rig, serial: str) -> None:
    """Another fdcanusb on this machine: a by-id link only, never opened (this run diagnoses the rig's one)."""

    tty = Path(rig.tmp) / "dev" / f"ttyACM{serial}"
    tty.write_text("")
    (Path(rig.by_id).parent / f"usb-mjbots_fdcanusb_{serial}-if00").symlink_to(tty)


def text_of(records) -> str:
    return json.dumps(records)


def declared(records) -> set[str]:
    return {record["declared_by"] for record in by_kind(records, "entity") if record.get("declared_by")}


def expected_by(records) -> str:
    return " ".join(str(record.get("value", "")) + str(record.get("message", "")) for record in records
                    if record["record"] in ("status", "reading"))


# =========================================================================== (a) CAN 15 on the five-bar's adapter


@pytest.mark.parametrize("which", ["rack folder only", "both folders"])
def test_a_can15_on_the_fivebar_adapter_never_takes_the_racks_wrist_pendulum(rig, contract, folders, which):
    rack, fivebar = folders
    bus_path = as_adapter(rig, FIVEBAR)
    chosen = (rack,) if which == "rack folder only" else (rack, fivebar)
    bus = motion_bus(15)
    bus.boards[15].uuid = W2_UUID.bytes  # the arm's own w2 board answers CAN 15 here
    records = diagnostics.diagnose(FIVEBAR, options_for(rig, hardware_folder=chosen, inventory=None), seams_for(rig, bus))
    conform(contract, records)
    paths = {record["path"] for record in by_kind(records, "entity")}
    assert f"{bus_path}/15" in paths  # the board itself is shown
    text = text_of(records)
    assert "wrist_pendulum" not in text and "steadywin-gim-unidentified" not in text
    assert "3d5b7053" not in text  # the rack board's uuid of record
    assert str(rack) not in declared(records)
    assert "one_dof_test_rack" not in text, "the rack folder expected or cited a board on the five-bar's adapter"
    if which == "both folders":
        assert declared(records) == {str(fivebar)}
        assert f"{bus_path}/15/motor" in paths  # w2's GIM4305, from bam_fb_v2


def test_a_the_rack_folder_wires_nothing_to_the_fivebar_adapter(folders):
    rack, fivebar = folders
    options = diagnostics.DiagnoseOptions(hardware_folder=(rack, fivebar))
    assert set(diagnostics.folder_boards(options, FIVEBAR)) == {11, 12, 13, 14, 15, 16, 17}
    assert {name for name, _ in diagnostics.folder_boards(options, FIVEBAR).values()} == {"bam_fb_v2"}
    assert diagnostics.hardware_joints(rack, FIVEBAR) == ({}, "")
    assert diagnostics.folder_boards(options, RACK)[15][0] == "one_dof_test_rack"  # the control: it IS the rack's there


# =========================================================================== (b) CAN 11 on the rack's adapter


def test_b_can11_on_the_rack_adapter_never_takes_the_fivebars_j1(rig, contract, folders):
    rack, fivebar = folders
    bus_path = f"fdcanusb-{RACK}/can"
    bus = motion_bus(1, 11, 15)
    bus.boards[1].uuid = bytes.fromhex("32bb145a" + "00" * 12)  # the rack's own wrist_hardstop and wrist_pendulum boards
    bus.boards[15].uuid = WRIST_PENDULUM_UUID.bytes
    records = diagnostics.diagnose(RACK, options_for(rig, hardware_folder=(fivebar, rack)), seams_for(rig, bus))
    conform(contract, records)
    entities = {record["path"]: record for record in by_kind(records, "entity")}
    assert f"{bus_path}/11" in entities
    assert not [path for path in entities if path.startswith(f"{bus_path}/11/")], "CAN 11 here got bam_fb_v2's j1 rows"
    text = text_of(records)
    assert '"j1"' not in text and J1_UUID_PREFIX not in text and "jmc-60asm400-5-1024c" not in text
    assert str(fivebar) not in declared(records) and "bam_fb_v2" not in text
    assert declared(records) == {str(rack)}  # the control: the rack's own stations still apply (CAN 1, 15)
    assert {f"{bus_path}/1/motor", f"{bus_path}/15/motor"} <= set(entities)


def test_b_the_fivebar_folder_wires_nothing_to_the_rack_adapter(folders):
    rack, fivebar = folders
    assert diagnostics.hardware_joints(fivebar, RACK) == ({}, "")
    assert 11 not in diagnostics.folder_boards(diagnostics.DiagnoseOptions(hardware_folder=(fivebar, rack)), RACK)


# =========================================================================== (c) CAN 51 off the belt's adapter


@pytest.mark.parametrize("serial", [FIVEBAR, RACK])
def test_c_can51_on_another_adapter_is_never_the_conveyor(rig, contract, folders, serial):
    bus_path = as_adapter(rig, serial) if serial != SERIAL else f"fdcanusb-{SERIAL}/can"
    other_adapter(rig, BELT)
    records = diagnostics.diagnose(serial, options_for(rig, hardware_folder=folders, conveyors=(f"{BELT}:51",)),
                                   seams_for(rig, motion_bus(11, 15, 51)))
    conform(contract, records)
    assert not [record for record in records if record.get("page") == "conveyor"]
    assert not [record for record in by_kind(records, "entity") if record["path"].endswith("/conveyor")]
    assert f"{bus_path}/51" not in {record["path"] for record in by_kind(records, "entity")}, "51 was probed here"
    assert "--conveyor" not in expected_by(records)


@pytest.mark.parametrize("serial", [FIVEBAR, RACK])
def test_c_the_belt_spec_scopes_to_its_adapter_only(serial):
    specs = (f"{BELT}:51",)
    assert diagnostics.conveyor_ids(specs, serial) == {}
    assert diagnostics.conveyor_probe_ids(specs, serial, adapters_present=3) == set()
    assert diagnostics.conveyor_probe_ids(specs, serial, adapters_present=1) == set()
    assert set(diagnostics.conveyor_ids(specs, BELT)) == {51}  # the control


# =========================================================================== (d) one uuid, two adapters


def uuid_checks(records):
    return [record for record in by_kind(records, "status") if record["name"].endswith(": uuid")]


def run_fivebar_can15(rig, contract, folders, board_uuid, read_identity=True, **board):
    rack, fivebar = folders
    bus_path = as_adapter(rig, FIVEBAR)
    other_adapter(rig, RACK)
    bus = motion_bus(15)
    bus.boards[15].uuid = board_uuid
    for key, value in board.items():
        setattr(bus.boards[15], key, value)
    records = diagnostics.diagnose(FIVEBAR, options_for(rig, hardware_folder=(rack, fivebar), inventory=None,
                                                        read_identity=read_identity), seams_for(rig, bus))
    conform(contract, records)
    return bus_path, records


def test_d_a_rack_board_answering_as_the_arms_w2_is_flagged_and_gets_no_w2_rows(rig, contract, folders):
    bus_path, records = run_fivebar_can15(rig, contract, folders, WRIST_PENDULUM_UUID.bytes)
    (check,) = uuid_checks(records)
    assert check["level"] == "warn" and check["code"] == "BoardUuidMismatch" and check["path"] == f"{bus_path}/15"
    assert check["message"] == ("uuid 3d5b7053… doesn't match the folder's d28a8925 for w2: wrong board or a stale record")
    paths = {record["path"] for record in by_kind(records, "entity")}
    assert f"{bus_path}/15" in paths
    assert not [path for path in paths if path.startswith(f"{bus_path}/15/")], "the folder's rows went onto another unit"


def test_d_control_the_matching_uuid_still_attaches_w2(rig, contract, folders):
    bus_path, records = run_fivebar_can15(rig, contract, folders, W2_UUID.bytes)
    assert not uuid_checks(records)
    paths = {record["path"] for record in by_kind(records, "entity")}
    assert f"{bus_path}/15/motor" in paths and declared(records) == {str(folders[1])}


def test_d_a_board_whose_uuid_cannot_be_read_says_so_and_keeps_its_rows(rig, contract, folders):
    bus_path, records = run_fivebar_can15(rig, contract, folders, W2_UUID.bytes, uuid_registers=False, read_identity=False)
    (check,) = uuid_checks(records)
    assert check["code"] == "BoardUuidUnread" and check["message"].startswith("uuid unread")
    assert f"{bus_path}/15/motor" in {record["path"] for record in by_kind(records, "entity")}
