"""The one-DOF test rack's three RobotDx gaps (Pendulum Milestone 1, criterion 3: "every part comes up in RobotDx"), found by
io-diagnostics' tests/test_one_dof_rack_pages.js on a fake 272813EF bus (2026-12-11):

- (iii) the joint sign: the hardware folder's ``ComponentSpec.sign`` (CAN 12 / 14: -1, from camera evidence) reached no record, so
  no page could show it. The board's servo reading now carries it (``sources["joint"]``), with its provenance: ``measured`` or
  ``nominal`` as the folder states it in ``sources["sign_provenance"]``, ``unstated`` when it says neither (never guessed), and
  the folder's own citation (``sources["sign"]``).
- (ii-a) CAN 15's motor ``steadywin-gim-unidentified`` had no display name: its row now says what is known and what is not.
- (i) expected boards: with no host expected setup, the boards a run expects came from the newest rack inventory snapshot that
  read this adapter (2026-10-23: CAN 1 and 14 only). The hardware folder states which boards are wired to this adapter; those are
  now expected too, each naming the folder (and its can_id citation) that expects it.
- (i-b) a description's parts list may be a mapping {joint name: parts}, so one robot description module can declare each
  station's bolted body (its hub, stop plate, disc) on its own joint and nothing on any other.

Fake bus of tests/test_diagnostics_plugin.py: no test opens a real port.

    cd ~/driver_moteus
    env -u VIRTUAL_ENV uv run --group dev pytest -q tests/test_diagnostics_rack_gaps.py
"""

from __future__ import annotations

import sys
import textwrap

import pytest

pytest.importorskip("moteus")
pytest.importorskip("robot_models")

from robot_msgs.control.hardware_folder import write_lock  # noqa: E402
from test_diagnostics_contract_page import BUS, motion_bus  # noqa: E402
from test_diagnostics_plugin import (  # noqa: E402, F401 - the fakes and their autouse tripwires
    SERIAL,
    FakeBoard,
    by_kind,
    conform,
    contract,
    keys_of,
    no_real_hardware,
    options_for,
    rig,
    seams_for,
    short_reply_bounds,
    status_named,
)

from driver_moteus import diagnostics  # noqa: E402

CAMERA = "deployment calibration/2026-12-11-camera-directions.json"


def rack_folder(tmp_path, stations, *, name="rack"):
    """A locked hwc/1 folder with one joint per ``(name, can_id, sign, sources)``: the one_dof_test_rack children's shape."""

    folder = tmp_path / "hardware" / name
    folder.mkdir(parents=True)
    joints = []
    for index, (joint, can_id, sign, sources) in enumerate(stations):
        joints.append(f'''J{index} = ComponentSpec({joint!r}, can_id={can_id}, sign={sign}, kind="revolute", parts=(
            PartUse("mjbots-moteus-c1", "driver"), PartUse("steadywin-gim4305-10", "motor")), sources={sources!r})''')
    names = ", ".join(f"J{index}" for index in range(len(stations)))
    (folder / "hardware.py").write_text(textwrap.dedent("\n".join([
        "from robot_msgs.control import ComponentSpec, HardwareDescription, PartUse",
        *[textwrap.dedent(text) for text in joints],
        f'HARDWARE = HardwareDescription(name={name!r}, version="v1", bus="fdcanusb:{SERIAL}", components=({names},))',
    ])))
    write_lock(folder)
    return folder


MEASURED = {"sign": f"Station('wrist_free').board_sign; {CAMERA}", "sign_provenance": "measured",
            "name/can_id": "config/hardware.py Station('wrist_free', 14, ...)"}
NOMINAL = {"sign": "Station('wrist_pendulum').board_sign: nominal +1, unmeasured", "sign_provenance": "nominal",
           "name/can_id": "config/hardware.py Station('wrist_pendulum', 15, ...)"}


def joints_of(records):
    return {record["name"]: record for record in by_kind(records, "entity") if record.get("kind") == "joint"}


def reading_of(records, can_id):
    return next(record for record in by_kind(records, "reading") if record["path"] == f"{BUS}/{can_id}")


# =========================================================================== (iii) the joint sign


def joint_source(records, can_id):
    return reading_of(records, can_id)["sources"]["joint"]


def test_the_boards_reading_carries_its_joints_sign_and_where_it_comes_from(rig, contract, tmp_path):
    """WHY on the reading and not the joint entity: the record contract's Entity has no field for it and the host round-trips every
    entity through the contract (an extra key is dropped); ``Reading.sources`` is the contract's page-source map and survives."""

    folder = rack_folder(tmp_path, [("wrist_free", 14, -1, MEASURED), ("wrist_pendulum", 15, 1, NOMINAL)])
    records = diagnostics.diagnose(SERIAL, options_for(rig, hardware_folder=folder), seams_for(rig, motion_bus(14, 15)))
    conform(contract, records)
    assert joint_source(records, 14) == {
        "name": "wrist_free", "sign": -1, "sign_provenance": "measured", "sign_source": MEASURED["sign"]}
    assert joint_source(records, 15) == {
        "name": "wrist_pendulum", "sign": 1, "sign_provenance": "nominal", "sign_source": NOMINAL["sign"]}
    assert joint_source(records, 14)["name"] in joints_of(records), "names the joint row it belongs to"


def test_a_folder_that_does_not_say_how_it_knows_its_sign_is_unstated_never_guessed(rig, contract, tmp_path):
    """pendulum_can11's shape before it said so: a combined ``sign/offset_rad`` citation and no provenance."""

    folder = rack_folder(tmp_path, [("can11_hinge", 15, 1, {"sign/offset_rad": "ROBOT_CONFIG defaults"}),
                                    ("bare", 14, -1, {})])
    records = diagnostics.diagnose(SERIAL, options_for(rig, hardware_folder=folder), seams_for(rig, motion_bus(14, 15)))
    conform(contract, records)
    assert joint_source(records, 15) == {"name": "can11_hinge", "sign": 1, "sign_provenance": "unstated",
                                         "sign_source": "ROBOT_CONFIG defaults"}
    assert joint_source(records, 14) == {"name": "bare", "sign": -1, "sign_provenance": "unstated", "sign_source": ""}


def test_a_provenance_outside_measured_or_nominal_is_shown_as_unstated(rig, contract, tmp_path):
    sources = {**MEASURED, "sign_provenance": "pretty sure"}
    folder = rack_folder(tmp_path, [("wrist_free", 14, -1, sources)])
    records = diagnostics.diagnose(SERIAL, options_for(rig, hardware_folder=folder), seams_for(rig, motion_bus(14)))
    conform(contract, records)
    assert joint_source(records, 14)["sign_provenance"] == "unstated"


def test_a_board_without_a_folder_joint_has_no_joint_source(rig, contract, tmp_path):
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, motion_bus(14)))
    conform(contract, records)
    assert "joint" not in reading_of(records, 14).get("sources", {})


# =========================================================================== (ii-a) CAN 15's unidentified motor


def test_the_unidentified_gim_reads_as_what_is_known_and_says_the_model_is_not():
    (row,) = diagnostics.motor_entities(BUS, [15], {15: type("Spec", (), {"parts": (
        type("Part", (), {"part_id": "steadywin-gim-unidentified", "role": "motor"})(),)})()})
    assert row["name"] == "SteadyWin GIM motor (model unidentified)"
    # WHY no model in its identity: nothing on record names it (robotparts' model is None); a made-up one would read as fact
    assert row["identity"] == {"model_id": "steadywin-gim-unidentified", "manufacturer": "SteadyWin"}


# =========================================================================== (i) expected boards


def test_the_folders_boards_are_expected_over_a_stale_inventory(rig, contract, tmp_path):
    """The rig's inventory last read CAN 1, 14, 15 here; the folder says 12 and 14 are wired. A silent 12 is named, by the folder."""

    folder = rack_folder(tmp_path, [("shoulder_free", 12, -1, {"name/can_id": "Station('shoulder_free', 12, ...)"}),
                                    ("wrist_free", 14, -1, MEASURED)])
    bus = type(motion_bus())([FakeBoard(14), FakeBoard(12, answers=False)])
    records = diagnostics.diagnose(SERIAL, options_for(rig, hardware_folder=folder), seams_for(rig, bus))
    conform(contract, records)
    bus_status = keys_of(status_named(records, ": CAN bus"))
    assert bus_status["expected_ids"] == "12, 14"
    assert bus_status["expected_by"] == f"hardware folder {folder.name}"
    silent = status_named(records, "CAN 12: servo")
    assert (silent["level"], silent["code"]) == ("error", "BoardNotAnswering")
    assert silent["message"].endswith(f"; expected by hardware folder {folder.name} (Station('shoulder_free', 12, ...))")
    assert keys_of(silent)["expected_by"] == f"hardware folder {folder.name} (Station('shoulder_free', 12, ...))"
    # the silent board's joint is still listed: the folder states it
    assert "shoulder_free" in joints_of(records)
    # the inventory's 1 and 15 are not expected any more: the folder is the deployment's record of what is wired here
    assert not [record for record in records if record.get("path", "") in (f"{BUS}/1", f"{BUS}/15")]


def test_the_hosts_expected_setup_and_the_folder_add_up(rig, contract, tmp_path):
    folder = rack_folder(tmp_path, [("wrist_free", 14, -1, MEASURED)])
    options = options_for(rig, hardware_folder=folder, expected_nodes=(1,), expected_by="1-DOF test rack (io-diagnostics expected setup)")
    records = diagnostics.diagnose(SERIAL, options, seams_for(rig, motion_bus(1, 14)))
    conform(contract, records)
    bus_status = keys_of(status_named(records, ": CAN bus"))
    assert bus_status["expected_ids"] == "1, 14"
    assert bus_status["expected_by"] == f"1-DOF test rack (io-diagnostics expected setup) + hardware folder {folder.name}"
    assert diagnostics._expected_ids(options, diagnostics.resolve(SERIAL, seams_for(rig, motion_bus(1, 14)))) == [1, 14]


def test_another_adapters_folder_expects_nothing_here_and_the_inventory_stays_the_fallback(rig, contract, tmp_path):
    folder = tmp_path / "hardware" / "elsewhere"
    folder.mkdir(parents=True)
    (folder / "hardware.py").write_text(textwrap.dedent('''
        from robot_msgs.control import ComponentSpec, HardwareDescription
        HARDWARE = HardwareDescription(name="elsewhere", version="v1", bus="fdcanusb:0607623A",
                                       components=(ComponentSpec("j1", can_id=12),))
    '''))
    write_lock(folder)
    records = diagnostics.diagnose(SERIAL, options_for(rig, hardware_folder=folder), seams_for(rig, motion_bus(1, 14, 15)))
    conform(contract, records)
    assert keys_of(status_named(records, ": CAN bus"))["expected_by"] == "rack inventory"


# =========================================================================== (i-b) per-joint description parts


DESCRIPTION = textwrap.dedent('''
    from dataclasses import dataclass

    @dataclass(frozen=True)
    class PartRef:
        part_id: str
        role: str = ""

    JOINT_PARTS = {
        "wrist_free": (PartRef("mjbots-fdcanusb", role="CAN-FD adapter"),
                       PartRef("bam-robotics-aruco-circle-marker-gim43", role="marker disc")),
        "shoulder_free": (PartRef("bam-robotics-rack-gearbox-aruco-mount", role="hub"),),
    }
    BAD = {"wrist_free": 7}
''')


@pytest.fixture
def description(tmp_path, monkeypatch):
    path = tmp_path / "description"
    path.mkdir()
    module = f"fake_rack_{tmp_path.name.replace('-', '_')}"
    (path / f"{module}.py").write_text(DESCRIPTION)
    yield path, module
    sys.modules.pop(module, None)
    monkeypatch.setattr(sys, "path", [entry for entry in sys.path if entry != str(path)])


def test_a_mapping_of_joint_parts_lists_each_joints_own_parts_only(rig, contract, tmp_path, description):
    path, module = description
    folder = rack_folder(tmp_path, [("wrist_free", 14, -1, MEASURED), ("wrist_pendulum", 15, 1, NOMINAL)])
    options = options_for(rig, hardware_folder=folder, description_parts=f"{module}:JOINT_PARTS", description_path=path)
    records = diagnostics.diagnose(SERIAL, options, seams_for(rig, motion_bus(14, 15)))
    conform(contract, records)
    joints = joints_of(records)
    lines = [(item["role"], item["model_id"], item.get("path", "")) for item in joints["wrist_free"]["assembly"]]
    assert lines == [("driver", "mjbots-moteus-c1", f"{BUS}/14"), ("motor", "steadywin-gim4305-10", f"{BUS}/14/motor"),
                     ("CAN-FD adapter", "mjbots-fdcanusb", f"fdcanusb-{SERIAL}"),
                     ("marker disc", "bam-robotics-aruco-circle-marker-gim43", "")]
    assert joints["wrist_free"]["assembly"][3]["declared_by"].startswith(f"{module}:JOINT_PARTS")
    # a joint the mapping does not name keeps its folder lines only, and no warning
    assert [item["model_id"] for item in joints["wrist_pendulum"]["assembly"]] == ["mjbots-moteus-c1", "steadywin-gim4305-10"]
    assert not [record for record in by_kind(records, "status") if record.get("code") == "DescriptionPartsUnreadable"]


def test_a_misshapen_mapping_entry_is_one_warning_on_the_joint(rig, contract, tmp_path, description):
    path, module = description
    folder = rack_folder(tmp_path, [("wrist_free", 14, -1, MEASURED)])
    options = options_for(rig, hardware_folder=folder, description_parts=f"{module}:BAD", description_path=path)
    records = diagnostics.diagnose(SERIAL, options, seams_for(rig, motion_bus(14)))
    conform(contract, records)
    (warning,) = [record for record in by_kind(records, "status") if record.get("code") == "DescriptionPartsUnreadable"]
    assert warning["level"] == "warn" and "wrist_free" in warning["message"]
