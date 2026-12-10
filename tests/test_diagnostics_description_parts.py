"""Pendulum Milestone 1, the last piece (io-diagnostics docs/peps/0009): the joint lists ALL of its parts.

The hardware folder names only the joint's servo stack (driver, motor, gearbox: robot_msgs ``PartUse``, frozen). The bolted body
that swings on the hinge (arm plate, end weight, weight shaft, spacer, end stop) and the CAN-FD adapter are written down in the
ROBOT DESCRIPTION (``bam_robot_descriptions.pendulum:PARTS``, nine ``PartRef(part_id, role)``). With
``--description-parts MODULE:ATTRIBUTE`` (and ``--description-path DIR`` to find the module), the joint's assembly is the folder's
parts first, then every description part not already listed, each saying where its line comes from (``declared_by``):

- a part another row of this run carries (the adapter: ``mjbots-fdcanusb``) links to that row;
- a bolted part has no row ("" path);
- a module that does not import, a missing attribute or a misshapen list is ONE warning on the joint, never a crash;
- without the option the run is byte-identical to before; with it, no new bus traffic.

Fake bus of tests/test_diagnostics_plugin.py: no test opens a real port.

    cd ~/driver_moteus
    env -u VIRTUAL_ENV uv run --group dev pytest -q tests/test_diagnostics_description_parts.py
"""

from __future__ import annotations

import json
import sys
import textwrap

import pytest

pytest.importorskip("moteus")
pytest.importorskip("robot_models")

from test_diagnostics_contract_page import BUS, motion_bus, pendulum_folder  # noqa: E402
from test_diagnostics_plugin import (  # noqa: E402, F401 - the fakes and their autouse tripwires
    SERIAL,
    assert_read_only,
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

ROOT = f"fdcanusb-{SERIAL}"
JOINT = f"{BUS}/15/can11_hinge"

# WHY these nine, in this order: bam_robot_descriptions.pendulum.PARTS at bam_ws origin/main 0dc597f7c, roles as written there
DESCRIPTION_SOURCE = textwrap.dedent('''
    from dataclasses import dataclass

    @dataclass(frozen=True)
    class PartRef:
        part_id: str
        role: str = ""

    PARTS = (
        PartRef("jmc-60asm200-5-1024c", role="motor"),
        PartRef("stepperonline-ad60-g10-d14", role="gearbox"),
        PartRef("mjbots-moteus-r4-11", role="driver"),
        PartRef("mjbots-fdcanusb", role="CAN-FD adapter"),
        PartRef("bam-robotics-1-dof-arm-plate", role="arm plate"),
        PartRef("weight-plate-2-5-lb", role="end weight"),
        PartRef("mcmaster-92981a913", role="weight shaft (fastener)"),
        PartRef("bam-robotics-1-dof-weight-internal-spacer", role="weight spacer"),
        PartRef("bam-robotics-1-dof-weight-shaft-end-stop", role="weight end stop (fastener)"),
    )
    NOT_A_LIST = 7
    NO_ROLE = (PartRef("bam-robotics-1-dof-arm-plate", role=""),)
''')


@pytest.fixture
def description(tmp_path, monkeypatch):
    """A description module on its own path (like the exported copy the live config points at), unimported afterwards."""

    path = tmp_path / "description"
    path.mkdir()
    module = f"fake_pendulum_{tmp_path.name.replace('-', '_')}"
    (path / f"{module}.py").write_text(DESCRIPTION_SOURCE)
    yield path, module
    sys.modules.pop(module, None)
    monkeypatch.setattr(sys, "path", [entry for entry in sys.path if entry != str(path)])


def run(rig, tmp_path, bus=None, **overrides):
    folder = pendulum_folder(tmp_path, can_id=15)
    bus = bus or motion_bus(1, 14, 15)
    records = diagnostics.diagnose(SERIAL, options_for(rig, hardware_folder=folder, **overrides), seams_for(rig, bus))
    return folder, bus, records


def joint_of(records):
    (joint,) = [record for record in by_kind(records, "entity") if record.get("kind") == "joint"]
    return joint


def warnings_on_joint(records):
    return [record for record in by_kind(records, "status") if record["path"] == JOINT]


# =========================================================================== all nine parts


def test_the_joint_lists_all_nine_parts_folder_first_then_the_description(rig, contract, tmp_path, description):
    path, module = description
    folder, _, records = run(rig, tmp_path, description_parts=f"{module}:PARTS", description_path=path)
    conform(contract, records)
    joint = joint_of(records)
    source = joint["assembly"][3]["declared_by"]
    assert source.startswith(f"{module}:PARTS") and str(path) in source, "says which attribute of which file it read"
    assert joint["declared_by"] == str(folder), "the joint itself is still declared by the hardware folder"
    assert joint["assembly"] == [
        # the hardware folder's PartUse entries, as before (no declared_by of their own: the joint's)
        {"role": "driver", "model_id": "mjbots-moteus-r4-11", "path": f"{BUS}/15"},
        {"role": "motor", "model_id": "jmc-60asm200-5-1024c", "path": f"{BUS}/15/motor"},
        {"role": "gearbox", "model_id": "stepperonline-ad60-g10-d14"},
        # the robot description's parts not already listed, in its order
        {"role": "CAN-FD adapter", "model_id": "mjbots-fdcanusb", "path": ROOT, "declared_by": source},
        {"role": "arm plate", "model_id": "bam-robotics-1-dof-arm-plate", "declared_by": source},
        {"role": "end weight", "model_id": "weight-plate-2-5-lb", "declared_by": source},
        {"role": "weight shaft (fastener)", "model_id": "mcmaster-92981a913", "declared_by": source},
        {"role": "weight spacer", "model_id": "bam-robotics-1-dof-weight-internal-spacer", "declared_by": source},
        {"role": "weight end stop (fastener)", "model_id": "bam-robotics-1-dof-weight-shaft-end-stop", "declared_by": source},
    ]
    assert warnings_on_joint(records) == []
    # bolted parts stay lines on the joint: no new entity rows
    paths = {record["path"] for record in by_kind(records, "entity")}
    assert not [p for p in paths if "plate" in p or "weight" in p or "92981" in p]


def test_the_adapter_line_links_to_the_adapters_own_row(rig, contract, tmp_path, description):
    path, module = description
    _, _, records = run(rig, tmp_path, description_parts=f"{module}:PARTS", description_path=path)
    adapter_line = next(part for part in joint_of(records)["assembly"] if part["model_id"] == "mjbots-fdcanusb")
    rows = {record["path"] for record in by_kind(records, "entity")}
    assert adapter_line["path"] == ROOT and ROOT in rows
    # every linked line resolves to a row this run emits
    for part in joint_of(records)["assembly"]:
        if part.get("path"):
            assert part["path"] in rows, part


def test_no_new_bus_traffic(rig, tmp_path, description):
    path, module = description
    _, plain_bus, _ = run(rig, tmp_path / "a")
    _, bus, _ = run(rig, tmp_path / "b", description_parts=f"{module}:PARTS", description_path=path)
    assert bus.serial_writes == plain_bus.serial_writes
    assert_read_only(bus)


def test_without_the_option_the_output_is_byte_identical(rig, tmp_path):
    """Every entity line byte for byte, and the same statuses: WHY not the whole run byte for byte: two runs of the fake bus
    already differ in their measured durations (wall-clock), with or without the option."""

    _, _, before = run(rig, tmp_path / "a")
    _, _, after = run(rig, tmp_path / "b", description_parts="", description_path=None)
    dump = lambda records: json.dumps(by_kind(records, "entity"), sort_keys=True).replace(str(tmp_path / "a"), "X").replace(
        str(tmp_path / "b"), "X")
    assert dump(before) == dump(after)
    statuses = lambda records: [(r["path"], r["name"], r["level"], r.get("code")) for r in by_kind(records, "status")]
    assert statuses(before) == statuses(after)
    assert all("declared_by" not in part for part in joint_of(after)["assembly"])


# =========================================================================== what cannot be read is one warning


@pytest.mark.parametrize(("spec", "needle"), [
    ("no_such_description_module:PARTS", "no_such_description_module"),
    ("{module}:MISSING", "MISSING"),
    ("{module}:NOT_A_LIST", "NOT_A_LIST"),
    ("{module}:NO_ROLE", "NO_ROLE"),
    ("{module}", "MODULE:ATTRIBUTE"),
])
def test_an_unreadable_description_is_one_warning_on_the_joint_never_a_crash(rig, contract, tmp_path, description, spec, needle):
    path, module = description
    _, _, records = run(rig, tmp_path, description_parts=spec.format(module=module), description_path=path)
    conform(contract, records)
    (warning,) = warnings_on_joint(records)
    assert warning["level"] == "warn" and warning["code"] == "DescriptionPartsUnreadable"
    assert needle in warning["message"] and "robot description" in warning["message"]
    # the folder's three lines are still there, unchanged
    assert [part["role"] for part in joint_of(records)["assembly"]] == ["driver", "motor", "gearbox"]


def test_a_description_is_read_only_when_this_adapter_has_a_joint(rig, tmp_path, description):
    """Another adapter's run (the folder names a different bus) never imports the description: no cost, no warning."""

    path, module = description
    folder = pendulum_folder(tmp_path, bus_serial="FFFFFFFF", can_id=15)
    records = diagnostics.diagnose(
        SERIAL, options_for(rig, hardware_folder=folder, description_parts="no_such_description_module:PARTS", description_path=path),
        seams_for(rig, motion_bus(15)))
    assert not [record for record in by_kind(records, "status") if "DescriptionParts" in (record.get("code") or "")]


def test_the_cli_takes_the_two_options():
    args = diagnostics.build_parser().parse_args(
        ["--description-parts", "bam_robot_descriptions.pendulum:PARTS", "--description-path", "/x", "diagnose", "--device", SERIAL])
    options = diagnostics._options(args, {})
    assert options.description_parts == "bam_robot_descriptions.pendulum:PARTS" and str(options.description_path) == "/x"
    assert "--description-parts MODULE:ATTRIBUTE" in diagnostics.describe()["global_options"]
