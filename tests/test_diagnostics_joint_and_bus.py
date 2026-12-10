"""Pendulum Milestone 1 in RobotDx (io-diagnostics docs/peps/0008, amending PEP 0007), on the fake bus of
tests/test_diagnostics_plugin.py: no test opens a real port.

- the adapter's own page: ``describe`` declares robot_models' CAN_BUS page beside SERVO's; ``diagnose`` adds one ``can_bus``
  reading on the adapter's row, a robot_msgs ``CanBusStatus`` built from the ``can status`` line it already reads (state from the
  busoff / err / warn flags, via fdcanusb_part's pure mapping; the counts and bitrates it does not read stay None);
- the joint: with ``--hardware-folder`` the board the folder names gets its joint row (``can11_hinge``, via the board) listing the
  parts the folder's ``PartUse`` entries name (driver, motor, gearbox) with their robotparts ids, the driver and motor pointing at
  their own rows, the gearbox (bolted) at none;
- every entity the folder declares says so (``declared_by``), so RobotDx shows where it comes from instead of a borrowed link.

    cd ~/driver_moteus
    env -u VIRTUAL_ENV uv run --group dev pytest -q tests/test_diagnostics_joint_and_bus.py
"""

from __future__ import annotations

import json

import pytest

pytest.importorskip("moteus")
pytest.importorskip("robot_models")

from robot_models.interfaces import CAN_BUS  # noqa: E402
from robot_models.interfaces.page import page_problems  # noqa: E402
from test_diagnostics_contract_page import BUS, motion_bus, pendulum_folder  # noqa: E402
from test_diagnostics_plugin import (  # noqa: E402, F401 - the fakes and their autouse tripwires
    NOW,
    NO_ACK_CAN_STATUS,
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


# =========================================================================== the adapter's CAN bus page


def test_describe_declares_the_can_bus_page_beside_the_servo_page():
    described = diagnostics.describe()
    assert described["contract"] == "servo"  # the boards' contract; the adapter's page is one more key of pages
    page = described["pages"]["can_bus"]
    assert page["schema"] == "contract-page/0" and page["title"] == CAN_BUS.page.title
    assert [section["title"] for section in page["sections"]] == [section.title for section in CAN_BUS.page.sections]
    assert page_problems(CAN_BUS) == []
    json.dumps(described, allow_nan=False)


def test_diagnose_adds_the_adapters_can_bus_reading_from_the_can_status_it_already_reads(rig, contract):
    bus = motion_bus(1, 14, 15)
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    conform(contract, records)
    (reading,) = [record for record in by_kind(records, "reading") if record["path"] == ROOT]
    assert reading["page"] == "can_bus" and reading["stamp"] == NOW and reading["source"] == "moteus_servo"
    value = reading["value"]
    assert value["state"] == "active"  # HEALTHY_CAN_STATUS: err=0 warn=0 busoff=0
    # the adapter prints flags and last-error codes, not counters, and diagnose reads no bitrate: unreported, never a made-up 0
    for field in ("tx_frame_count", "rx_frame_count", "tx_error_count", "rx_error_count", "nominal_bitrate", "data_bitrate"):
        assert value[field] is None, field
    assert value["adapter"] == {"vendor_id": 0x0483, "product_id": 0x5740, "serial": SERIAL, "port_path": "1-3"}
    assert value["header"]["stamp"] == NOW and value["header"]["meta"] == {"dlec": "0", "lec": "2", "pexc": "0", "tdc": "25"}
    assert bus.serial_writes == [b"can status\n"], "no new bus traffic: the one can status diagnose always sends"
    assert_read_only(bus)


def test_the_bus_state_follows_the_adapters_flags(rig, contract):
    bus = motion_bus(15)
    bus.can_status_line = NO_ACK_CAN_STATUS  # err=1 warn=1: error-passive
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    conform(contract, records)
    (reading,) = [record for record in by_kind(records, "reading") if record["path"] == ROOT]
    assert reading["value"]["state"] == "passive"
    bus.can_status_line = "lec=5 dlec=0 err=1 warn=1 busoff=1 pexc=0 tdc=0"
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    (reading,) = [record for record in by_kind(records, "reading") if record["path"] == ROOT]
    assert reading["value"]["state"] == "bus_off"


def test_no_can_status_no_bus_reading(rig, contract):
    """A passive run never opens the port, so there is no status to show: the adapter's page says so, it is never guessed."""

    records = diagnostics.diagnose(SERIAL, options_for(rig, passive=True), seams_for(rig, motion_bus(15)))
    conform(contract, records)
    assert not [record for record in by_kind(records, "reading") if record["path"] == ROOT]


# =========================================================================== the joint and the parts it is built from


def test_the_hardware_folder_adds_the_joint_via_its_board_listing_its_parts(rig, contract, tmp_path):
    folder = pendulum_folder(tmp_path, can_id=15)
    records = diagnostics.diagnose(SERIAL, options_for(rig, hardware_folder=folder), seams_for(rig, motion_bus(1, 14, 15)))
    conform(contract, records)
    joints = [record for record in by_kind(records, "entity") if record.get("kind") == "joint"]
    assert joints == [{
        "schema": contract.SCHEMA, "record": "entity", "path": f"{BUS}/15/can11_hinge", "name": "can11_hinge", "kind": "joint",
        "via": f"{BUS}/15", "owner": "moteus_servo", "declared_by": str(folder),
        "assembly": [{"role": "driver", "model_id": "mjbots-moteus-r4-11", "path": f"{BUS}/15"},
                     {"role": "motor", "model_id": "jmc-60asm200-5-1024c", "path": f"{BUS}/15/motor"},
                     {"role": "gearbox", "model_id": "stepperonline-ad60-g10-d14"}],
    }]
    # the board's page Link names exactly this joint (ServoState.name), so RobotDx can open it
    reading = next(record for record in by_kind(records, "reading") if record["path"] == f"{BUS}/15")
    assert reading["value"]["name"] == [joints[0]["name"]]
    # bolted parts are lines on the joint, never rows: no gearbox entity anywhere
    assert not [record for record in by_kind(records, "entity") if "gearbox" in record["path"] or "ad60" in record["path"]]


def test_every_entity_the_folder_declares_says_where_it_comes_from(rig, contract, tmp_path):
    folder = pendulum_folder(tmp_path, can_id=15)
    records = diagnostics.diagnose(SERIAL, options_for(rig, hardware_folder=folder), seams_for(rig, motion_bus(15)))
    conform(contract, records)
    declared = {record["path"]: record.get("declared_by") for record in by_kind(records, "entity") if record.get("declared_by")}
    assert declared == {f"{BUS}/15/motor": str(folder), f"{BUS}/15/can11_hinge": str(folder)}
    # the board and the bus are discovered, not declared: they keep their link and heartbeat
    board = next(record for record in by_kind(records, "entity") if record["path"] == f"{BUS}/15")
    assert "declared_by" not in board


def test_without_a_folder_there_is_no_joint(rig, contract):
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, motion_bus(15)))
    conform(contract, records)
    assert not [record for record in by_kind(records, "entity") if record.get("kind") == "joint"]


def test_a_joint_whose_board_is_silent_still_lists_its_parts(rig, contract, tmp_path):
    """The folder states the joint whether or not the board answers this run: a silent board's joint is still where its parts
    are written down (the board's own row and statuses say it is silent)."""

    from test_diagnostics_plugin import FakeBoard

    folder = pendulum_folder(tmp_path, can_id=15)
    bus = type(motion_bus())([FakeBoard(15, answers=False)])
    records = diagnostics.diagnose(SERIAL, options_for(rig, hardware_folder=folder, expect_ids=(15,)), seams_for(rig, bus))
    conform(contract, records)
    assert [record["path"] for record in by_kind(records, "entity") if record.get("kind") == "joint"] == [f"{BUS}/15/can11_hinge"]
