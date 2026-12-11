"""The conveyor's contract page in RobotDx, declared by the moteus plugin (describe) and filled by diagnose, on the fake bus
of tests/test_diagnostics_plugin.py: no test opens a real port.

- ``describe`` declares a ``conveyor`` page (robot_models' CONVEYOR types: JointState / ServoCommand / ConveyorSettings) beside
  the servo and can_bus pages, every field it names checked against the contract by robot_models' own ``page_problems``;
- ``diagnose --conveyor 51`` adds, for that board only, a conveyor entity reached via the board and a ``reading`` with the
  conveyor page: the board's own servo reading in belt units (m, m/s, N), no extra frame and no write.

    cd ~/driver_moteus
    /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- env -u VIRTUAL_ENV uv run --group dev pytest -q tests/test_diagnostics_conveyor_page.py
"""

from __future__ import annotations

import json
import math

import pytest

moteus = pytest.importorskip("moteus")
pytest.importorskip("robot_models")

from robot_models.interfaces import CONVEYOR  # noqa: E402
from robot_models.interfaces.page import page_problems  # noqa: E402
from test_diagnostics_contract_page import BUS, MOTION, motion_bus  # noqa: E402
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

M_PER_REV = math.pi * 0.050  # the cell's belt: a 50 mm roller on the gearbox output (driver_moteus.conveyor.CELL_BELT)


def test_describe_declares_the_conveyor_page_beside_the_servo_page():
    described = diagnostics.describe()
    assert described["contract"] == "servo"  # each board is still a servo
    assert set(described["pages"]) >= {"servo", "can_bus", "conveyor"}
    page = described["pages"]["conveyor"]
    assert page["schema"] == "contract-page/0" and page["title"] == "Conveyor"
    assert [section["title"] for section in page["sections"]] == ["State", "Command", "Settings"]
    assert page_problems(CONVEYOR, diagnostics.conveyor_page()) == []  # every named field exists on the contract types
    belt = page["sections"][0]["panels"][0]
    assert belt["kind"] == "plot" and {"path": "velocity", "unit": "m/s", "label": "speed"} in belt["fields"]
    command = page["sections"][1]["panels"][0]
    assert command["kind"] == "command_form" and command["side_effect"] == "moves" and command["generated"] is True
    settings = {row["path"] for row in page["sections"][2]["panels"][0]["fields"]}
    assert settings == {"max_speed", "acceleration"}
    assert "--conveyor [ADAPTER:]ID[=M_PER_REV]" in described["global_options"]
    json.dumps(described, allow_nan=False)


def test_the_cell_belts_metres_per_rev_matches_the_conveyor_part():
    from driver_moteus.conveyor import belt_m_per_rev

    assert diagnostics.CONVEYOR_M_PER_REV == pytest.approx(belt_m_per_rev())


def test_diagnose_adds_a_conveyor_reading_in_belt_units_for_the_board_named_only(rig, contract):
    bus = motion_bus(1, 14, 15)
    records = diagnostics.diagnose(SERIAL, options_for(rig, conveyors=("14",)), seams_for(rig, bus))
    parsed = conform(contract, records)
    readings = [record for record in parsed if isinstance(record, contract.Reading) and record.page == "conveyor"]
    assert [reading.path for reading in readings] == [f"{BUS}/14/conveyor"]

    (reading,) = [record for record in by_kind(records, "reading") if record["page"] == "conveyor"]
    position_rev, velocity_rev_s, torque_nm = MOTION[14]
    value = reading["value"]
    assert value["name"] == ["can14_conveyor"]
    assert value["position"] == [pytest.approx(position_rev * M_PER_REV)]  # m
    assert value["velocity"] == [pytest.approx(velocity_rev_s * M_PER_REV)]  # m/s
    assert value["effort"] == [pytest.approx(torque_nm / (M_PER_REV / (2 * math.pi)))]  # N of belt force
    assert value["header"]["meta"] == {"fault": "0", "m_per_rev": f"{M_PER_REV:.9g}"}
    (belt,) = [record for record in by_kind(records, "entity") if record["path"] == f"{BUS}/14/conveyor"]
    assert belt["via"] == f"{BUS}/14" and belt["kind"] == "part"
    # the board keeps its servo reading, unchanged
    assert f"{BUS}/14" in {record["path"] for record in by_kind(records, "reading") if record["page"] == "servo"}
    assert_read_only(bus)  # no extra frame, no write


def test_a_negative_metres_per_rev_flips_the_belts_sign(rig, contract):
    records = diagnostics.diagnose(SERIAL, options_for(rig, conveyors=(f"1=-{M_PER_REV}",)), seams_for(rig, motion_bus(1)))
    conform(contract, records)
    (reading,) = [record for record in by_kind(records, "reading") if record["page"] == "conveyor"]
    assert reading["value"]["velocity"] == [pytest.approx(-MOTION[1][1] * M_PER_REV)]
    assert reading["value"]["effort"][0] == pytest.approx(-MOTION[1][2] / (M_PER_REV / (2 * math.pi)))


def test_without_conveyor_the_run_is_what_it_was(rig):
    plain = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, motion_bus(1, 14)))
    assert not [record for record in plain if record.get("page") == "conveyor" or record["path"].endswith("/conveyor")]


def test_the_cli_takes_conveyor_before_the_verb():
    args = diagnostics.build_parser().parse_args(["--conveyor", "51", "--conveyor", "52=0.1", "diagnose", "--device", SERIAL])
    options = diagnostics._options(args, {})
    assert diagnostics.conveyor_ids(options.conveyors) == {51: pytest.approx(M_PER_REV), 52: 0.1}


# ---- the belt's board 51 is outside the periodic scan (CAN 1-32): --conveyor names the adapter it hangs on
# WHY (Milestone 1, 2026-12-10, io-diagnostics e0e3b72's gap): `--conveyor 51` alone never found the belt's board, because
# diagnose scans only CAN 1-32 and 51 showed only when an inventory or the expected setup named it.

OTHER_SERIAL = "12038DC8"


def second_adapter(rig):
    """A second fdcanusb on this machine (a by-id link only: it is never opened, this run diagnoses SERIAL)."""

    by_id = rig.tmp / "dev" / "serial" / "by-id"
    (rig.tmp / "dev" / "ttyACM1").write_text("")
    (by_id / f"usb-mjbots_fdcanusb_{OTHER_SERIAL}-if00").symlink_to(rig.tmp / "dev" / "ttyACM1")


def conveyor_paths(records):
    return [record["path"] for record in by_kind(records, "reading") if record["page"] == "conveyor"]


def test_adapter_qualified_conveyor_probes_an_id_outside_the_scan(rig, contract):
    second_adapter(rig)
    records = diagnostics.diagnose(SERIAL, options_for(rig, conveyors=(f"{SERIAL}:51",)), seams_for(rig, motion_bus(1, 51)))
    conform(contract, records)
    assert conveyor_paths(records) == [f"{BUS}/51/conveyor"]
    assert f"{BUS}/51" in {record["path"] for record in by_kind(records, "reading") if record["page"] == "servo"}


def test_a_conveyor_on_another_adapter_is_neither_probed_nor_shown_here(rig, contract):
    second_adapter(rig)
    bus = motion_bus(1, 51)
    records = diagnostics.diagnose(SERIAL, options_for(rig, conveyors=(f"{OTHER_SERIAL}:51",)), seams_for(rig, bus))
    conform(contract, records)
    assert conveyor_paths(records) == []
    assert f"{BUS}/51" not in {record["path"] for record in by_kind(records, "entity")}, "51 was probed on the wrong adapter"


def test_a_bare_conveyor_id_is_probed_when_this_is_the_only_adapter(rig, contract):
    records = diagnostics.diagnose(SERIAL, options_for(rig, conveyors=("51",)), seams_for(rig, motion_bus(1, 51)))
    conform(contract, records)
    assert conveyor_paths(records) == [f"{BUS}/51/conveyor"]


def test_a_bare_conveyor_id_is_not_probed_when_several_adapters_are_present(rig, contract):
    second_adapter(rig)
    records = diagnostics.diagnose(SERIAL, options_for(rig, conveyors=("51",)), seams_for(rig, motion_bus(1, 51)))
    conform(contract, records)
    assert conveyor_paths(records) == [], "ambiguous: name the adapter, ADAPTER:ID"


def test_the_cli_takes_an_adapter_qualified_conveyor():
    args = diagnostics.build_parser().parse_args(
        ["--conveyor", f"{OTHER_SERIAL}:51", "--conveyor", f"{SERIAL}:52=0.1", "diagnose", "--device", SERIAL])
    options = diagnostics._options(args, {})
    assert diagnostics.conveyor_ids(options.conveyors, SERIAL) == {52: 0.1}
    assert diagnostics.conveyor_ids(options.conveyors, OTHER_SERIAL.lower()) == {51: pytest.approx(M_PER_REV)}
    with pytest.raises(ValueError):
        diagnostics.conveyor_ids([f"{SERIAL}:"], SERIAL)
