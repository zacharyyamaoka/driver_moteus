"""The moteus plugin's contract page in RobotDx (io-diagnostics docs/contract-pages.md) and the motor a deployment's hardware
folder names, on the fake bus of tests/test_diagnostics_plugin.py: no test opens a real port.

- ``describe`` declares the servo contract and robot_models' own SERVO page as ``contract-page/0`` JSON;
- ``diagnose`` adds one ``reading`` per board it hears, a robot_msgs ``ServoState`` in SI units, built from the query replies it
  already reads (no extra frame, no write), and leaves every other record as it was;
- ``--hardware-folder`` adds the motor wired to a board the folder names (an entity reached via the board: no reading, no page).

    cd ~/driver_moteus
    env -u VIRTUAL_ENV uv run --group dev pytest -q tests/test_diagnostics_contract_page.py
"""

from __future__ import annotations

import json
import math
import textwrap

import pytest

moteus = pytest.importorskip("moteus")
pytest.importorskip("robot_models")

from robot_models.interfaces import SERVO  # noqa: E402
from robot_models.interfaces.page import page_problems  # noqa: E402
from robot_msgs.control.hardware_folder import write_lock  # noqa: E402
from test_diagnostics_plugin import (  # noqa: E402, F401 - the fakes and their autouse tripwires
    NOW,
    SERIAL,
    FakeBoard,
    FakeBus,
    FakeTransport,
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

BUS = f"fdcanusb-{SERIAL}/can"
# What each fake board's query reply carries beside mode / fault / voltage / temperature, as moteus reports it: output
# revolutions, revolutions per second, N.m (the default query's position / velocity / torque registers).
MOTION = {1: (0.25, 0.5, 0.12), 14: (-0.5, 0.0, -1.5), 15: (0.0, -0.25, 0.0)}


class MotionTransport(FakeTransport):
    """The fake transport, whose query replies also carry position, velocity and torque, as a real moteus's default query
    reply does (the fake of test_diagnostics_plugin answers only the four registers the plugin read before)."""

    async def cycle(self, commands, *args, **kwargs):
        replies = await super().cycle(commands, *args, **kwargs)
        for reply in replies:
            if moteus.Register.MODE in reply.values and reply.id in MOTION:
                position, velocity, torque = MOTION[reply.id]
                reply.values.update({moteus.Register.POSITION: position, moteus.Register.VELOCITY: velocity,
                                     moteus.Register.TORQUE: torque})
        return replies


class MotionBus(FakeBus):
    def fdcanusb(self, path=None, **kwargs):
        transport = super().fdcanusb(path, **kwargs)
        return MotionTransport(self, deaf=transport.deaf)


def motion_bus(*can_ids):
    return MotionBus([FakeBoard(can_id) for can_id in can_ids])


def pendulum_folder(tmp_path, *, bus_serial=SERIAL, can_id=15):
    """A hardware folder (robot_msgs hwc/1) shaped like bam_robot_descriptions' pendulum_can11: one joint on one board, built
    from a driver, a motor and a gearbox, locked."""

    folder = tmp_path / "hardware" / "pendulum"
    folder.mkdir(parents=True)
    (folder / "hardware.py").write_text(textwrap.dedent(f'''
        from robot_msgs.control import ComponentSpec, HardwareDescription, PartUse

        HINGE = ComponentSpec("can11_hinge", can_id={can_id}, kind="revolute", parts=(
            PartUse("mjbots-moteus-r4-11", "driver"),
            PartUse("jmc-60asm200-5-1024c", "motor"),
            PartUse("stepperonline-ad60-g10-d14", "gearbox"),
        ))
        HARDWARE = HardwareDescription(name="pendulum", version="v1", bus="fdcanusb:{bus_serial}", components=(HINGE,))
    '''))
    write_lock(folder)
    return folder


# =========================================================================== describe


def test_describe_declares_the_servo_contract_and_its_page_as_contract_page_0():
    described = diagnostics.describe()
    assert described["contract"] == "servo"
    page = described["pages"]["servo"]
    assert page["schema"] == "contract-page/0" and page["title"] == SERVO.page.title
    assert [section["title"] for section in page["sections"]] == ["State", "Command", "Settings"]
    assert page_problems(SERVO) == []  # every field the page names exists on the contract's types
    state = page["sections"][0]["panels"]
    assert state[0] == {"kind": "link", "title": "Joint", "source": "state", "side_effect": state[0]["side_effect"],
                        "field": "name", "to": "joint"}
    motion = next(panel for panel in state if panel["title"] == "Motion")
    assert motion["kind"] == "plot" and {"path": "position", "unit": "rad", "label": "position"} in motion["fields"]
    # Command and Settings name no fields: each lists its contract type's fields (generated from ServoCommand / ServoSettings)
    command = page["sections"][1]["panels"][0]
    assert command["kind"] == "command_form" and command["generated"] is True
    rows = {row["path"]: row for row in command["fields"]}
    assert rows["position"]["type"] == "array" and rows["name"]["type"] == "tuple[str]"
    assert "header" not in [row["path"] for row in command["fields"]]
    settings = page["sections"][2]["panels"][0]
    assert settings["kind"] == "settings_form" and settings["generated"] is True and settings["fields"]
    json.dumps(described, allow_nan=False)  # one JSON line


# =========================================================================== diagnose: one reading per board


def test_diagnose_adds_one_servo_reading_per_board_it_hears_in_si_units(rig, contract):
    bus = motion_bus(1, 14, 15)
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    parsed = conform(contract, records)
    assert sum(isinstance(record, contract.Reading) and record.page == "servo" for record in parsed) == 3

    readings = {record["path"]: record for record in by_kind(records, "reading") if record["page"] == "servo"}
    assert set(readings) == {f"{BUS}/1", f"{BUS}/14", f"{BUS}/15"}
    for can_id, (position_rev, velocity_rev_s, torque_nm) in MOTION.items():
        reading = readings[f"{BUS}/{can_id}"]
        assert reading["page"] == "servo" and reading["stamp"] == NOW and reading["expected_period_s"] == 300.0
        assert reading["source"] == "moteus_servo"
        value = reading["value"]
        assert value["name"] == [f"can{can_id}"]
        assert value["position"] == [pytest.approx(position_rev * 2 * math.pi)]  # rad
        assert value["velocity"] == [pytest.approx(velocity_rev_s * 2 * math.pi)]  # rad/s
        assert value["effort"] == [pytest.approx(torque_nm)]  # N.m
        assert value["temperature"] == [31.0] and value["voltage"] == [36.5] and value["fault"] == [0]
        assert value["header"]["stamp"] == NOW
    assert_read_only(bus)  # query frames and console reads only: the reading cost no frame and no write


def test_a_board_that_does_not_answer_gets_no_reading(rig, contract):
    bus = MotionBus([FakeBoard(1), FakeBoard(14), FakeBoard(15, answers=False)])
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    conform(contract, records)
    assert {record["path"] for record in by_kind(records, "reading") if record["page"] == "servo"} == {f"{BUS}/1", f"{BUS}/14"}
    assert f"{BUS}/15" in {record["path"] for record in by_kind(records, "entity")}  # still a row, as before


def test_a_reply_without_motion_registers_reads_as_unmeasured_not_zero(rig, contract):
    bus = FakeBus([FakeBoard(1)])  # the plain fake: mode, fault, voltage, temperature only
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    conform(contract, records)
    (reading,) = [record for record in by_kind(records, "reading") if record["page"] == "servo"]
    assert reading["value"]["position"] == [None] and reading["value"]["velocity"] is None
    assert reading["value"]["effort"] is None and reading["value"]["voltage"] == [36.5]


def test_every_record_but_the_readings_is_what_it_was(rig, monkeypatch):
    """The readings are additive: drop them and the run is byte-for-byte the one without them."""

    with_readings = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, motion_bus(1, 14, 15)))
    monkeypatch.setattr(diagnostics, "servo_readings", lambda *args, **kwargs: [])
    monkeypatch.setattr(diagnostics, "can_bus_reading", lambda *args, **kwargs: [])
    without = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, motion_bus(1, 14, 15)))
    assert [untimed(record) for record in with_readings if record["record"] != "reading"] == [untimed(r) for r in without]
    assert len(with_readings) == len(without) + 3 + 1  # a servo reading per board, and the adapter's can_bus reading


def untimed(record):
    """A record without the wall-clock cycle timings (``cycle_time_*``), which differ from run to run on any bus."""

    out = dict(record)
    if "measurements" in out:
        out["measurements"] = [item for item in out["measurements"] if not item["key"].startswith("cycle_time")]
    return out


def test_a_passive_run_has_no_reading(rig, contract):
    bus = motion_bus(1)
    records = diagnostics.diagnose(SERIAL, options_for(rig, passive=True), seams_for(rig, bus))
    conform(contract, records)
    assert by_kind(records, "reading") == []


# =========================================================================== --hardware-folder: the motor wired to its board


def test_the_hardware_folder_adds_the_motor_wired_to_the_board_it_names(rig, contract, tmp_path):
    folder = pendulum_folder(tmp_path, can_id=15)
    records = diagnostics.diagnose(SERIAL, options_for(rig, hardware_folder=folder), seams_for(rig, motion_bus(1, 14, 15)))
    parsed = conform(contract, records)

    motors = [record for record in by_kind(records, "entity") if record["path"].endswith("/motor")]
    assert motors == [{"schema": contract.SCHEMA, "record": "entity", "path": f"{BUS}/15/motor",
                       "name": "JMC 60ASM200-5-1024C motor", "kind": "part", "via": f"{BUS}/15",
                       "identity": {"model_id": "jmc-60asm200-5-1024c", "manufacturer": "JMC", "model": "60ASM200-5-1024C"},
                       "owner": "moteus_servo",
                       "declared_by": str(folder)}]  # PEP 0008: RobotDx says where it comes from, not a borrowed link
    # the motor has no reading (no page): its board's page is the servo's, and names the joint the folder gives it
    assert f"{BUS}/15/motor" not in {record["path"] for record in by_kind(records, "reading")}
    readings = {record["path"]: record for record in by_kind(records, "reading")}
    assert readings[f"{BUS}/15"]["value"]["name"] == ["can11_hinge"]
    assert readings[f"{BUS}/1"]["value"]["name"] == ["can1"]
    # bolted parts (the gearbox) are never nested under the board: they are reached through the joint
    assert not any("gearbox" in record["path"] or "ad60" in record["path"] for record in by_kind(records, "entity"))
    assert not [record for record in parsed if isinstance(record, contract.DiagnosticStatus) and record.level != "ok"]


def test_a_hardware_folder_for_another_adapter_adds_nothing(rig, contract, tmp_path):
    folder = pendulum_folder(tmp_path, bus_serial="28B3A25D", can_id=15)
    records = diagnostics.diagnose(SERIAL, options_for(rig, hardware_folder=folder), seams_for(rig, motion_bus(15)))
    conform(contract, records)
    assert not [record for record in by_kind(records, "entity") if record["path"].endswith("/motor")]


def test_a_stale_hardware_folder_is_a_warning_on_the_adapter_not_a_crash(rig, contract, tmp_path):
    folder = pendulum_folder(tmp_path, can_id=15)
    (folder / "hardware.py").write_text((folder / "hardware.py").read_text() + "\n# edited after the lock\n")
    records = diagnostics.diagnose(SERIAL, options_for(rig, hardware_folder=folder), seams_for(rig, motion_bus(15)))
    conform(contract, records)
    problem = next(record for record in by_kind(records, "status") if record["name"].endswith(": hardware folder"))
    assert problem["level"] == "warn" and problem["path"] == f"fdcanusb-{SERIAL}"
    assert problem["code"] == "HardwareFolderUnreadable" and str(folder) in problem["message"]
    assert not [record for record in by_kind(records, "entity") if record["path"].endswith("/motor")]


def test_the_cli_takes_the_hardware_folder_before_the_verb(tmp_path):
    options = diagnostics._options(
        diagnostics.build_parser().parse_args(["--hardware-folder", str(tmp_path), "diagnose", "--device", SERIAL]), {})
    assert options.hardware_folder == tmp_path
    assert diagnostics._options(diagnostics.build_parser().parse_args(["diagnose", "--device", SERIAL]), {}).hardware_folder is None
