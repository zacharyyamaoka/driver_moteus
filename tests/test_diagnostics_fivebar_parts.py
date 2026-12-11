"""The five-bar arm's boards in RobotDx (io-diagnostics lane moteus-parts, 2026-12-10): moteus c1 x4 and their GIM4305 motors.

- ``--hardware-folder`` repeats: the pendulum's folder and the five-bar arm's live side by side, each applying only to the adapter
  its bus names; one flag behaves exactly as before.
- ``--description-for`` scopes the robot description's parts to one folder's joints (the pendulum's nine parts never land on the
  arm's joints).
- a c1 (family 2) answers as ``mjbots-moteus-c1`` and its GIM4305-10SHS is a motor row via it, from the folder.
- the twin of a c1 starts from a c1's own dump (``conf_table.image_for_model``), not the r4.11's.

Fake bus of tests/test_diagnostics_plugin.py: no test opens a real port.

    cd ~/driver_moteus
    env -u VIRTUAL_ENV uv run --group dev pytest -q tests/test_diagnostics_fivebar_parts.py
"""

from __future__ import annotations

import asyncio
import textwrap

import pytest

pytest.importorskip("moteus")
pytest.importorskip("robot_models")

from robot_msgs.control.hardware_folder import write_lock  # noqa: E402
from test_diagnostics_contract_page import BUS, motion_bus, pendulum_folder  # noqa: E402
from test_diagnostics_plugin import (  # noqa: E402, F401 - the fakes and their autouse tripwires
    SERIAL,
    FakeBoard,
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
from driver_moteus.conf_table import C1_IMAGE, DEFAULT_IMAGE, ConfTable, image_for_model  # noqa: E402
from driver_moteus.firmware_twin import FirmwareTwin  # noqa: E402

GIM4305 = "aifitlab-8541438771336"


def arm_folder(tmp_path, *, bus_serial=SERIAL):
    """Shaped like bam_robot_descriptions hardware/fivebar_arm: CAN 11 an r4.11 + JMC + AD60, CAN 14 a c1 + GIM4305."""

    folder = tmp_path / "hardware" / "fivebar_arm"
    folder.mkdir(parents=True)
    (folder / "hardware.py").write_text(textwrap.dedent(f'''
        from robot_msgs.control import ComponentSpec, HardwareDescription, PartUse

        J1 = ComponentSpec("J1", can_id=11, parts=(PartUse("mjbots-moteus-r4-11", "driver"),
                           PartUse("jmc-60asm400-5-1024c", "motor"), PartUse("stepperonline-ad60-g10-d14", "gearbox")))
        W1 = ComponentSpec("W1", can_id=14, parts=(PartUse("mjbots-moteus-c1", "driver"), PartUse("{GIM4305}", "motor")))
        HARDWARE = HardwareDescription(name="fivebar_arm", version="v1", bus="fdcanusb:{bus_serial}", components=(J1, W1))
    '''))
    write_lock(folder)
    return folder


def arm_bus():
    """CAN 11 an r4.11 (family 0, hwrev 8), CAN 14 a c1 (family 2), as each board's own firmware reports it."""

    bus = motion_bus(11, 14)
    # WHY values(): FakeBus.boards is keyed by CAN id since 1108d3b (frames delivered only to the addressed board)
    for board in bus.boards.values():
        board.family, board.hwrev = (0, 8) if board.can_id == 11 else (2, 0)
    return bus


def entities_of(records):
    return {record["path"]: record for record in by_kind(records, "entity")}


def test_a_c1_with_its_gim4305_is_a_board_row_and_a_motor_row(rig, contract, tmp_path):
    folder = arm_folder(tmp_path)
    records = diagnostics.diagnose(SERIAL, options_for(rig, hardware_folder=folder), seams_for(rig, arm_bus()))
    conform(contract, records)
    rows = entities_of(records)
    assert rows[f"{BUS}/14"]["identity"]["model_id"] == "mjbots-moteus-c1"
    assert rows[f"{BUS}/11"]["identity"]["model_id"] == "mjbots-moteus-r4-11"
    assert rows[f"{BUS}/14/motor"]["identity"]["model_id"] == GIM4305  # + its brand and model (test_diagnostics_rows_settings)
    assert rows[f"{BUS}/14/motor"]["via"] == f"{BUS}/14" and rows[f"{BUS}/14/motor"]["declared_by"] == str(folder)
    assert rows[f"{BUS}/11/motor"]["identity"]["model_id"] == "jmc-60asm400-5-1024c"
    assert [item["model_id"] for item in rows[f"{BUS}/14/W1"]["assembly"]] == ["mjbots-moteus-c1", GIM4305]
    readings = {record["path"]: record for record in by_kind(records, "reading")}
    assert readings[f"{BUS}/14"]["value"]["name"] == ["W1"]


def test_two_folders_each_apply_only_to_the_adapter_their_bus_names(rig, contract, tmp_path):
    here = arm_folder(tmp_path / "a")
    elsewhere = pendulum_folder(tmp_path / "b", bus_serial="28B3A25D", can_id=14)
    records = diagnostics.diagnose(SERIAL, options_for(rig, hardware_folder=(elsewhere, here)), seams_for(rig, arm_bus()))
    conform(contract, records)
    motors = {path: record for path, record in entities_of(records).items() if path.endswith("/motor")}
    assert set(motors) == {f"{BUS}/11/motor", f"{BUS}/14/motor"}
    assert {record["declared_by"] for record in motors.values()} == {str(here)}
    assert not [record for record in by_kind(records, "status") if record.get("code") == "HardwareFolderUnreadable"]


def test_one_unreadable_folder_of_two_warns_by_name_and_the_other_still_applies(rig, contract, tmp_path):
    here = arm_folder(tmp_path)
    missing = tmp_path / "hardware" / "pendulum_can11"
    records = diagnostics.diagnose(SERIAL, options_for(rig, hardware_folder=(missing, here)), seams_for(rig, arm_bus()))
    conform(contract, records)
    (warning,) = [record for record in by_kind(records, "status") if record.get("code") == "HardwareFolderUnreadable"]
    assert warning["name"].endswith(": hardware folder pendulum_can11") and str(missing) in warning["message"]
    assert f"{BUS}/14/motor" in entities_of(records)


DESCRIPTION = textwrap.dedent('''
    from dataclasses import dataclass

    @dataclass(frozen=True)
    class PartRef:
        part_id: str
        role: str = ""

    PARTS = (PartRef("bam-robotics-1-dof-arm-plate", role="arm plate"),)
''')


def test_the_description_parts_land_only_on_the_folder_they_are_for(rig, contract, tmp_path):
    (tmp_path / "pendulum_parts.py").write_text(DESCRIPTION)
    folder = arm_folder(tmp_path)
    options = dict(hardware_folder=folder, description_parts="pendulum_parts:PARTS", description_path=tmp_path)
    scoped = diagnostics.diagnose(SERIAL, options_for(rig, description_for="pendulum_can11", **options), seams_for(rig, arm_bus()))
    assert "bam-robotics-1-dof-arm-plate" not in {item["model_id"] for item in entities_of(scoped)[f"{BUS}/14/W1"]["assembly"]}
    unscoped = diagnostics.diagnose(SERIAL, options_for(rig, **options), seams_for(rig, arm_bus()))
    assert "bam-robotics-1-dof-arm-plate" in {item["model_id"] for item in entities_of(unscoped)[f"{BUS}/14/W1"]["assembly"]}


def test_the_cli_takes_several_folders_and_one_stays_a_path(tmp_path):
    parse = diagnostics.build_parser().parse_args
    one = diagnostics._options(parse(["--hardware-folder", str(tmp_path), "diagnose", "--device", SERIAL]), {})
    assert one.hardware_folder == tmp_path
    two = diagnostics._options(parse(["--hardware-folder", str(tmp_path / "a"), "--hardware-folder", str(tmp_path / "b"),
                                      "--description-for", "a", "diagnose", "--device", SERIAL]), {})
    assert two.hardware_folder == (tmp_path / "a", tmp_path / "b") and two.description_for == "a"


# =========================================================================== the twin as each board type


def test_each_board_type_has_its_own_shipped_image():
    assert image_for_model("mjbots-moteus-c1").name == C1_IMAGE
    assert image_for_model("mjbots-moteus-r4-11").name == DEFAULT_IMAGE
    assert image_for_model("").name == DEFAULT_IMAGE and image_for_model(None).name == DEFAULT_IMAGE
    c1, r4 = ConfTable.from_image(image_for_model("mjbots-moteus-c1")), ConfTable.from_image(image_for_model("mjbots-moteus-r4-11"))
    assert c1.keys() == r4.keys(), "one firmware schema: the c1 needs no other settings table"
    assert c1["servo.current_sense_ohm"] == pytest.approx(0.002) and r4["servo.current_sense_ohm"] == pytest.approx(0.0005)
    assert c1["motor.poles"] == 28 and r4["motor.poles"] == 10  # the GIM4305's 28 poles, the JMC's 10
    assert c1["id.id"] == 14


def test_a_twin_seeded_as_a_c1_answers_with_the_c1s_values():
    twin = FirmwareTwin(None, 14, image=image_for_model("mjbots-moteus-c1"))
    assert asyncio.run(twin.conf_get("motor.Kv")) == pytest.approx(157.474)
    assert asyncio.run(twin.conf_get("servo.max_voltage")) == pytest.approx(44.0)
    twin.close()
