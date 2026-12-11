"""Two RobotDx gaps the five-bar showed (io-diagnostics lane fivebar-wire, 2026-12-10):

- a motor row read "motor aifitlab-8541438771336": it now reads as the part robotparts names ("SteadyWin GIM4305-10 motor"),
  its robotparts id still in ``identity.model_id``;
- the servo page's Settings form showed only field types: each board's reading now carries ``sources.settings``, the
  robot_msgs ``ServoSettings`` its config values make (max_effort N.m, max_velocity rad/s, watchdog_timeout s).

Fake bus of tests/test_diagnostics_plugin.py: no test opens a real port.

    cd ~/driver_moteus
    env -u VIRTUAL_ENV uv run --group dev pytest -q tests/test_diagnostics_rows_settings.py
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

pytest.importorskip("moteus")
pytest.importorskip("robot_models")

from test_diagnostics_contract_page import BUS  # noqa: E402
from test_diagnostics_fivebar_parts import GIM4305, arm_bus, arm_folder, entities_of  # noqa: E402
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
from driver_moteus import firmware as fw  # noqa: E402

TAU = 2.0 * math.pi


def readings_of(records):
    return {record["path"]: record for record in by_kind(records, "reading")}


# =========================================================================== readable motor rows


def test_a_motor_row_is_named_by_its_part_and_keeps_its_robotparts_id(rig, contract, tmp_path):
    folder = arm_folder(tmp_path)
    records = diagnostics.diagnose(SERIAL, options_for(rig, hardware_folder=folder), seams_for(rig, arm_bus()))
    conform(contract, records)
    rows = entities_of(records)
    gim, jmc = rows[f"{BUS}/14/motor"], rows[f"{BUS}/11/motor"]
    assert gim["name"] == "SteadyWin GIM4305-10 motor" and gim["identity"]["model_id"] == GIM4305
    assert jmc["name"] == "JMC 60ASM400-5-1024C motor" and jmc["identity"]["model_id"] == "jmc-60asm400-5-1024c"
    assert gim["identity"]["manufacturer"] == "SteadyWin" and gim["identity"]["model"] == "GIM4305-10"


def test_the_five_bar_folders_own_gim4305_id_reads_as_the_same_motor():
    """bam_fb_v2 names the wrist motors ``steadywin-gim4305-10`` (the datasheet id), the earlier folder ``aifitlab-...``."""

    assert diagnostics.motor_name("steadywin-gim4305-10") == diagnostics.motor_name(GIM4305) == "SteadyWin GIM4305-10"
    assert diagnostics.motor_name("jmc-60asm200-5-1024c") == "JMC 60ASM200-5-1024C"  # the pendulum's


def test_a_motor_robotparts_does_not_name_here_keeps_its_id_as_its_name():
    (row,) = diagnostics.motor_entities(BUS, [3], {3: _spec("someone-motor-x", "motor")})
    assert row["name"] == "motor someone-motor-x" and row["identity"] == {"model_id": "someone-motor-x"}


def test_the_names_are_robotparts_own_brand_and_model():
    """Oracle: robotparts' catalog (a dev-only check, like the contract): every name is ``<brand> <model>`` as robotparts states
    them, case-insensitively for the brand (robotparts v1 spells it "Steadywin")."""

    root = Path("/home/bam/robotparts/python")
    if not root.exists():
        pytest.skip("robotparts is not on this machine")
    sys.path.insert(0, str(root))
    try:
        import robotparts  # noqa: PLC0415
        import robotparts.v2 as v2  # noqa: PLC0415
    except Exception as error:  # noqa: BLE001
        pytest.skip(f"robotparts does not import here: {error}")
    finally:
        sys.path.remove(str(root))
    checked = 0
    for part_id, (brand, model) in diagnostics.MOTOR_NAMES.items():
        part = None
        for getter in (v2.get, robotparts.get):
            try:
                part = getter(part_id)
                break
            except Exception:  # noqa: BLE001 - a part kept only in the other catalog, or in a user folder
                continue
        if part is None:
            continue
        # a part robotparts knows only by family (model None) has no model here either: its row says so in words
        assert (str(part.brand).lower(), part.model) == (brand.lower(), model), part_id
        checked += 1
    assert checked >= 3


# =========================================================================== Settings with values


def test_each_reading_carries_the_servo_settings_its_config_makes(rig, contract, tmp_path):
    bus = arm_bus()
    for board in bus.boards.values():
        board.config = {**board.config, "servo.max_velocity": "8", "motor.Kv": "157.474"}
    records = diagnostics.diagnose(SERIAL, options_for(rig, hardware_folder=arm_folder(tmp_path)), seams_for(rig, bus))
    conform(contract, records)
    settings = readings_of(records)[f"{BUS}/14"]["sources"]["settings"]
    kt = fw.TORQUE_FACTOR / 157.474
    assert settings["max_effort"] == pytest.approx(20.0 * kt / 0.1)  # servo.max_current_A x Kt / rotor_to_output_ratio
    assert settings["max_velocity"] == pytest.approx(8.0 * TAU)  # rev/s at the output -> rad/s
    assert settings["watchdog_timeout"] == pytest.approx(0.1)
    assert "header" not in settings


def test_a_key_the_board_does_not_answer_is_a_missing_setting_not_a_made_up_one(rig, contract, tmp_path):
    """The fake answers no servo.max_velocity and no motor.Kv: those settings are null (the form shows them unread), the
    watchdog still reads, and the config verdict is not made worse by two keys only the Settings form uses."""

    records = diagnostics.diagnose(SERIAL, options_for(rig, hardware_folder=arm_folder(tmp_path)), seams_for(rig, arm_bus()))
    conform(contract, records)
    settings = readings_of(records)[f"{BUS}/14"]["sources"]["settings"]
    assert settings == {"max_effort": None, "max_velocity": None, "watchdog_timeout": pytest.approx(0.1)}
    config = [record for record in by_kind(records, "status") if record["path"] == f"{BUS}/14" and record["name"].endswith("config")]
    assert config and all(record["level"] == "ok" for record in config), config


def test_a_kv_of_zero_uses_the_firmwares_default_torque_constant():
    settings = diagnostics.servo_settings_of({"servo.max_current_A": 2.0, "servo.max_velocity": 1.0, "servo.default_timeout_s": 0.2,
                                               "motor.Kv": 0.0, "motor_position.rotor_to_output_ratio": 0.1})
    assert settings["max_effort"] == pytest.approx(2.0 * fw.DEFAULT_TORQUE_CONSTANT / 0.1)


def _spec(part_id, role):
    from robot_msgs.control import ComponentSpec, PartUse  # noqa: PLC0415

    return ComponentSpec("j", can_id=3, parts=(PartUse(part_id, role),))
