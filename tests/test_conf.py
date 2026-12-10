"""The twin's config table answers ``conf`` the way the board does (mjlib 0dacef30, moteus e158ce7; conf_table.py).

Zach, 2026-12-10: "we need to be able to set config, and have it reject it, update it internally etc".
"""

from __future__ import annotations

import asyncio
import math

import pytest

from driver_moteus import ConfError, ConfTable, MoteusBoard, MoteusCommand, MoteusConfigError, Servo, VirtualClock
from driver_moteus.conf_table import parse_like_mjlib, read_image


def twin():
    return Servo(None, 11, backend="twin", clock=VirtualClock())


def test_the_table_is_the_dump_key_for_key():
    rows = read_image()
    table = ConfTable(rows)
    assert len(table.keys()) == len(rows) == 2116
    assert table.enumerate()[0] == "uuid.uuid.0 0"  # zeroed in the shipped image
    assert table.key("servo.pid_position.kp").ctype == "float" and not table.key("servo.pid_position.kp").inferred
    assert table.key("servo.timeout_mode").ctype == "u8"
    assert table.key("aux1.i2c.i2c_hz").inferred


def test_unknown_group_and_unknown_field_are_refused_with_the_boards_lines():
    table = ConfTable.from_image()
    with pytest.raises(ConfError, match="ERR unknown group"):
        table.set("nosuchgroup.kp", "1")
    with pytest.raises(ConfError, match="ERR error setting"):
        table.set("servo.no_such_field", "1")
    with pytest.raises(ConfError, match="ERR error reading"):
        table.get("servo.no_such_field")


@pytest.mark.parametrize(("ctype", "text", "stored"), [
    ("float", "abc", 0.0),         # strtof, end pointer ignored: no digits -> 0
    ("float", "12abc", 12.0),
    ("float", "nan", math.nan),
    ("float", "0.1", 0.10000000149011612),  # a C float
    ("u8", "300", 44),             # 300 wraps in a uint8_t
    ("u8", "-1", 255),
    ("u16", "70000", 4464),
    ("i8", "0x10", 16),            # strtoll base 0
    ("i8", "010", 8),              # ... octal
    ("bool", "2", 1),
    ("bool", "abc", 0),
])
def test_values_are_parsed_like_mjlib_and_never_refused(ctype, text, stored):
    value = parse_like_mjlib(ctype, text)
    assert (math.isnan(value) and math.isnan(stored)) or value == stored


def test_pwm_rate_is_clamped_by_update_config_after_the_u16_wraps():
    board = MoteusBoard()
    assert board.conf_set("servo.pwm_rate_hz", 70000) == 15000  # 70000 -> 4464 (u16) -> clamped up to 15 kHz
    assert board.conf_get("servo.pwm_rate_hz") == 15000
    assert board.conf_set("servo.pwm_rate_hz", 40001) == 40000  # even only
    assert board.config.period_s == pytest.approx(1 / 20000)   # > 30 kHz: the ISR runs at half rate


def test_max_current_is_clamped_to_what_the_shunt_can_sense():
    board = MoteusBoard()
    gain, shunt = board.conf_get("drv8323_conf.csa_gain"), board.conf_get("servo.current_sense_ohm")
    sensable = 0.95 * 0.5 * 2.8 / gain / shunt
    assert board.conf_set("servo.max_current_A", 1e6) == pytest.approx(sensable, rel=1e-6)


def test_a_refused_change_alters_nothing():
    servo = twin()
    before = asyncio.run(servo.conf_enumerate())
    with pytest.raises(MoteusConfigError) as error:
        asyncio.run(servo.conf_set("servo.pid_position.kpp", 1.0))
    assert error.value.reply == "ERR error setting"
    assert asyncio.run(servo.conf_enumerate()) == before


def test_persist_is_refused_on_the_twin_and_changes_nothing():
    servo = twin()
    kp = asyncio.run(servo.conf_get("servo.pid_position.kp"))
    with pytest.raises(ValueError, match="no flash"):
        asyncio.run(servo.conf_set("servo.pid_position.kp", kp + 1, persist=True))
    assert asyncio.run(servo.conf_get("servo.pid_position.kp")) == kp
    with pytest.raises(ValueError, match="no flash"):
        asyncio.run(servo.conf_write())


def test_an_accepted_change_takes_effect_on_the_next_tick():
    board = MoteusBoard()
    board.conf_set("servo.pid_position.ki", 0.0)
    board.command(MoteusCommand.position(0.01))  # small: no current limit acts
    first = board.tick(0.0, 0.0).torque_nm
    board.conf_set("servo.pid_position.kp", float(board.conf_get("servo.pid_position.kp")) / 2)
    board.command(MoteusCommand.position(0.01))  # small: no current limit acts
    second = board.tick(0.0, 0.0).torque_nm
    assert second == pytest.approx(first / 2, rel=1e-6)


def test_changing_the_encoder_config_while_controlling_faults_config_changed_41():
    board = MoteusBoard()
    board.command(MoteusCommand.position(0.0))
    assert board.tick(0.0, 0.0).mode == 10
    board.conf_set("motor_position.rotor_to_output_ratio", 0.2)
    assert (board.mode, board.fault) == (1, 41)
    board.stop()
    assert board.tick(0.0, 0.0).mode == 0
    board.conf_set("motor_position.rotor_to_output_ratio", 0.1)  # stopped: no fault
    assert (board.mode, board.fault) == (0, 0)


def test_power_cycle_restores_flash_and_write_saves_to_it():
    board = MoteusBoard()
    kp = board.conf_get("servo.pid_position.kp")
    board.conf_set("servo.pid_position.kp", 1.0)
    board.power_cycle()
    assert board.conf_get("servo.pid_position.kp") == kp
    board.conf_set("servo.pid_position.kp", 1.0)
    board.conf_write()
    board.power_cycle()
    assert board.conf_get("servo.pid_position.kp") == 1.0
