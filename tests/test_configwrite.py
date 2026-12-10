"""The guarded config write (lifted from bam_rack_twin), run on the twin: backup, read back, roll back, flash rules."""

from __future__ import annotations

import asyncio
import json

import pytest

from driver_moteus import MoteusCommand, MoteusConfig, MoteusConfigError, Servo, VirtualClock
from driver_moteus.configwrite import Refused, guarded_write, parse_assignments


def twin():
    return Servo(MoteusConfig(), 11, backend="twin", clock=VirtualClock())


def test_a_ram_write_backs_up_the_whole_table_reads_back_and_leaves_a_receipt(tmp_path):
    servo = twin()
    receipt = asyncio.run(guarded_write(servo, {"servo.pid_position.kp": 75.0}, tmp_path, reason="test"))
    assert receipt["changed"]["servo.pid_position.kp"] == {"before": 200.0, "requested": 75.0, "after": 75.0}
    assert receipt["backup_kind"] == "full (conf enumerate)"
    assert len((tmp_path / receipt["backup"].split("/")[-1]).read_text().splitlines()) == 2116
    assert json.loads((tmp_path / receipt["receipt"].split("/")[-1]).read_text())["flashed"] is False
    assert asyncio.run(servo.conf_get("servo.pid_position.kp")) == 75.0


def test_a_value_the_board_does_not_keep_rolls_every_key_back(tmp_path):
    servo = twin()
    with pytest.raises(Refused, match="reads back 15000"):
        asyncio.run(guarded_write(servo, {"servo.pid_position.kp": 75.0, "servo.pwm_rate_hz": 70000}, tmp_path))
    assert asyncio.run(servo.conf_get("servo.pid_position.kp")) == 200.0
    assert asyncio.run(servo.conf_get("servo.pwm_rate_hz")) == 30000


def test_an_unknown_key_is_refused_before_anything_is_written(tmp_path):
    servo = twin()
    with pytest.raises(Refused, match="could not be read"):
        asyncio.run(guarded_write(servo, {"servo.pid_position.kp": 75.0, "servo.nope": 1.0}, tmp_path))
    assert asyncio.run(servo.conf_get("servo.pid_position.kp")) == 200.0


def test_a_controlling_board_is_refused_unless_holding_is_allowed_and_never_flashed(tmp_path):
    servo = twin()
    asyncio.run(servo.cycle(MoteusCommand.position(0.0)))
    servo.clock.advance(0.01)
    with pytest.raises(Refused, match="not stopped"):
        asyncio.run(guarded_write(servo, {"servo.pid_position.kd": 2.0}, tmp_path))
    with pytest.raises(Refused, match="PWM overrun"):
        asyncio.run(guarded_write(servo, {"servo.pid_position.kd": 2.0}, tmp_path, persist=True, allow_holding=True))
    receipt = asyncio.run(guarded_write(servo, {"servo.pid_position.kd": 2.0}, tmp_path, allow_holding=True))
    assert receipt["changed"]["servo.pid_position.kd"]["after"] == 2.0


def test_flashing_the_twin_is_refused(tmp_path):
    with pytest.raises(ValueError, match="no flash"):
        asyncio.run(guarded_write(twin(), {"servo.pid_position.kd": 2.0}, tmp_path, persist=True))


def test_assignments_parse_and_refuse_non_finite():
    assert parse_assignments(["servo.pid_position.kp=75"]) == {"servo.pid_position.kp": 75.0}
    with pytest.raises(Refused):
        parse_assignments(["servo.pid_position.kp=nan"])
    with pytest.raises(Refused):
        parse_assignments(["kp"])


def test_the_config_error_carries_the_boards_line():
    with pytest.raises(MoteusConfigError) as error:
        asyncio.run(twin().conf_get("nosuch.key"))
    assert error.value.reply == "ERR unknown group"
