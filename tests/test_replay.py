"""Success ladder D2: the firmware twin replays recorded real ``conf`` sessions and answers identically.

Oracle: what the real board answered, recorded on the rack (bam_rack_twin's guarded writes, 2026-11-15/16, on
/archive), never this package's code. A doctored recording must fail (the harness can say no).
"""

from __future__ import annotations

import asyncio
import json
from pathlib import Path

import pytest

from driver_moteus import replay
from driver_moteus.conf_table import DEFAULT_IMAGE

RECORDED = Path("/archive/datasets/bam_rig/onedof_2026-11-15/config_backups")
SHIPPED_IMAGE = Path(replay.__file__).parent / "data" / DEFAULT_IMAGE


@pytest.mark.skipif(not RECORDED.is_dir(), reason="the rack's recorded sessions live on /archive")
@pytest.mark.parametrize("path", sorted(RECORDED.glob("*-write.json")) or [None], ids=lambda p: p and p.name)
def test_every_recorded_real_session_replays_identically(path):
    session = replay.load(path)
    assert session.image.exists() and len(session.steps) >= 3
    assert replay.replay(session) == []


def write_session(tmp_path: Path, rows: list[dict]) -> Path:
    path = tmp_path / "session.jsonl"
    header = {"schema": replay.SCHEMA, "can_id": 11, "image": str(SHIPPED_IMAGE)}
    path.write_text("\n".join(json.dumps(row) for row in [header, *rows]) + "\n")
    return path


def test_refusals_and_clamps_replay_with_the_boards_own_lines(tmp_path):
    session = replay.load(write_session(tmp_path, [
        {"op": "set", "key": "servo.pid_position.kpp", "value": "50", "reply": "ERR error setting"},
        {"op": "set", "key": "nosuchgroup.x", "value": "1", "reply": "ERR unknown group"},
        {"op": "get", "key": "servo.pid_position.kpp", "reply": "ERR error reading"},
        {"op": "set", "key": "servo.pwm_rate_hz", "value": "40001", "reply": "OK"},
        {"op": "get", "key": "servo.pwm_rate_hz", "reply": "40000"},
    ]))
    assert replay.replay(session) == []


def test_a_doctored_recording_fails(tmp_path):
    session = replay.load(write_session(tmp_path, [
        {"op": "set", "key": "servo.pid_position.kpp", "value": "50", "reply": "OK"},
        {"op": "set", "key": "servo.pwm_rate_hz", "value": "40001", "reply": "OK"},
        {"op": "get", "key": "servo.pwm_rate_hz", "reply": "40001"},
    ]))
    mismatches = replay.replay(session)
    assert [m.index for m in mismatches] == [0, 2]
    assert "ERR error setting" in str(mismatches[0]) and "40000" in str(mismatches[1])


def test_the_cli_exits_1_on_a_mismatch_and_0_on_a_match(tmp_path, capsys):
    good = write_session(tmp_path, [{"op": "set", "key": "servo.pwm_rate_hz", "value": "40001", "reply": "OK"}])
    assert replay.main(["replay", str(good)]) == 0
    bad = write_session(tmp_path, [{"op": "set", "key": "servo.nope", "value": "1", "reply": "OK"}])
    assert replay.main(["replay", str(bad)]) == 1
    assert "FAIL" in capsys.readouterr().out


def test_record_refuses_without_the_real_flag(monkeypatch, tmp_path):
    monkeypatch.delenv("DRIVER_MOTEUS_REAL", raising=False)
    assert replay.main(["record", "--can-id", "11", "--fdcanusb", "X", "--out", str(tmp_path / "s.jsonl")]) == 2


class FakeBoard:
    """The recorder's peer, standing in for a real board (a dict of keys; unknown keys refused as the board does)."""

    def __init__(self):
        self.values = {"servo.pid_position.kp": 200.0}
        self.writes: list[tuple[str, object]] = []

    async def conf_get(self, key):
        from driver_moteus import MoteusConfigError

        if key not in self.values:
            raise MoteusConfigError(key, "ERR error reading")
        return self.values[key]

    async def conf_set(self, key, value):
        from driver_moteus import MoteusConfigError

        if key not in self.values:
            raise MoteusConfigError(key, "ERR error setting")
        self.writes.append((key, value))
        self.values[key] = float(value)


def test_the_recorder_writes_get_set_get_and_restores_every_key(tmp_path):
    board = FakeBoard()
    image = tmp_path / "s.cfg"
    image.write_text(SHIPPED_IMAGE.read_text())
    out = asyncio.run(replay.record_session(board, 11, image, tmp_path / "s.jsonl",
                                            [("servo.pid_position.kp", "400"), ("servo.kpp", "1")]))
    session = replay.load(out)
    assert [(s.op, s.key, s.reply) for s in session.steps] == [
        ("get", "servo.pid_position.kp", "200"), ("set", "servo.pid_position.kp", "OK"),
        ("get", "servo.pid_position.kp", "400"), ("get", "servo.kpp", "ERR error reading"),
        ("set", "servo.kpp", "ERR error setting"), ("get", "servo.kpp", "ERR error reading")]
    assert board.values["servo.pid_position.kp"] == 200.0  # restored, RAM only
