"""``get_conf``: a READ-ONLY raw ``conf get`` of named keys on a served moteus board, plus its uuid (fakes only).

A client attached to the owner's deployment sends, on ``can<id>__request``::

    {verb: get_conf, text: "servopos.position_min,servopos.position_max,motor.Kv"}

and reads on ``can<id>__response`` a UserResponse "done" whose ``header.meta`` carries ``uuid``, ``can_id`` and
``values`` (JSON ``{key: raw string, or null when the board has no such key}``). The rulers here:

1. the values and the uuid come back for the keys asked;
2. the wire carries ONLY reads: ``conf get`` lines (bracketed by ``conf get id.id``), the console's ``tel stop``, the
   UUID register query and console polls; never a register write (position / stop / brake all write MODE), never
   ``conf set`` / ``conf write`` / ``conf load`` / ``conf default``;
3. a key that is not a plain dotted conf key (whitespace, a newline, a second verb) is refused and NOTHING is sent;
4. it answers while ``control`` is disabled (it is a read, like get_config).
"""

from __future__ import annotations

import json

import pytest

pytest.importorskip("moteus")
pytest.importorskip("like_keras")
pytest.importorskip("robot_components")
pytest.importorskip("robot_drivers.component")

import test_part_real_backend as real
from robot_msgs.interaction import CommandRequest
from robot_msgs.std import Header
from test_owner import FakeMoteus, _scanned, _seams, no_tty  # noqa: F401  (no_tty is a fixture)
from test_part_real_backend import BOARD_UUID, FakeBoardTransport, assert_only_reads, make_part

from driver_moteus import frame_budget
from driver_moteus.part import parse_conf_keys
from driver_moteus_owner import adapter_system

SERIAL = "272813EF"
# The seven fields of the first real use, by their moteus spellings (rack_acceptance.CONFIG_FIELDS, the board dumps in
# src/driver_moteus/data/*.cfg).
KEYS = ("servopos.position_min", "servopos.position_max", "motor.Kv", "motor.resistance_ohm", "motor.poles",
        "servo.voltage_mode_control", "servo.pid_position.ilimit")
BOARD_CONF = {"servopos.position_min": -0.25, "servopos.position_max": 0.5, "motor.Kv": 0.0,
              "motor.resistance_ohm": 0.0615, "motor.poles": 14, "servo.voltage_mode_control": 0,
              "servo.pid_position.ilimit": 0.0}
READ_SUBFRAMES = {"read", "diagnostic write", "poll", "flow poll"}
BAD_KEYS = ("x\nconf write", "servopos.position_min 1", "conf set servopos.position_min 1", "motor.Kv\r",
            "motor.Kv;conf write", "", "a\tb", "conf write")


def _request(text: str, request_id: str = "conf-1") -> CommandRequest:
    return CommandRequest(header=Header(stamp=0.0), request_id=request_id, source="test", text=text, verb="get_conf")


def _served_board(tmp_path):
    """The owner's ``can11`` component over FakeMoteus (the real part on the shared adapter), with the board's conf."""
    fake = FakeMoteus(ids=(11,))
    board = fake.board.boards[11]
    board.conf.update(BOARD_CONF)
    system = adapter_system(SERIAL, layout_result=_scanned(tmp_path, ids=(11,)), seams=_seams(tmp_path, fake))
    return system, system._children["can11"], board


def _console_lines_are_reads(lines) -> None:
    for line in lines:
        assert line.startswith(b"conf get ") or line == b"tel stop", f"not a read: {line!r}"


def _no_register_writes(frames) -> None:
    for payload in frames:
        kinds = {subframe.kind for subframe in frame_budget._parse_request(payload)}
        assert kinds <= READ_SUBFRAMES, f"a frame that is not a read went out: {payload.hex()} ({kinds})"


# ------------------------------------------------------------------------------------------------- 1. the values


def test_get_conf_returns_each_keys_raw_value_and_the_board_uuid(tmp_path, no_tty):
    system, component, board = _served_board(tmp_path)
    try:
        component.update()  # the first step reads, as the running deployment does
        out = component.update(request=_request(",".join((*KEYS, "no.such.key"))))
    finally:
        system.__dict__["adapter"].shutdown()
    response = out.response
    assert response.status == "done", response.text
    assert response.request_id == "conf-1"
    meta = response.header.meta
    assert meta["uuid"] == str(BOARD_UUID) and meta["can_id"] == "11"
    values = json.loads(meta["values"])
    assert list(values) == [*KEYS, "no.such.key"]
    assert values["no.such.key"] is None
    for key in KEYS:
        assert values[key] is not None and float(values[key]) == pytest.approx(BOARD_CONF[key]), key
    assert json.loads(response.text) == {"can_id": 11, "uuid": str(BOARD_UUID), "values": values}


def test_the_part_alone_answers_raw_strings_and_the_uuid():
    board = FakeBoardTransport(conf={**real.CONF, **BOARD_CONF})
    part = make_part(board)
    try:
        result = part.get_conf(KEYS)
    finally:
        part.close()
    assert result["uuid"] == str(BOARD_UUID) and result["can_id"] == real.CAN_ID
    assert result["values"] == {key: str(BOARD_CONF[key]) for key in KEYS}  # as the board said it, unparsed


# ------------------------------------------------------------------------------------------- 2. only reads on the wire


def test_get_conf_sends_only_conf_get_lines_and_the_uuid_query():
    board = FakeBoardTransport(conf={**real.CONF, **BOARD_CONF})
    part = make_part(board)
    try:
        part.get_conf(KEYS)
    finally:
        part.close()
    assert board.console_lines == [b"tel stop", b"conf get id.id", *(f"conf get {key}".encode() for key in KEYS),
                                   b"conf get id.id"]
    _no_register_writes(board.frames)
    assert_only_reads(board)
    reads = [{subframe.register for subframe in frame_budget._parse_request(payload) if subframe.kind == "read"}
             for payload in board.frames]
    import moteus

    register_reads = [registers for registers in reads if registers]
    assert register_reads and all(int(moteus.Register.UUID1) in registers for registers in register_reads)


def test_get_conf_through_the_served_component_sends_only_reads(tmp_path, no_tty):
    system, component, board = _served_board(tmp_path)
    try:
        component.update()
        board.frames.clear()
        board.console_lines.clear()
        component.update(request=_request(",".join(KEYS)))
    finally:
        system.__dict__["adapter"].shutdown()
    _console_lines_are_reads(board.console_lines)
    asked = [line.removeprefix(b"conf get ").decode() for line in board.console_lines if line.startswith(b"conf get ")]
    assert asked == ["id.id", *KEYS, "id.id"]
    _no_register_writes(board.frames)
    assert_only_reads(board)


# --------------------------------------------------------------------------------------------- 3. refused, nothing sent


@pytest.mark.parametrize("bad", BAD_KEYS)
def test_a_key_that_is_not_a_plain_conf_key_is_refused_by_the_part_before_anything_is_sent(bad):
    board = FakeBoardTransport(conf={**real.CONF, **BOARD_CONF})
    part = make_part(board)
    try:
        with pytest.raises(ValueError):
            part.get_conf(("motor.Kv", bad))
    finally:
        part.close()
    assert board.frames == [] and board.console_lines == []


@pytest.mark.parametrize("text", ["x\nconf write", "servopos.position_min 1", "motor.Kv,conf write",
                                  "motor.Kv,servopos.position_min 1", "", "motor.Kv,", "{verb: get_conf}"])
def test_a_bad_request_is_refused_on_the_response_and_nothing_reaches_the_console(tmp_path, no_tty, text):
    system, component, board = _served_board(tmp_path)
    try:
        component.update()
        board.frames.clear()
        board.console_lines.clear()
        out = component.update(request=_request(text or " "))
    finally:
        system.__dict__["adapter"].shutdown()
    assert out.response.status == "refused", out.response.text
    assert board.console_lines == []
    for payload in board.frames:  # only the step's own state query went out
        kinds = {subframe.kind for subframe in frame_budget._parse_request(payload)}
        assert kinds == {"read"}, payload.hex()


def test_parse_conf_keys_takes_commas_and_refuses_the_rest():
    assert parse_conf_keys("servopos.position_min, motor.Kv,servo.pid_position.ilimit") == (
        "servopos.position_min", "motor.Kv", "servo.pid_position.ilimit")
    assert parse_conf_keys("motor.Kv,motor.Kv") == ("motor.Kv",)
    assert parse_conf_keys("aux1.pins[0].mode") == ("aux1.pins[0].mode",)
    for bad in ("x\nconf write", "servopos.position_min 1", "a,,b", "", "motor.Kv\t", "conf write"):
        with pytest.raises(ValueError):
            parse_conf_keys(bad)


# ----------------------------------------------------------------------------------------- 4. while control is disabled


def test_get_conf_answers_while_control_is_disabled(tmp_path, no_tty):
    system, component, board = _served_board(tmp_path)
    try:
        component.update(control=False)
        out = component.update(request=_request(",".join(KEYS)))
        assert component.state.control_enabled is False
        utility = component.update(request=CommandRequest(header=Header(stamp=0.0), request_id="r", source="test",
                                                          text="", verb="check_comms"))
    finally:
        system.__dict__["adapter"].shutdown()
    assert out.response.status == "done", out.response.text
    assert json.loads(out.response.header.meta["values"])["motor.poles"] is not None
    assert utility.response.status == "refused"  # a utility is still refused while disabled: get_conf alone is a read
    _no_register_writes(board.frames)
    assert_only_reads(board)


# ------------------------------------------------------------------------------ over the served socket, as a client does


def test_lk_call_get_conf_over_the_attach_socket(tmp_path, monkeypatch, no_tty):
    """``lk call <addr> can11__request '{verb: get_conf, text: "..."}'`` against the running deployment (FakeMoteus under
    the shared adapter): the reply is "done" with the values and the uuid, and only reads reached the board."""
    import subprocess
    import sys

    from test_owner import _short_runtime

    from driver_moteus_owner import adapter_deployment

    _short_runtime(monkeypatch)
    fake = FakeMoteus(ids=(11,))
    board = fake.board.boards[11]
    board.conf.update(BOARD_CONF)
    deployment = adapter_deployment(SERIAL, layout_result=_scanned(tmp_path, ids=(11,)), seams=_seams(tmp_path, fake))
    address = deployment.describe()["attach"]["socket"]
    deployment.start()
    try:
        ran = subprocess.run([sys.executable, "-m", "like_keras.cli", "call", address, "can11__request",
                              f'{{verb: get_conf, text: "{",".join(KEYS)}"}}', "--timeout", "10"],
                             capture_output=True, text=True, timeout=60, stdin=subprocess.DEVNULL)
    finally:
        deployment.stop()
    assert ran.returncode == 0, ran.stdout + ran.stderr
    reply = json.loads(ran.stdout.strip().splitlines()[-1])["reply"]
    assert reply["status"] == "done", reply
    meta = reply["header"]["meta"]
    assert meta["uuid"] == str(BOARD_UUID)
    values = json.loads(meta["values"])
    assert {key: float(value) for key, value in values.items()} == pytest.approx(BOARD_CONF)
    _console_lines_are_reads(board.console_lines)
    _no_register_writes(board.frames)
