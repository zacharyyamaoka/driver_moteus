"""H3 wave 6 round 2 acceptance (driver_moteus): the frame budget replays every reply branch.

What is pinned (``src/dev/bam_rig_loop/briefs/H3.md`` "### H3 wave 6, round 2" and
"#### Wave 6 round 2 results"):

- **W6R2.1 and W6R2.4, every reply branch.** ``check_frame_budget`` refuses a frame unless a moteus
  board, whatever its tunnels hold, processes it as written and answers every part of it. The
  oracle is ``h3_w6r2_mjlib_replay.py``: a port of mjlib's ``micro_server.cc`` and
  moteus_controller.cc's register server that never imports the guard, checked here against what
  the firmware's own code answered (``h3_w6r2_mjlib_golden.py``: that C++ compiled unmodified).
  Pinned: one frame per branch, Codex's frames among them (reads; READ_ERROR 2 and READ_ERROR 1,
  which ends the frame; WRITE_ERROR, and one with no room to report it; regular and flow polls
  whose copy is sized before the length byte; zero-length polls; a held flow packet resent past
  byte 64, where the board asserts; diagnostic writes with a reply; unknown tunnel channels; a
  UUID mask the board discards on; a read in a frame without a reply; a request cut short), then
  soundness over a seeded corpus, and exactness for frames with at most one tunnel subframe.
- **W6R2.3, payloads.** A frame whose data is not plain bytes is refused through ``write`` and
  through ``cycle`` before a real moteus Transport and its fdcanusb serializer see it.
- **The reply the wire asks for**: a raw frame, or a source id with bit 7 set, asks for a reply
  through its arbitration id, whatever ``reply_required`` says, and is judged as asking for one.
- **W6R2.5, every MoteusHardware send path** (``query``, ``stop`` with and without a query,
  ``cycle``, and every ``Stream`` path), with an injected controller over an unguarded transport,
  over moteus's default transport, or with a stream factory: refused, and nothing reaches it.
  The caller's controller is left as it was (SafeServo checks its transport is the one it
  opened), its settings at the time of a send are the ones sent, and ``cycle`` still checks the
  frame of a controller double that has no transport.
- **W6R2.2, the lint**: every spelling (an alias of moteus, ``from moteus import X as Y``, a
  constructor assigned to a name, ``getattr`` with a literal name, the module under another name,
  a transport-less ``Controller`` imported plainly or subclassed, a guard shadowed by a local one)
  is named, and guarded spellings pass. The repository scan is ``test_h3_w6_frame_budget.py``'s,
  using ``h3_w6r2_sender_lint.py`` (its blind spots are stated there).
- **W6R2.6, the subprocess boundary.** ``moteus_with_targets.py`` execs mjbots' ``moteus_tool``,
  out of the guard's reach. Run through it with moteus's transport replaced by an inert recorder
  at interpreter start, every frame the tool puts on the wire fits and is answered whole.
- **Every frame that fits today still fits**: MoteusHardware's 62 B frame, SafeServo's 64 B frame,
  the 42 B queries, moteus's own ``Stream`` frames, query / stop / brake by CAN id and by UUID,
  and discovery's broadcast.

No test opens a port: moteus's Fdcanusb and default transport are tripwires unless a test records
them, and the subprocess's interpreter refuses every serial device.

Run::

    cd ~/bam_ws/src/core/mdp/agent/actuators/driver_moteus
    env -u VIRTUAL_ENV uv run --extra test pytest -q tests/test_h3_w6r2_frame_budget.py
"""

from __future__ import annotations

import array
import asyncio
import inspect
import json
import os
import random
import struct
import subprocess
import sys
import textwrap
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest

moteus = pytest.importorskip("moteus")
import h3_w6r2_mjlib_replay as firmware  # noqa: E402  (the oracle; never imports the guard)
from h3_w6r2_mjlib_golden import BRANCHES  # noqa: E402
from h3_w6r2_sender_lint import could_name_a_sender, unguarded_senders  # noqa: E402
from moteus import multiplex as mp  # noqa: E402
from moteus.moteus import make_parser  # noqa: E402
from moteus.transport_device import Frame  # noqa: E402

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
UTILS = PACKAGE_ROOT / "utils"
UUID_PREFIX = bytes.fromhex("192551cb")  # CAN 12's UUID, its first 4 bytes
FAKE_PORT = "/dev/serial/by-id/usb-mjbots_fdcanusb_FAKE0000-if00"
# SafeServo's position frame as ``_cycle`` builds it (traj ``tests/h3_w6_recorded_frames.py``
# SAFE_SERVO_FRAME, round 7's layout with its F32 echo): UUID-addressed, 64 B, reply 36 B.
SAFE_SERVO_FRAME = bytes.fromhex(
    "09d402192551cb01000a0f2083f9a23d3661023d8fc2f53c02237f7f0d250000003f0d278fc2f53c0228f6ec01"
    "2d0111001f0110040c19700d1b050080001d1b")


@pytest.fixture(autouse=True)
def no_real_adapter(monkeypatch):
    """No test here may open a port: a real Fdcanusb or moteus's default transport raises."""

    def tripwire(what):
        def refuse(*args, **kwargs):
            raise AssertionError(f"{what} would open a real adapter in a test")

        return refuse

    monkeypatch.setattr(moteus, "Fdcanusb", tripwire("moteus.Fdcanusb"))
    monkeypatch.setattr(moteus.fdcanusb, "Fdcanusb", tripwire("moteus.fdcanusb.Fdcanusb"))
    for owner in (moteus, sys.modules["moteus.moteus"], sys.modules["moteus.transport_factory"]):
        monkeypatch.setattr(owner, "get_singleton_transport",
                            tripwire("moteus.get_singleton_transport"), raising=False)


def run(coroutine):
    return asyncio.run(coroutine)


def budget_api():
    """The guard's API, looked up per test so a build without it fails each test for that."""

    import driver_moteus

    missing = [name for name in ("FrameBudgetError", "check_frame_budget", "guard_transport",
                                 "open_fdcanusb", "CAN_FD_MAX_DATA_BYTES")
               if not hasattr(driver_moteus, name)]
    if missing:
        pytest.fail(f"driver_moteus has no frame budget guard (missing {missing})")
    return driver_moteus


def refusal_of(action) -> BaseException | None:
    try:
        action()
    except Exception as raised:  # noqa: BLE001 - its type is checked by the caller
        return raised
    return None


def assert_refused(action, *, names: tuple[str, ...] = ()) -> str:
    """``action()`` raises the guard's error. WHY the action runs before the API is looked up: on a
    build that lets the frame through, that, not a missing name, is the failure to report."""

    refusal = refusal_of(action)
    if refusal is None:
        pytest.fail("nothing refused the frame: it was handed on to the transport")
    api = budget_api()
    assert isinstance(refusal, api.FrameBudgetError), f"refused by something else: {refusal!r}"
    message = str(refusal)
    for name in names:
        assert name in message, f"the refusal does not name {name!r}: {message}"
    return message


def command(data, *, reply_required: bool, destination: Any = 12) -> Any:
    built = moteus.Command()
    built.destination = destination
    built.data = data if not isinstance(data, (bytes, bytearray)) else bytes(data)
    built.reply_required = reply_required
    built.parse = make_parser(destination)
    return built


def admitted(data: bytes, reply_required: bool) -> bool:
    api = budget_api()
    try:
        api.check_frame_budget(command(data, reply_required=reply_required))
    except api.FrameBudgetError:
        return False
    return True


# =========================================================================== the oracle


@pytest.mark.parametrize("row", BRANCHES, ids=[row[0] for row in BRANCHES])
def test_the_oracle_answers_every_branch_as_the_firmware_did(row):
    """The replay gives the reply bytes (and assertion) the compiled firmware gave, in each state
    the verdict uses, and the verdict the branch table states."""

    name, frame_hex, reply, expect, why, where, golden = row
    data = bytes.fromhex(frame_hex)
    for state in firmware.STATES:
        replay = firmware.board_in_state(state, data).process(firmware.pad_to_dlc(data),
                                                              reply_requested=reply)
        mine = (None if replay.reply is None else replay.reply.hex(), replay.asserted is not None)
        assert mine == tuple(golden[state]), (name, state, where)
    verdict = firmware.answered_whole(data, reply_requested=reply)
    assert verdict.whole is (expect != "refuse"), (name, verdict.why)
    assert why in verdict.why, (name, verdict.why)


def resolution(**fields: int) -> Any:
    query = moteus.QueryResolution()
    for name, value in fields.items():
        setattr(query, name, value)
    return query


L0_WIDE = resolution(mode=mp.INT8, position=mp.F32, velocity=mp.F32, torque=mp.F32,
                     q_current=mp.F32, d_current=mp.F32, abs_position=mp.F32, power=mp.F32,
                     motor_temperature=mp.F32, trajectory_complete=mp.INT8, home_state=mp.INT8,
                     voltage=mp.F32, temperature=mp.F32, fault=mp.INT8)
L0_REDUCED = resolution(mode=mp.INT8, position=mp.F32, velocity=mp.F32, torque=mp.F32,
                        q_current=mp.F32, d_current=mp.F32, home_state=mp.INT8, voltage=mp.F32,
                        temperature=mp.F32, fault=mp.INT8)
DOG_LEG_ALL_F32 = resolution(mode=mp.INT8, position=mp.F32, velocity=mp.F32, torque=mp.F32,
                             fault=mp.INT8, q_current=mp.F32, d_current=mp.F32, voltage=mp.F32,
                             power=mp.F32, temperature=mp.F32, motor_temperature=mp.F32)
DOG_LEG_AS_BUILT = resolution(mode=mp.INT8, position=mp.F32, velocity=mp.F32, torque=mp.F32,
                              fault=mp.INT8, q_current=mp.F32, d_current=mp.F32,
                              voltage=mp.INT16, power=mp.INT16, temperature=mp.INT16,
                              motor_temperature=mp.INT8)


@pytest.mark.parametrize(("name", "query", "first_lost"), [
    ("L0 wide (57 B)", L0_WIDE, 0x00D),  # VOLTAGE + TEMPERATURE, then FAULT: 500 of 500 replies
    ("L0 reduced (42 B)", L0_REDUCED, None),
    ("dog-leg all F32 (51 B)", DOG_LEG_ALL_F32, 0x00F),  # FAULT alone
    ("dog-leg as built (42 B)", DOG_LEG_AS_BUILT, None),
])
def test_the_oracle_judges_the_rigs_queries_as_the_rigs_answered(name, query, first_lost):
    frame = moteus.Controller(id=12, query_resolution=query).make_query()
    verdict = firmware.answered_whole(frame.data, reply_requested=True)
    if first_lost is None:
        assert verdict.whole, (name, verdict.why)
    else:
        assert not verdict.whole and verdict.lost.register == first_lost, (name, verdict.why)


def test_the_oracles_register_table_is_moteus_controller_cc():
    """moteus_controller.cc fw 1.0.0, Write() l.601-885 and Read() l.895-1266 (the table was
    extracted from both switches mechanically; these are the rows the budget leans on)."""

    table = firmware.REGISTERS
    assert len(table) == 120
    assert table[0x000] == ("mode", "any") and firmware.NUM_MODES == 16
    assert table[0x001] == ("not_writeable", "any")  # POSITION: a write is a WRITE_ERROR 2
    assert all(table[number] == ("success", "any") for number in range(0x020, 0x02E))
    assert table[0x01B] == ("success", "any")  # kVoltageDqQ: SafeServo's echo
    assert 0x008 not in table and 0x009 not in table and 0x080 not in table
    assert all(table[number] == ("not_writeable", "int32_only") for number in range(0x150, 0x154))
    assert table[0x110] == ("not_writeable", "error") and table[0x130] == ("success", "error")
    assert all(table[number] == ("uuid_mask", "error") for number in range(0x154, 0x158))


# =========================================================================== every branch


@pytest.mark.parametrize("row", [row for row in BRANCHES if row[3] != "either"],
                         ids=[row[0] for row in BRANCHES if row[3] != "either"])
def test_the_guard_decides_every_branch_as_the_firmware_answers_it(row):
    name, frame_hex, reply, expect, why, where, golden = row
    frame = command(bytes.fromhex(frame_hex), reply_required=reply)
    if expect == "admit":
        budget_api().check_frame_budget(frame)
    else:
        assert_refused(lambda: budget_api().check_frame_budget(frame))


# A seeded corpus. WHY two kinds of frame: frames of subframes a board accepts (the budget alone
# decides them) test the arithmetic at its edges; wild frames (unknown registers, channels and
# types, values that error, frames cut short) test the branches that end a frame.
_READABLE = sorted(number for number, (_, read) in firmware.REGISTERS.items() if read == "any")
_WRITABLE = sorted(number for number, (write, _) in firmware.REGISTERS.items()
                   if write == "success")


def _accepted_subframe(rng: random.Random, tunnel: bool) -> bytes:
    roll = rng.random() if tunnel else rng.random() * 0.85
    varuint = firmware.varuint_bytes
    if roll < 0.5:
        kind, start, count = rng.randrange(4), rng.choice(_READABLE), 1
        while (count < 16 and firmware.REGISTERS.get(start + count, ("", ""))[1] == "any"
               and rng.random() < 0.7):
            count += 1
        if count <= 3 and rng.random() < 0.6:
            return bytes([0x10 | kind << 2 | count]) + varuint(start)
        return bytes([0x10 | kind << 2]) + varuint(count) + varuint(start)
    if roll < 0.85:
        kind, start, count = rng.randrange(4), rng.choice(_WRITABLE), 1
        while (count < 5 and firmware.REGISTERS.get(start + count, ("", ""))[0] == "success"
               and rng.random() < 0.6):
            count += 1
        values = b"".join(struct.pack(("<b", "<h", "<i", "<f")[kind], rng.choice((0, 1, 7)))
                          for _ in range(count))
        head = bytes([kind << 2 | count]) if count <= 3 else bytes([kind << 2, count])
        return head + varuint(start) + values
    channel = rng.choice((1, 2, 3))
    if roll < 0.92:
        return bytes([0x42, channel]) + varuint(rng.choice((0, 1, 10, 30, 37, 38, 39, 41, 61)))
    if roll < 0.97:
        return bytes([0x44, channel, rng.choice((0, 1, 200))]) + varuint(
            rng.choice((0, 1, 20, 38, 61)))
    size = rng.choice((0, 1, 5))
    return bytes([0x40, channel, size]) + b"x" * size


def accepted_frame(rng: random.Random, *, tunnel_subframes: int = 3) -> bytes:
    data, tunnels = b"", 0
    target = rng.choice((3, 8, 16, 24, 32, 40, 48, 56, 64))
    while len(data) < target:
        piece = _accepted_subframe(rng, tunnels < tunnel_subframes)
        if len(data) + len(piece) > 64:
            break
        tunnels += piece[0] in (0x40, 0x42, 0x44)
        data += piece
    return data


def wild_frame(rng: random.Random) -> bytes:
    varuint = firmware.varuint_bytes
    data = b""
    if rng.random() < 0.15:
        data += bytes([0x09]) + varuint(0x154) + UUID_PREFIX
    target = rng.choice((4, 8, 16, 24, 32, 40, 48, 56, 64))
    while len(data) < target:
        roll = rng.random()
        if roll < 0.3:
            kind = rng.randrange(4)
            register = rng.choice((0x000, 0x008, 0x00F, 0x020, 0x070, 0x100, 0x110, 0x130,
                                   0x150, 0x154, 0x200, rng.randrange(0x200)))
            count = rng.choice((1, 2, 3, 5, 12, 20))
            data += (bytes([0x10 | kind << 2 | count]) if count <= 3
                     else bytes([0x10 | kind << 2]) + varuint(count)) + varuint(register)
        elif roll < 0.55:
            kind = rng.randrange(4)
            register = rng.choice((0x000, 0x001, 0x008, 0x020, 0x02D, 0x130, 0x155, 0x200))
            count = rng.choice((1, 2, 3, 4))
            width = (1, 2, 4, 4)[kind]
            values = b"".join(rng.randbytes(width) if register else bytes([rng.choice(
                (0, 10, 16, 99))]) + bytes(width - 1) for _ in range(count))
            data += (bytes([kind << 2 | count]) if count <= 3
                     else bytes([kind << 2]) + varuint(count)) + varuint(register) + values
        elif roll < 0.68:
            data += bytes([0x42, rng.choice((1, 2, 3, 4))]) + varuint(
                rng.choice((0, 1, 38, 39, 41, 61, 200)))
        elif roll < 0.78:
            data += bytes([0x44, rng.choice((1, 3, 5)), rng.choice((0, 1, 255))]) + varuint(
                rng.choice((0, 1, 38, 61)))
        elif roll < 0.88:
            size = rng.choice((0, 2, 9))
            data += bytes([0x40, rng.choice((1, 2, 6)), size]) + b"y" * size
        elif roll < 0.95:
            data += bytes([0x50])
        else:
            data += bytes([rng.choice((0x60, 0x41, 0x30, 0x20, 0xFF))])
    if rng.random() < 0.1:
        data = data[:rng.randrange(1, len(data) + 1)]
    return data[:64]


def test_the_guard_admits_no_frame_a_board_would_not_answer_whole():
    """Soundness: whatever the guard lets through, a moteus board processes as written and answers
    whole, in every state the oracle tries (the first counterexamples are named)."""

    budget_api()
    rng = random.Random(20261005)
    corpus = [(accepted_frame(rng), rng.random() < 0.9) for _ in range(2500)]
    corpus += [(wild_frame(rng), rng.random() < 0.85) for _ in range(2500)]
    unsound, admitted_count = [], 0
    for data, reply in corpus:
        if not admitted(data, reply):
            continue
        admitted_count += 1
        verdict = firmware.answered_whole(data, reply_requested=reply)
        if not verdict.whole:
            unsound.append(f"{data.hex()} (reply={reply}): {verdict.why} [{verdict.state}]")
    assert admitted_count > 500, f"the corpus tested almost nothing: {admitted_count} admitted"
    assert unsound == [], (f"{len(unsound)} of {admitted_count} admitted frames are lost on a "
                           "board:\n" + "\n".join(unsound[:6]))


def test_the_guard_is_exact_on_frames_with_at_most_one_tunnel_subframe():
    """Exactness, both ways: a frame of accepted reads and writes and at most one poll or
    diagnostic write is admitted exactly when the board answers it whole. (Too loose loses data;
    too strict refuses moteus's own frames; wave 6's poll arithmetic was the first.)"""

    budget_api()
    rng = random.Random(5)
    wrong = []
    for _ in range(3000):
        data = accepted_frame(rng, tunnel_subframes=1)
        whole = firmware.answered_whole(data, reply_requested=True)
        guard_admits = admitted(data, True)
        if guard_admits is not whole.whole:
            wrong.append(f"{data.hex()}: board {'whole' if whole.whole else whole.why}, guard "
                         f"{'admits' if guard_admits else 'refuses'}")
    assert wrong == [], f"{len(wrong)} frames judged unlike the board:\n" + "\n".join(wrong[:6])


# =========================================================================== what fits today


def hardware_kwargs() -> dict[str, Any]:
    from driver_moteus import MoteusCommand, command_to_python_kwargs

    return command_to_python_kwargs(MoteusCommand.combined(
        position_rad=0.5, velocity_rad_s=0.2, feedforward_torque_nm=0.03, kp_scale=0.7,
        kd_scale=0.8, ilimit_scale=0.9, maximum_torque_nm=0.5, watchdog_timeout_s=0.08))


def uuid_controller(**kwargs: Any) -> Any:
    return moteus.Controller(id=moteus.DeviceAddress(uuid=UUID_PREFIX), **kwargs)


def todays_frames() -> list[tuple[str, Any]]:
    from moteus.transport import _make_uuid_query

    query_data, _ = _make_uuid_query()
    frames = [("MoteusHardware.cycle by CAN id (62 B)",
               moteus.Controller(id=12).make_position(**hardware_kwargs())),
              ("SafeServo's position frame (64 B)", command(SAFE_SERVO_FRAME, reply_required=True)),
              ("discovery's broadcast", command(query_data, reply_required=True,
                                                destination=0x7F))]
    for label, query in (("L0 reduced", L0_REDUCED), ("dog-leg as built", DOG_LEG_AS_BUILT)):
        frames.append((f"{label} (42 B)", moteus.Controller(id=12, query_resolution=query)
                       .make_query()))
    for addressed, controller in (("by CAN id", moteus.Controller(id=12)),
                                  ("by UUID", uuid_controller())):
        frames += [(f"query {addressed}", controller.make_query()),
                   (f"stop {addressed}", controller.make_stop()),
                   (f"stop with a query {addressed}", controller.make_stop(query=True)),
                   (f"brake with a query {addressed}", controller.make_brake(query=True)),
                   (f"Stream write {addressed}", controller.make_diagnostic_write(
                       data=b"c" * controller.max_diagnostic_write)),
                   (f"Stream poll {addressed}", controller.make_diagnostic_read(max_length=61)),
                   (f"Stream flow poll {addressed}",
                    controller.make_diagnostic_read_flow(packet_number=0, max_length=61)),
                   (f"Stream flow-control probe {addressed}",
                    controller.make_diagnostic_read_flow(packet_number=200, max_length=1))]
    return frames


TODAYS_FRAMES = todays_frames()


@pytest.mark.parametrize(("label", "frame"), TODAYS_FRAMES,
                         ids=[label for label, _ in TODAYS_FRAMES])
def test_every_frame_that_fits_today_is_answered_whole_and_admitted(label, frame):
    assert len(frame.data) <= 64, label
    verdict = firmware.answered_whole(frame.data, reply_requested=frame.reply_required)
    assert verdict.whole, (label, verdict.why)
    budget_api().check_frame_budget(frame)


# =========================================================================== W6R2.3: payloads


class _SerialRecorder:
    def __init__(self):
        self.lines: list[bytes] = []

    def write(self, data: bytes) -> None:
        self.lines.append(data)


class _InertFdcanusb:
    """moteus's real fdcanusb serializer (``FdcanusbDevice._write_send_frame``) writing into a
    recorder, never a port: what reaches it is what a wire would get."""

    def __init__(self):
        from moteus.fdcanusb_device import FdcanusbDevice

        self.serial = _SerialRecorder()
        adapter = object.__new__(FdcanusbDevice)
        adapter._disable_brs = False
        adapter._padding_hex = "50"
        adapter._checksum_active = False
        adapter._serial = self.serial
        adapter._debug_log = None
        self.adapter = adapter

    def parent(self):
        return None

    def empty_bus_tx_safe(self):
        return False

    async def send_frame(self, frame):
        await self.adapter._write_send_frame(frame)

    async def transaction(self, requests, **kwargs):
        for request in requests:
            if request.frame is not None:
                await self.send_frame(request.frame)


L0_WIDE_QUERY = bytes(moteus.Controller(id=12, query_resolution=L0_WIDE).make_query().data)
UNREADABLE_PAYLOADS = [
    ("65 octets as a list (Codex)", [0x50] * 65, False),
    ("L0's lossy 57 B query as a list", list(L0_WIDE_QUERY), True),
    ("a list with a value past a byte", [0x11, 0x00, 0x100], True),
    ("a str", "1100", True),
    ("None", None, True),
    ("a tuple of octets past 64", tuple([0x50] * 70), False),
    # 0x0111 is the bytes 11 01 (a read the board answers) to bytes(); the serializer writes the
    # element "111", a line the fdcanusb cannot parse as the frame that was judged
    ("a 16-bit word through a memoryview", memoryview(array.array("H", [0x0111])), True),
]


@pytest.mark.parametrize("via", ["write", "cycle"])
@pytest.mark.parametrize(("label", "payload", "reply"), UNREADABLE_PAYLOADS,
                         ids=[row[0] for row in UNREADABLE_PAYLOADS])
def test_a_payload_the_guard_cannot_read_as_bytes_never_reaches_the_serializer(via, label,
                                                                               payload, reply):
    api = budget_api()
    device = _InertFdcanusb()
    guarded = api.guard_transport(moteus.Transport(device))
    frame = command(payload, reply_required=reply)

    def send():
        if via == "write":
            run(guarded.write(frame))
        else:
            run(guarded.cycle([frame]))

    assert_refused(send)
    assert device.serial.lines == [], f"{label} reached the serializer: {device.serial.lines}"


def test_the_inert_serializer_puts_a_fitting_bytes_frame_on_its_wire():
    """The control for the test above: the same path carries a frame that fits."""

    api = budget_api()
    device = _InertFdcanusb()
    guarded = api.guard_transport(moteus.Transport(device))
    stop = moteus.Controller(id=12).make_stop()
    run(guarded.write(stop))
    assert len(device.serial.lines) == 1
    assert device.serial.lines[0].split()[3].lower() == bytes(stop.data).hex().encode()


def test_a_test_double_without_frame_data_still_passes_through():
    """WHY: a moteus transport reads ``command.data`` before it sends anything, so an object
    without one never reaches a wire; the packages' existing fakes pass such objects."""

    for double in (("position", {}), 12, None, SimpleNamespace(kind="query")):
        budget_api().check_frame_budget(double)


# =========================================================================== the wire's reply bit


def test_a_frame_that_asks_for_a_reply_through_its_arbitration_id_is_judged_as_asking():
    """moteus sets bit 15 of the arbitration id from ``reply_required`` or a source id with bit 7,
    and takes a raw frame's id as given (``transport.py`` ``_command_to_frame``); the board answers
    whenever the bit is set (``micro_server.cc`` l.237-239), whatever ``reply_required`` says."""

    # Two 61 B polls: whole when nothing is answered; with a reply the second starts at byte 42.
    # WHY no read in it: a read in a frame without a reply is refused for that alone.
    lossy = bytes.fromhex("42013d" + "42013d")
    assert firmware.answered_whole(lossy, reply_requested=False).whole
    assert not firmware.answered_whole(lossy, reply_requested=True).whole
    budget_api().check_frame_budget(command(lossy, reply_required=False))
    raw = command(lossy, reply_required=False)
    raw.raw, raw.arbitration_id = True, 0x8000 | 12
    by_source = command(lossy, reply_required=False)
    by_source.source = 0x80
    for frame in (raw, by_source):
        assert_refused(lambda frame=frame: budget_api().check_frame_budget(frame))
    quiet_raw = command(bytes.fromhex("010000"), reply_required=False)
    quiet_raw.raw, quiet_raw.arbitration_id = True, 12
    budget_api().check_frame_budget(quiet_raw)


# =========================================================================== W6R2.5: MoteusHardware


def reply_frame(request: Any) -> Frame:
    """The board's answer to a register frame (every read register answers 0, MODE 10)."""

    data, reply, offset = bytes(request.data), bytearray(), 0
    while offset < len(data):
        code = data[offset]
        offset += 1
        if code == mp.NOP:
            continue
        count = code & 0x3
        if count == 0:
            count, offset = mp.read_varuint(offset, data)
        register, offset = mp.read_varuint(offset, data)
        kind = (code >> 2) & 0x3
        if code < mp.READ_BASE:
            offset += count * (1, 2, 4, 4)[kind]
            continue
        for number in range(register, register + count):
            value = 10 if number == 0 else 0
            reply += bytes([mp.REPLY_BASE | (kind << 2) | 1]) + firmware.varuint_bytes(number)
            reply += (struct.pack("<f", value) if kind == 3
                      else value.to_bytes((1, 2, 4)[kind], "little", signed=True))
    destination = request.destination if isinstance(request.destination, int) else 0x7F
    return Frame(arbitration_id=destination << 8, data=bytes(reply), is_fd=True)


class ReachedTheTransport(Exception):
    """A frame past the budget reached an unguarded transport (and a wire would have had it)."""


class RecordingTransport:
    """An unguarded moteus transport that records every frame it is handed and answers register
    frames that ask for a reply. WHY it raises on a frame the board would not answer whole: a
    build that lets one through then fails at once, instead of a Stream polling it forever."""

    def __init__(self):
        self.frames: list[Any] = []

    def _record(self, frames) -> None:
        for frame in frames:
            self.frames.append(frame)
            data = bytes(frame.data)
            if not firmware.answered_whole(data, reply_requested=bool(
                    getattr(frame, "reply_required", False))).whole:
                raise ReachedTheTransport(f"a {len(data)} B frame the board would not answer "
                                          f"whole reached an unguarded transport: {data.hex()}")

    async def cycle(self, commands, **kwargs):
        commands = list(commands)
        self._record(commands)
        return [frame.parse(reply_frame(frame)) for frame in commands
                if getattr(frame, "reply_required", False)
                and bytes(frame.data)[:1] < bytes([0x20])]

    async def write(self, frame):
        self._record([frame])

    async def read(self, channel=None):
        await asyncio.sleep(0)
        return []

    async def flush_read_queue(self, timeout=0.1, channel=None):
        return None


class OverBudgetController(moteus.Controller):
    """A real moteus Controller whose every frame runs one byte past CAN-FD (NOP-padded to 65 B),
    as a new encoding or one more register would: every path must refuse it before its
    transport."""

    def _past_the_budget(self, frame):
        frame.data = bytes(frame.data) + bytes([mp.NOP]) * (65 - len(frame.data))
        return frame

    def make_query(self, *args, **kwargs):
        return self._past_the_budget(super().make_query(*args, **kwargs))

    def make_stop(self, *args, **kwargs):
        return self._past_the_budget(super().make_stop(*args, **kwargs))

    def make_position(self, *args, **kwargs):
        return self._past_the_budget(super().make_position(*args, **kwargs))

    def make_diagnostic_write(self, *args, **kwargs):
        return self._past_the_budget(super().make_diagnostic_write(*args, **kwargs))

    def make_diagnostic_read(self, *args, **kwargs):
        return self._past_the_budget(super().make_diagnostic_read(*args, **kwargs))

    def make_diagnostic_read_flow(self, *args, **kwargs):
        return self._past_the_budget(super().make_diagnostic_read_flow(*args, **kwargs))


def a_pid_config() -> Any:
    from driver_moteus import MoteusPidConfig

    return MoteusPidConfig(kp=8.0, ki=0.5, kd=0.2, iratelimit=-1.0, ilimit=0.4,
                           velocity_threshold_rev_s=0.03,
                           velocity_zero_capture_threshold_rev_s=0.07)


def a_command() -> Any:
    from driver_moteus import MoteusCommand

    return MoteusCommand.combined(position_rad=0.5, velocity_rad_s=0.2, feedforward_torque_nm=0.03,
                                  kp_scale=0.7, kd_scale=0.8, ilimit_scale=0.9,
                                  maximum_torque_nm=0.5, watchdog_timeout_s=0.08)


# Every public coroutine of MoteusHardware that can send a frame, and how to call it.
SEND_PATHS = {
    "cycle": lambda hardware: hardware.cycle(a_command()),
    "query": lambda hardware: hardware.query(),
    "stop": lambda hardware: hardware.stop(),
    "stop(query=True)": lambda hardware: hardware.stop(query=True),
    "read_pid_config": lambda hardware: hardware.read_pid_config(),
    "read_control_rate_hz": lambda hardware: hardware.read_control_rate_hz(),
    "read_rotor_to_output_ratio": lambda hardware: hardware.read_rotor_to_output_ratio(),
    "configure_rotor_to_output_ratio": lambda hardware: hardware.configure_rotor_to_output_ratio(
        0.1),
    "configure_rotor_to_output_ratio(stop_first=False)":
        lambda hardware: hardware.configure_rotor_to_output_ratio(0.1, stop_first=False),
    "configure_pid": lambda hardware: hardware.configure_pid(a_pid_config()),
    "configure_pid(stop_first=False)":
        lambda hardware: hardware.configure_pid(a_pid_config(), stop_first=False),
    "configure_external_trajectory_mode":
        lambda hardware: hardware.configure_external_trajectory_mode(),
    "configure_external_trajectory_mode(stop_first=False)":
        lambda hardware: hardware.configure_external_trajectory_mode(stop_first=False),
    # driver_moteus: the generic config verbs are send paths too, so they get rows (and every check below).
    "conf_get": lambda hardware: hardware.conf_get("servo.pid_position.kp"),
    "conf_set": lambda hardware: hardware.conf_set("servo.pid_position.kp", 3.0),
    "conf_set(persist=True)": lambda hardware: hardware.conf_set("servo.pid_position.kp", 3.0, persist=True),
    "conf_write": lambda hardware: hardware.conf_write(),
}


def test_every_public_send_path_of_moteus_hardware_is_in_the_table():
    """WHY: a new public coroutine is a new send path; it gets a row here or this fails."""

    from driver_moteus import MoteusHardware

    public = {name for name, member in inspect.getmembers(MoteusHardware)
              if not name.startswith("_") and inspect.iscoroutinefunction(member)}
    covered = {name.split("(")[0] for name in SEND_PATHS}
    assert public == covered, f"send paths without a row: {sorted(public - covered)}"


def _hardware(variant: str, transport: RecordingTransport, monkeypatch, controller_type=None):
    from driver_moteus import MoteusHardware

    controller_type = controller_type or OverBudgetController
    if variant == "injected controller, unguarded transport":
        return MoteusHardware(can_id=12, controller=controller_type(id=12, transport=transport))
    if variant == "injected controller, moteus's default transport":
        for owner in (moteus, sys.modules["moteus.moteus"],
                      sys.modules["moteus.transport_factory"]):
            monkeypatch.setattr(owner, "get_singleton_transport", lambda *a, **k: transport,
                                raising=False)
        return MoteusHardware(can_id=12, controller=controller_type(id=12))
    if variant == "injected controller, a stream factory":
        return MoteusHardware(can_id=12, controller=controller_type(id=12, transport=transport),
                              stream_factory=lambda controller: moteus.Stream(controller))
    raise AssertionError(variant)


VARIANTS = ["injected controller, unguarded transport",
            "injected controller, moteus's default transport",
            "injected controller, a stream factory"]


@pytest.mark.parametrize("variant", VARIANTS)
@pytest.mark.parametrize("path", list(SEND_PATHS))
def test_every_moteus_hardware_send_path_refuses_a_frame_past_the_budget(path, variant,
                                                                         monkeypatch):
    transport = RecordingTransport()
    hardware = _hardware(variant, transport, monkeypatch)
    assert_refused(lambda: run(SEND_PATHS[path](hardware)), names=("65 B", "64 B"))
    assert transport.frames == [], [bytes(frame.data).hex() for frame in transport.frames]


@pytest.mark.parametrize("variant", VARIANTS[:2])
@pytest.mark.parametrize("path", ["query", "stop(query=True)"])
def test_an_injected_controllers_51_byte_snapshot_is_refused_before_its_transport(path, variant,
                                                                                monkeypatch):
    """Item 65's frame: the dog-leg's all-F32 snapshot (51 B) puts FAULT at reply byte 48, where
    moteus drops it."""

    class DogLegSnapshot(moteus.Controller):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, query_resolution=DOG_LEG_ALL_F32, **kwargs)

    snapshot = DogLegSnapshot(id=12).make_query()
    verdict = firmware.answered_whole(snapshot.data, reply_requested=True)
    assert not verdict.whole and verdict.lost.register == 0x00F, verdict.why
    transport = RecordingTransport()
    hardware = _hardware(variant, transport, monkeypatch, controller_type=DogLegSnapshot)
    assert_refused(lambda: run(SEND_PATHS[path](hardware)))
    assert transport.frames == []


class _ControllerDouble:
    """A controller double with no ``transport`` (as the packages' fakes are): it builds a real
    moteus frame and hands it to its own bus, so only ``cycle``'s own check stands in its way."""

    def __init__(self, frame: Any):
        self.frame, self.sent = frame, []

    def make_position(self, **kwargs):
        return self.frame

    async def execute(self, frame):
        self.sent.append(frame)
        return None


def test_cycle_checks_its_frame_before_a_controller_double_without_a_transport_sends_it():
    """Wave 6's seam check stays: a 69 B UUID-addressed frame from a controller that has no
    transport to guard is refused before ``execute``."""

    from driver_moteus import MoteusHardware

    double = _ControllerDouble(uuid_controller().make_position(**hardware_kwargs()))
    hardware = MoteusHardware(can_id=12, controller=double)
    assert_refused(lambda: run(hardware.cycle(a_command())), names=("69 B", "64 B"))
    assert double.sent == []


def test_an_injected_controller_is_left_as_the_caller_gave_it():
    """WHY: SafeServo injects a controller holding its locked transport and checks the controller's
    transport is that very object; the guard must not be bolted onto the caller's controller."""

    from driver_moteus import MoteusHardware

    transport = RecordingTransport()
    controller = moteus.Controller(id=12, transport=transport)
    hardware = MoteusHardware(can_id=12, controller=controller)
    run(hardware.query())
    run(hardware.stop(query=True))
    assert controller.transport is transport
    default = moteus.Controller(id=12)
    MoteusHardware(can_id=12, controller=default)
    assert default.transport is None


def test_an_injected_controllers_later_settings_are_the_ones_sent():
    """The controller as it is at the send: a position resolution the caller sets after building
    MoteusHardware (as SafeServo sets ``position_resolution``) shapes the frame that goes out."""

    from driver_moteus import MoteusHardware

    transport = RecordingTransport()
    controller = moteus.Controller(id=12, transport=transport)
    hardware = MoteusHardware(can_id=12, controller=controller)
    run(hardware.cycle(a_command()))
    before = controller.make_position(**hardware_kwargs())
    controller.position_resolution = resolution_of_position(position=mp.INT16, velocity=mp.INT16)
    run(hardware.cycle(a_command()))
    after = controller.make_position(**hardware_kwargs())
    assert bytes(before.data) != bytes(after.data)
    assert [bytes(frame.data) for frame in transport.frames] == [bytes(before.data),
                                                                 bytes(after.data)]


def resolution_of_position(**fields: int) -> Any:
    position = moteus.PositionResolution()
    for name, value in fields.items():
        setattr(position, name, value)
    return position


def test_an_injected_ordinary_controller_still_sends_its_frames_whole():
    from driver_moteus import MoteusHardware

    transport = RecordingTransport()
    hardware = MoteusHardware(can_id=12, controller=moteus.Controller(id=12, transport=transport))
    feedback = run(hardware.cycle(a_command()))
    run(hardware.query())
    run(hardware.stop(query=True))
    run(hardware.stop())
    assert [len(frame.data) for frame in transport.frames] == [62, 6, 9, 3]
    assert feedback.mode == 10


# =========================================================================== W6R2.2: the lint


NAMED = [
    "import moteus as m\nt = m.Fdcanusb(path=p)\n",  # Codex
    "import moteus as m\nt = m.PythonCan(interface='socketcan')\n",  # Codex
    "from moteus import Fdcanusb as Adapter\nt = Adapter(path=p)\n",  # Codex
    "from moteus import Controller\nc = Controller(id=12)\n",  # Codex
    "import moteus\nAdapter = moteus.Fdcanusb\nt = Adapter(path=p)\n",  # Codex
    "import moteus as m\nAdapter = m.Fdcanusb\nt = Adapter(path=p)\n",
    "import moteus\nself.make_bus = moteus.PythonCan\n",
    "from moteus.fdcanusb import Fdcanusb\nt = Fdcanusb(path=p)\n",
    "from moteus import fdcanusb as f\nt = f.Fdcanusb(path=p)\n",
    "import moteus.transport as tr\nt = tr.Transport(devices)\n",
    "import importlib\nm = importlib.import_module('moteus')\nt = m.Transport(devices)\n",
    "m = __import__('moteus')\nt = m.TransportWrapper(devices)\n",
    "from driver_moteus.hardware import _load_moteus\nm = _load_moteus()\nt = m.Transport(d)\n",
    "from moteus import *\nt = Transport(devices)\n",
    "from moteus import *\nc = Controller(id=1)\n",
    "import moteus\nt = getattr(moteus, 'Transport')(devices)\n",
    "def open_bus(module, path):\n    return module.FdcanusbDevice(path)\n",
    "import moteus as m\nt = m.get_singleton_transport()\n",
    "import moteus\nfactory = moteus.TRANSPORT_FACTORIES[0]\n",
    "import functools, moteus\nmake = functools.partial(moteus.Fdcanusb, path=p)\n",
    "import moteus\nclass Adapter(moteus.Fdcanusb):\n    pass\n",
    "import moteus\nclass Pinned(moteus.Controller):\n    pass\nc = Pinned(id=3)\n",
    "from moteus import Controller as C\nc = C(id=3, transport=None)\n",
    "import moteus\nc = moteus.Controller(**settings)\n",
    "import moteus.moteus\nc = moteus.moteus.Controller(id=2)\n",
    "def guard_transport(t):\n    return t\nimport moteus\n"
    "t = guard_transport(moteus.Fdcanusb(path=p))\n",
]
GUARDED = [
    "import moteus as m\nt = guard_transport(m.Fdcanusb(path=p))\n",
    "from moteus import Fdcanusb as Adapter\nfrom driver_moteus import guard_transport\n"
    "t = guard_transport(Adapter(path=p))\n",
    "from driver_moteus import guard_transport as g\nimport moteus as m\n"
    "t = g(m.Fdcanusb(path=p))\n",
    "from driver_moteus import open_fdcanusb\nt = open_fdcanusb(path=p)\n",
    "from moteus import Controller\nc = Controller(id=12, transport=t)\n",
    "import moteus as m\nc = m.Controller(12, m.QueryResolution(), m.PositionResolution(), None, "
    "None, None, None, t)\n",
    "import moteus\nfound = moteus.Fdcanusb.detect_fdcanusb()\n",
    "import moteus\ndef f(t: moteus.Fdcanusb) -> moteus.Transport:\n    return t\n",
    "import moteus\nc = moteus.Controller(id=1, transport=driver_moteus.guard_transport(t))\n",
]


@pytest.mark.parametrize("source", NAMED)
def test_the_lint_names_every_spelling_of_an_unguarded_sender(source):
    assert unguarded_senders(source), source
    # the repository scan only parses a file with a telltale word: none of these may be skipped
    assert could_name_a_sender(source), source


def test_a_shadowing_guard_transport_does_not_guard_anything():
    source = ("def guard_transport(t):\n    return t\nimport moteus\n"
              "t = guard_transport(moteus.Fdcanusb(path=p))\n")
    findings = unguarded_senders(source)
    assert any("moteus.Fdcanusb(path=p)" in finding for finding in findings), findings


@pytest.mark.parametrize("source", GUARDED)
def test_the_lint_passes_every_guarded_spelling(source):
    assert unguarded_senders(source) == [], source


# =========================================================================== W6R2.6: subprocesses


_INERT_BOARD = textwrap.dedent('''
    """Interpreter-start hook for the W6R2.6 capture: moteus's transport is an inert recorder of
    one board's console, and no serial device can be opened (any attempt raises). WHY it ends the
    process when it cannot install itself: a hook that failed quietly would leave moteus_tool
    free to open a real adapter."""
    import json, os, sys

    def _refuse(*args, **kwargs):
        raise RuntimeError("the W6R2.6 capture opened a serial device")

    try:
        import serial
        serial.Serial.__init__ = _refuse
        import moteus
        from moteus import fdcanusb_device, pythoncan_device, transport_device

        fdcanusb_device.FdcanusbDevice.__init__ = _refuse
        pythoncan_device.PythonCanDevice.__init__ = _refuse
    except BaseException as failure:
        sys.stderr.write(f"W6R2.6 hook could not install itself: {failure!r}\\n")
        sys.stderr.flush()
        os._exit(97)

    class InertBoard(transport_device.TransportDevice):
        def __init__(self, log_path):
            super().__init__()
            self.log_path, self.console, self.packet = log_path, bytearray(), 0

        def empty_bus_tx_safe(self):
            return False

        def _record(self, frame):
            with open(self.log_path, "a") as log:
                log.write(json.dumps({"id": frame.arbitration_id,
                                      "data": bytes(frame.data).hex()}) + "\\n")

        async def send_frame(self, frame):
            self._record(frame)

        async def transaction(self, requests, **kwargs):
            for request in requests:
                if request.frame is None:
                    continue
                self._record(request.frame)
                reply = self._answer(bytes(request.frame.data))
                if reply is None or request.frame_filter is None:
                    continue
                arbitration_id = request.frame.arbitration_id
                answer = transport_device.Frame(
                    arbitration_id=((arbitration_id & 0x7F) << 8)
                    | ((arbitration_id >> 8) & 0x7F), data=reply, is_fd=True)
                if request.frame_filter(answer):
                    request.responses.append(answer)

        def _answer(self, data):
            if data[:1] == b"\\x40":  # a console line: the console answers OK
                if data[3:3 + data[2]].endswith(b"\\n"):
                    self.console += b"OK\\r\\n"
                return None
            if data[:1] == b"\\x42":
                chunk = bytes(self.console[:data[2]])
                del self.console[:len(chunk)]
                return bytes([0x41, data[1], len(chunk)]) + chunk
            if data[:1] == b"\\x44":
                chunk = bytes(self.console[:data[3]])
                del self.console[:len(chunk)]
                self.packet = (self.packet + 1) % 256
                return bytes([0x43, data[1], self.packet, len(chunk)]) + chunk
            return None

    def _inert_transport(*args, **kwargs):
        return moteus.Transport([InertBoard(os.environ["H3W6R2_FRAME_LOG"])])

    try:
        for _owner in (moteus, moteus.moteus, moteus.transport_factory):
            _owner.get_singleton_transport = _inert_transport
    except BaseException as failure:
        sys.stderr.write(f"W6R2.6 hook could not install itself: {failure!r}\\n")
        sys.stderr.flush()
        os._exit(97)
''')


@pytest.mark.parametrize("tool_args", [["--stop"], ["--stop", "--tel-stop"]])
def test_moteus_tool_through_moteus_with_targets_puts_only_frames_that_fit_on_the_wire(
        tool_args, tmp_path):
    """W6R2.6: the exec'd tool is out of the guard's reach (another process image); its frames are
    moteus's own Stream frames, sized to fit. Captured from the real tool, exec'd by the real
    launcher, with an inert board on its transport."""

    hook = tmp_path / "hook"
    hook.mkdir()
    (hook / "sitecustomize.py").write_text(_INERT_BOARD, encoding="utf-8")
    frame_log = tmp_path / "frames.jsonl"
    venv_bin = Path(sys.executable).parent
    environment = {**os.environ, "PYTHONPATH": str(hook), "H3W6R2_FRAME_LOG": str(frame_log),
                   "PATH": f"{venv_bin}{os.pathsep}{os.environ.get('PATH', '')}"}
    environment.pop("VIRTUAL_ENV", None)
    finished = subprocess.run(
        [sys.executable, str(UTILS / "moteus_with_targets.py"), "moteus_tool", "-t", "12",
         *tool_args], env=environment, capture_output=True, text=True, timeout=120)
    assert finished.returncode == 0, finished.stderr[-2000:]
    frames = [json.loads(line) for line in frame_log.read_text().splitlines()]
    assert frames, "the tool sent nothing"
    kinds = set()
    for frame in frames:
        data = bytes.fromhex(frame["data"])
        reply = bool(frame["id"] & 0x8000)
        kinds.add(data[0])
        assert len(data) <= 64, frame
        verdict = firmware.answered_whole(data, reply_requested=reply)
        assert verdict.whole, (frame, verdict.why)
        budget_api().check_frame_budget(command(data, reply_required=reply))
    assert kinds <= {0x40, 0x42, 0x44}, f"the tool sent more than Stream frames: {kinds}"
    assert 0x40 in kinds and kinds & {0x42, 0x44}
