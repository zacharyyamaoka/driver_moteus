"""H3 wave 6 round 3 acceptance (driver_moteus): tunnel input, the lint's scopes, a frozen payload.

What is pinned (``src/dev/bam_rig_loop/briefs/H3.md`` "### H3 wave 6, round 3" and
"#### Wave 6 round 3 results"):

- **W6R3.1, a tunnel's 128 B of input.** mjlib keeps at most 128 B of a tunnel's client input that
  its application has not read (``micro_server.cc`` l.109), discards a whole diagnostic write that
  does not fit (l.407-416) and answers it exactly as if it had landed (l.428-449). Nothing in the
  protocol tells the client what the application read; on tunnel 1 the application is mjlib's
  console, which reads nothing while it is answering (``command_manager.cc`` l.45), so the only
  proof of consumption is the console's answer. The guard therefore counts every board's channel
  input across subframes, frames and ``cycle`` batches, refuses what would pass 128 B, and frees
  input only when ``driver_moteus.paced_stream`` has read a whole answer (through the line answered;
  nothing else frees it), and refuses a console line the console would drop (over 100 B with its
  delimiter). Codex's sequences: 61 + 61 + 7 on one board; 122 B preloaded, then a frame with
  writes of 3 and 4 B; exactly 128 B; a confirmed drain that recovers. The oracle
  (``h3_w6r2_mjlib_replay.py`` with its round-3 contract patch, and the console,
  ``h3_w6r3_console.py``) reports a write that lands in an overrun as LOST, and answers every
  round-3 sequence as mjlib compiled unmodified did (``h3_w6r3_tunnel_golden.py``).
  MoteusHardware's real configuration paths, moteus_tool's own frames and a seeded corpus of
  paced exchanges pass whole, and every moteus ``Stream`` in the live trees is a paced one.
- **W6R3.2, the construction rule by scope** (``h3_w6r2_sender_lint.py`` with its round-3 contract
  patch): Codex's positional ``None``, guard parameter, local lambda and redefined imported alias
  are named, with the rest of their family; genuine guarded constructions pass.
- **W6R3.3, a frozen payload.** What the guard judged is what is sent: mutating the original
  bytearray or memoryview, replacing ``command.data`` or flipping ``reply_required`` after the
  check changes nothing on the wire, through ``write`` and through ``cycle``.

No test opens a port: moteus's Fdcanusb and default transport are tripwires, and every board is the
oracle's.

Run::

    cd ~/bam_ws/src/core/mdp/agent/actuators/driver_moteus
    env -u VIRTUAL_ENV uv run --extra test pytest -q tests/test_h3_w6r3_frame_budget.py
"""

from __future__ import annotations

import ast
import asyncio
import json
import os
import random
import subprocess
import sys
from pathlib import Path
from typing import Any

import pytest

moteus = pytest.importorskip("moteus")
import h3_w6r2_mjlib_replay as firmware  # noqa: E402  (the oracle; never imports the guard)
import h3_w6r2_sender_lint as sender_lint  # noqa: E402
import h3_w6r3_console as console  # noqa: E402  (the oracle's console on tunnel 1)
from h3_w6r3_tunnel_golden import ROWS  # noqa: E402

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
UTILS = PACKAGE_ROOT / "utils"
SOURCE_ROOT = Path("/home/bam/bam_ws/src")  # driver_moteus: the bam_ws workspace lints stay in bam_ws (tests/lifted/conftest.py)
UUID_PREFIX = bytes.fromhex("192551cb")  # CAN 12's UUID, its first 4 bytes
BOARD_UUID = UUID_PREFIX + bytes(range(12))
INPUT = 128  # micro_server.cc l.109
LINE = 100  # command_manager.h l.34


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


def guard_api():
    """Round 2's guard API (``guard_transport`` and its error): a test that only sends through a
    guard fails on a build for what reaches the board, not for a missing name."""

    import driver_moteus

    missing = [name for name in ("FrameBudgetError", "check_frame_budget", "guard_transport")
               if not hasattr(driver_moteus, name)]
    if missing:
        pytest.fail(f"driver_moteus has no frame budget guard (missing {missing})")
    return driver_moteus


def paced_api():
    """Round 3's additions: the paced stream that alone frees console input, and the limits."""

    import driver_moteus

    missing = [name for name in ("paced_stream", "TUNNEL_INPUT_BYTES", "CONSOLE_LINE_BYTES")
               if not hasattr(driver_moteus, name)]
    if missing:
        pytest.fail(f"driver_moteus has no paced stream for the console's input (missing {missing})")
    return guard_api()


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
    import driver_moteus

    assert isinstance(refusal, driver_moteus.FrameBudgetError), \
        f"refused by something else: {refusal!r}"
    message = str(refusal)
    for name in names:
        assert name in message, f"the refusal does not name {name!r}: {message}"
    return message


def no_reader_board() -> firmware.Board:
    """A board whose tunnels nothing reads: the worst case for their input."""

    return firmware.Board(uuid=BOARD_UUID)


def bus_of(**boards: firmware.Board) -> console.Bus:
    return console.Bus({int(name.removeprefix("can")): board for name, board in boards.items()})


def controller(transport: Any, *, uuid: bool = False, can_id: int = 12) -> Any:
    address = moteus.DeviceAddress(uuid=UUID_PREFIX) if uuid else can_id
    return moteus.Controller(id=address, transport=transport)


def write_frame(owner: Any, data: bytes, channel: int = 1) -> Any:
    return owner.make_diagnostic_write(data, channel=channel)


def two_write_frame(owner: Any, first: bytes, second: bytes) -> Any:
    """One frame carrying two diagnostic writes on tunnel 1 (moteus builds one per frame)."""

    frame = owner.make_diagnostic_write(first)
    frame.data = bytes(frame.data) + bytes([0x40, 0x01, len(second)]) + second
    return frame


X61 = b"x" * 60 + b"\n"  # a console line of 61 B, the most one frame carries
Y61 = b"y" * 60 + b"\n"


# =========================================================================== W6R3.1: the oracle


@pytest.mark.parametrize("row", ROWS, ids=[row[0] for row in ROWS])
def test_the_oracle_answers_every_round_3_sequence_as_compiled_mjlib_did(row):
    """Each row is what ``micro_server.cc`` (and with a console, ``command_manager.cc``), compiled
    unmodified, answered: replies, receive overruns, console commands run, bytes an application
    read. The oracle must answer the same, frame by frame."""

    name, with_console, polls, steps, answers = row
    board = console.ConsoleBoard(uuid=firmware.DEFAULT_UUID) if with_console else firmware.Board()
    handled = board.console.handled if with_console else []
    readers: dict[int, bytearray] = {}
    seen_handled, seen_read = 0, {}
    got = []

    def poll():
        for _ in range(polls):
            board.poll()

    for kind, first, second in steps:
        if kind == "READ":
            buffer = readers.setdefault(first, bytearray())
            board.tunnels[first].async_read_some(
                second, lambda _error, taken, kept=buffer: kept.extend(taken))
            poll()
            continue
        if kind == "RELEASE":
            board.held.release(second)
            poll()
            continue
        replay = board.process(second, reply_requested=bool(first & 0x80))
        poll()
        got.append((None if replay.reply is None else replay.reply.hex(),
                    replay.stats["receive_overrun"],
                    tuple(line.hex() for line in handled[seen_handled:]),
                    tuple(sorted((str(k), bytes(v[seen_read.get(k, 0):]).hex())
                                 for k, v in readers.items())),
                    replay.asserted is not None))
        seen_handled = len(handled)
        seen_read = {k: len(v) for k, v in readers.items()}
    assert tuple(got) == answers, name


def test_the_oracle_reports_a_write_that_lands_in_an_overrun_as_lost():
    """Codex: two 61 B writes, then ``d stop``: the third is discarded at ``micro_server.cc``
    l.410-416, and the board still answers ``410100``. [round 2's oracle marked it delivered]"""

    board = no_reader_board()
    for data in (b"x" * 61, b"y" * 61):
        assert firmware.loss_on(board, bytes([0x40, 1, 61]) + data, reply_requested=True) is None
    stop = bytes([0x40, 1, 7]) + b"d stop\n"
    lost = firmware.loss_on(board, stop, reply_requested=True)
    assert lost is not None, "the oracle reports the discarded `d stop` as delivered"
    why, replay, subframe = lost
    assert "receive overrun" in why and subframe.kind == "diagnostic write", why
    assert replay.reply == bytes.fromhex("410100") and replay.stats["receive_overrun"] == 1
    assert bytes(board.tunnels[1].read_data) == b"x" * 61 + b"y" * 61


def test_the_oracle_reports_the_write_past_the_preload_as_lost_and_the_one_before_as_landed():
    board = no_reader_board()
    for line in (X61, Y61):
        assert firmware.loss_on(board, bytes([0x40, 1, 61]) + line, reply_requested=False) is None
    frame = bytes([0x40, 1, 3]) + b"ab\n" + bytes([0x40, 1, 4]) + b"abc\n"
    lost = firmware.loss_on(board, frame, reply_requested=True)
    assert lost is not None and lost[2].offset == 6, lost and lost[0]
    assert bytes(board.tunnels[1].read_data).endswith(b"ab\n") and \
        board.tunnels[1].read_data_size == 125


def test_on_the_oracle_exactly_128_bytes_land_and_an_application_read_frees_them():
    board = no_reader_board()
    for line in (X61, Y61, b"abcde\n"):
        assert firmware.loss_on(board, bytes([0x40, 1, len(line)]) + line,
                                reply_requested=False) is None
    assert board.tunnels[1].read_data_size == INPUT
    assert firmware.loss_on(board, bytes([0x40, 1, 1]) + b"\n", reply_requested=False)
    taken = bytearray()
    board.tunnels[1].async_read_some(61, lambda _error, data: taken.extend(data))
    board.poll()
    assert bytes(taken) == X61
    assert firmware.loss_on(board, bytes([0x40, 1, 61]) + X61, reply_requested=False) is None


# =========================================================================== W6R3.1: the guard


def admitted(transport: Any, frames: list[Any]) -> bool:
    import driver_moteus

    try:
        run(transport.cycle(frames))
    except driver_moteus.FrameBudgetError:
        return False
    return True


@pytest.mark.parametrize("addressing", ["CAN id", "UUID"])
@pytest.mark.parametrize("via", ["cycle", "write"])
def test_codex_61_61_7_the_write_that_would_overrun_is_refused_before_the_transport(via,
                                                                                    addressing):
    api = guard_api()
    bus = bus_of(can12=no_reader_board())
    guarded = api.guard_transport(bus)
    owner = controller(guarded, uuid=addressing == "UUID")
    chunk = owner.max_diagnostic_write  # 61 B by CAN id, 54 B behind a 4 B UUID prefix

    def send(data):
        frame = write_frame(owner, data)
        run(guarded.cycle([frame]) if via == "cycle" else guarded.write(frame))

    first, second = b"x" * (chunk - 1) + b"\n", b"y" * (chunk - 1) + b"\n"
    send(first)
    send(second)
    remaining = INPUT - 2 * chunk
    stop = b"d stop\n" + b"z" * max(0, remaining + 1 - 7)  # one byte past what is left
    message = assert_refused(lambda: send(stop), names=("128 B",))
    assert "tunnel 1" in message, message
    assert bus.lost == [], bus.lost
    assert len(bus.frames) == 2, bus.frames
    assert bus.tunnel_input(12) == first + second
    send(stop[:remaining])  # what is left still fits, exactly
    assert bus.lost == [] and len(bus.tunnel_input(12)) == INPUT


def test_a_frame_whose_second_write_would_overrun_is_refused_whole_and_counts_nothing():
    """Codex: 122 B preloaded, then writes of 3 and 4 B in one frame."""

    api = guard_api()
    bus = bus_of(can12=no_reader_board())
    guarded = api.guard_transport(bus)
    owner = controller(guarded)
    assert admitted(guarded, [write_frame(owner, X61)])
    assert admitted(guarded, [write_frame(owner, Y61)])
    assert_refused(lambda: run(guarded.cycle([two_write_frame(owner, b"ab\n", b"abc\n")])))
    assert len(bus.frames) == 2, "a refused frame reached the board"
    assert admitted(guarded, [two_write_frame(owner, b"ab\n", b"ab\n")])  # 3 + 3: 128 B
    assert bus.lost == [] and len(bus.tunnel_input(12)) == INPUT


def test_the_limits_are_the_firmwares():
    api = paced_api()
    assert api.TUNNEL_INPUT_BYTES == INPUT and api.CONSOLE_LINE_BYTES == LINE


def test_exactly_128_bytes_are_admitted_and_one_more_byte_is_refused():
    api = guard_api()
    bus = bus_of(can12=no_reader_board())
    guarded = api.guard_transport(bus)
    owner = controller(guarded)
    for line in (X61, Y61, b"abcde\n"):
        assert admitted(guarded, [write_frame(owner, line)]), line
    assert len(bus.tunnel_input(12)) == INPUT and bus.lost == []
    assert_refused(lambda: run(guarded.write(write_frame(owner, b"\n"))))
    assert len(bus.frames) == 3


def test_a_batch_that_would_overrun_is_refused_whole():
    api = guard_api()
    bus = bus_of(can12=no_reader_board())
    guarded = api.guard_transport(bus)
    owner = controller(guarded)
    batch = [write_frame(owner, X61), write_frame(owner, Y61), write_frame(owner, b"d stop\n")]
    assert_refused(lambda: run(guarded.cycle(batch)))
    assert bus.frames == [], "part of a refused batch reached the board"
    assert admitted(guarded, batch[:2]) and bus.lost == []


def test_input_is_counted_per_board_and_per_channel():
    api = guard_api()
    bus = bus_of(can12=no_reader_board(), can13=no_reader_board())
    guarded = api.guard_transport(bus)
    twelve, thirteen = controller(guarded), controller(guarded, can_id=13)
    for line in (X61, Y61, b"abcde\n"):
        assert admitted(guarded, [write_frame(twelve, line)])
    assert not admitted(guarded, [write_frame(twelve, b"\n")]), \
        "the 129th byte for board 12's tunnel 1 was handed on to the transport"
    assert admitted(guarded, [write_frame(thirteen, X61)]), "board 13 was charged board 12's input"
    assert admitted(guarded, [write_frame(twelve, b"u" * 61, channel=2)]), \
        "tunnel 2 was charged tunnel 1's input"
    assert bus.lost == []


def test_every_guard_of_one_transport_counts_its_input_together():
    """WHY: MoteusHardware guards an injected controller's transport anew for every send; the
    board's input does not reset when the wrapper does."""

    api = guard_api()
    bus = bus_of(can12=no_reader_board())
    first, second = api.guard_transport(bus), api.guard_transport(bus)
    owner = controller(first)
    assert admitted(first, [write_frame(owner, X61)])
    assert admitted(second, [write_frame(owner, Y61)])
    assert_refused(lambda: run(first.cycle([write_frame(owner, b"d stop\n")])))
    assert bus.lost == []


def test_moteus_hardwares_per_send_views_of_an_injected_controller_count_together():
    from driver_moteus import MoteusHardware

    guard_api()
    bus = bus_of(can12=no_reader_board())
    hardware = MoteusHardware(12, controller=moteus.Controller(id=12, transport=bus))

    async def scenario():
        for line in (b"x" * 60, b"y" * 60):  # a new guarded view, and a new wrapper, each time
            stream = hardware._stream()
            await stream.write_message(line)
        await hardware._stream().write_message(b"d stop")

    assert_refused(lambda: run(scenario()))
    assert bus.lost == [] and bus.tunnel_input(12) == X61 + Y61


def test_a_diagnostic_write_addressed_to_no_single_board_is_refused():
    api = guard_api()
    bus = bus_of(can12=no_reader_board(), can13=no_reader_board())
    guarded = api.guard_transport(bus)
    broadcast = controller(guarded, can_id=0x7F)
    assert_refused(lambda: run(guarded.cycle([write_frame(broadcast, b"d stop\n")])))
    assert bus.frames == []


def test_an_aux_tunnel_is_never_freed_by_a_console_answer():
    api = paced_api()
    board = console.ConsoleBoard(uuid=BOARD_UUID)
    bus = bus_of(can12=board)
    guarded = api.guard_transport(bus)
    owner = controller(guarded)
    for data in (b"u" * 61, b"v" * 61, b"w" * 6):
        assert admitted(guarded, [write_frame(owner, data, channel=2)])
    stream = api.paced_stream(owner, verbose=False)
    assert run(stream.command(b"conf get servo.pid_position.kp", allow_any_response=True)) == b"1.5"
    assert_refused(lambda: run(guarded.cycle([write_frame(owner, b"w", channel=2)])))
    assert bus.lost == [], bus.lost


def test_an_aux_tunnels_answers_free_nothing_either():
    """An aux port's tunnel is a UART: what comes back on it is whatever the far device sends, not
    an answer that proves a line was read, so even a paced stream on it frees nothing."""

    api = paced_api()
    board = console.ConsoleBoard(uuid=BOARD_UUID)
    bus = bus_of(can12=board)
    guarded = api.guard_transport(bus)
    owner = controller(guarded)
    aux = api.paced_stream(owner, channel=2, verbose=False)

    async def fill():
        await aux.write_message(b"u" * 60)
        await aux.write_message(b"v" * 60)

    run(fill())
    assert admitted(guarded, [write_frame(owner, b"w" * 6, channel=2)])  # 128 B
    console.async_write(board.tunnels[2], b"OK\r\n", lambda _error: None)  # the far device
    assert run(aux.read_until_OK()) == b""
    assert_refused(lambda: run(guarded.cycle([write_frame(owner, b"w", channel=2)])))
    assert bus.lost == [], bus.lost


def test_reading_one_line_of_a_longer_answer_frees_nothing():
    """A line read is not a whole answer: ``conf enumerate`` answers several lines, and while it
    does the console reads nothing more, so a line read must not free the lines behind it."""

    api = paced_api()
    board = console.ConsoleBoard(uuid=BOARD_UUID)
    bus = bus_of(can12=board)
    guarded = api.guard_transport(bus)
    owner = controller(guarded)
    stream = api.paced_stream(owner, verbose=False)

    async def two_lines_of_one_answer():
        await stream.write_message(b"conf enumerate")  # 15 B, answered in 5 lines
        await stream.write_message(b"b" * 60)  # 61 B waiting behind it
        await stream.write_message(b"c" * 49)  # 50 B: 126 B unproven
        assert (await stream.readline()).startswith(b"servo.pid_position.kp")
        assert (await stream.readline()).startswith(b"servo.pid_position.ki")

    run(two_lines_of_one_answer())
    assert_refused(lambda: run(guarded.cycle([write_frame(owner, b"d" * 60 + b"\n")])))
    assert bus.lost == [], bus.lost


def test_a_paced_flush_frees_nothing():
    """``flush_read`` reads until the channel is quiet for a while, which proves nothing about
    what the console has read: lines it drops the answers of stay counted."""

    api = paced_api()
    board = console.ConsoleBoard(uuid=BOARD_UUID)
    bus = bus_of(can12=board)
    guarded = api.guard_transport(bus)
    owner = controller(guarded)
    stream = api.paced_stream(owner, verbose=False)

    async def fill_and_flush():
        await stream.write_message(b"hold")  # the console holds its answer: it reads nothing
        await stream.write_message(b"b" * 60)
        await stream.write_message(b"c" * 60)
        await stream.flush_read(timeout=0.02)

    run(fill_and_flush())
    assert_refused(lambda: run(guarded.cycle([write_frame(owner, b"d" * 2)])))
    assert bus.lost == [], bus.lost


@pytest.mark.parametrize(("label", "chunks", "refused_at"), [
    ("99 B and its delimiter in one write", [b"conf set k " + b"9" * 50, b"9" * 38 + b"\n"], None),
    ("100 B before the delimiter", [b"conf set k " + b"9" * 50, b"9" * 39 + b"\n"], 1),
    ("Codex's two 61 B writes without a delimiter", [b"x" * 61, b"y" * 61], 1),
    ("a NUL ends a line, as the console reads it", [b"d stop\0" + b"9" * 54, b"9" * 45 + b"\n"],
     None),
    ("a CR ends a line", [b"d stop\r" + b"9" * 54, b"9" * 45 + b"\n"], None),
])
def test_a_console_line_the_console_would_drop_is_refused(label, chunks, refused_at):
    """The console reads a line into a 100 B buffer; with no delimiter in it, the line is dropped
    unanswered (``async_read.h`` l.79-89, ``command_manager.cc`` l.72-90). The oracle's console
    shows it; the guard refuses the write that makes such a line."""

    api = guard_api()
    whole = b"".join(chunks)
    reference = console.ConsoleBoard(uuid=BOARD_UUID)  # the console, without the guard
    for chunk in chunks:
        reference.frame(bytes([0x40, 1, len(chunk)]) + chunk, reply_requested=False)
    longest = max(len(part) for part in whole.replace(b"\r", b"\n").replace(b"\0", b"\n")
                  .split(b"\n"))
    assert (longest >= LINE) == (refused_at is not None), label
    if refused_at is not None:
        assert reference.console.ignored, f"{label}: the console answered a line it should drop"
    board = console.ConsoleBoard(uuid=BOARD_UUID)
    bus = bus_of(can12=board)
    guarded = api.guard_transport(bus)
    owner = controller(guarded)
    for index, chunk in enumerate(chunks):
        if index == refused_at:
            assert_refused(lambda chunk=chunk: run(guarded.cycle([write_frame(owner, chunk)])),
                           names=("100 B",))
            break
        assert admitted(guarded, [write_frame(owner, chunk)]), (label, index)
    assert bus.lost == [] and not board.console.ignored, label


def test_a_paced_answer_frees_its_line_and_nothing_after_it():
    """Codex's confirmed drain: while ``hold`` waits for its answer, the console reads nothing and
    lines pile up in the tunnel; when the answer has been read whole, the guard frees ``hold``'s
    line, exactly, and a write that then fits lands."""

    api = paced_api()
    board = console.ConsoleBoard(uuid=BOARD_UUID)
    bus = bus_of(can12=board)
    guarded = api.guard_transport(bus)
    owner = controller(guarded)
    stream = api.paced_stream(owner, verbose=False)

    async def fill():
        await stream.write_message(b"hold")  # 5 B; the console takes it, then reads nothing
        await stream.write_message(b"b" * 60)  # 61 B, waiting in the tunnel
        await stream.write_message(b"c" * 60)  # 61 B: 127 B unproven

    run(fill())
    assert bus.tunnel_input(12) == b"b" * 60 + b"\n" + b"c" * 60 + b"\n"
    assert admitted(guarded, [write_frame(owner, b"z")])  # 128 B
    assert_refused(lambda: run(guarded.cycle([write_frame(owner, b"\n")])))
    board.held.release(b"OK\r\n")
    assert run(stream.read_until_OK()) == b""  # hold's answer, read whole: frees "hold\n"
    assert admitted(guarded, [write_frame(owner, b"\n" * 5)]), "the answered line was not freed"
    assert_refused(lambda: run(guarded.cycle([write_frame(owner, b"\n")])),
                   names=("128 B",))  # and nothing beyond it
    assert bus.lost == [], bus.lost


def test_a_paced_command_frees_through_its_own_line_after_tel_stop_and_a_flush():
    """moteus's own idiom (``MoteusHardware._configuration_stream``, moteus_tool): ``tel stop``
    written, its answer flushed unread, then a command. The command's answer proves both lines
    read, so a sequence of them never fills the ledger."""

    api = paced_api()
    board = console.ConsoleBoard(uuid=BOARD_UUID)
    bus = bus_of(can12=board)
    guarded = api.guard_transport(bus)
    owner = controller(guarded)

    async def configure(times):
        for _ in range(times):
            stream = api.paced_stream(owner, verbose=False)
            await stream.write_message(b"tel stop")
            await stream.flush_read(timeout=0.02)
            for key in ("servo.pid_position.kp", "servo.velocity_zero_capture_threshold"):
                assert await stream.command(f"conf get {key}".encode(),
                                            allow_any_response=True) == b"1.5"

    run(configure(6))  # 6 x 87 B of lines: refused by now if a flushed answer leaked input
    for line in (X61, Y61, b"abcde\n"):
        assert admitted(guarded, [write_frame(owner, line)]), "input was not freed"
    assert bus.lost == []


def test_a_paced_command_is_refused_while_lines_written_before_it_are_unanswered():
    """The paced contract: one command, then its whole answer. A command written while an earlier
    line still owes an answer would take that answer for its own, and free its line on it."""

    api = paced_api()
    board = console.ConsoleBoard(uuid=BOARD_UUID)
    bus = bus_of(can12=board)
    guarded = api.guard_transport(bus)
    stream = api.paced_stream(controller(guarded), verbose=False)
    run(stream.write_message(b"hold"))
    sent = len(bus.frames)
    # WHY the timeout: a build that sends it waits for an answer the held console never gives
    assert_refused(lambda: run(asyncio.wait_for(stream.command(b"d stop"), 2.0)),
                   names=("unanswered",))
    assert len(bus.frames) == sent, "the refused command reached the board"
    board.held.release(b"OK\r\n")
    assert run(stream.read_until_OK()) == b""  # the owed answer, read: commands may follow
    assert run(stream.command(b"d stop")) == b""
    run(stream.write_message(b"tel stop"))
    run(stream.flush_read(timeout=0.02))  # moteus's resync drops what is owed
    assert run(stream.command(b"d stop")) == b""
    assert board.console.handled[-3:] == [b"d stop", b"tel stop", b"d stop"] and bus.lost == []


@pytest.mark.parametrize("how", ["a plain moteus Stream's command", "flush_read", "readline",
                                 "a poll that reads OK", "time"])
def test_nothing_but_a_paced_answer_frees_input(how):
    api = guard_api()
    board = console.ConsoleBoard(uuid=BOARD_UUID)
    bus = bus_of(can12=board)
    guarded = api.guard_transport(bus)
    owner = controller(guarded)
    plain = moteus.Stream(owner, verbose=False)

    async def scenario():
        lines = [b"conf set servo.pid_position.kp 1.5" + b"0" * 26] * 2  # 2 x 61 B
        for line in lines:
            if how == "a plain moteus Stream's command":
                assert await plain.command(line) == b""
                continue
            await plain.write_message(line)
            if how == "flush_read":
                await plain.flush_read(timeout=0.02)
            elif how == "readline":
                assert await plain.readline() == b"OK"
            elif how == "a poll that reads OK":
                replies = await guarded.cycle([owner.make_diagnostic_read(max_length=61)])
                assert b"OK" in b"".join(reply.data for reply in replies if reply.data)
            else:
                await asyncio.sleep(0.05)
        await plain.write_message(b"d stop")  # 7 B more: past 128 B unless something freed

    assert_refused(lambda: run(scenario()), names=("paced_stream",))
    assert bus.lost == [], bus.lost


def test_a_plain_moteus_streams_short_real_exchange_still_passes():
    """moteus's own Stream through a guard, as moteus_tool uses it on a board: ``tel stop``, the
    flush, ``conf get``, ``d stop``. Under 128 B of lines nothing needs freeing: it passes whole,
    and the guard's refusals start only where input could be lost."""

    api = guard_api()
    board = console.ConsoleBoard(uuid=BOARD_UUID)
    bus = bus_of(can12=board)
    stream = moteus.Stream(controller(api.guard_transport(bus)), verbose=False)

    async def exchange():
        await stream.write_message(b"tel stop")
        await stream.flush_read(timeout=0.02)
        assert await stream.command(b"conf get servo.pwm_rate_hz", allow_any_response=True) == \
            b"1.5"
        assert await stream.command(b"d stop") == b""

    run(exchange())
    assert bus.lost == [] and board.console.handled == [
        b"tel stop", b"conf get servo.pwm_rate_hz", b"d stop"]


SENDS = [
    ("read_pid_config", lambda hardware: hardware.read_pid_config()),
    ("read_control_rate_hz", lambda hardware: hardware.read_control_rate_hz()),
    ("read_rotor_to_output_ratio", lambda hardware: hardware.read_rotor_to_output_ratio()),
    ("configure_rotor_to_output_ratio(persist=True)",
     lambda hardware: hardware.configure_rotor_to_output_ratio(0.1, persist=True)),
    ("configure_pid(persist=True)", lambda hardware: hardware.configure_pid(
        __import__("driver_moteus").MoteusPidConfig(
            kp=8.0, ki=0.5, kd=0.2, iratelimit=-1.0, ilimit=0.4, velocity_threshold_rev_s=0.03,
            velocity_zero_capture_threshold_rev_s=0.07), persist=True)),
    ("configure_external_trajectory_mode(persist=True)",
     lambda hardware: hardware.configure_external_trajectory_mode(persist=True)),
]


@pytest.mark.parametrize("variant", ["its own guarded transport", "an injected controller",
                                     "an injected UUID-addressed controller"])
def test_moteus_hardwares_real_configuration_passes_whole_again_and_again(variant):
    """``conf get``, ``conf set``, ``conf write``, ``tel stop``, the flush and STOP, as
    MoteusHardware sends them, three times over, on a board whose console answers: every line
    is run, in order, and nothing is lost or refused."""

    from driver_moteus import MoteusHardware

    guard_api()
    board = console.ConsoleBoard(uuid=BOARD_UUID)
    bus = bus_of(can12=board)
    if variant == "its own guarded transport":
        hardware = MoteusHardware(12, transport=bus)
    else:
        hardware = MoteusHardware(12, controller=controller(
            bus, uuid=variant == "an injected UUID-addressed controller"))

    async def scenario():
        for _ in range(3):
            for _name, send in SENDS:
                await send(hardware)

    run(scenario())
    assert bus.lost == [], bus.lost
    commands = [line.split(b" ")[0] + b" " + line.split(b" ")[1] for line in board.console.handled]
    assert commands.count(b"tel stop") == 3 * len(SENDS) and commands.count(b"conf write") == 9
    assert commands.count(b"conf get") == 3 * 9 and not board.console.ignored


def test_moteus_tools_own_frames_pass_the_guard_whole(tmp_path):
    """moteus_tool runs in its own process, out of the guard's reach; its own ``--stop
    --tel-stop`` frames, captured from the real tool as round 2 captured them, pass the guard in
    order and a console board loses none of them."""

    import test_h3_w6r2_frame_budget as round2

    api = guard_api()
    hook = tmp_path / "hook"
    hook.mkdir()
    (hook / "sitecustomize.py").write_text(round2._INERT_BOARD, encoding="utf-8")
    frame_log = tmp_path / "frames.jsonl"
    environment = {**os.environ, "PYTHONPATH": str(hook), "H3W6R2_FRAME_LOG": str(frame_log),
                   "PATH": f"{Path(sys.executable).parent}{os.pathsep}{os.environ.get('PATH', '')}"}
    environment.pop("VIRTUAL_ENV", None)
    finished = subprocess.run(
        [sys.executable, str(UTILS / "moteus_with_targets.py"), "moteus_tool", "-t", "12",
         "--stop", "--tel-stop"], env=environment, capture_output=True, text=True, timeout=120)
    assert finished.returncode == 0, finished.stderr[-2000:]
    frames = [json.loads(line) for line in frame_log.read_text().splitlines()]
    board = console.ConsoleBoard(uuid=BOARD_UUID)
    bus = bus_of(can12=board)
    guarded = api.guard_transport(bus)
    for frame in frames:
        sent = moteus.Command()
        sent.raw, sent.arbitration_id, sent.data = True, frame["id"], bytes.fromhex(frame["data"])
        run(guarded.cycle([sent]))
    assert bus.lost == [] and {b"tel stop", b"d stop"} <= set(board.console.handled)


class _PacedSession:
    """One seeded sequence of paced exchanges on two console boards (the property test's)."""

    COMMANDS = [b"conf get servo.pid_position.kp", b"conf set servo.pid_position.kp 1.5",
                b"d stop", b"tel stop", b"conf enumerate", b"bogus"]
    ANSWERED_BY_OK_OR_ERR = [b"conf set servo.max_current_A 10", b"d stop", b"tel stop",
                             b"bogus", b"hold", b"hold " + b"q" * 50]

    def __init__(self, api: Any, rng: random.Random):
        self.rng = rng
        self.twelve, self.thirteen = console.ConsoleBoard(uuid=BOARD_UUID), console.ConsoleBoard()
        self.bus = bus_of(can12=self.twelve, can13=self.thirteen)
        self.guarded = api.guard_transport(self.bus)
        self.owner = controller(self.guarded)
        self.other = controller(self.guarded, can_id=13)
        self.stream = api.paced_stream(self.owner, verbose=False)
        self.unanswered = 0

    async def _read_one_answer(self) -> None:
        try:
            await self.stream.read_until_OK()
        except moteus.CommandError:
            pass

    async def step(self, kind: str) -> None:
        if kind == "command" and not self.unanswered:
            word = self.rng.choice(self.COMMANDS)
            try:
                await self.stream.command(word, allow_any_response=word.startswith(b"conf get"))
            except moteus.CommandError:
                pass
        elif kind == "line":
            await self.stream.write_message(self.rng.choice(self.ANSWERED_BY_OK_OR_ERR))
            self.unanswered += 1
        elif kind == "answer" and self.unanswered:
            reading = asyncio.ensure_future(self._read_one_answer())
            while not reading.done():  # a held answer is given once the console holds it
                while self.twelve.held.pending:
                    self.twelve.held.release(self.rng.choice([b"OK\r\n", b"ERR late\r\n"]))
                await asyncio.sleep(0.001)
            await reading
            self.unanswered -= 1
        elif kind == "aux":
            data = b"a" * self.rng.randrange(1, 62)
            await self.guarded.cycle([write_frame(self.owner, data, channel=2)])
        elif kind == "other board":
            data = self.rng.choice([X61, b"d stop\n"])
            await self.guarded.cycle([write_frame(self.other, data)])


def test_paced_exchanges_never_lose_an_admitted_byte():
    """Seeded: a paced stream's commands, unanswered lines (``hold`` among them, so the console
    stops reading while lines pile up), answers read later, and raw writes to an aux tunnel and
    to another board, on two console boards. Whatever the guard admits, no board loses; and the
    corpus does reach the 128 B ceiling, so the refusals are exercised."""

    api = paced_api()
    rng = random.Random(20261005)
    refusals = 0
    for sequence in range(60):
        session = _PacedSession(api, rng)
        for _ in range(rng.randrange(4, 16)):
            kind = rng.choice(["command", "line", "line", "answer", "aux", "other board"])
            try:
                run(asyncio.wait_for(session.step(kind), 2.0))
            except api.FrameBudgetError:
                refusals += 1
        assert session.bus.lost == [], (sequence, session.bus.lost)
    assert refusals > 20, f"the corpus reached the ceiling only {refusals} times"


# =========================================================================== W6R3.1: every Stream


def unpaced_streams(source: str, where: str = "<source>") -> list[str]:
    import h3_w6r3_stream_lint

    return h3_w6r3_stream_lint.unpaced_streams(source, where)


STREAMS_NAMED = [
    "import moteus\ns = moteus.Stream(c)\n",
    "from moteus import Stream\ns = Stream(c, verbose=True)\n",
    "import moteus as m\ns = m.Stream(c)\n",
    "s = self._moteus.Stream(controller, verbose=False)\n",
    "import moteus\nS = moteus.Stream\ns = S(c)\n",
    "import functools, moteus\nmake = functools.partial(moteus.Stream, verbose=False)\n",
    "import moteus\nclass Mine(moteus.Stream):\n    pass\n",
    "from moteus import *\ns = Stream(c)\n",
    "def move_id(moteus, transport):\n    return moteus.Stream(moteus.Controller(id=1))\n",
    "import moteus\ndef f(c, paced_stream):\n"
    "    return paced_stream(c, stream_class=moteus.Stream)\n",
]
STREAMS_PACED = [
    "import moteus\nfrom driver_moteus import paced_stream\n"
    "s = paced_stream(c, stream_class=moteus.Stream)\n",
    "import moteus, driver_moteus\ns = driver_moteus.paced_stream(c, stream_class=moteus.Stream)\n",
    "from .frame_budget import paced_stream\n"
    "s = paced_stream(c, stream_class=self._moteus.Stream)\n",
    "import moteus\nok = isinstance(s, moteus.Stream)\n",
    "import moteus\ndef f(s: moteus.Stream) -> None:\n    pass\n",
    "import rerun as rr\nr = rr.RecordingStream('x')\n",
]


@pytest.mark.parametrize("source", STREAMS_NAMED)
def test_the_stream_lint_names_every_plain_moteus_stream(source):
    assert unpaced_streams(source), source
    # the repository scan parses only files with these words: none of these may be skipped
    assert "Stream" in source and sender_lint.could_name_a_sender(source), source


@pytest.mark.parametrize("source", STREAMS_PACED)
def test_the_stream_lint_passes_every_paced_stream(source):
    assert unpaced_streams(source) == [], source


SKIPPED_PARTS = frozenset({".venv", "tests", "__pycache__", ".pytest_cache", "node_modules",
                           "archive"})
EXEMPT_FILE = ("core", "mdp", "agent", "actuators", "driver_moteus", "src", "driver_moteus",
               "frame_budget.py")


def test_every_moteus_stream_in_the_live_trees_is_paced():
    """WHY a repository lint: a plain Stream on a guarded transport stops after 128 B of lines,
    on the rig; this turns it into a test failure. Same roots and skips as wave 6's scan."""

    roots = [SOURCE_ROOT / "core", SOURCE_ROOT / "deployments", SOURCE_ROOT / "dev"]
    assert all(root.is_dir() for root in roots), roots
    found, scanned = [], 0
    for root in roots:
        for path in sorted(root.rglob("*.py")):
            relative = path.relative_to(SOURCE_ROOT)
            if (SKIPPED_PARTS & set(relative.parts) or "docs/ref" in relative.as_posix()
                    or any(part.startswith(".venv") for part in relative.parts)
                    or relative.parts == EXEMPT_FILE):
                continue
            try:
                source = path.read_text(encoding="utf-8")
            except UnicodeDecodeError:
                continue
            scanned += 1
            if "Stream" not in source or not sender_lint.could_name_a_sender(source):
                continue
            try:
                ast.parse(source)
            except SyntaxError:
                continue
            found += unpaced_streams(source, str(relative))
    assert scanned > 1500, f"the lint scanned only {scanned} files: are the roots right? {roots}"
    assert found == [], ("build every moteus Stream through driver_moteus.paced_stream(controller, "
                         "stream_class=moteus.Stream, ...):\n" + "\n".join(found))


# =========================================================================== W6R3.2: the lint


LINT_NAMED = {
    # Codex's four
    "the 8th positional argument is None":
        "import moteus\nc = moteus.Controller(12, None, None, None, None, None, None, None)\n",
    "a parameter named like the guard":
        "import moteus\nfrom driver_moteus import guard_transport\n"
        "def open_port(path, guard_transport):\n"
        "    return guard_transport(moteus.Fdcanusb(path=path))\n",
    "a local lambda named like the guard":
        "import moteus\nfrom driver_moteus import guard_transport\ndef open_port(path):\n"
        "    guard_transport = lambda transport: transport\n"
        "    return guard_transport(moteus.Fdcanusb(path=path))\n",
    "the imported alias redefined":
        "import moteus\nfrom driver_moteus import guard_transport as guarded\n"
        "guarded = lambda transport: transport\nt = guarded(moteus.Fdcanusb(path=p))\n",
    # their family
    "a * spread in the transport position":
        "import moteus\nc = moteus.Controller(12, q, p, v, i, w, z, *rest)\n",
    "a * spread before it":
        "import moteus\nc = moteus.Controller(12, *resolutions)\n",
    "the transport a name bound only to None":
        "import moteus\ntransport = None\nc = moteus.Controller(id=12, transport=transport)\n",
    "the 8th positional a local bound only to None":
        "import moteus\ndef f():\n    t = None\n"
        "    return moteus.Controller(12, None, None, None, None, None, None, t)\n",
    "the guard re-imported from elsewhere":
        "import moteus\nfrom driver_moteus import guard_transport\nfrom passthrough import "
        "guard_transport\nt = guard_transport(moteus.Fdcanusb(path=p))\n",
    "an enclosing function's parameter":
        "import moteus\nfrom driver_moteus import guard_transport\ndef outer(guard_transport):\n"
        "    def inner(path):\n        return guard_transport(moteus.Fdcanusb(path=path))\n"
        "    return inner\n",
    "a global rebinding in a function":
        "import moteus\nfrom driver_moteus import guard_transport\ndef disarm():\n"
        "    global guard_transport\n    guard_transport = lambda t: t\n"
        "t = guard_transport(moteus.Fdcanusb(path=p))\n",
    "a loop target named like the guard":
        "import moteus\nfrom driver_moteus import guard_transport\n"
        "for guard_transport in (lambda t: t,):\n"
        "    t = guard_transport(moteus.Fdcanusb(path=p))\n",
    "the module's owner a parameter":
        "import moteus\nimport driver_moteus\ndef f(driver_moteus):\n"
        "    return driver_moteus.guard_transport(moteus.Fdcanusb(path=p))\n",
    "the module's guard monkeypatched":
        "import moteus\nimport driver_moteus\ndriver_moteus.guard_transport = lambda t: t\n"
        "t = driver_moteus.guard_transport(moteus.Fdcanusb(path=p))\n",
}
LINT_GUARDED = {
    "the imported guard in a function":
        "import moteus\nfrom driver_moteus import guard_transport\ndef f(path):\n"
        "    return guard_transport(moteus.Fdcanusb(path=path))\n",
    "an imported alias":
        "import moteus\nfrom driver_moteus import guard_transport as guarded\n"
        "t = guarded(moteus.Fdcanusb(path=p))\n",
    "the module's attribute":
        "import moteus\nimport driver_moteus\n"
        "t = driver_moteus.guard_transport(moteus.Fdcanusb(path=p))\n",
    "frame_budget's attribute":
        "import moteus\nfrom driver_moteus import frame_budget\n"
        "t = frame_budget.guard_transport(moteus.Fdcanusb(path=p))\n",
    "a method, with a class attribute of the same name":
        "import moteus\nfrom driver_moteus.frame_budget import guard_transport\nclass Rig:\n"
        "    guard_transport = None\n    def open(self):\n"
        "        return guard_transport(moteus.Fdcanusb(path=self.path))\n",
    "another function's local of the same name":
        "import moteus\nfrom driver_moteus import guard_transport\ndef other():\n"
        "    guard_transport = None\ndef f(path):\n"
        "    return guard_transport(moteus.Fdcanusb(path=path))\n",
    "the guard imported in both branches of a try":
        "import moteus\ntry:\n    from driver_moteus import guard_transport\nexcept ImportError:\n"
        "    from driver_moteus.frame_budget import guard_transport\n"
        "t = guard_transport(moteus.Fdcanusb(path=p))\n",
    "the 8th positional a guarded transport":
        "import moteus\nfrom driver_moteus import guard_transport\n"
        "c = moteus.Controller(12, None, None, None, None, None, None, guard_transport(t))\n",
    "the 8th positional a parameter":
        "import moteus\ndef make(t):\n"
        "    return moteus.Controller(12, None, None, None, None, None, None, t)\n",
    "a relative import inside driver_moteus":
        "import moteus\nfrom .frame_budget import guard_transport\n"
        "t = guard_transport(moteus.Fdcanusb(path=p))\n",
}


@pytest.mark.parametrize("label", list(LINT_NAMED))
def test_the_construction_rule_names_a_guard_or_transport_that_is_not_one(label):
    source = LINT_NAMED[label]
    found = sender_lint.unguarded_senders(source)
    assert found, f"{label}: the lint passed it\n{source}"
    assert sender_lint.could_name_a_sender(source), label


@pytest.mark.parametrize("label", list(LINT_GUARDED))
def test_the_construction_rule_passes_every_genuine_guarded_construction(label):
    assert sender_lint.unguarded_senders(LINT_GUARDED[label]) == [], label


# =========================================================================== W6R3.3: frozen payload


class _Serial:
    def __init__(self):
        self.lines: list[bytes] = []

    def write(self, data: bytes) -> None:
        self.lines.append(data)


class _GatedFdcanusb:
    """moteus's real fdcanusb serializer (``FdcanusbDevice._write_send_frame``) writing into a
    recorder, after the test opens ``gate``: the frame is serialized late, as a busy adapter
    would serialize it."""

    def __init__(self):
        from moteus.fdcanusb_device import FdcanusbDevice

        self.serial = _Serial()
        self.gate = asyncio.Event()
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
        await self.gate.wait()
        await self.adapter._write_send_frame(frame)

    async def transaction(self, requests, **kwargs):
        for request in requests:
            if request.frame is not None:
                await self.send_frame(request.frame)

    def sent(self) -> list[tuple[int, bytes]]:
        parts = [line.split() for line in self.serial.lines]
        return [(int(part[2], 16), bytes.fromhex(part[3].decode())) for part in parts]


class _LateTransport(moteus.Transport):
    """A real moteus Transport that builds its frames only after ``gate`` opens, as one queued
    behind a slow device would: everything the caller changes before then is what it reads."""

    def __init__(self, device):
        super().__init__([device])
        self.gate = device.gate

    async def cycle(self, commands, **kwargs):
        await self.gate.wait()
        return await super().cycle(commands, **kwargs)

    async def write(self, command):
        await self.gate.wait()
        return await super().write(command)


STOP_CHECKED = bytes.fromhex("010000")  # MODE <- 0 (stop): what the guard judges
MUTATIONS = {
    # in-place: the bytearray grows past one CAN-FD frame (Codex)
    "the bytearray grows to 65 B": lambda frame, buffer: buffer.extend(b"\x50" * 62),
    # in-place: the same length, now a different command (MODE <- 10, position)
    "the bytearray now writes MODE 10": lambda frame, buffer: buffer.__setitem__(2, 10),
    # replaced: the attribute now holds another payload
    "command.data replaced": lambda frame, buffer: setattr(frame, "data", b"\x50" * 65),
    # the wire's reply bit, flipped: a frame judged as asking for nothing now asks
    "reply_required flipped": lambda frame, buffer: setattr(frame, "reply_required", True),
    # the board it goes to: the one whose input was counted, or another (moteus's DeviceAddress
    # is a frozen dataclass, so an address cannot change in place: only be replaced)
    "destination replaced": lambda frame, buffer: setattr(frame, "destination", 13),
}
IN_PLACE = ("the bytearray grows to 65 B", "the bytearray now writes MODE 10")


@pytest.mark.parametrize("payload_kind", ["bytes", "bytearray", "memoryview of a bytearray"])
@pytest.mark.parametrize("label", list(MUTATIONS))
@pytest.mark.parametrize("late", ["the transport builds the frame late",
                                  "the device serializes it late"])
@pytest.mark.parametrize("via", ["write", "cycle"])
def test_what_is_sent_is_what_was_checked_whatever_happens_to_the_original(via, late, label,
                                                                            payload_kind):
    api = guard_api()
    device = _GatedFdcanusb()
    inner = _LateTransport(device) if late.startswith("the transport") else moteus.Transport(
        [device])
    guarded = api.guard_transport(inner)
    if label in IN_PLACE and payload_kind == "bytes":
        pytest.skip("bytes cannot change in place")
    buffer = bytearray(STOP_CHECKED)
    frame = moteus.Command()
    frame.destination = 12
    frame.data = {"bytes": STOP_CHECKED, "bytearray": buffer}.get(payload_kind) or memoryview(
        buffer)
    frame.reply_required = False
    frame.parse = moteus.moteus.make_parser(12)

    async def scenario():
        send = asyncio.ensure_future(guarded.write(frame) if via == "write"
                                     else guarded.cycle([frame]))
        for _ in range(5):  # the guard judges and hands on; the inner transport waits
            await asyncio.sleep(0)
        assert not send.done()
        MUTATIONS[label](frame, buffer)
        device.gate.set()
        await send

    if label == "the bytearray grows to 65 B" and payload_kind != "bytearray":
        pytest.skip("a memoryview pins its bytearray's size: it cannot grow under a view")
    run(scenario())
    sent = device.sent()
    assert len(sent) == 1, sent
    arbitration_id, data = sent[0]
    assert data == STOP_CHECKED, (f"{label}: the wire got {data.hex()}, not the "
                                  f"{STOP_CHECKED.hex()} the guard checked")
    assert not arbitration_id & 0x8000, f"{label}: the wire asks for a reply the guard never judged"
    assert arbitration_id & 0x7F == 12, f"{label}: the wire goes to CAN {arbitration_id & 0x7F}"


def test_a_frozen_frame_still_answers_its_caller():
    """The private copy keeps everything a reply needs (its parser, filter and address): a query
    through the guard still parses its board's reply."""

    api = guard_api()
    board = no_reader_board()
    guarded = api.guard_transport(bus_of(can12=board))
    query = moteus.Controller(id=12).make_query()
    results = run(guarded.cycle([query]))
    assert len(results) == 1 and results[0].id == 12, results
