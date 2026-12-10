"""One frame budget for every moteus sender: a request is processed as written and answered whole.

WHY (H3 wave 6, item 58): CAN-FD carries 64 data bytes, but moteus 1.0.0 builds longer frames
without complaint and the fdcanusb firmware copies the hex it is handed into ``char data[64]`` with
no bound, then sends a zero-length frame past 64 bytes.  A reply is lossy well before 64 B: mjlib
(``micro_server.cc``) stops processing a frame once fewer than ``kResponseTailReserve`` = 5 + 2 + 16
= 23 of the reply's 64 B remain and drops every later subframe, reads and writes, without an error.
So every reply subframe must start within the first 41 B, and "the reply is at most 64 B" (what
``expected_reply_size`` measures) is the wrong rule in both directions: it admits the 57 B query
that lost VOLTAGE, TEMPERATURE and FAULT in 500 of 500 replies on the rig, and it refuses
moteus's own 61 B diagnostic ``Stream`` poll, which the firmware answers with at most 41 B.

WHY a replay of every reply branch (H3 wave 6 round 2, W6R2.1 and W6R2.4): wave 6 summed the sizes
of the reads and counted a poll as the bytes it asked for.  The firmware sizes a tunnel copy
*before* it writes the length byte, answers a zero-length poll and a diagnostic write with a
header, resends a held flow-control packet without looking at the room left (and asserts past
byte 64), answers a rejected register write with a WRITE_ERROR, and ends the frame at a READ_ERROR.
``check_frame_budget`` therefore replays the request the way ``micro_server.cc`` processes it,
against the board's worst state: every tunnel has output waiting, and every tunnel holds a 38 B
flow-control packet that the frame does not acknowledge.  Every branch is cited where it is
replayed.  A reported WRITE_ERROR that fits is admitted: the budget's job is fit and whole, and a
register-semantics check would be a guard of its own.

One guard, structural: a transport that judges every frame before any real transport sees it
(``guard_transport``, ``open_fdcanusb``), which a repository lint
(``tests/test_h3_w6_frame_budget.py``) makes the only way to open one under ``src/core/mdp`` or
``src/deployments``; plus the same check at the two seams that are handed a controller or a
transport they did not open (``MoteusHardware``, ``bam_runtime``'s ``live_observer``).
Decision record: ``docs/peps/0005-one-frame-budget-for-every-moteus-sender.md``.

WHY a ledger of tunnel input, freed only by a paced console answer (H3 wave 6 round 3, W6R3.1):
mjlib keeps at most 128 B of a tunnel's client input that its application has not read
(``micro_server.cc`` l.109), discards a whole diagnostic write that does not fit (l.407-416) and
answers it exactly as if it had landed (l.428-449): round 2 consumed the length and forgot it, so
``d stop`` was lost behind two 61 B writes with the normal reply.  The protocol never says what
the application read, and on tunnel 1 the application is mjlib's console, which reads nothing
while an answer is outstanding (``command_manager.cc`` l.45): the only proof of consumption is the
console's answer to a line.  So the guard counts every board's tunnel input per underlying
transport, refuses what would pass 128 B, refuses a console line the console would drop (100 B,
``command_manager.h`` l.34), and frees input only when ``paced_stream`` has read a whole answer,
through the line answered.  Nothing else frees it: not a poll that reads OK, not time, not a plain
``moteus.Stream`` (refused, fail-safe, once 128 B of its lines are unproven).  The guarantee rests
on three conditions that moteus's own ``Stream`` needs for correct answers: the console is in sync
when an exchange starts, a declared answer is whole, and there is one writer per console.

WHY a private frozen copy (H3 wave 6 round 3, W6R3.3): a bytearray or writable memoryview is
admitted and checked as a bytes copy, but the caller's object was forwarded, so a delayed device
let a checked 1 B payload grow to 65 B on its way to the serializer.  ``cycle`` and ``write`` now
copy the frame, snapshot its payload as bytes, then check, count and send that copy.

This module imports nothing from ``moteus`` at import time: moteus is an optional extra here, and
``open_fdcanusb`` resolves it on first use.
"""

from __future__ import annotations

import copy
import struct
import weakref
from collections.abc import Iterable
from dataclasses import dataclass, field
from typing import Any

# One CAN-FD frame's data bytes (the fdcanusb firmware's ``char data[64]``).
CAN_FD_MAX_DATA_BYTES = 64
# mjlib's ``kResponseTailReserve`` = ``kMaxVaruintSize`` (5) + ``kCrcSize`` (2) + 16.
REPLY_TAIL_RESERVE_BYTES = 5 + 2 + 16
# The last reply byte a subframe may start at and still be answered (64 - 23).
LATEST_REPLY_SUBFRAME_START = CAN_FD_MAX_DATA_BYTES - REPLY_TAIL_RESERVE_BYTES
_MAX_VARUINT_BYTES = 5  # mjlib ``kMaxVaruintSize``
_UINT32_MASK = 0xFFFFFFFF
# The most a tunnel copies into one reply subframe: 64 - 23 (micro_server.cc l.428-500).
_MAX_TUNNEL_COPY = LATEST_REPLY_SUBFRAME_START
# A held flow-control packet resent whole: type, channel, packet number, length byte, 38 B of data
# (a fresh flow poll copies at most 64 - 3 - 23 = 38 B, micro_server.cc l.538-575).
_FLOW_RESEND_BYTES = 4 + 38
_TUNNEL_CHANNELS = (1, 2, 3)  # fw/moteus.cc l.235-240, moteus_controller.cc l.485, 497
_NUM_MODES = 16  # fw/bldc_servo_structs.h kNumModes: a write of 16 or more to MODE is rejected
# What a tunnel keeps of its client's input until its application reads it (micro_server.cc l.109
# ``read_data_[128]``): a diagnostic write that does not fit is discarded whole.
TUNNEL_INPUT_BYTES = 128
# The console's line buffer on tunnel 1 (mjlib ``micro/command_manager.h`` l.34 ``max_line_length``,
# kept by fw/moteus.cc l.240-243): a line with no delimiter in this many bytes is dropped
# unanswered (``async_read.h`` l.79-89).
CONSOLE_LINE_BYTES = 100
_CONSOLE_CHANNEL = 1  # fw/moteus.cc l.240-243: tunnel 1 is the console; 2 and 3 are aux UARTs
_CONSOLE_DELIMITERS = frozenset(b"\r\n\0")  # async_read.h l.58: strchr("\r\n", c) takes the NUL
_BROADCAST_CAN_ID = 0x7F

# The multiplex subframe types (mjlib ``multiplex/format.h`` l.160-191).
_READ_BASE = 0x10
_REPLY_BASE = 0x20
_STREAM_CLIENT_DATA = 0x40
_STREAM_CLIENT_POLL = 0x42
_STREAM_CLIENT_POLL_FLOW = 0x44
_NOP = 0x50
_VALUE_BYTES = (1, 2, 4, 4)  # int8, int16, int32, f32
_INT32 = 2

# moteus_controller.cc's register server (fw 1.0.0: ``Write()`` l.601-885, ``Read()`` l.895-1266),
# as runs of (first, last, write, read) taken from both switches.
#   write: "success" | "not_writeable" (WRITE_ERROR 2) | "mode" (WRITE_ERROR 1 from 16 up)
#          | "uuid_mask" (the board discards the frame unless the value is its UUID word)
#   read:  "any" | "int32_only" (``if (type != 2) { break; }``: READ_ERROR 1 at another type)
#          | "error" (READ_ERROR 1)
# A register outside every run is unknown: a write is a WRITE_ERROR 1, a read a READ_ERROR 1.
_REGISTER_RUNS = (
    (0x000, 0x000, "mode", "any"),
    (0x001, 0x007, "not_writeable", "any"),
    (0x00A, 0x00F, "not_writeable", "any"),
    (0x010, 0x012, "success", "any"),
    (0x014, 0x016, "success", "any"),
    (0x018, 0x01E, "success", "any"),
    (0x020, 0x02D, "success", "any"),
    (0x030, 0x034, "not_writeable", "any"),
    (0x038, 0x03D, "not_writeable", "any"),
    (0x040, 0x048, "success", "any"),
    (0x050, 0x055, "not_writeable", "any"),
    (0x058, 0x058, "not_writeable", "any"),
    (0x05C, 0x05D, "success", "any"),
    (0x05E, 0x064, "not_writeable", "any"),
    (0x068, 0x06C, "not_writeable", "any"),
    (0x070, 0x070, "not_writeable", "any"),
    (0x071, 0x071, "success", "any"),
    (0x072, 0x075, "not_writeable", "any"),
    (0x076, 0x07F, "success", "any"),
    (0x100, 0x102, "not_writeable", "int32_only"),
    (0x110, 0x110, "not_writeable", "error"),
    (0x120, 0x122, "not_writeable", "int32_only"),
    (0x130, 0x133, "success", "error"),
    (0x140, 0x141, "not_writeable", "any"),
    (0x150, 0x153, "not_writeable", "int32_only"),
    (0x154, 0x157, "uuid_mask", "error"),
    (0x158, 0x158, "not_writeable", "any"),
)
_REGISTERS: dict[int, tuple[str, str]] = {
    number: (write, read)
    for first, last, write, read in _REGISTER_RUNS
    for number in range(first, last + 1)
}
_UUID_MASK_FIRST = 0x154


class FrameBudgetError(ValueError):
    """A frame that would not reach the board, or whose reply would not come back whole."""


class _Unreadable(Exception):
    """A request that mjlib would read otherwise than its sender wrote it."""


class _Refusal(Exception):
    """A request the board would not process as written, or would not answer whole."""


@dataclass
class _Subframe:
    kind: str  # "nop" | "write" | "read" | "diagnostic write" | "poll" | "flow poll"
    offset: int
    value_kind: int = 0  # 0 int8, 1 int16, 2 int32, 3 f32
    count: int = 0
    long_count: bool = False
    register: int = 0
    values: list[bytes] = field(default_factory=list)
    channel: int = 0
    ask: int = 0
    data: bytes = b""  # a diagnostic write's payload


class _Request:
    """The request as the board reads it (``multiplex/stream.h`` varuint and scalar readers).

    WHY every cut-short or over-wide read is an error and not a partial answer: the adapter pads
    a frame with NOP (``transport_device.py`` ``_round_up_dlc``), which completes a subframe cut
    short into another command, and mjlib reads a varuint past 5 bytes or 32 bits as ``UINT32_MAX``
    or wrapped (``stream.h`` l.87-113): either way the board does not do what was written.
    """

    def __init__(self, data: bytes) -> None:
        self.data = data
        self.offset = 0

    def remaining(self) -> int:
        return len(self.data) - self.offset

    def varuint(self) -> int:
        start = self.offset
        value = shift = 0
        for index in range(_MAX_VARUINT_BYTES):
            if self.offset >= len(self.data):
                raise _Unreadable(f"a varuint at request byte {start} is cut short")
            byte = self.data[self.offset]
            self.offset += 1
            value |= (byte & 0x7F) << shift
            shift += 7
            if not byte & 0x80:
                if index == _MAX_VARUINT_BYTES - 1 and byte & 0xF0:
                    break
                return value
        raise _Unreadable(f"a varuint at request byte {start} does not fit mjlib's 32 bits")

    def take(self, size: int, what: str, start: int) -> bytes:
        if size > self.remaining():
            raise _Unreadable(f"the {what} at request byte {start} is cut short")
        chunk = self.data[self.offset:self.offset + size]
        self.offset += size
        return chunk


def _varuint_length(value: int) -> int:
    return max(1, (value.bit_length() + 6) // 7)


def _parse_request(data: bytes) -> list[_Subframe]:
    """Every subframe of ``data`` as ``ProcessSubframes`` (micro_server.cc l.281-384) reads it."""

    request = _Request(data)
    subframes: list[_Subframe] = []
    while request.remaining():
        start = request.offset
        code = request.varuint()
        if code == _NOP:  # l.342-344
            subframes.append(_Subframe("nop", start))
        elif code < _REPLY_BASE:  # writes l.610-667, reads l.698-789
            long_count = not code & 0x3
            count = request.varuint() if long_count else code & 0x3
            register = request.varuint()
            value_kind = (code >> 2) & 0x3
            if code >= _READ_BASE:
                subframes.append(_Subframe("read", start, value_kind, count, long_count,
                                           register))
            else:
                width = _VALUE_BYTES[value_kind]
                if count * width > request.remaining():
                    raise _Unreadable(f"the write at request byte {start} is cut short")
                values = [request.take(width, "write", start) for _ in range(count)]
                subframes.append(_Subframe("write", start, value_kind, count, long_count,
                                           register, values))
        elif code == _STREAM_CLIENT_DATA:  # l.387-453
            channel = request.varuint()
            written = request.take(request.varuint(), "diagnostic write", start)
            subframes.append(_Subframe("diagnostic write", start, channel=channel, data=written))
        elif code == _STREAM_CLIENT_POLL:  # l.455-501
            channel = request.varuint()
            subframes.append(_Subframe("poll", start, channel=channel, ask=request.varuint()))
        elif code == _STREAM_CLIENT_POLL_FLOW:  # l.503-580
            channel = request.varuint()
            request.take(1, "flow poll", start)
            subframes.append(_Subframe("flow poll", start, channel=channel,
                                       ask=request.varuint()))
        else:  # l.379-382: the frame ends
            raise _Unreadable(f"subframe type 0x{code:02x} at request byte {start} is not one "
                              "moteus processes")
        if subframes[-1].kind in ("diagnostic write", "poll", "flow poll") and (
                subframes[-1].channel not in _TUNNEL_CHANNELS):
            # l.400-403, l.467-470, l.516-519 (FindTunnel): malformed, and the frame ends
            raise _Unreadable(f"the {subframes[-1].kind} at request byte {start} names tunnel "
                              f"channel {subframes[-1].channel}, which moteus does not have")
    return subframes


def _reply_bytes_of_read(subframe: _Subframe) -> int:
    header = 1 + (_varuint_length(subframe.count) if subframe.long_count else 0)
    header += _varuint_length(subframe.register)
    return header + subframe.count * _VALUE_BYTES[subframe.value_kind]


def _mode_is_rejected(value_kind: int, raw: bytes) -> bool:
    """``Write()`` of MODE: ``static_cast<int8_t>`` of the value, rejected from 16 up
    (moteus_controller.cc l.816-884).  WHY an int32 of NaN or out of range is 0: that is what the
    cast gives on the board, and 0 is no rejected mode."""

    if value_kind == 3:
        number = struct.unpack("<f", raw)[0]
        value = int(number) if number == number and abs(number) < 2**31 else 0
    else:
        value = int.from_bytes(raw, "little", signed=True)
    return (value + 128) % 256 - 128 >= _NUM_MODES


def _replay(subframes: list[_Subframe], *, reply_asked: bool) -> None:
    """Process ``subframes`` as ``micro_server.cc`` does, against the board's worst state; raise
    ``_Refusal`` at the first thing lost.  ``reply_at`` is the reply byte the next subframe's
    answer starts at (``BufferWriteStream::position``)."""

    reply_at = 0
    uuid_words: dict[int, bytes] = {}
    for subframe in subframes:
        if subframe.kind == "nop":
            continue
        name = subframe.kind
        if reply_asked and reply_at > LATEST_REPLY_SUBFRAME_START:  # l.293-297
            raise _Refusal(
                f"would lose its {name}: it would start at reply byte {reply_at}, but moteus "
                f"answers a subframe only if it starts within the first "
                f"{LATEST_REPLY_SUBFRAME_START} B of the reply (a {REPLY_TAIL_RESERVE_BYTES} B "
                f"reserve of {CAN_FD_MAX_DATA_BYTES} B) and drops the rest without an error")
        if subframe.kind == "write":
            reply_at = _replay_write(subframe, reply_at, reply_asked, uuid_words)
        elif subframe.kind == "read":
            reply_at = _replay_read(subframe, reply_at, reply_asked)
        elif not reply_asked:  # a tunnel subframe with no reply: handled, nothing written
            continue
        elif subframe.kind == "flow poll":
            # l.528-537: a held packet is resent whole, with no look at the room left; past reply
            # byte 64 the board asserts (``base/buffer_stream.h`` l.31): a fault a client's
            # frame can trigger.  WHY always assumed held: whether one is held is the board's.
            if reply_at + _FLOW_RESEND_BYTES > CAN_FD_MAX_DATA_BYTES:
                raise _Refusal(
                    f"would make the board assert: a flow poll at reply byte {reply_at} resends "
                    f"a held {_FLOW_RESEND_BYTES - 4} B packet to byte "
                    f"{reply_at + _FLOW_RESEND_BYTES}, past the {CAN_FD_MAX_DATA_BYTES} B of one "
                    "CAN-FD frame")
            reply_at += _FLOW_RESEND_BYTES
        else:
            # l.427-449, l.474-498: type and channel, then the copy sized from the room left
            # AFTER those 2 B (the length byte is not counted), then the length byte, then the
            # data.  A poll copies at most what it asked; a diagnostic write asks for all.
            room = CAN_FD_MAX_DATA_BYTES - (reply_at + 2) - REPLY_TAIL_RESERVE_BYTES
            wanted = subframe.ask if subframe.kind == "poll" else _MAX_TUNNEL_COPY
            reply_at += 3 + max(0, min(_MAX_TUNNEL_COPY, wanted, room))


def _replay_write(subframe: _Subframe, reply_at: int, reply_asked: bool,
                  uuid_words: dict[int, bytes]) -> int:
    for index, raw in enumerate(subframe.values):
        register = (subframe.register + index) & _UINT32_MASK
        action = _REGISTERS.get(register, ("unknown", "error"))[0]
        if action == "mode" and _mode_is_rejected(subframe.value_kind, raw):
            action = "unknown"
        if action == "uuid_mask":
            # moteus_controller.cc l.796-813, micro_server.cc l.654-657: a mask that is not the
            # board's UUID word discards the whole frame, with no reply.  The board a frame
            # addresses is the one its first mask write names; WHY any other type is refused:
            # moteus writes the mask as int32, and a mask in another type only matches by luck.
            word = (register - _UUID_MASK_FIRST) * 4
            if subframe.value_kind != _INT32 or uuid_words.setdefault(word, raw) != raw:
                raise _Refusal(
                    "would be discarded: a UUID mask write does not match the frame's own, so "
                    "the board applies and answers nothing")
        elif action in ("not_writeable", "unknown") and reply_asked:
            # l.596-602, l.636-653: WRITE_ERROR (type, register, code) while the reserve is
            # not reached; with no room left it is not reported at all.
            if CAN_FD_MAX_DATA_BYTES - reply_at < REPLY_TAIL_RESERVE_BYTES:
                raise _Refusal(
                    f"would lose a WRITE_ERROR: the write of register 0x{register:03x} is "
                    f"rejected and there is no room left to report it ({reply_at} of "
                    f"{CAN_FD_MAX_DATA_BYTES} B used, a {REPLY_TAIL_RESERVE_BYTES} B reserve)")
            reply_at += 1 + _varuint_length(register) + 1
    return reply_at


def _replay_read(subframe: _Subframe, reply_at: int, reply_asked: bool) -> int:
    if not reply_asked:
        # l.703: a read returns before its count and register when no reply is asked for, so
        # they are parsed as subframes (``11001f0113`` made a board write 19 to POSITION).
        raise _Refusal(
            f"would be misread: its read at request byte {subframe.offset} asks for no reply, "
            "and mjlib then parses the read's count and register as subframes")
    size = _reply_bytes_of_read(subframe)
    if reply_at + size > CAN_FD_MAX_DATA_BYTES:  # l.746-751: READ_ERROR 2 instead
        raise _Refusal(
            f"would answer READ_ERROR instead of its read of 0x{subframe.register:03x}: it "
            f"would end at reply byte {reply_at + size}, past the {CAN_FD_MAX_DATA_BYTES} B of "
            "one CAN-FD frame")
    for index in range(subframe.count):
        register = (subframe.register + index) & _UINT32_MASK
        readable = _REGISTERS.get(register, ("unknown", "error"))[1]
        if readable == "any" or (readable == "int32_only" and subframe.value_kind == _INT32):
            continue
        # l.767-783; moteus_controller.cc ``Read()`` l.1228-1239, l.1264-1265: the read becomes
        # one READ_ERROR 1 and the frame ends, so every later subframe is lost as well.
        raise _Refusal(
            f"would answer READ_ERROR 1 for register 0x{register:03x} (unknown, or an int32-only "
            "register read at another type) and end the frame, losing every subframe after it")
    return reply_at + size


def _plain_bytes(data: Any) -> bytes | None:
    """``data`` as bytes when it is plain bytes (``bytes``, ``bytearray`` or a one-dimensional
    ``memoryview`` of format ``B``), else None.

    WHY exact types and no ``bytes(data)`` of anything else: ``bytes([0x50] * 65)`` is judged
    while a serializer that formats the list element by element writes another frame (H3 wave 6
    round 2, W6R2.3: 65 octets as a list went through a guarded transport into the fdcanusb
    serializer).  What is judged must be what is serialized.
    """

    if type(data) in (bytes, bytearray):
        return bytes(data)
    if (type(data) is memoryview and data.format == "B" and data.ndim == 1
            and data.c_contiguous):
        return bytes(data)


def _reply_asked(command: Any) -> bool:
    """Whether the frame asks the board for a reply, as the wire says it.

    WHY the arbitration id and not ``reply_required`` alone: the board answers whenever bit 7 of
    the source byte (bit 15 of the arbitration id) is set (micro_server.cc l.237-239).  moteus
    sets it from ``reply_required`` or a ``source`` with bit 7, and takes a raw command's id as
    given (``transport.py`` ``_command_to_frame``).
    """

    arbitration_id = getattr(command, "arbitration_id", None)
    if getattr(command, "raw", False) or not hasattr(command, "reply_required"):
        return isinstance(arbitration_id, int) and bool(arbitration_id & 0x8000)
    source = getattr(command, "source", 0)
    return bool(command.reply_required) or (isinstance(source, int) and bool(source & 0x80))


_ABSENT = object()


def check_frame_budget(command: Any) -> None:
    """Raise ``FrameBudgetError`` unless ``command`` reaches the board whole and a moteus board
    processes it as written and, when it asks for a reply, answers every part of it.

    Rules: the data is plain bytes of at most 64 B; every subframe can be read the way mjlib
    reads it; and, replayed against the board's worst state, nothing is lost: no reply subframe
    starts past reply byte 41, no register read ends past byte 64 or meets a register the board
    cannot read, no rejected write goes unreported, no flow resend runs past byte 64, a UUID mask
    does not make the board discard the frame, and a read is never in a frame that asks for no
    reply.  A frame that asks for no reply is judged on its request alone (the board writes
    nothing, so nothing is dropped).  An object with no ``data`` is no moteus frame and is not
    judged.

    WHY the pass-through: every frame a moteus transport can put on a wire carries ``data``; the
    tuples, ids and namespaces that tests hand to a fake never reach one, and the packages'
    existing fakes must keep working.
    """

    _judge(command)


def _judge(command: Any) -> tuple[bytes, list[_Subframe]] | None:
    """``check_frame_budget``'s judgement, with what it read: the payload and its subframes, or
    None for an object with no ``data`` (not a moteus frame)."""

    data = getattr(command, "data", _ABSENT)
    if data is _ABSENT:
        return None
    payload = _plain_bytes(data)
    if payload is None:
        raise FrameBudgetError(
            f"frame data is a {type(data).__name__}, not plain bytes (bytes, bytearray or a "
            "memoryview of format B), so what is judged would not be what a transport "
            "serializes")
    if len(payload) > CAN_FD_MAX_DATA_BYTES:
        raise FrameBudgetError(
            f"frame data is {len(payload)} B, over the {CAN_FD_MAX_DATA_BYTES} B of one CAN-FD "
            f"frame: {payload.hex()}")
    reply_asked = _reply_asked(command)
    try:
        subframes = _parse_request(payload)
    except _Unreadable as unreadable:
        what = ("the reply to this" if reply_asked else "this")
        how = ("cannot be accounted for" if reply_asked else "cannot be read as written")
        raise FrameBudgetError(
            f"{what} {len(payload)} B frame {how} ({unreadable}): {payload.hex()}") from unreadable
    planned = sum(_reply_bytes_of_read(sub) for sub in subframes if sub.kind == "read")
    try:
        _replay(subframes, reply_asked=reply_asked)
    except _Refusal as refusal:
        raise FrameBudgetError(
            f"the reply to this {len(payload)} B frame plans {planned} B and {refusal}: "
            f"{payload.hex()}") from refusal
    return payload, subframes


# =========================================================================== tunnel input ledger


class _InputRefusal(Exception):
    """A diagnostic write the board would lose, or a console line it would drop."""


@dataclass
class _Line:
    serial: int
    size: int  # with its delimiter
    owed: bool  # the console answers it, and nothing has read that answer yet


class _TunnelInput:
    """One board's tunnel: the client input sent to it and not proven read.

    On tunnel 1 the input is kept as the console's lines (CR, LF and NUL end one), because an
    answer proves its own line and every byte before it were read, and no more.  On an aux tunnel
    the bytes are only counted: nothing the client sees there proves a read.
    """

    def __init__(self, channel: int) -> None:
        self.channel = channel
        self.lines: list[_Line] = []  # completed lines still unproven, oldest first
        self.open_size = 0  # bytes of the line being written, with no delimiter yet
        self.open_is_command = False  # its first word is not empty
        self.serial = 0  # the last line's number: grows for the life of the ledger

    def copy(self) -> _TunnelInput:
        twin = _TunnelInput(self.channel)
        twin.lines = [_Line(line.serial, line.size, line.owed) for line in self.lines]
        twin.open_size, twin.open_is_command, twin.serial = (
            self.open_size, self.open_is_command, self.serial)
        return twin

    def unproven(self) -> int:
        return sum(line.size for line in self.lines) + self.open_size

    def take(self, data: bytes) -> None:
        """Count ``data`` as sent; raise ``_InputRefusal`` if the board would lose it."""

        if self.channel == _CONSOLE_CHANNEL:
            for byte in data:
                if byte in _CONSOLE_DELIMITERS:
                    # command_manager.cc l.106: a line whose first word is empty gets no answer
                    self.serial += 1
                    self.lines.append(_Line(self.serial, self.open_size + 1,
                                            self.open_size > 0 and self.open_is_command))
                    self.open_size = 0
                    continue
                if not self.open_size:
                    self.open_is_command = byte != 0x20
                self.open_size += 1
                if self.open_size >= CONSOLE_LINE_BYTES:
                    raise _InputRefusal(
                        f"would make a console line of {CONSOLE_LINE_BYTES} B with no delimiter: "
                        f"moteus's console reads a line into a {CONSOLE_LINE_BYTES} B buffer and "
                        "drops one that fills it unanswered (async_read.h l.79-89), taking every "
                        "later write of the line with it; a line, with its CR, LF or NUL, must "
                        f"fit in {CONSOLE_LINE_BYTES} B")
        else:
            self.open_size += len(data)
        if self.unproven() > TUNNEL_INPUT_BYTES:
            raise _InputRefusal(
                f"would leave {self.unproven()} B of tunnel {self.channel}'s input unread, past "
                f"the {TUNNEL_INPUT_BYTES} B it keeps: the board discards a write that does not "
                "fit and answers it as if it had landed (micro_server.cc l.407-449), and only "
                "driver_moteus.paced_stream, on a whole console answer, frees tunnel 1's input")

    def unanswered(self) -> int:
        return sum(1 for line in self.lines if line.owed)

    def release_owed(self) -> None:
        """Nothing is owed any more (a flush dropped the answers); nothing is proven read."""

        for line in self.lines:
            line.owed = False

    def free_through(self, serial: int) -> None:
        self.lines = [line for line in self.lines if line.serial > serial]

    def free_oldest_owed(self) -> None:
        for line in self.lines:
            if line.owed:
                self.free_through(line.serial)
                return


def _address_of(command: Any) -> tuple[int, int]:
    """The (CAN prefix, CAN id) a frame goes out on, as ``transport.py`` ``_command_to_frame``
    builds its arbitration id; 0x7f is every board."""

    if getattr(command, "raw", False):
        arbitration_id = getattr(command, "arbitration_id", None)
        if isinstance(arbitration_id, int):
            return (arbitration_id >> 16) & 0x1FFF, arbitration_id & 0x7F
        return 0, _BROADCAST_CAN_ID
    destination = getattr(command, "destination", None)
    can_id = destination if isinstance(destination, int) else getattr(destination, "can_id", None)
    prefix = getattr(command, "can_prefix", 0)
    return (prefix if isinstance(prefix, int) else 0,
            can_id if isinstance(can_id, int) else _BROADCAST_CAN_ID)


def _board_of(command: Any, subframes: list[_Subframe]) -> tuple | None:
    """The board a frame's tunnel writes reach: ``("id", prefix, can_id)``, or, when the frame
    writes a UUID mask, ``("uuid", prefix, ((word, bytes), ...))``; None when it is addressed to
    every board with no mask (each one would take the write).

    WHY the board and not the frame: the 128 B belong to one board's tunnel, whatever frames
    reach it.  Blind spot: one board under two keys (its CAN id and its UUID) is counted twice.
    """

    mask: dict[int, bytes] = {}
    for subframe in subframes:
        if subframe.kind != "write" or subframe.value_kind != _INT32:
            continue
        for index, raw in enumerate(subframe.values):
            register = (subframe.register + index) & _UINT32_MASK
            if _UUID_MASK_FIRST <= register < _UUID_MASK_FIRST + 4:
                mask.setdefault(register - _UUID_MASK_FIRST, raw)
    prefix, can_id = _address_of(command)
    if mask:
        return ("uuid", prefix, tuple(sorted(mask.items())))
    if can_id == _BROADCAST_CAN_ID:
        return None
    return ("id", prefix, can_id)


def _board_label(board: tuple) -> str:
    if board[0] == "uuid":
        return "UUID " + b"".join(raw for _word, raw in board[2]).hex()
    return f"CAN {board[2]}" + (f" (prefix {board[1]})" if board[1] else "")


class _Ledger:
    """Every board's tunnel input for one underlying transport (WHY shared: see ``_ledger_for``)."""

    def __init__(self) -> None:
        self._tunnels: dict[tuple[tuple, int], _TunnelInput] = {}

    def tunnel(self, board: tuple, channel: int) -> _TunnelInput | None:
        return self._tunnels.get((board, channel))

    def charge(self, judged: list[tuple[Any, bytes, list[_Subframe]]]) -> None:
        """Count every diagnostic write of ``judged`` frames, or, if any would be lost, count none
        and raise ``FrameBudgetError``.  WHY all or nothing: a batch is one bus round."""

        trial: dict[tuple[tuple, int], _TunnelInput] = {}
        for command, payload, subframes in judged:
            writes = [subframe for subframe in subframes if subframe.kind == "diagnostic write"]
            if not writes:
                continue
            board = _board_of(command, subframes)
            for write in writes:
                if board is None:
                    # WHY: every board on the bus would take the write, and no one board's input
                    # can be counted for it
                    raise FrameBudgetError(
                        f"the diagnostic write at request byte {write.offset} of this "
                        f"{len(payload)} B frame is addressed to every board (CAN id "
                        f"{_BROADCAST_CAN_ID} and no UUID mask): each one would take it, so "
                        f"no board's {TUNNEL_INPUT_BYTES} B of tunnel input can be counted for "
                        f"it: {payload.hex()}")
                slot = (board, write.channel)
                state = trial.get(slot)
                if state is None:
                    live = self._tunnels.get(slot)
                    state = trial[slot] = live.copy() if live else _TunnelInput(write.channel)
                try:
                    state.take(write.data)
                except _InputRefusal as refusal:
                    raise FrameBudgetError(
                        f"the diagnostic write of {len(write.data)} B at request byte "
                        f"{write.offset} of this {len(payload)} B frame, to "
                        f"{_board_label(board)}'s tunnel {write.channel}, {refusal}: "
                        f"{payload.hex()}") from refusal
        self._tunnels.update(trial)


# One ledger per underlying transport, by identity, so that every guard of it counts together.
_LEDGERS: dict[int, tuple[weakref.ref, _Ledger]] = {}


def _ledger_for(transport: Any) -> _Ledger:
    """The ledger of ``transport``, made on first use.

    WHY shared by every guard of one transport (H3 wave 6 round 3): ``MoteusHardware`` guards an
    injected controller's transport anew for every send, and the board's input does not reset when
    the wrapper does.  A transport that cannot be weakly referenced gets a ledger of its own per
    guard (the lifetime of the guard), never a table entry that could outlive it.
    """

    entry = _LEDGERS.get(id(transport))
    if entry is not None and entry[0]() is transport:
        return entry[1]
    ledger = _Ledger()
    try:
        key = id(transport)
        reference = weakref.ref(transport, lambda _gone: _LEDGERS.pop(key, None))
    except TypeError:
        return ledger
    _LEDGERS[id(transport)] = (reference, ledger)
    return ledger


def _guard_beneath(transport: Any) -> _GuardedTransport | None:
    """The guard ``transport`` is, or wraps (``_LockedTransport._transport``, the resolved default
    transport's ``_resolved``): the one a frame sent through ``transport`` meets on its way."""

    for _ in range(8):
        if transport is None:
            return None
        if isinstance(transport, _GuardedTransport):
            return transport
        try:
            members = vars(transport)
        except TypeError:
            return None
        transport = members.get("_transport") or members.get("_resolved")
    return None


def _ledger_of(transport: Any) -> _Ledger | None:
    """The ledger counting what is sent through ``transport``, or None if no guard is on it."""

    guard = _guard_beneath(transport)
    return None if guard is None else guard._ledger


# =========================================================================== the guard


def _frozen(command: Any) -> Any:
    """A private copy of ``command`` whose payload is the immutable bytes that will be judged.

    WHY (H3 wave 6 round 3, W6R3.3): a bytearray or writable memoryview is judged as a bytes copy,
    and the caller's object stays writable until a delayed transport reads it; the copy is what is
    checked, counted and sent.  A destination that is not an int is copied too.  An object with no
    ``data`` is no moteus frame and goes through as it is.
    """

    data = getattr(command, "data", _ABSENT)
    if data is _ABSENT:
        return command
    frozen = copy.copy(command)
    payload = _plain_bytes(data)
    try:
        if payload is not None:
            frozen.data = payload
        destination = getattr(frozen, "destination", None)
        if destination is not None and not isinstance(destination, int):
            frozen.destination = copy.copy(destination)
    except AttributeError:  # an immutable frame: nothing about it can change under us
        if payload is not None and type(data) is not bytes:
            raise FrameBudgetError(
                f"a {type(command).__name__} frame cannot be copied, and its {type(data).__name__} "
                "payload can still change after it is judged") from None
    return frozen


class _GuardedTransport:
    """A moteus transport that judges every frame it is asked to send before the real one sees it.

    ``cycle`` refuses its whole batch if one frame breaks the budget: a batch is one bus round
    (every joint of a tick), and half a tick is worse than none.  Everything that is not sending
    (``read``, ``discover``, ``flush_read_queue``, ``close``, ...) is the wrapped transport's.

    It also counts every board's tunnel input in the transport's ledger (H3 wave 6 round 3), and
    sends a private frozen copy of each frame it judged.
    """

    def __init__(self, transport: Any) -> None:
        self._transport = transport
        beneath = _guard_beneath(transport)
        # WHY: SafeServo's ``_LockedTransport`` wraps a guard, and ``MoteusHardware`` guards that
        # wrapper once more.  Both guards share the inner one's ledger and only the inner counts:
        # counted twice, a line would be two entries and the paced stream could free only one.
        self._ledger = _ledger_for(transport) if beneath is None else beneath._ledger
        self._counts = beneath is None

    def _judged(self, frames: list[Any]) -> list[Any]:
        frozen = [_frozen(frame) for frame in frames]
        judged = []
        for frame in frozen:
            found = _judge(frame)
            if found is not None:
                judged.append((frame, *found))
        if self._counts:
            self._ledger.charge(judged)
        return frozen

    async def cycle(self, commands: Iterable[Any], *args: Any, **kwargs: Any) -> Any:
        return await self._transport.cycle(self._judged(list(commands)), *args, **kwargs)

    async def write(self, command: Any, *args: Any, **kwargs: Any) -> Any:
        (frozen,) = self._judged([command])
        return await self._transport.write(frozen, *args, **kwargs)

    def __getattr__(self, name: str) -> Any:
        if name.startswith("__"):  # not a transport method: keep copy / pickle / hasattr honest
            raise AttributeError(name)
        return getattr(self._transport, name)


def guard_transport(transport: Any) -> Any:
    """``transport`` behind the frame budget (idempotent: a guarded transport is not wrapped twice).

    WHY a wrapper and not a call each sender remembers: the next sender is written by someone who
    has not read this; a transport that cannot be obtained unguarded does not depend on them.
    """

    if isinstance(transport, _GuardedTransport):
        return transport
    return _GuardedTransport(transport)


# =========================================================================== the paced stream


_PACED_CLASSES: dict[type, type] = {}


def paced_stream(controller: Any, *, stream_class: type | None = None, **kwargs: Any) -> Any:
    """A diagnostic ``Stream`` of ``controller`` (``moteus.Stream`` unless ``stream_class`` is
    given; ``kwargs`` go to it) that frees its board's console input when it has read an answer.

    WHY (H3 wave 6 round 3, W6R3.1): the guard counts tunnel 1's input and frees none of it on its
    own; mjlib's console reads a line only when it is not answering, so the answer to a line is the
    one proof that the line (and every byte before it) was read.  This stream says so to the guard,
    and only here:

    * ``command`` refuses, sending nothing, while lines written before it are unanswered; once it
      has read its whole answer (an OK or ERR line, or the one line ``allow_any_response`` asks
      for) it frees every byte through its own line;
    * ``read_until_OK`` frees through the oldest unanswered line;
    * ``flush_read`` stops owing the answers it dropped, and frees nothing; ``readline`` frees
      nothing; and tunnels 2 and 3 are never freed, whatever comes back on them.

    A controller whose transport is not behind a guard (a test double) is paced by nothing: every
    call goes straight to ``stream_class``.  The class is built on first use, so this module
    imports without moteus.
    """

    if stream_class is None:
        from .hardware import _load_moteus

        stream_class = _load_moteus().Stream
    paced = _PACED_CLASSES.get(stream_class)
    if paced is None:
        paced = _PACED_CLASSES[stream_class] = _make_paced_class(stream_class)
    return paced(controller, **kwargs)


def _make_paced_class(base: type) -> type:
    def is_err(line: bytes | None) -> bool:
        return line is not None and line.startswith(b"ERR")

    class PacedStream(base):  # type: ignore[misc, valid-type]
        def __init__(self, controller: Any, *args: Any, **kwargs: Any) -> None:
            super().__init__(controller, *args, **kwargs)
            self._h3_last_line: bytes | None = None
            self._h3_in_command = False

        def _h3_tunnel(self) -> _TunnelInput | None:
            """This stream's board's tunnel 1 in the guard's ledger, or None (not guarded, not the
            console, nothing sent yet)."""

            if getattr(self, "channel", _CONSOLE_CHANNEL) != _CONSOLE_CHANNEL:
                return None
            ledger = _ledger_of(getattr(self.controller, "transport", None))
            make = getattr(self.controller, "make_diagnostic_write", None)
            if ledger is None or make is None:
                return None
            try:
                # WHY the board is read off a frame of its own controller: the guard keys what it
                # counts by the frame's address, and this is the very frame the stream sends
                frame = make(b"", channel=_CONSOLE_CHANNEL)
                payload = _plain_bytes(frame.data)
                board = None if payload is None else _board_of(frame, _parse_request(payload))
            except (AttributeError, TypeError, ValueError, _Unreadable):
                return None
            return None if board is None else ledger.tunnel(board, _CONSOLE_CHANNEL)

        def _h3_free_own_line(self, serial_before: int) -> None:
            tunnel = self._h3_tunnel()
            if tunnel is not None and tunnel.serial > serial_before:
                tunnel.free_through(tunnel.serial)

        def _h3_answer_read(self) -> None:
            if self._h3_in_command:  # ``command`` frees through its own line, not the oldest's
                return
            tunnel = self._h3_tunnel()
            if tunnel is not None:
                tunnel.free_oldest_owed()

        async def readline(self) -> bytes:
            line = await super().readline()
            self._h3_last_line = line
            return line

        async def read_until_OK(self) -> bytes:
            self._h3_last_line = None
            try:
                result = await super().read_until_OK()
            except Exception:
                if is_err(self._h3_last_line):  # an ERR line is a whole answer too
                    self._h3_answer_read()
                raise
            self._h3_answer_read()
            return result

        async def flush_read(self, *args: Any, **kwargs: Any) -> Any:
            result = await super().flush_read(*args, **kwargs)
            tunnel = self._h3_tunnel()
            if tunnel is not None:
                tunnel.release_owed()  # moteus's resync: what it dropped is no longer awaited
            return result

        async def command(self, data: bytes, allow_any_response: bool = False) -> Any:
            tunnel = self._h3_tunnel()
            if tunnel is not None and tunnel.unanswered():
                raise FrameBudgetError(
                    f"a paced command while {tunnel.unanswered()} line(s) written before it are "
                    "unanswered: the answer it would read is theirs, and it would free its own "
                    "line on it; read their answers (read_until_OK) or drop them with flush_read "
                    "first")
            serial_before = 0 if tunnel is None else tunnel.serial
            self._h3_in_command = True
            self._h3_last_line = None
            try:
                if allow_any_response:
                    result = await super().command(data, allow_any_response=True)
                else:
                    result = await super().command(data)
            except Exception:
                if is_err(self._h3_last_line):
                    self._h3_free_own_line(serial_before)
                raise
            finally:
                self._h3_in_command = False
            self._h3_free_own_line(serial_before)
            return result

    PacedStream.__name__ = f"Paced{base.__name__}"
    PacedStream.__qualname__ = PacedStream.__name__
    return PacedStream


def open_fdcanusb(path: str | None = None, **kwargs: Any) -> Any:
    """``moteus.Fdcanusb(path=path, **kwargs)`` behind the frame budget.

    Moteus is resolved here, at call time, so a package without it imports this module freely.
    """

    from .hardware import _load_moteus

    return guard_transport(_load_moteus().Fdcanusb(path=path, **kwargs))
