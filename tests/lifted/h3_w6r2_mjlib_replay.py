"""H3 wave 6 round 2: an independent replay of how a moteus board processes one multiplex frame.

This is the acceptance's oracle for the frame budget, so it never imports ``driver_moteus``. It is
a port of the firmware's own code, not of the guard's arithmetic:

- mjlib's ``MicroServer`` frame processing (``mjlib/multiplex/micro_server.cc``, mjlib 0dacef30 as
  fetched with moteus ``fw_source`` 6f063a90a9, the fw 1.0.0 tree): ``ProcessFrame`` l.209-256,
  ``ProcessSubframes`` l.281-384, the diagnostic tunnel handlers l.387-580, register writes
  l.596-667, register reads l.669-789; the byte streams it reads and writes with
  (``mjlib/multiplex/stream.h`` ``ReadVaruint``/``ReadScalar``/``WriteVaruint``,
  ``mjlib/base/buffer_stream.h`` ``BufferWriteStream``); the subframe codes (``format.h``
  l.152-198).
- The register server moteus puts behind it (``fw/moteus_controller.cc``: the ``Register`` enum
  l.224-368, ``Write()`` l.601-885, ``Read()`` l.895-1266; ``kNumModes`` l.143 of
  ``fw/bldc_servo_structs.h``), its 64-byte CAN-FD datagram server (``fw/fdcan_micro_server.h``:
  ``properties().max_size`` = 64 l.81, a write completes synchronously l.76, a short reply is
  padded with 0x50) and its three tunnels (``fw/moteus.cc`` l.235-240 and
  ``moteus_controller.cc`` l.485, 497: channel 1 is the console, 2 and 3 the aux ports).

Cross-validated against that C++ compiled unmodified (``micro_server.cc`` with a register server
built from the same table): every frame of a seeded corpus, in every board state used here, gives
the same reply bytes, the same register calls in the same order, the same stats and the same
assertion (H3.md "Wave 6 round 2 results").

What a frame costs a board depends on the board's state, so ``replay_frame`` takes one and
``answered_whole`` asks the question the frame budget asks, across the states that bound it:
a quiet board, a board whose tunnels always have output waiting, and one that also holds an
unacknowledged flow-control packet of the largest size the firmware ever sends.
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass, field

# --- constants, each from the firmware source --------------------------------------------------
MAX_SIZE = 64  # fdcan_micro_server.h l.81 properties().max_size; ProcessFrame l.229-235 caps to it
BUFFER_SIZE = 256  # micro_server.h Options::buffer_size (moteus.cc keeps the default)
RESPONSE_TAIL_RESERVE = 5 + 2 + 16  # micro_server.cc l.125-126: kMaxVaruintSize + kCrcSize + 16
CHANNELS = (1, 2, 3)  # MakeTunnel(1) moteus.cc l.240; (2), (3) moteus_controller.cc l.485, 497
NUM_MODES = 16  # bldc_servo_structs.h l.143 kNumModes (kBrake = 15 is the last mode)
UINT32_MAX = 0xFFFFFFFF

# format.h l.160-191
WRITE_BASE = 0x00
READ_BASE = 0x10
REPLY_BASE = 0x20
WRITE_ERROR = 0x30
READ_ERROR = 0x31
CLIENT_TO_SERVER = 0x40
SERVER_TO_CLIENT = 0x41
CLIENT_POLL_SERVER = 0x42
SERVER_TO_CLIENT_FLOW = 0x43
CLIENT_POLL_SERVER_FLOW = 0x44
NOP = 0x50

# Write actions (micro_server.h Server::WriteAction) and the error codes the server emits.
SUCCESS, UNKNOWN_REGISTER, NOT_WRITEABLE, DISCARD_REMAINING = 0, 1, 2, 3

# moteus_controller.cc's register server (Write() l.601-885, Read() l.895-1266), as runs of
# (first, last, write, read), extracted mechanically from both switches:
#   write: "success" | "not_writeable" | "mode" (kUnknownRegister when int8(value) >= kNumModes)
#          | "uuid_mask" (kDiscardRemaining unless the value is this board's UUID word)
#   read:  "any" | "int32_only" (``if (type != 2) { break; }``: error 1 otherwise) | "error"
# Any register outside these runs is unknown: a write answers kUnknownRegister, a read error 1.
REGISTER_RUNS = (
    (0x000, 0x000, "mode", "any"),  # kMode
    (0x001, 0x007, "not_writeable", "any"),  # kPosition..kPower
    (0x00a, 0x00f, "not_writeable", "any"),  # kMotorTemperature..kFault
    (0x010, 0x012, "success", "any"),  # kPwmPhaseA..kPwmPhaseC
    (0x014, 0x016, "success", "any"),  # kVoltagePhaseA..kVoltagePhaseC
    (0x018, 0x01e, "success", "any"),  # kVFocTheta..kVFocThetaRate
    (0x020, 0x02d, "success", "any"),  # kCommandPosition..kCommandIgnorePositionBounds
    (0x030, 0x034, "not_writeable", "any"),  # kPositionKp..kPositionCommandTorque
    (0x038, 0x03d, "not_writeable", "any"),  # kControlPosition..kErrorTorque
    (0x040, 0x048, "success", "any"),  # kStayWithinLower..kStayWithinIgnorePositionBounds
    (0x050, 0x055, "not_writeable", "any"),  # kEncoder0Position..kEncoder2Velocity
    (0x058, 0x058, "not_writeable", "any"),  # kEncoderValidity
    (0x05c, 0x05d, "success", "any"),  # kAux1GpioCommand..kAux2GpioCommand
    (0x05e, 0x064, "not_writeable", "any"),  # kAux1GpioStatus..kAux1AnalogIn5
    (0x068, 0x06c, "not_writeable", "any"),  # kAux2AnalogIn1..kAux2AnalogIn5
    (0x070, 0x070, "not_writeable", "any"),  # kMillisecondCounter
    (0x071, 0x071, "success", "any"),  # kClockTrim
    (0x072, 0x075, "not_writeable", "any"),  # kAux1PwmInputPeriod..kAux2PwmInputDutyCycle
    (0x076, 0x07f, "success", "any"),  # kAux1Pwm1..kAux2Pwm5
    (0x100, 0x102, "not_writeable", "int32_only"),  # kModelNumber..kRegisterMapVersion
    (0x110, 0x110, "not_writeable", "error"),  # kMultiplexId
    (0x120, 0x122, "not_writeable", "int32_only"),  # kSerialNumber1..kSerialNumber3
    (0x130, 0x133, "success", "error"),  # kSetOutputNearest..kRecapturePositionVelocity
    (0x140, 0x141, "not_writeable", "any"),  # kDriverFault1..kDriverFault2
    (0x150, 0x153, "not_writeable", "int32_only"),  # kUuid1..kUuid4
    (0x154, 0x157, "uuid_mask", "error"),  # kUuidMask1..kUuidMask4
    (0x158, 0x158, "not_writeable", "any"),  # kUuidMaskCapable
)
REGISTERS: dict[int, tuple[str, str]] = {
    number: (write, read)
    for first, last, write, read in REGISTER_RUNS for number in range(first, last + 1)}
UUID_MASK_FIRST = 0x154
DEFAULT_UUID = bytes.fromhex("00112233445566778899aabbccddeeff")

_VALUE_FORMATS = ("<b", "<h", "<i", "<f")  # Value: int8_t, int16_t, int32_t, float


class BoardAssert(Exception):
    """An ``MJ_ASSERT`` fired inside the frame (``mjlib/base/buffer_stream.h``): the board
    faults."""


# --- the byte streams ---------------------------------------------------------------------------
class _Request:
    """``base::BufferReadStream`` + ``multiplex::ReadStream`` (stream.h specializations)."""

    def __init__(self, data: bytes):
        self.data = data
        self.offset = 0

    def remaining(self) -> int:
        return len(self.data) - self.offset

    def read_varuint(self) -> int | None:
        # stream.h ReadStream<BufferReadStream>::ReadVaruint: at most 5 bytes; a 5th byte that
        # still continues yields UINT32_MAX (5 bytes consumed); running out consumes what was read.
        result = 0
        position = 0
        for _ in range(5):
            if self.remaining() == 0:
                return None
            byte = self.data[self.offset]
            self.offset += 1
            result = (result | ((byte & 0x7F) << position)) & UINT32_MAX
            position += 7
            if not byte & 0x80:
                return result
        return UINT32_MAX

    def read_scalar(self, size: int) -> bytes | None:
        # ReadStream<BufferReadStream>::ReadScalar: nothing is consumed when too few bytes remain
        if self.remaining() < size:
            return None
        chunk = self.data[self.offset:self.offset + size]
        self.offset += size
        return chunk

    def read(self, size: int) -> bytes:  # BufferReadStream::read: at most what remains
        chunk = self.data[self.offset:self.offset + size]
        self.offset += len(chunk)
        return chunk

    def ignore(self, size: int) -> None:  # BufferReadStream::ignore
        self.offset += min(size, self.remaining())


def varuint_bytes(value: int) -> bytes:
    """``WriteStream::WriteVaruint``."""

    out = bytearray()
    while True:
        byte = value & 0x7F
        value >>= 7
        out.append(byte | (0x80 if value else 0))
        if not value:
            return bytes(out)


def varuint_size(value: int) -> int:  # format.h GetVaruintSize
    return len(varuint_bytes(value))


class _Reply:
    """``base::BufferWriteStream`` over a view capped at ``MAX_SIZE`` (ProcessFrame l.229-235).

    Every write past the view raises ``BoardAssert``: ``write`` asserts before copying, the
    varuint and scalar writers copy and then ``skip``, which asserts (buffer_stream.h)."""

    def __init__(self):
        self.data = bytearray()

    def remaining(self) -> int:
        return MAX_SIZE - len(self.data)

    def write(self, chunk: bytes) -> None:
        if len(self.data) + len(chunk) > MAX_SIZE:
            raise BoardAssert(f"reply write of {len(chunk)} B at reply byte {len(self.data)}")
        self.data += chunk

    def write_varuint(self, value: int) -> None:
        self.write(varuint_bytes(value))

    def position(self) -> int:
        return len(self.data)

    def reset(self, position: int) -> None:
        del self.data[position:]


# --- the board ----------------------------------------------------------------------------------
def output_byte(position: int) -> int:
    """The tunnel output stream's byte at ``position`` (any deterministic stream would do)."""

    return ord("A") + position % 26


TUNNEL_INPUT_BYTES = 128  # micro_server.cc l.109: TunnelStream::read_data_[128]


@dataclass
class Tunnel:
    """``MicroServer::Impl::TunnelStream`` plus the application feeding it.

    ``output`` is the bytes the application still has to send, ``None`` for endless: it offers
    the next ``window`` whenever the server takes some (the worst case for a reply).

    [H3 wave 6 round 3] The input side as well: ``read_data`` is ``read_data_`` (what the client
    wrote and the application has not taken), and an application can post a read
    (``async_read_some``, TunnelStream::AsyncReadSome l.50-63) that ``do_read_transfer`` fills
    (l.78-101), or write through ``async_write_some`` (l.66-76) instead of the generator. WHY: the
    tunnel's 128 B of input are only freed when its application reads, and round 2's port had no
    application reading at all, so it could not show a write landing in a full buffer (Codex)."""

    channel: int
    output: int | None = 0
    window: int = 256
    taken: int = 0
    offered: bytes = b""  # TunnelStream::write_buffer_
    read_data: bytearray = field(default_factory=bytearray)  # TunnelStream::read_data_
    flow_packet_number: int = 0
    flow_pending: bool = False
    flow_pending_size: int = 0
    acked: int = 0
    read_request: int = 0  # TunnelStream::read_buffer_.size() (0: no read posted)
    read_callback: object = None  # TunnelStream::read_callback_
    app_write_callback: object = None  # TunnelStream::write_callback_ of an AsyncWriteSome caller
    parent: object = None  # the Board (MicroServer::Impl), for anything_to_do_

    @property
    def read_data_size(self) -> int:  # TunnelStream::read_data_size_
        return len(self.read_data)

    def offer(self) -> None:
        remaining = self.window if self.output is None else min(self.window,
                                                                self.output - self.taken)
        if remaining <= 0:
            return
        self.offered = bytes(output_byte(self.taken + index) for index in range(remaining))

    def write_callback(self, size: int) -> None:
        """The application's AsyncWriteSome callback: ``size`` bytes went out; offer the rest
        (the generator), or hand them to the application that wrote them [H3 wave 6 round 3]."""

        self.taken += size
        self.acked += size
        if self.app_write_callback is not None:
            callback, self.app_write_callback = self.app_write_callback, None
            callback(None, size)
            return
        self.offer()

    def async_write_some(self, data: bytes, callback) -> None:
        """``TunnelStream::AsyncWriteSome`` (l.66-76): held until a poll copies it out."""

        if self.offered:
            raise BoardAssert("AsyncWriteSome with a write already outstanding")
        self.offered = bytes(data)
        self.app_write_callback = callback

    def async_read_some(self, size: int, callback) -> None:
        """``TunnelStream::AsyncReadSome`` (l.50-63): the transfer itself waits for a top-level
        call (Poll, or the next client write)."""

        if self.read_request:
            raise BoardAssert("AsyncReadSome with a read already outstanding")
        self.read_request = size
        self.read_callback = callback
        if size and self.read_data and self.parent is not None:
            self.parent.anything_to_do = True

    def do_read_transfer(self) -> bool:
        """``TunnelStream::DoReadTransfer`` (l.78-101)."""

        if not self.read_data or not self.read_request:
            return False
        to_copy = min(self.read_request, len(self.read_data))
        taken = bytes(self.read_data[:to_copy])
        del self.read_data[:to_copy]
        self.read_request = 0
        callback, self.read_callback = self.read_callback, None
        callback(None, taken)
        return True


@dataclass
class Event:
    """One request subframe as the board processed it."""

    kind: str  # "nop" | "write" | "read" | "diagnostic write" | "poll" | "flow poll"
    offset: int  # where it starts in the request
    register: int | None = None
    channel: int | None = None
    ok: bool = True
    detail: str = ""


@dataclass
class FrameReplay:
    reply: bytes | None
    asserted: str | None
    log: list[str]
    stats: dict[str, int]
    acked: dict[int, int]
    events: list[Event] = field(default_factory=list)
    stop: tuple[int, str] | None = None  # (request offset, why processing stopped early)


class Board:
    """One moteus board: its tunnels, its register server, and mjlib processing its frames."""

    def __init__(self, *, uuid: bytes = DEFAULT_UUID, outputs: dict[int, int | None] | None = None,
                 window: int = 256):
        self.uuid = uuid
        self.tunnels = {channel: Tunnel(channel, window=window) for channel in CHANNELS}
        self.anything_to_do = False  # MicroServer::Impl::anything_to_do_ [H3 wave 6 round 3]
        for tunnel in self.tunnels.values():
            tunnel.parent = self
        for channel, output in (outputs or {}).items():
            self.tunnels[channel].output = output
            self.tunnels[channel].offer()
        self.discard_all = False
        self.stats = dict.fromkeys(("response_buffer_full", "malformed_subframe",
                                    "unknown_subframe", "missing_subframe", "receive_overrun",
                                    "discards", "wrong_id"), 0)

    # moteus_controller.cc's Server -------------------------------------------------------------
    def _server_write(self, register: int, kind: int, raw: bytes, log: list[str]) -> int:
        value = struct.unpack(_VALUE_FORMATS[kind], raw)[0]
        if self.discard_all:
            action = DISCARD_REMAINING
        else:
            write = REGISTERS.get(register, ("unknown", "error"))[0]
            if write == "success":
                action = SUCCESS
            elif write == "not_writeable":
                action = NOT_WRITEABLE
            elif write == "mode":  # ReadIntMapping: static_cast<int8_t> of the value
                mode = (_as_int32(value) + 128) % 256 - 128
                action = UNKNOWN_REGISTER if mode >= NUM_MODES else SUCCESS
            elif write == "uuid_mask":  # l.796-813
                index = (register - UUID_MASK_FIRST) * 4
                expected = struct.unpack("<i", self.uuid[index:index + 4])[0]
                written = _as_int32(value)
                if expected != written:
                    self.discard_all = True
                    action = DISCARD_REMAINING
                else:
                    action = SUCCESS
            else:
                action = UNKNOWN_REGISTER
        log.append(f"W {register} t{kind} {_format_value(value)} -> {action}")
        return action

    def _server_read(self, register: int, kind: int, log: list[str]) -> bytes | None:
        result = None
        if not self.discard_all:
            read = REGISTERS.get(register, ("unknown", "error"))[1]
            if read == "any" or (read == "int32_only" and kind == 2):
                # any value would do; these match the cross-validation harness's register server
                result = (struct.pack("<b", ((register & 0x7F) + 128) % 256 - 128),
                          struct.pack("<h", (register + 2**15) % 2**16 - 2**15),
                          struct.pack("<i", (register + 2**31) % 2**32 - 2**31),
                          struct.pack("<f", float(register)))[kind]
        log.append(f"R {register} t{kind} -> {'ok' if result is not None else 'err'}")
        return result

    # mjlib MicroServer -------------------------------------------------------------------------
    def poll(self) -> None:
        """``MicroServer::Poll`` (l.164-176), which moteus's main loop runs after every frame
        (fw/moteus.cc l.348-353) [H3 wave 6 round 3]."""

        if not self.anything_to_do:
            return
        all_done = True
        for tunnel in self.tunnels.values():
            if tunnel.do_read_transfer():
                all_done = False
        if all_done:
            self.anything_to_do = False

    def process(self, data: bytes, *, reply_requested: bool) -> FrameReplay:
        """``ProcessFrame`` (l.209-256) for a frame addressed to this board."""

        before = dict(self.stats)
        for tunnel in self.tunnels.values():
            tunnel.acked = 0
        log: list[str] = []
        reply = _Reply()
        need_response = reply_requested  # && !write_outstanding_: the FDCAN write is synchronous
        replay = FrameReplay(reply=None, asserted=None, log=log, stats={}, acked={})
        self.discard_all = False
        log.append("S")  # StartFrame
        try:
            self._process_subframes(_Request(bytes(data)), reply,
                                    reply if need_response else None, replay)
        except BoardAssert as fault:
            replay.asserted = str(fault)
        if replay.asserted is None:
            discard = self.discard_all
            log.append("C discard" if discard else "C accept")  # CompleteFrame
            if discard:
                self.stats["discards"] += 1
            elif need_response:
                replay.reply = bytes(reply.data)
        replay.stats = {name: self.stats[name] - before[name] for name in self.stats}
        replay.acked = {channel: tunnel.acked for channel, tunnel in self.tunnels.items()}
        return replay

    def _process_subframes(self, request: _Request, buffer: _Reply, response: _Reply | None,
                           replay: FrameReplay) -> None:
        """``ProcessSubframes`` (l.281-384)."""

        while request.remaining():
            start = request.offset
            if buffer.remaining() < RESPONSE_TAIL_RESERVE:  # l.293-297
                self.stats["response_buffer_full"] += 1
                replay.stop = (start, "the reply's reserve is reached")
                return
            subframe_type = request.read_varuint()
            if subframe_type is None:  # l.299-304
                self.stats["missing_subframe"] += 1
                replay.stop = (start, "a subframe type is cut short")
                return
            if subframe_type == CLIENT_TO_SERVER:
                if self._client_to_server(request, buffer, response, replay, start):
                    self.stats["malformed_subframe"] += 1
                    replay.stop = (start, "a malformed diagnostic write")
                    return
                continue
            if subframe_type == CLIENT_POLL_SERVER:
                if self._poll(request, buffer, response, replay, start):
                    self.stats["malformed_subframe"] += 1
                    replay.stop = (start, "a malformed diagnostic poll")
                    return
                continue
            if subframe_type == CLIENT_POLL_SERVER_FLOW:
                if self._poll_flow(request, buffer, response, replay, start):
                    self.stats["malformed_subframe"] += 1
                    replay.stop = (start, "a malformed flow-control poll")
                    return
                continue
            if subframe_type == NOP:
                replay.events.append(Event("nop", start))
                continue
            if WRITE_BASE <= subframe_type < WRITE_BASE + 16:
                action = self._write(subframe_type - WRITE_BASE, request, buffer, response,
                                     replay, start)
                if action == "malformed":
                    self.stats["malformed_subframe"] += 1
                    replay.stop = (start, "a malformed register write")
                    return
                if action == "discard":
                    replay.stop = (start, "the board discards the frame")
                    return
                continue
            if READ_BASE <= subframe_type < READ_BASE + 16:
                if self._read(subframe_type - READ_BASE, request, buffer, response, replay,
                              start):
                    self.stats["malformed_subframe"] += 1
                    replay.stop = (start, "a register read ends the frame (READ_ERROR or "
                                          "malformed)")
                    return
                continue
            self.stats["unknown_subframe"] += 1  # l.379-382
            replay.stop = (start, f"unknown subframe type 0x{subframe_type:x}")
            return

    def _copy_room(self, buffer: _Reply) -> int:
        return buffer.remaining() - RESPONSE_TAIL_RESERVE

    def _client_to_server(self, request, buffer, response, replay, start) -> bool:
        """``ProcessSubframeClientToServer`` (l.387-453); True when malformed."""

        channel = request.read_varuint()
        size = request.read_varuint() if channel is not None else None
        if channel is None or size is None or request.remaining() < size:
            return True
        tunnel = self.tunnels.get(channel)
        if tunnel is None:  # FindTunnel
            return True
        room = TUNNEL_INPUT_BYTES - tunnel.read_data_size  # l.407-408
        if size > room:  # l.410-416
            self.stats["receive_overrun"] += 1
            request.ignore(size)
            # [H3 wave 6 round 3] LOST, not processed: mjlib discards the whole write, and the
            # reply below answers exactly as if it had landed (Codex: round 2 marked it ok).
            event = Event("diagnostic write", start, channel=channel, ok=False,
                          detail=f"receive overrun: its {size} B do not fit the {room} B left of "
                                 f"tunnel {channel}'s {TUNNEL_INPUT_BYTES} B input, so mjlib "
                                 "discards them (micro_server.cc l.410-416)")
        else:
            tunnel.read_data += request.read(size)
            event = Event("diagnostic write", start, channel=channel)
        tunnel.do_read_transfer()  # l.423
        self.anything_to_do = True  # l.425
        replay.events.append(event)
        if response is not None:
            response.write_varuint(SERVER_TO_CLIENT)
            response.write_varuint(channel)
            to_copy = max(0, min(MAX_SIZE - RESPONSE_TAIL_RESERVE,
                                 min(len(tunnel.offered), self._copy_room(buffer))))
            response.write_varuint(to_copy)
            if to_copy > 0:
                response.write(tunnel.offered[:to_copy])
                tunnel.offered = b""
                tunnel.flow_pending = False
                tunnel.flow_pending_size = 0
                tunnel.write_callback(to_copy)
        return False

    def _poll(self, request, buffer, response, replay, start) -> bool:
        """``ProcessSubframeClientPollServer`` (l.455-501)."""

        channel = request.read_varuint()
        max_bytes = request.read_varuint()
        if channel is None or max_bytes is None:
            return True
        tunnel = self.tunnels.get(channel)
        if tunnel is None:
            return True
        replay.events.append(Event("poll", start, channel=channel))
        if response is not None:
            response.write_varuint(SERVER_TO_CLIENT)
            response.write_varuint(channel)
            to_copy = max(0, min(MAX_SIZE - RESPONSE_TAIL_RESERVE,
                                 min(max_bytes, min(len(tunnel.offered),
                                                    self._copy_room(buffer)))))
            response.write_varuint(to_copy)
            if to_copy > 0:
                response.write(tunnel.offered[:to_copy])
                tunnel.offered = b""
                tunnel.flow_pending = False
                tunnel.flow_pending_size = 0
                tunnel.write_callback(to_copy)
        return False

    def _poll_flow(self, request, buffer, response, replay, start) -> bool:
        """``ProcessSubframeClientPollServerFlow`` (l.503-580)."""

        channel = request.read_varuint()
        packet = request.read_scalar(1)
        max_bytes = request.read_varuint()
        if channel is None or packet is None or max_bytes is None:
            return True
        tunnel = self.tunnels.get(channel)
        if tunnel is None:
            return True
        packet_number = packet[0]
        event = Event("flow poll", start, channel=channel)
        replay.events.append(event)
        if response is not None:
            response.write_varuint(SERVER_TO_CLIENT_FLOW)
            response.write_varuint(channel)
            if tunnel.flow_pending and packet_number != tunnel.flow_packet_number:
                # l.528-537: the held packet again, with no look at the room left
                event.detail = "retransmission"
                response.write(bytes([tunnel.flow_packet_number]))
                response.write_varuint(tunnel.flow_pending_size)
                if tunnel.flow_pending_size > 0:
                    response.write(tunnel.offered[:tunnel.flow_pending_size])
            else:
                if tunnel.flow_pending:  # l.541-553: acknowledged, release it
                    acked_size = tunnel.flow_pending_size
                    tunnel.flow_pending = False
                    tunnel.flow_pending_size = 0
                    tunnel.offered = b""
                    tunnel.write_callback(acked_size)
                tunnel.flow_packet_number = (tunnel.flow_packet_number + 1) % 256
                response.write(bytes([tunnel.flow_packet_number]))
                to_copy = max(0, min(MAX_SIZE - RESPONSE_TAIL_RESERVE,
                                     min(max_bytes, min(len(tunnel.offered),
                                                        self._copy_room(buffer)))))
                response.write_varuint(to_copy)
                if to_copy > 0:
                    tunnel.flow_pending = True
                    tunnel.flow_pending_size = to_copy
                    response.write(tunnel.offered[:to_copy])
        return False

    def _write(self, type_length, request, buffer, response, replay, start) -> str:
        """``ProcessSubframeWrite`` (l.610-667): "continue" | "malformed" | "discard"."""

        encoded_length = type_length % 4
        kind = type_length // 4
        count = request.read_varuint() if encoded_length == 0 else encoded_length
        if count is None:
            return "malformed"
        register = request.read_varuint()
        if register is None:
            return "malformed"
        event = Event("write", start, register=register)
        replay.events.append(event)
        current = register
        for _ in range(count):
            raw = request.read_scalar((1, 2, 4, 4)[kind])
            if raw is None:
                event.ok = False
                event.detail = "a value is cut short"
                return "malformed"
            response_full = (response is not None
                             and buffer.remaining() < RESPONSE_TAIL_RESERVE)
            if response_full:
                self.stats["response_buffer_full"] += 1
            action = self._server_write(current, kind, raw, replay.log)
            if action in (UNKNOWN_REGISTER, NOT_WRITEABLE):
                code = 1 if action == UNKNOWN_REGISTER else 2
                if not response_full:
                    if response is not None:  # EmitWriteError
                        response.write_varuint(WRITE_ERROR)
                        response.write_varuint(current)
                        response.write_varuint(code)
                        event.detail += f" WRITE_ERROR 0x{current:x}/{code};"
                elif response is not None:
                    event.ok = False
                    event.detail += f" WRITE_ERROR 0x{current:x}/{code} not reported (no room);"
            elif action == DISCARD_REMAINING:
                self.stats["discards"] += 1
                return "discard"
            current = (current + 1) & UINT32_MAX
        return "continue"

    def _read(self, type_length, request, buffer, response, replay, start) -> bool:
        """``ProcessSubframeRead`` (l.698-789); True ends the frame."""

        if response is None:  # l.703: returns before its count and register are consumed
            replay.events.append(Event("read", start, ok=False,
                                       detail="no reply: its arguments are parsed as subframes"))
            return False
        encoded_length = type_length % 4
        kind = type_length // 4
        count = request.read_varuint() if encoded_length == 0 else encoded_length
        if count is None:
            return True
        register = request.read_varuint()
        if register is None:
            return True
        event = Event("read", start, register=register)
        replay.events.append(event)
        if buffer.remaining() < RESPONSE_TAIL_RESERVE:  # l.719-723
            self.stats["response_buffer_full"] += 1
            event.ok = False
            event.detail = "dropped: the reply's reserve is reached"
            return False
        value_size = (1, 2, 4, 4)[kind]
        reply_size = (1 + (varuint_size(count) if encoded_length == 0 else 0)
                      + varuint_size(register) + count * value_size)
        if buffer.remaining() < reply_size:  # l.746-751: READ_ERROR 2, and on to the next
            response.write_varuint(READ_ERROR)
            response.write_varuint(register)
            response.write_varuint(2)
            self.stats["response_buffer_full"] += 1
            event.ok = False
            event.detail = f"READ_ERROR 2: its {reply_size} B do not fit"
            return False
        start_position = response.position()
        response.write_varuint(REPLY_BASE | (kind * 4) | encoded_length)
        if encoded_length == 0:
            response.write_varuint(count)
        response.write_varuint(register)
        current = register
        for _ in range(count):
            value = self._server_read(current, kind, replay.log)
            if value is None:  # l.776-782: the whole reply becomes one READ_ERROR, frame over
                response.reset(start_position)
                response.write_varuint(READ_ERROR)
                response.write_varuint(current)
                response.write_varuint(1)
                event.ok = False
                event.detail = f"READ_ERROR 1 at 0x{current:x}"
                return True
            response.write(value)
            current = (current + 1) & UINT32_MAX
        return False


def _as_int32(value: float | int) -> int:
    """``static_cast<int32_t>`` of a register value: an integer wraps; a float truncates toward
    zero, and one that is NaN or outside int32 becomes a value whose low byte is 0 or -1 on the
    STM32 (VCVT saturates) and 0 on x86 (CVTTSS2SI's 0x80000000) - never a mode of 16 or more."""

    if isinstance(value, int):
        return (value + 2**31) % 2**32 - 2**31
    if math.isfinite(value) and -2**31 <= math.trunc(value) < 2**31:
        return int(math.trunc(value))
    return 0


def _format_value(value: float | int) -> str:
    """As the harness prints a value (``std::ostream << double``: %g, with nan's sign)."""

    value = float(value)
    if math.isnan(value):
        return "-nan" if math.copysign(1.0, value) < 0 else "nan"
    if math.isinf(value):
        return "-inf" if value < 0 else "inf"
    return f"{value:g}"


def pad_to_dlc(data: bytes) -> bytes:
    """The frame the board receives: fdcanusb rounds a CAN-FD frame up to a DLC length and pads
    with 0x50, NOP (moteus ``transport_device.py`` ``_round_up_dlc`` / ``padding_hex``)."""

    size = len(data)
    for dlc in (8, 12, 16, 20, 24, 32, 48, 64):
        if size <= dlc:
            return data + bytes([NOP]) * ((dlc if size > 8 else size) - size)
    return data


# --- the client's view of its own request -------------------------------------------------------
@dataclass
class ClientSubframe:
    kind: str
    offset: int
    register: int | None = None
    channel: int | None = None
    packet: int | None = None
    code: int | None = None
    values: tuple[bytes, ...] = ()


def client_subframes(data: bytes) -> tuple[list[ClientSubframe], str | None]:
    """The request as its sender wrote it (no padding): its subframes, or why it cannot be read.

    A request mjlib would read differently from how it was written (a subframe cut short, which
    the adapter's NOP padding would then complete; a type mjlib does not process; a varuint mjlib
    would cap) is unreadable."""

    request = _Request(bytes(data))
    subframes: list[ClientSubframe] = []

    def varuint() -> int:
        before = request.offset
        value = request.read_varuint()
        if value is None:
            raise ValueError(f"a varuint at request byte {before} is cut short")
        if request.offset - before == 5 and data[before + 4] & 0xF0:
            raise ValueError(f"a varuint at request byte {before} does not fit mjlib's 32 bits")
        return value

    try:
        while request.remaining():
            start = request.offset
            code = varuint()
            if code == NOP:
                subframes.append(ClientSubframe("nop", start))
            elif code < 0x20:
                count = code & 0x3 or varuint()
                register = varuint()
                if code >= READ_BASE:
                    subframes.append(ClientSubframe("read", start, register=register, code=code))
                else:
                    width = (1, 2, 4, 4)[(code >> 2) & 0x3]
                    if request.remaining() < count * width:
                        raise ValueError(f"the write at request byte {start} is cut short")
                    values = tuple(request.read(width) for _ in range(count))
                    subframes.append(ClientSubframe("write", start, register=register, code=code,
                                                    values=values))
            elif code == CLIENT_TO_SERVER:
                channel = varuint()
                size = varuint()
                if request.remaining() < size:
                    raise ValueError(f"the diagnostic write at request byte {start} is cut short")
                request.read(size)
                subframes.append(ClientSubframe("diagnostic write", start, channel=channel))
            elif code == CLIENT_POLL_SERVER:
                channel = varuint()
                varuint()
                subframes.append(ClientSubframe("poll", start, channel=channel))
            elif code == CLIENT_POLL_SERVER_FLOW:
                channel = varuint()
                packet = request.read_scalar(1)
                if packet is None:
                    raise ValueError(f"the flow poll at request byte {start} is cut short")
                varuint()
                subframes.append(ClientSubframe("flow poll", start, channel=channel,
                                                packet=packet[0]))
            else:
                raise ValueError(f"subframe type 0x{code:x} at request byte {start} is not one "
                                 "mjlib processes")
    except ValueError as unreadable:
        return subframes, str(unreadable)
    return subframes, None


# --- the question the frame budget asks ---------------------------------------------------------
def uuid_of(data: bytes) -> bytes:
    """The UUID a frame's int32 mask writes name, the first write of each word wherever it is in
    the frame: the replayed board is the one the frame addresses (a later write that contradicts
    it, or a mask written as another type, makes that board discard the frame)."""

    uuid = bytearray(DEFAULT_UUID)
    named: set[int] = set()
    subframes, _ = client_subframes(data)
    for sub in subframes:
        if sub.kind != "write" or (sub.code >> 2) & 0x3 != 2:
            continue
        for index, raw in enumerate(sub.values):
            number = sub.register + index
            if UUID_MASK_FIRST <= number < UUID_MASK_FIRST + 4:
                word = (number - UUID_MASK_FIRST) * 4
                if word not in named:
                    named.add(word)
                    uuid[word:word + 4] = raw
    return bytes(uuid)


STATES = ("quiet", "chatty", "holding a flow packet")


def board_in_state(state: str, data: bytes) -> Board:
    """A board addressed by ``data`` in one of ``STATES``.

    - quiet: no tunnel has output waiting.
    - chatty: every tunnel always has output waiting (the application re-offers at once).
    - holding a flow packet: chatty, and every tunnel holds an unacknowledged flow-control packet
      of 38 B, the most the firmware ever sends (a fresh flow poll copies at most
      64 - 3 - 23 = 38 B), numbered unlike any flow poll in ``data``, so each one retransmits it.
      The board is brought there by real flow polls, not by setting its fields.
    """

    board = Board(uuid=uuid_of(data),
                  outputs={} if state == "quiet" else dict.fromkeys(CHANNELS))
    if state == "holding a flow packet":
        hold_flow_packets(board, data)
    return board


def hold_flow_packets(board: Board, data: bytes) -> list[bytes]:
    """Bring every tunnel of a chatty ``board`` to hold a 38 B flow packet numbered unlike any
    flow poll in ``data``, by real flow polls (each acknowledging the last); returns them."""

    subframes, _ = client_subframes(data)
    sent = []
    for channel in CHANNELS:
        used = {sub.packet for sub in subframes
                if sub.kind == "flow poll" and sub.channel == channel}
        tunnel = board.tunnels[channel]
        for _ in range(257):
            poll = bytes([CLIENT_POLL_SERVER_FLOW, channel, tunnel.flow_packet_number, 61])
            board.process(poll, reply_requested=True)
            sent.append(poll)
            if tunnel.flow_packet_number not in used:
                break
        assert tunnel.flow_pending and tunnel.flow_pending_size == 38, tunnel
    return sent


@dataclass
class Verdict:
    whole: bool
    why: str = ""
    state: str = ""
    replay: FrameReplay | None = None
    lost: ClientSubframe | None = None  # the first part of the request that is lost, if one is


def answered_whole(data: bytes, *, reply_requested: bool) -> Verdict:
    """Does a moteus board process this request as written and answer every part of it, whatever
    its tunnels hold? (The frame budget's question, asked of the firmware's own code.)

    Lost, in any state: a request over 64 B; a request mjlib would read differently from how it
    was written; a frame the board it addresses discards (a contradicting UUID mask write); any
    subframe the board never processes (the reply's reserve, a READ_ERROR, an
    unknown channel or type ends the frame); a read answered with a READ_ERROR; a register write
    whose WRITE_ERROR there is no room to report; a read in a frame that asks for no reply (mjlib
    then parses its count and register as subframes); and a board that asserts.
    A WRITE_ERROR that is reported is an answer, not a loss.
    [H3 wave 6 round 3] So is a diagnostic write that lands in a receive overrun (``loss_on``
    reports it). No state here holds tunnel input, and one frame carries at most 61 B of it, so
    a single frame on these boards never overruns: the 128 B are a sequence's budget, judged
    frame by frame on one ``Board`` with ``loss_on``."""

    data = bytes(data)
    if len(data) > MAX_SIZE:
        return Verdict(False, f"the request is {len(data)} B, over the {MAX_SIZE} B of a CAN-FD "
                              "frame")
    subframes, unreadable = client_subframes(data)
    if unreadable:
        return Verdict(False, f"the request cannot be read as written: {unreadable}")
    if not reply_requested and any(sub.kind == "read" for sub in subframes):
        first = next(sub for sub in subframes if sub.kind == "read")
        return Verdict(False, f"the read at request byte {first.offset} asks for no reply: mjlib "
                              "parses its count and register as subframes (micro_server.cc l.703)")
    for state in STATES:
        lost = loss_on(board_in_state(state, data), data, reply_requested=reply_requested)
        if lost is not None:
            return Verdict(False, lost[0], state, lost[1], lost[2])
    return Verdict(True)


def loss_on(board: Board, data: bytes, *, reply_requested: bool
            ) -> tuple[str, FrameReplay, ClientSubframe | None] | None:
    """What ``board`` loses of the readable request ``data``: (why, its replay, the first lost
    subframe), or None."""

    subframes, _ = client_subframes(data)
    replay = board.process(pad_to_dlc(bytes(data)), reply_requested=reply_requested)
    if replay.asserted:
        return f"the board asserts ({replay.asserted})", replay, None
    if replay.log and replay.log[-1] == "C discard":
        return ("the board discards the frame (a UUID mask write does not match it): nothing is "
                "applied or answered", replay, None)
    processed = {event.offset: event for event in replay.events if event.kind != "nop"}
    for sub in subframes:
        if sub.kind == "nop":
            continue
        event = processed.get(sub.offset)
        if event is None or event.kind != sub.kind:
            why = replay.stop[1] if replay.stop else "it is parsed as something else"
            return (f"the {sub.kind} at request byte {sub.offset} is never processed: {why}",
                    replay, sub)
        if not event.ok:
            return (f"the {sub.kind} at request byte {sub.offset}: {event.detail.strip()}",
                    replay, sub)
    return None
