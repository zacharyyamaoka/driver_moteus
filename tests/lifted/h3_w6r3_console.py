"""H3 wave 6 round 3: the console on a moteus board's tunnel 1, ported, and a bus of such boards.

Part of the acceptance's oracle, so it never imports ``driver_moteus``. It extends
``h3_w6r2_mjlib_replay.py`` (mjlib's ``MicroServer``) with the application that reads tunnel 1 on
a moteus board: mjlib's ``micro::CommandManager``, built by ``fw/moteus.cc`` l.240-243 as
``CommandManager(&pool, serial, &write_stream)`` with its default options (``max_line_length`` =
100, ``mjlib/micro/command_manager.h`` l.34). Ported line by line from mjlib 0dacef30 (the commit
moteus fw 1.0.0 pins, as fetched by traj's ``tools/firmware_loop_oracle``):

- ``micro/command_manager.cc``: ``MaybeStartRead`` l.44-69 (no read while a command's answer is
  being written, l.45), ``HandleRead`` l.71-95 (a line too long for the buffer is ignored up to
  the next delimiter, unanswered, l.72-90), ``HandleCommand`` l.97-155 (a line whose first word
  is empty gets no answer, l.106; the answer's completion clears ``write_outstanding_`` and reads
  again, l.143-150), ``UnknownGroup`` l.157-161;
- ``micro/async_read.h``: ``AsyncReadUntilCheck`` l.54-92 (``strchr(delimiters, c)``, so a NUL
  ends a line as well as CR and LF; a full buffer with no delimiter is ``kDelimiterNotFound``),
  ``AsyncReadUntilHelper`` l.94-122, ``AsyncIgnoreUntil`` l.130-172;
- ``micro/async_exclusive.h`` (the console shares its write stream, ``AsyncStart`` and its queue
  of 3) and ``micro/async_stream.h`` ``AsyncWrite`` l.97-125; ``base/tokenizer.h``.

The command handlers are not moteus's: they answer as moteus's do in shape (``conf get`` one value
line, ``conf set`` / ``tel stop`` / ``d stop`` ``OK``, ``conf enumerate`` several lines then
``OK``, an unknown group ``ERR unknown command``), plus ``hold``, whose answer the test releases,
standing in for a command that answers late (``d cal``, a flash write). The cross-check compiles
the same handlers against mjlib's own ``command_manager.cc`` (H3.md "Wave 6 round 3 results").

``Bus`` puts boards behind a moteus-shaped transport (``cycle``, ``write``, ``read``): every frame
is padded as fdcanusb pads it, delivered to the board it addresses, followed by the main loop's
``MicroServer::Poll`` (``fw/moteus.cc`` l.348-353: one frame, then the poll), and answered with
the board's reply, parsed by the command's own parser.
"""

from __future__ import annotations

import asyncio
import struct
from collections.abc import Callable
from typing import Any

import h3_w6r2_mjlib_replay as firmware

LINE_BYTES = 100  # command_manager.h l.34 Options::max_line_length (moteus.cc keeps the default)
DELIMITERS = b"\r\n\0"  # async_read.h l.58: strchr("\r\n", c) also matches the terminating NUL
MAX_LOCKERS = 3  # async_exclusive.h: AsyncExclusive<T, MaxLockers = 3>


class AsyncExclusive:
    """``micro::AsyncExclusive<AsyncWriteStream>`` (async_exclusive.h)."""

    def __init__(self, resource: Any):
        self.resource = resource
        self.outstanding = False
        self.queue: list[Callable | None] = [None] * MAX_LOCKERS

    def async_start(self, operation: Callable) -> None:
        if not self.outstanding:
            self.outstanding = True
            operation(self.resource, self._release)
            return
        for index, item in enumerate(self.queue):
            if item is None:
                self.queue[index] = operation
                return
        raise firmware.BoardAssert("AsyncExclusive: too many lockers")

    def _release(self) -> None:
        self.outstanding = False
        for index, item in enumerate(self.queue):
            if item is not None:
                self.queue[index] = None
                self.async_start(item)
                return


def async_write(stream: Any, data: bytes, callback: Callable) -> None:
    """``micro::AsyncWrite`` (async_stream.h l.97-125): AsyncWriteSome until all is written."""

    if not data:
        callback(None)
        return

    def continuation(error: Any, size: int) -> None:
        if error:
            callback(error)
            return
        if len(data) == size:
            callback(None)
            return
        async_write(stream, data[size:], callback)

    stream.async_write_some(data, continuation)


class _ReadUntil:
    """``AsyncReadUntilContext`` with its ``AsyncStreamBuf`` (async_read.h)."""

    def __init__(self, stream: Any, streambuf: bytearray, callback: Callable):
        self.stream = stream
        self.streambuf = streambuf  # the bytes in the buffer; its capacity is LINE_BYTES
        self.callback = callback
        self.result = b""


def _read_until_check(ctx: _ReadUntil) -> bool:
    """``AsyncReadUntilCheck`` (l.54-92)."""

    for index, byte in enumerate(ctx.streambuf):
        if byte in DELIMITERS:
            copy_size = min(index + 1, LINE_BYTES)
            ctx.result = bytes(ctx.streambuf[:copy_size])
            del ctx.streambuf[:index + 1]
            ctx.callback(None, copy_size)
            return True
    if len(ctx.streambuf) == LINE_BYTES:
        reply_size = len(ctx.streambuf)
        ctx.streambuf.clear()
        ctx.callback("kDelimiterNotFound", reply_size)
        return True
    return False


def async_read_until(ctx: _ReadUntil) -> None:
    """``AsyncReadUntil`` / ``AsyncReadUntilHelper`` (l.94-122)."""

    if _read_until_check(ctx):
        return

    def handler(error: Any, taken: bytes) -> None:
        ctx.streambuf += taken
        if error:
            ctx.callback(error, len(ctx.streambuf))
            return
        if _read_until_check(ctx):
            return
        async_read_until(ctx)

    ctx.stream.async_read_some(LINE_BYTES - len(ctx.streambuf), handler)


def async_ignore_until(ctx: _ReadUntil) -> None:
    """``AsyncIgnoreUntil`` (l.130-172)."""

    for index, byte in enumerate(ctx.streambuf):
        if byte in DELIMITERS:
            del ctx.streambuf[:index + 1]
            ctx.callback(None, 0)
            return
    ctx.streambuf.clear()

    def handler(error: Any, taken: bytes) -> None:
        if error:
            ctx.callback(error, 0)
            return
        ctx.streambuf += taken
        async_ignore_until(ctx)

    ctx.stream.async_read_some(LINE_BYTES, handler)


Handler = Callable[[bytes, Any, Callable], None]  # (arguments, stream, done(error))


class Console:
    """``micro::CommandManager`` on tunnel 1 (command_manager.cc), with ``handlers`` registered."""

    def __init__(self, tunnel: firmware.Tunnel, handlers: dict[bytes, Handler]):
        self.tunnel = tunnel
        self.write_stream = AsyncExclusive(tunnel)
        self.handlers = dict(handlers)
        self.streambuf = bytearray()
        self.write_outstanding = False
        self.read_outstanding = False
        self.handled: list[bytes] = []  # every registered command run: word, " ", arguments
        self.ignored = 0  # lines dropped for having no delimiter within LINE_BYTES

    def start(self) -> None:  # CommandManager::AsyncStart -> MaybeStartRead
        self.maybe_start_read()

    def maybe_start_read(self) -> None:  # l.44-69
        if self.write_outstanding:
            return
        if self.read_outstanding:
            return

        def done(error: Any, size: int) -> None:
            self.read_outstanding = False
            self.handle_read(error, size)

        self.context = _ReadUntil(self.tunnel, self.streambuf, done)
        self.read_outstanding = True
        async_read_until(self.context)

    def handle_read(self, error: Any, size: int) -> None:  # l.71-95
        if error:
            self.ignored += 1

            def done(_error: Any, _size: int) -> None:
                self.read_outstanding = False
                self.maybe_start_read()

            self.context = _ReadUntil(self.tunnel, self.streambuf, done)
            self.read_outstanding = True
            async_ignore_until(self.context)
            return
        self.handle_command(size)
        self.maybe_start_read()

    def handle_command(self, size: int) -> None:  # l.97-155
        if self.write_outstanding:
            raise firmware.BoardAssert("HandleCommand with a write outstanding")
        line = self.context.result[:size - 1]
        word, separator, rest = line.partition(b" ")  # base::Tokenizer(line, " ").next()
        arguments = rest if separator else b""
        if not word:
            return
        handler = self.handlers.get(word)
        if handler is None:
            handler = _unknown_group
        else:
            self.handled.append(word + b" " + arguments)  # what the handler is given
        self.write_outstanding = True

        def operation(stream: Any, release: Callable) -> None:
            def finished(_error: Any) -> None:
                self.write_outstanding = False
                release()
                self.maybe_start_read()

            handler(arguments, stream, finished)

        self.write_stream.async_start(operation)


def _unknown_group(arguments: bytes, stream: Any, done: Callable) -> None:  # l.157-161
    async_write(stream, b"ERR unknown command\r\n", done)


VALUE_LINE = b"1.5\r\n"
ENUMERATE_LINES = (b"servo.pid_position.kp 1.5\r\n", b"servo.pid_position.ki 0\r\n",
                   b"servo.pid_position.kd 0.05\r\n", b"motor_position.rotor_to_output_ratio 1\r\n")


def _conf(arguments: bytes, stream: Any, done: Callable) -> None:
    word = arguments.partition(b" ")[0]
    if word == b"get":
        async_write(stream, VALUE_LINE, done)
    elif word in (b"set", b"write"):
        async_write(stream, b"OK\r\n", done)
    elif word == b"enumerate":
        lines = [*ENUMERATE_LINES, b"OK\r\n"]

        def next_line(error: Any = None) -> None:
            if error or not lines:
                done(error)
                return
            async_write(stream, lines.pop(0), next_line)

        next_line()
    else:
        async_write(stream, b"ERR unknown subcommand\r\n", done)


def _ok_to_stop(arguments: bytes, stream: Any, done: Callable) -> None:
    if arguments.partition(b" ")[0] == b"stop":
        async_write(stream, b"OK\r\n", done)
    else:
        async_write(stream, b"ERR unknown subcommand\r\n", done)


class HeldAnswers:
    """``hold``: a command whose answer comes when the test says (a late-answering command)."""

    def __init__(self):
        self.pending: list[tuple[Any, Callable]] = []

    def __call__(self, arguments: bytes, stream: Any, done: Callable) -> None:
        self.pending.append((stream, done))

    def release(self, text: bytes = b"OK\r\n") -> None:
        if not self.pending:
            return
        stream, done = self.pending.pop(0)
        async_write(stream, text, done)


def handlers(held: HeldAnswers | None = None) -> dict[bytes, Handler]:
    table: dict[bytes, Handler] = {b"conf": _conf, b"tel": _ok_to_stop, b"d": _ok_to_stop}
    if held is not None:
        table[b"hold"] = held
    return table


class ConsoleBoard(firmware.Board):
    """A board whose tunnel 1 is read by the console (``fw/moteus.cc`` l.240-243, AsyncStart at
    l.343, before the main loop). Tunnels 2 and 3 keep no reader: the aux ports' UARTs are not
    modelled, and nothing the client sees tells it whether they read."""

    def __init__(self, *, uuid: bytes = firmware.DEFAULT_UUID, held: HeldAnswers | None = None):
        super().__init__(uuid=uuid)
        self.held = held if held is not None else HeldAnswers()
        self.console = Console(self.tunnels[1], handlers(self.held))
        self.console.start()

    def frame(self, data: bytes, *, reply_requested: bool) -> firmware.FrameReplay:
        """One main-loop iteration (fw/moteus.cc l.348-353): this frame, then ``Poll``."""

        replay = self.process(firmware.pad_to_dlc(bytes(data)), reply_requested=reply_requested)
        self.poll()
        return replay


# =========================================================================== a bus of boards


def _destination_of(command: Any) -> int:
    if getattr(command, "raw", False):
        return command.arbitration_id & 0x7F
    destination = command.destination
    if isinstance(destination, int):
        return destination
    return destination.can_id if destination.can_id is not None else 0x7F


def _reply_requested(command: Any) -> bool:
    if getattr(command, "raw", False):
        return bool(command.arbitration_id & 0x8000)
    return bool(command.reply_required) or bool(getattr(command, "source", 0) & 0x80)


class Bus:
    """A moteus-shaped transport over boards: ``{can_id: board}``. A UUID-addressed frame reaches
    every board (destination 0x7f), and each one applies its own UUID mask, as on a real bus.

    ``frames`` keeps every frame delivered, ``(can_id, data, reply_requested, FrameReplay)``, and
    ``lost`` every subframe a board lost (``loss_on``'s words): a test asserts it stays empty."""

    def __init__(self, boards: dict[int, firmware.Board]):
        self.boards = boards
        self.frames: list[tuple[int, bytes, bool, firmware.FrameReplay]] = []
        self.lost: list[str] = []

    def deliver(self, command: Any) -> list[Any]:
        from moteus.transport_device import Frame

        data = bytes(command.data)  # what a transport serializes, as the fdcanusb device does
        destination = _destination_of(command)
        reply_requested = _reply_requested(command)
        targets = (self.boards.items() if destination == 0x7F else
                   [(destination, self.boards[destination])] if destination in self.boards else [])
        results = []
        for can_id, board in targets:
            subframes, _ = firmware.client_subframes(data)
            replay = board.process(firmware.pad_to_dlc(data), reply_requested=reply_requested)
            board.poll()
            self.frames.append((can_id, data, reply_requested, replay))
            if replay.log and replay.log[-1] == "C discard":
                continue  # another board's UUID: it drops the frame, as it should
            processed = {event.offset: event for event in replay.events if event.kind != "nop"}
            for sub in subframes:
                event = processed.get(sub.offset)
                if sub.kind != "nop" and (event is None or not event.ok):
                    self.lost.append(f"CAN {can_id}: the {sub.kind} at request byte {sub.offset}: "
                                     f"{'never processed' if event is None else event.detail}")
            if replay.reply is not None:
                source = getattr(command, "source", 0) & 0x7F
                frame = Frame(arbitration_id=(can_id << 8) | source, data=replay.reply,
                              is_extended_id=True, is_fd=True)
                parse = getattr(command, "parse", None)
                results.append(parse(frame) if parse is not None else frame)
        return results

    async def cycle(self, commands: Any, **_kwargs: Any) -> list[Any]:
        results = []
        for command in list(commands):
            results.extend(self.deliver(command))
        return results

    async def write(self, command: Any) -> None:
        self.deliver(command)

    async def read(self, *_args: Any, **_kwargs: Any) -> Any:
        await asyncio.Event().wait()  # nothing unsolicited ever arrives (flush_transport waits)

    def tunnel_input(self, can_id: int, channel: int = 1) -> bytes:
        return bytes(self.boards[can_id].tunnels[channel].read_data)


def mask_words(uuid_prefix: bytes) -> tuple[int, ...]:
    return struct.unpack(f"<{len(uuid_prefix) // 4}i", uuid_prefix)
