"""``MoteusServoPart``: robot_models' ``Servo`` outside (synchronous, robot_msgs in and out) over the moteus twin.

    from driver_moteus.part import MoteusServoPart
    servo = MoteusServoPart("hinge")                     # a MoteusServoTwin on a virtual clock
    servo.command(ServoCommand(name=("hinge",), position=np.array([0.1])))   # one period_s of board + model
    servo.read()                                          # ServoState: position, velocity, effort, fault, ...

It is how this driver joins robot_models' conformance grid (``robot_models.interfaces.conformance``, the ``SERVO``
contract). Needs the ``robot-models`` extra (robot_models + robot_msgs); the driver itself does not.

The mapping is ``driver_moteus.messages`` (pure functions); the two places the shapes do not line up on their own
(written down in docs/explanation/robot-models.md):

- ``ServoCommand`` -> ``MoteusCommand``: position, velocity, feedforward_effort and max_effort as they are (SI);
  ``stiffness`` / ``damping`` (N.m/rad, N.m.s/rad) become kp/kd *scales* of the board's gains (moteus has no absolute
  per-command gains); mode ``stop`` is the board's stop; ``brake`` is refused (not in this driver's command set).
- ``ServoSettings``: ``max_effort`` = ``servo.max_current_A`` x Kt / ``rotor_to_output_ratio``, ``max_velocity`` =
  ``servo.max_velocity`` (rev/s) in rad/s, ``watchdog_timeout`` = ``servo.default_timeout_s``.
  **Float32**: the board stores C floats, so a value read back can differ from the one set by ~1e-8 relative, above
  the contract's 1e-9 read-back tolerance; ``configure`` reads back exactly only for float32-exact board values.
  **No refusals by value**: the board never refuses a value (conf_table.py), so this outside refuses what the board
  would silently clamp instead: a ``max_effort`` above the current the board can sense.
- Time: a ``command()`` runs the twin one ``period_s`` on its virtual clock (the contract's "a simulated servo
  advances one period_s per command(), never on read()").

``backend="real"`` (Pendulum Milestone 1, 2026-12-10) is the same part over a real board, READ-ONLY:

    servo = MoteusServoPart("can11_hinge", MoteusConfig(fdcanusb="272813EF"), backend="real", can_id=11)
    servo.read()                  # one query frame: ServoState in SI
    servo.settings()              # conf get, bracketed by conf get id.id
    servo.run("check_comms")      # a read + the board's identity: uuid, firmware git hash -> release

``command()``, ``configure()`` and ``identify`` (a wiggle) are refused, and under the part a ``QueryOnlyTransport``
refuses any frame that writes a register or a console line that is not a read, so no code path can move the board.
Every await on the transport is bounded (moteus 1.0.0 never bounds a reply from a real fdcanusb). The caller owns the
bus: the rack's bus lock and the port-holder check are the script's (bam_ws hardware/pendulum_can11/read_only_check.py).
"""

from __future__ import annotations

import asyncio
import math
import time
from pathlib import Path
from types import SimpleNamespace
from typing import Any

from robot_models.interfaces import servo as _servo
from robot_models.interfaces.base import ActuatorBase, wiggle
from robot_models.joint_model import JointSnapshot, restore_joint, snapshot_joint
from robot_msgs.control import ServoCommand, ServoSettings, ServoState

from . import firmware as fw
from . import messages
from .config import MoteusConfig
from .firmware_twin import MoteusServoTwin, VirtualClock

MODE_FAULT = 1
BACKENDS = ("firmware_twin", "real")
BACKEND_ALIASES = {"twin": "firmware_twin"}


def _backend(name: str) -> str:
    backend = BACKEND_ALIASES.get(name, name)
    if backend not in BACKENDS:
        raise ValueError(f"backend must be one of {BACKENDS}, got {name!r}")
    return backend


class MoteusServoPart(ActuatorBase):
    settings_type = ServoSettings
    command_type = ServoCommand
    UTILITIES = _servo.UTILITIES

    def __new__(cls, *args: Any, backend: str = "firmware_twin", **options: Any) -> MoteusServoPart:
        # WHY one constructor for both backends: like ``driver.Servo``, picking the metal is a word in the caller's
        # code (``backend="real"``), and everything above the part runs unchanged on either.
        if cls is MoteusServoPart and _backend(backend) == "real":
            return super().__new__(RealMoteusServoPart)
        return super().__new__(cls)

    def __init__(self, name: str, config: MoteusConfig | None = None, *, can_id: int = 1, period_s: float = 0.01,
                 backend: str = "firmware_twin", **twin_options: Any) -> None:
        if _backend(backend) != "firmware_twin":
            raise ValueError(f"{type(self).__name__} is the firmware-twin part; got backend {backend!r}")
        super().__init__(name)
        self.period_s = float(period_s)
        self._config, self._can_id, self._twin_options = config, can_id, dict(twin_options)
        self._loop = asyncio.new_event_loop()
        self._model_start: JointSnapshot | None = None
        self._build()

    def _build(self) -> None:
        options = dict(self._twin_options)
        if "model" in options:
            # WHY restore in place, never a copy (robot_models 0.7.0 reset contract, PEP 0008): reset must bring the
            # joint back where it started, and a joint of a shared MujocoWorld cannot be copied without copying the
            # whole arm. Keep the model, snapshot it at the first build, restore that snapshot on every later one; a
            # MuJoCo joint restores only its own dof, so the other parts' joints stay where they are.
            model = options["model"]
            if self._model_start is None:
                self._model_start = snapshot_joint(model)
            else:
                restore_joint(model, self._model_start)
        self.clock = options.pop("clock", None) or VirtualClock()
        self.twin = MoteusServoTwin(self._config, self._can_id, clock=self.clock, **options)
        self._seq = 0

    def _run(self, coroutine: Any) -> Any:
        return self._loop.run_until_complete(coroutine)

    # ---- the stream
    def _read(self) -> ServoState:
        feedback = self._run(self.twin.query())
        self._seq += 1
        return messages.to_servo_state(self.name, feedback, seq=self._seq, stamp=self.clock.monotonic())

    def _command(self, command: ServoCommand) -> None:
        try:
            mode = messages.command_mode(command)
        except ValueError as error:
            raise ValueError(f"{self.name!r}: {error}") from None
        if mode == "stop":
            self._run(self.twin.stop())
        else:
            self._run(self.twin.cycle(messages.to_moteus_command(command, self.twin.board.config)))
        self.clock.advance(self.period_s)

    # ---- settings
    def _settings(self) -> ServoSettings:
        return messages.servo_settings(self.twin.board.conf, self.twin.board.config)

    def _apply(self, changes: dict[str, Any]) -> None:
        try:
            writes = messages.settings_writes(changes, self.twin.board.conf, self.twin.board.config)
        except ValueError as error:
            raise ValueError(f"{self.name!r}: {error}") from None
        for key, value in writes.items():
            self._run(self.twin.conf_set(key, value))

    # ---- utilities
    def _reset(self) -> None:
        self.twin.close()
        self._build()

    def _identify(self) -> dict[str, Any]:
        return wiggle(self, amplitude_rad=math.radians(5.0), cycles=3, hz=1.0, period_s=self.period_s)

    def _close(self) -> None:
        self.twin.close()


# ==================================================================================================== the real board

# WHY these bounds: a board answers a query in ~1 ms and a console line in a few; moteus 1.0.0 waits for a real
# fdcanusb's reply with no bound at all (diagnostics.py ``_ask``), so every await here carries one of these.
QUERY_REPLY_TIMEOUT_S = 0.1  # diagnostics.QUERY_REPLY_BOUND_S
CONSOLE_TIMEOUT_S = 1.5  # diagnostics.COMMAND_TIMEOUT_S
TELEMETRY_TIMEOUT_S = 3.0  # diagnostics.TELEMETRY_TIMEOUT_S
FLUSH_TIMEOUT_S = 1.0  # moteus.Stream.flush_read drains for 0.2 s on its own
ID_KEY = "id.id"
SETTINGS_KEYS = ("servo.max_current_A", "servo.max_velocity", "servo.default_timeout_s", "motor.Kv",
                 "motor_position.rotor_to_output_ratio")
# The console lines a read-only part may send: reads of config and telemetry. WHY ``tel fmt``: it only switches a
# telemetry channel's console format to binary (RAM, as ``moteus_tool --info`` does every run); no conf, no motion.
READ_ONLY_CONSOLE = (b"conf get ", b"conf enumerate ", b"tel stop", b"tel schema ", b"tel fmt ", b"tel get ")


class ReadOnlyRefusal(RuntimeError):
    """A read-only part (or its transport) refused to send something that is not a read; nothing was sent."""


class QueryOnlyTransport:
    """A moteus transport that sends only reads: query frames, console polls, and the console lines in
    ``READ_ONLY_CONSOLE``. Any frame with a register write (a position, velocity, torque or stop command: every
    command writes MODE) or another console line (``conf set``, ``conf write``, ``d ...``) is refused before the
    wrapped transport sees it, with the whole batch.

    WHY a wire-level guard as well as the part's refusals: the part's ``command()`` refuses, but this is what makes
    "no code path can move the board" true for code that reaches past the part (its ``servo``, a moteus Controller
    built on its transport). WHY console text is followed across frames: ``moteus.Stream`` cuts a line into
    diagnostic writes of ~48 B, so a ``conf set`` can begin in one frame and end in the next; a partial line is
    refused as soon as it cannot become a read.
    """

    def __init__(self, transport: Any) -> None:
        self._transport = transport
        self._console_line = b""

    def _check(self, command: Any) -> bytes:
        from .frame_budget import _parse_request  # noqa: PLC0415  WHY: the board's own subframe reader, one copy

        data = getattr(command, "data", None)
        if type(data) not in (bytes, bytearray):
            raise ReadOnlyRefusal(f"refused: {type(command).__name__} has no frame payload to judge")
        try:
            subframes = _parse_request(bytes(data))
        except Exception as error:  # noqa: BLE001
            raise ReadOnlyRefusal(f"refused: unreadable frame {bytes(data).hex()}: {error}") from None
        line = self._console_line
        for subframe in subframes:
            if subframe.kind == "write":
                raise ReadOnlyRefusal(f"refused: frame writes register 0x{subframe.register:03x} "
                                      f"(read-only): {bytes(data).hex()}")
            if subframe.kind != "diagnostic write":
                continue
            if subframe.channel != 1:
                raise ReadOnlyRefusal(f"refused: a write to aux tunnel {subframe.channel} (read-only)")
            for byte in subframe.data:
                if byte in b"\r\n\x00":
                    if line.strip() and not line.strip().startswith(READ_ONLY_CONSOLE):
                        raise ReadOnlyRefusal(f"refused: console line {line!r} is not a read (read-only)")
                    line = b""
                    continue
                line += bytes((byte,))
                head = line.lstrip()
                if head and not any(head.startswith(allowed) or allowed.startswith(head)
                                    for allowed in READ_ONLY_CONSOLE):
                    raise ReadOnlyRefusal(f"refused: console line {head!r}... is not a read (read-only)")
        return line

    def _judge(self, commands: list[Any]) -> None:
        line = self._console_line
        for command in commands:
            self._console_line = line
            line = self._check(command)
        self._console_line = line

    async def cycle(self, commands: Any, *args: Any, **kwargs: Any) -> Any:
        commands = list(commands)
        saved = self._console_line
        try:
            self._judge(commands)
        except ReadOnlyRefusal:
            self._console_line = saved
            raise
        return await self._transport.cycle(commands, *args, **kwargs)

    async def write(self, command: Any, *args: Any, **kwargs: Any) -> Any:
        saved = self._console_line
        try:
            self._judge([command])
        except ReadOnlyRefusal:
            self._console_line = saved
            raise
        return await self._transport.write(command, *args, **kwargs)

    def close(self) -> None:
        close = getattr(self._transport, "close", None)
        if callable(close):
            close()

    def __getattr__(self, name: str) -> Any:
        if name.startswith("__") or name in ("_transport", "_console_line"):
            raise AttributeError(name)
        return getattr(self._transport, name)


async def read_firmware_git_hash(stream: Any, moteus_module: Any) -> str:
    """The board's firmware git hash (``tel get git``, as ``moteus_tool --info`` reads it), hex."""

    from .diagnostics import read_telemetry  # noqa: PLC0415  WHY lazy: diagnostics is a large module

    git = await read_telemetry(stream, "git", moteus_module)
    return "".join(f"{byte:02x}" for byte in git.hash)


def firmware_release(git_hash: str, cache: Path | None) -> str:
    """The release version whose ELF in the offline firmware cache carries ``git_hash``; "" if none does."""

    from .diagnostics import firmware_releases  # noqa: PLC0415

    return next((version for prefix, version in firmware_releases(cache).items()
                 if git_hash and git_hash.startswith(prefix)), "")


def _default_firmware_cache() -> Path:
    return Path.home() / ".cache" / "moteus-firmware"  # diagnostics.DEFAULT_FIRMWARE_CACHE (update-moteus-firmware's)


class RealMoteusServoPart(MoteusServoPart):
    """``MoteusServoPart(..., backend="real")``: one real moteus board, read-only (see the module docstring).

    ``config.fdcanusb`` names the adapter (a by-id path or a bare serial); ``transport`` replaces it (a test's fake).
    Building it opens nothing: the adapter opens at the first read.
    """

    simulated = False

    def __init__(self, name: str, config: MoteusConfig | None = None, *, can_id: int = 1, period_s: float = 0.01,
                 backend: str = "real", read_only: bool = True, transport: Any | None = None,
                 reply_timeout_s: float = QUERY_REPLY_TIMEOUT_S, console_timeout_s: float = CONSOLE_TIMEOUT_S,
                 telemetry_timeout_s: float = TELEMETRY_TIMEOUT_S, firmware_cache: Path | None = None) -> None:
        if _backend(backend) != "real":
            raise ValueError(f"{type(self).__name__} is the real-board part; got backend {backend!r}")
        if not read_only:
            # WHY refused, not half-built: Pendulum Milestone 1 is reading the board; a real part that moves is a later
            # rung with its own sim proof and slow-first probe.
            raise NotImplementedError("the real backend is read-only for now (read_only=True)")
        config = config or MoteusConfig()
        if transport is None and not config.fdcanusb:
            # WHY: with no adapter named, moteus autodetect takes whichever fdcanusb sorts first (skill moteus-fdcanusb)
            raise ValueError("the real backend needs its adapter named: MoteusConfig(fdcanusb=<by-id path or serial>) "
                             "or transport=")
        ActuatorBase.__init__(self, name)
        from .driver import MoteusServo, _LazyFdcanusb, adapter_path  # noqa: PLC0415

        self.period_s = float(period_s)
        self.read_only = True
        self._config, self._can_id = config, can_id
        self.reply_timeout_s, self.console_timeout_s = float(reply_timeout_s), float(console_timeout_s)
        self.telemetry_timeout_s = float(telemetry_timeout_s)
        self.firmware_cache = firmware_cache if firmware_cache is not None else _default_firmware_cache()
        self._owns_transport = transport is None
        self._adapter = transport if transport is not None else _LazyFdcanusb(adapter_path(config.fdcanusb))
        # WHY the query-only wire under the driver's own guard: the driver judges frame sizes, this judges intent.
        self.servo = MoteusServo(config, can_id, transport=QueryOnlyTransport(self._adapter))
        self._loop = asyncio.new_event_loop()
        self._seq = 0

    # ---- bounded awaits
    def _run(self, coroutine: Any, timeout_s: float | None = None) -> Any:
        bound = self.telemetry_timeout_s + 4 * self.console_timeout_s if timeout_s is None else timeout_s
        return self._loop.run_until_complete(asyncio.wait_for(coroutine, bound))

    async def _query(self, make: Any) -> Any:
        """One query transaction, bounded; retried once on silence. WHY the retry: fdcanusb firmware 0.1-20260216+
        drops the reply to the first frame after 1 s without USB traffic (skill moteus-fdcanusb)."""

        from .hardware import MoteusCommunicationError  # noqa: PLC0415

        controller = self.servo._guarded_controller()
        for attempt in (1, 2):
            try:
                return await asyncio.wait_for(controller.execute(make(controller)), self.reply_timeout_s)
            except (asyncio.TimeoutError, TimeoutError):
                if attempt == 2:
                    raise MoteusCommunicationError(
                        f"CAN {self._can_id} did not answer a query within {self.reply_timeout_s:g} s (twice)") from None
        raise AssertionError("unreachable")

    async def _console(self) -> Any:
        """A paced console stream with telemetry stopped and stale lines flushed, every step bounded."""

        stream = self.servo._stream()
        await asyncio.wait_for(stream.write_message(b"tel stop"), self.console_timeout_s)
        await asyncio.wait_for(stream.flush_read(), FLUSH_TIMEOUT_S)
        return stream

    async def _conf_get(self, stream: Any, key: str) -> float:
        from .hardware import MoteusConfigError, _parse_config_float  # noqa: PLC0415

        raw = await asyncio.wait_for(stream.command(f"conf get {key}".encode("ascii"), allow_any_response=True),
                                     self.console_timeout_s)
        text = (raw.decode("ascii", "replace") if isinstance(raw, (bytes, bytearray)) else str(raw)).strip()
        if text.startswith("ERR"):
            raise MoteusConfigError(key, text)
        return _parse_config_float(raw, key)

    async def _conf_read(self, keys: tuple[str, ...]) -> dict[str, float]:
        """``keys`` read between two ``conf get id.id`` that must both answer this board's id.

        WHY the bracket (diagnostics.read_config's guard): a console out of step shifts every answer by one, and a
        shifted answer read as a ratio or a current is a wrong fact, not an error."""

        from .hardware import MoteusCommunicationError  # noqa: PLC0415

        stream = await self._console()
        values: dict[str, float] = {}
        for key in (ID_KEY, *keys, ID_KEY):
            value = await self._conf_get(stream, key)
            if key == ID_KEY:
                if value != float(self._can_id):
                    raise MoteusCommunicationError(f"conf get {ID_KEY} answered {value:g}, not {self._can_id}: the "
                                                   "console is out of step or another board answered")
            else:
                values[key] = value
        return values

    # ---- the stream
    def _read(self) -> ServoState:
        from .hardware import feedback_from_result  # noqa: PLC0415

        reply = self._run(self._query(lambda controller: controller.make_query()))
        feedback = feedback_from_result(reply, can_id=self._can_id)
        self._seq += 1
        return messages.to_servo_state(self.name, feedback, seq=self._seq, stamp=time.monotonic())

    def _command(self, command: ServoCommand) -> None:
        raise ValueError(f"{self.name!r} is read-only: command refused, nothing sent")

    # ---- settings
    def _settings(self) -> ServoSettings:
        conf = self._run(self._conf_read(SETTINGS_KEYS))
        kv = conf["motor.Kv"]
        # WHY the board's own Kt rule (board.py _update_config): Kt = TORQUE_FACTOR / Kv, the firmware default at Kv 0
        board = SimpleNamespace(torque_constant=fw.TORQUE_FACTOR / kv if kv != 0.0 else fw.DEFAULT_TORQUE_CONSTANT,
                                rotor_to_output_ratio=conf["motor_position.rotor_to_output_ratio"])
        return messages.servo_settings(conf, board)

    def configure(self, changes: Any) -> Any:
        # WHY before the base's read-back: a read-only part refuses without touching the bus at all.
        raise ValueError(f"{self.name!r} is read-only: configure refused, nothing sent")

    def _apply(self, changes: dict[str, Any]) -> None:
        raise ValueError(f"{self.name!r} is read-only: configure refused, nothing sent")

    # ---- utilities
    def utilities(self) -> tuple[Any, ...]:
        # WHY identify is not offered: it is a wiggle (motion).
        return tuple(utility for utility in self.UTILITIES if utility.name != "identify")

    def identity(self) -> dict[str, Any]:
        """The board's identity, read-only: ``can_id``, ``uuid`` (UUID registers), ``git_hash`` (``tel get git``)
        and ``firmware`` (the release whose ELF carries that hash in the firmware cache; "" if none)."""

        from .diagnostics import _uuid_of, _uuid_query  # noqa: PLC0415

        moteus_module = self.servo._moteus
        reply = self._run(self._query(lambda controller: _uuid_query(controller, moteus_module)))
        board_uuid = _uuid_of(reply) if reply is not None else ""

        async def git() -> str:
            stream = await self._console()
            return await asyncio.wait_for(read_firmware_git_hash(stream, moteus_module), self.telemetry_timeout_s)

        git_hash = self._run(git())
        return {"can_id": self._can_id, "uuid": board_uuid, "git_hash": git_hash,
                "firmware": firmware_release(git_hash, self.firmware_cache)}

    def _check_comms(self) -> dict[str, Any]:
        started = time.perf_counter()
        self.read()
        read_ms = round((time.perf_counter() - started) * 1e3, 3)
        return {"read_ms": read_ms, **self.identity()}

    def _identify(self) -> dict[str, Any]:
        raise ValueError(f"{self.name!r} is read-only: identify (a wiggle) refused, nothing sent")

    def _reset(self) -> None:
        # Read-only: nothing on the board to reset. The adapter closes and reopens at the next read.
        self._close_adapter()
        self._seq = 0

    def _close_adapter(self) -> None:
        if self._owns_transport:
            self._adapter.close()

    def _close(self) -> None:
        self._close_adapter()
        pending = [task for task in asyncio.all_tasks(self._loop) if not task.done()]
        for task in pending:
            task.cancel()
        if pending:
            self._loop.run_until_complete(asyncio.gather(*pending, return_exceptions=True))
        self._loop.close()


__all__ = ["MoteusServoPart", "QueryOnlyTransport", "ReadOnlyRefusal", "RealMoteusServoPart"]
