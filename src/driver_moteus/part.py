"""``MoteusServoPart``: robot_models' ``Servo`` outside (synchronous, robot_msgs in and out) over the moteus twin.

    from driver_moteus.part import MoteusServoPart
    servo = MoteusServoPart("hinge")                     # a MoteusServoTwin on a virtual clock
    servo.command(ServoCommand(name=("hinge",), position=np.array([0.1])))   # one period_s of board + model
    servo.read()                                          # ServoState: position, velocity, effort, fault, ...

It is how this driver joins robot_models' conformance grid (``robot_drivers.conformance``, the ``SERVO``
contract). Needs the ``robot-models`` extra (robot_models + robot_msgs); the driver itself does not.

The mapping is ``driver_moteus.messages`` (pure functions); the two places the shapes do not line up on their own
(written down in docs/explanation/robot-models.md):

- ``ServoCommand`` -> ``MoteusCommand``: position, velocity, feedforward_effort and max_effort as they are (SI);
  ``stiffness`` / ``damping`` (N.m/rad, N.m.s/rad) become kp/kd *scales* of the board's gains (moteus has no absolute
  per-command gains); mode ``stop`` is the board's stop; ``brake`` is refused (not in this driver's command set).
- ``ServoConfig``: ``max_effort`` = ``servo.max_current_A`` x Kt / ``rotor_to_output_ratio``, ``max_velocity`` =
  ``servo.max_velocity`` (rev/s) in rad/s, ``watchdog_timeout`` = ``servo.default_timeout_s``.
  **Float32**: the board stores C floats, so a value read back can differ from the one set by ~1e-8 relative, above
  the contract's 1e-9 read-back tolerance; ``configure`` reads back exactly only for float32-exact board values.
  **No refusals by value**: the board never refuses a value (conf_table.py), so this outside refuses what the board
  would silently clamp instead: a ``max_effort`` above the current the board can sense.
- Limp: a position command with a non-finite position or a ``max_effort`` of 0 is the board's stop (mode 0, no
  torque) on both backends (``messages.command_mode``), so a limp twin joint coasts under its model as the real one does.
- Limits: a reply's limit code (96-105, e.g. 102 at the torque cap) is no fault: ``ServoState.fault`` stays 0 and
  ``header.meta`` carries ``limit_code`` / ``limit`` (``messages.to_servo_state``).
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

``read_only=False`` (Pendulum Milestone 1, the commanding half) is the same part that moves the board, within limits
the caller names (required; read-only stays the default):

    servo = MoteusServoPart("can11_hinge", MoteusConfig(fdcanusb="272813EF"), backend="real", can_id=11,
                            read_only=False, max_effort_nm=4.0, max_velocity_rad_s=math.radians(10),
                            position_window_rad=(-0.2, 0.2))
    servo.command(ServoCommand(...))   # clamped, then one position frame; mode "stop" is the board's stop
    servo.close()                      # sends the board's stop if it ever commanded

Every ``command()`` is clamped BEFORE it reaches the wire: the target into the position window (clamped, counted in
``clamps["window"]``), then slew-limited to ``max_velocity`` from the last target (seeded from a measured position);
the velocity field to +-max_velocity; the torque cap to min(max_effort, the command's max_effort); feed-forward to
+-that cap; stiffness/damping to kp/kd scales in [0, 1] of the board's gains. Every position frame carries
``ilimit_scale`` 0 (PD + feed-forward only) and ``watchdog_timeout`` (default 0.25 s), so a dead host stops the joint.
A non-finite position or a max_effort of 0 is the board's stop (fail closed); ``brake`` is refused. A reply in fault
or watchdog-timeout mode, or with a fault code that is not a limit (96-105), sends the stop and raises. ``configure`` sets the part's own limits (at most the board's
ceilings, read once by ``conf get``) and never ``conf set``s the board. Under the part, ``CommandGuardTransport``
refuses any frame outside those limits and every console line that is not a read. ``FirmwareTwinWire``
(``twin_wire.py``) runs this exact path against the firmware twin.
"""

from __future__ import annotations

import asyncio
import math
import re
import time
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np
from robot_drivers import servo as _servo
from robot_models.interfaces.base import ActuatorBase, wiggle
from robot_msgs.control import ServoCommand, ServoConfig, ServoState

from . import firmware as fw
from . import messages
from .config import MoteusConfig
from .firmware_twin import MoteusServoTwin, VirtualClock
from .hardware import command_to_python_kwargs, feedback_from_result
from .safety import LIMITER_CODES
from .types import MoteusCommand

MODE_FAULT = 1
MODE_TIMEOUT = 11  # moteus: the watchdog expired; position commands are ignored until a stop
TAU = 2.0 * math.pi
BACKENDS = ("firmware_twin", "real")
BACKEND_ALIASES = {"twin": "firmware_twin"}


def _first(values: Any, default: float = math.nan) -> float:
    """The first entry of an optional robot_msgs array; ``default`` when absent or NaN (robot_msgs: NaN = unset)."""

    if values is None:
        return default
    value = float(np.asarray(values, dtype=float)[0])
    return default if math.isnan(value) else value


def _backend(name: str) -> str:
    backend = BACKEND_ALIASES.get(name, name)
    if backend not in BACKENDS:
        raise ValueError(f"backend must be one of {BACKENDS}, got {name!r}")
    return backend


class MoteusServoPart(ActuatorBase):
    settings_type = ServoConfig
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
        self._model = twin_options.get("model")  # as handed in: the FOC driver's model slot (robot_drivers PEP 0004)
        self._loop = asyncio.new_event_loop()
        self._joint: Any = None
        self._build()

    def _build(self) -> None:
        options = dict(self._twin_options)
        if self._joint is not None:
            # WHY the joint's own reset utility, never a copy (robot_models PEP 0011, the inner seam's ``reset``): reset
            # must bring the joint back where it was built, and a joint of a shared MujocoWorld cannot be copied without
            # copying the whole arm. The first build puts the model behind JOINT_MODEL; every later one resets that same
            # part and hands it back (a MuJoCo joint resets only its own dof, the other parts' joints stay put).
            self._joint.run("reset")
            options["model"] = self._joint
        options.setdefault("joint_name", self.name)
        self.clock = options.pop("clock", None) or VirtualClock()
        self.twin = MoteusServoTwin(self._config, self._can_id, clock=self.clock, **options)
        self._joint = self.twin.joint
        self._seq = 0

    def _run(self, coroutine: Any) -> Any:
        return self._loop.run_until_complete(coroutine)

    # ---- the inside: the FOC driver's model slot (robot_drivers.foc, docs/peps/0004)
    @property
    def model(self) -> Any:
        """The model this part pushes on, as it was handed in (the twin's default ``RigidJointModel`` when none was)."""
        self._no_slot_on_metal()
        return self._model if self._model is not None else self.twin.model

    @property
    def inner(self) -> Any:
        """The slot: robot_models' ``InnerModel`` over the joint the firmware twin pushes (``robot_drivers.foc.model_slot``)."""
        from robot_models.interfaces.signatures import InnerModel

        from .joint_model import SignatureJoint

        self._no_slot_on_metal()
        joint = self.twin.joint
        return joint.inner if isinstance(joint, SignatureJoint) else InnerModel.of(joint)

    def _no_slot_on_metal(self) -> None:
        # WHY AttributeError: a real board's inside is the metal, so it is a Servo, not a FocDriver (PEP 0004), and
        # ``isinstance(part, FocDriver)`` must say so (a Protocol's data members are checked with hasattr).
        if "twin" not in self.__dict__:
            raise AttributeError(f"{type(self).__name__} has no model slot: its inside is the real board")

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
    def _settings(self) -> ServoConfig:
        return messages.servo_settings(self.twin.board.conf, self.twin.board.config)

    def _apply(self, changes: dict[str, Any]) -> None:
        try:
            writes = messages.settings_writes(changes, self.twin.board.conf, self.twin.board.config)
        except ValueError as error:
            raise ValueError(f"{self.name!r}: {error}") from None
        for key, value in writes.items():
            self._run(self.twin.conf_set(key, value))

    # ---- get_conf (a read, never a utility: it takes keys)
    def get_conf(self, keys: Any) -> dict[str, Any]:
        """``{"can_id", "uuid", "values": {key: raw value string, or None for a key the board does not have}}``. Every
        key is checked (``conf_keys``) before any is read. The twin has no UUID registers: its uuid is ""."""

        from .hardware import MoteusConfigError  # noqa: PLC0415

        values: dict[str, str | None] = {}
        for key in conf_keys(keys):
            try:
                values[key] = _raw_conf(self._run(self.twin.conf_get(key)))
            except MoteusConfigError:
                values[key] = None
        return {"can_id": self._can_id, "uuid": "", "values": values}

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
# WHY 0.25 s, sent on every position frame: a host that dies mid-move stops writing, and the board leaves position
# mode on its own within this (moteus watchdog -> servo.timeout_mode); the rack's bus box and sim2real
# (hardware/commands.py BOARD_WATCHDOG_S) use the same 0.25 s. It must also outlast one period, or the board would time
# out between two healthy writes. WHY a ceiling of 0.5 s: the rack board's own servo.default_timeout_s (CAN 11 reads 0.5
# s, 2026-12-10); a host under heavy load (load average ~150, 2026-12-10) may use the board's own watchdog as its
# backstop, never a longer one. A caller that may run late also sets max_command_gap_s (see _command).
DEFAULT_WATCHDOG_TIMEOUT_S = 0.25
MAX_WATCHDOG_TIMEOUT_S = 0.5
GAIN_KEYS = ("servo.pid_position.kp", "servo.pid_position.kd", "servo.pid_position.ki")
ID_KEY = "id.id"
SETTINGS_KEYS = ("servo.max_current_A", "servo.max_velocity", "servo.default_timeout_s", "motor.Kv",
                 "motor_position.rotor_to_output_ratio")
# The console lines a read-only part may send: reads of config and telemetry. WHY ``tel fmt``: it only switches a
# telemetry channel's console format to binary (RAM, as ``moteus_tool --info`` does every run); no conf, no motion.
READ_ONLY_CONSOLE = (b"conf get ", b"conf enumerate ", b"tel stop", b"tel schema ", b"tel fmt ", b"tel get ")

# ``get_conf``: a raw ``conf get`` of keys a client names (the owner's ``get_conf`` request). WHY a whitelist of characters,
# checked for EVERY key before anything is sent: a key is spliced into a console line, so a space, a newline or a ``;``
# could carry a second command (``x\nconf write``, ``servopos.position_min 1`` = a ``conf set`` minus its verb). A plain
# dotted conf key (``servo.pid_position.ilimit``, ``aux1.pins[0].mode``) never needs anything else.
GET_CONF = "get_conf"
CONF_KEY = re.compile(r"[A-Za-z0-9_.\[\]]+")
MAX_CONF_KEYS = 64
MAX_CONF_KEY_CHARS = 96


def conf_keys(keys: Any) -> tuple[str, ...]:
    """``keys`` checked as plain dotted moteus conf keys, in order, duplicates dropped; ValueError naming the first that
    is not one (whitespace, a newline, a second verb, anything outside ``[A-Za-z0-9_.[]]``), or for none / too many."""

    if isinstance(keys, (str, bytes)):
        raise ValueError(f"get_conf takes a list of keys, not one string: {keys!r}")
    checked: list[str] = []
    for key in keys:
        if not isinstance(key, str) or len(key) > MAX_CONF_KEY_CHARS or CONF_KEY.fullmatch(key) is None:
            raise ValueError(f"get_conf refused: {key!r} is not a plain dotted conf key (letters, digits, _ . [ ] only, "
                             f"at most {MAX_CONF_KEY_CHARS} characters); nothing sent")
        if key not in checked:
            checked.append(key)
    if not checked:
        raise ValueError("get_conf refused: it names no key; nothing sent")
    if len(checked) > MAX_CONF_KEYS:
        raise ValueError(f"get_conf refused: {len(checked)} keys, at most {MAX_CONF_KEYS} per request; nothing sent")
    return tuple(checked)


def parse_conf_keys(text: str) -> tuple[str, ...]:
    """A request's ``text`` -> its keys: comma-separated (``"servopos.position_min, motor.Kv"``), plain spaces around a
    comma allowed, every key then checked by ``conf_keys``. WHY commas, not whitespace: whitespace inside a key is what
    must be refused, so it cannot also be the separator."""

    return conf_keys([item.strip(" ") for item in str(text).split(",")])


def _raw_conf(value: Any) -> str:
    """The twin's conf value as the board's console prints it: an integer without a point, a float as Python spells it."""

    number = float(value)
    return str(int(number)) if number.is_integer() and abs(number) < 2**31 else repr(number)


def _check_watchdog(watchdog_timeout_s: float, period_s: float) -> None:
    value = float(watchdog_timeout_s)
    if not (math.isfinite(value) and period_s < value <= MAX_WATCHDOG_TIMEOUT_S):
        raise ValueError(f"watchdog_timeout {watchdog_timeout_s!r} s must be in ({period_s:g}, "
                         f"{MAX_WATCHDOG_TIMEOUT_S:g}]: longer than one period, and short enough that a dead host stops "
                         "the joint")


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
        writes = [subframe for subframe in subframes if subframe.kind == "write"]
        if writes:
            self._judge_writes(writes, bytes(data))
        line = self._console_line
        for subframe in subframes:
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

    def _judge_writes(self, writes: list[Any], data: bytes) -> None:
        """Register writes in one frame: none is a read, so this wire refuses them all."""

        raise ReadOnlyRefusal(f"refused: frame writes register 0x{writes[0].register:03x} (read-only): {data.hex()}")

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


class CommandRefusal(ReadOnlyRefusal):
    """A commanding part's wire refused a frame outside the part's limits; nothing was sent."""


# The registers a commanding part may write (moteus register map): MODE, then the position-mode block.
REGISTER_MODE = 0x000
MODE_STOPPED, MODE_POSITION = 0, 10
REGISTER_POSITION, REGISTER_VELOCITY, REGISTER_FEEDFORWARD_TORQUE = 0x020, 0x021, 0x022
REGISTER_KP_SCALE, REGISTER_KD_SCALE, REGISTER_MAXIMUM_TORQUE = 0x023, 0x024, 0x025
REGISTER_WATCHDOG_TIMEOUT, REGISTER_VELOCITY_LIMIT, REGISTER_ACCEL_LIMIT = 0x027, 0x028, 0x029
REGISTER_ILIMIT_SCALE, REGISTER_IGNORE_POSITION_BOUNDS = 0x02B, 0x02D
# WHY not 0x026 (stop position), 0x02a / 0x02c (fixed voltage / current override): each moves the rotor outside the
# position loop this part's limits are written for.
COMMAND_REGISTERS = frozenset({REGISTER_MODE, REGISTER_POSITION, REGISTER_VELOCITY, REGISTER_FEEDFORWARD_TORQUE,
                               REGISTER_KP_SCALE, REGISTER_KD_SCALE, REGISTER_MAXIMUM_TORQUE, REGISTER_WATCHDOG_TIMEOUT,
                               REGISTER_VELOCITY_LIMIT, REGISTER_ACCEL_LIMIT, REGISTER_ILIMIT_SCALE,
                               REGISTER_IGNORE_POSITION_BOUNDS})
FLOAT32_SLACK = 1e-5  # relative: a limit sent as a float32 reads back ~6e-8 off


def _register_values(writes: list[Any]) -> dict[int, float]:
    """register -> value of every register a frame writes (float32 values; MODE as any int width)."""

    import struct  # noqa: PLC0415

    values: dict[int, float] = {}
    for subframe in writes:
        for index, raw in enumerate(subframe.values):
            register = subframe.register + index
            if subframe.value_kind == 3:
                values[register] = struct.unpack("<f", raw)[0]
            elif register == REGISTER_MODE:
                values[register] = int.from_bytes(raw, "little", signed=True)
            else:
                raise CommandRefusal(f"refused: register 0x{register:03x} written as an integer; this wire judges "
                                     "float32 command values only")
    return values


class CommandGuardTransport(QueryOnlyTransport):
    """The commanding part's wire: a position command or the board's stop, inside ``limits()``, and nothing else.

    Every frame that writes a register must write MODE: stopped (0) or position (10). A position frame must carry a
    finite ``maximum_torque`` in (0, max_effort], a ``watchdog_timeout`` in (0, watchdog_timeout], ``ilimit_scale``
    0, kp/kd scales in [0, 1], ``|feedforward| <= max_effort``, ``|velocity| <= max_velocity`` and, when the part has
    a position window, a finite position inside it. Console lines stay read-only (the base class): no ``conf set``,
    no ``conf write``, no ``d`` command.

    WHY a wire-level check on top of the part's clamps: the part clamps every ServoCommand, and this makes "no frame
    exceeds the limits" true for code that reaches past the part (its ``servo``, a moteus Controller built on it).
    WHY ``ilimit_scale`` 0 on every position frame: PD + feed-forward only on the metal (Zach 2026-11-13); a board
    whose ``servo.pid_position.ki`` is not 0 still integrates nothing when its integrator limit is scaled to 0.
    """

    def __init__(self, transport: Any, limits: Any) -> None:
        super().__init__(transport)
        self._limits = limits

    def _judge_writes(self, writes: list[Any], data: bytes) -> None:
        values = _register_values(writes)
        extra = sorted(set(values) - COMMAND_REGISTERS)
        if extra:
            raise CommandRefusal(f"refused: frame writes register 0x{extra[0]:03x}, not a position-mode register: "
                                 f"{data.hex()}")
        mode = values.get(REGISTER_MODE)
        if mode == MODE_STOPPED:
            if len(values) != 1:
                raise CommandRefusal(f"refused: a stop frame that writes more than MODE: {data.hex()}")
            return
        if mode != MODE_POSITION:
            raise CommandRefusal(f"refused: mode {mode} (only stopped 0 or position 10): {data.hex()}")
        limits = self._limits()

        def within(register: int, low: float, high: float, what: str) -> None:
            value = values.get(register)
            if value is None or not math.isfinite(value):
                raise CommandRefusal(f"refused: a position frame without a finite {what}: {data.hex()}")
            slack = FLOAT32_SLACK * max(1.0, abs(low), abs(high))
            if not low - slack <= value <= high + slack:
                raise CommandRefusal(f"refused: {what} {value:g} outside [{low:g}, {high:g}]: {data.hex()}")

        cap = limits["max_effort"]
        within(REGISTER_MAXIMUM_TORQUE, 0.0, cap, "maximum_torque (N.m)")
        if values[REGISTER_MAXIMUM_TORQUE] <= 0.0:
            raise CommandRefusal(f"refused: maximum_torque {values[REGISTER_MAXIMUM_TORQUE]:g} is not > 0")
        within(REGISTER_WATCHDOG_TIMEOUT, 0.0, limits["watchdog_timeout"], "watchdog_timeout (s)")
        if values[REGISTER_WATCHDOG_TIMEOUT] <= 0.0:
            raise CommandRefusal("refused: watchdog_timeout <= 0 disables the board's watchdog")
        within(REGISTER_ILIMIT_SCALE, 0.0, 0.0, "ilimit_scale")
        for register, what in ((REGISTER_KP_SCALE, "kp_scale"), (REGISTER_KD_SCALE, "kd_scale")):
            if register in values:
                within(register, 0.0, 1.0, what)
        if REGISTER_FEEDFORWARD_TORQUE in values:
            within(REGISTER_FEEDFORWARD_TORQUE, -cap, cap, "feedforward_torque (N.m)")
        speed = limits["max_velocity"] / TAU
        if REGISTER_VELOCITY in values:
            within(REGISTER_VELOCITY, -speed, speed, "velocity (rev/s)")
        window = limits.get("position_window")
        if window is not None:
            within(REGISTER_POSITION, window[0] / TAU, window[1] / TAU, "position (rev)")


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
                 max_effort_nm: float | None = None, max_velocity_rad_s: float | None = None,
                 watchdog_timeout_s: float = DEFAULT_WATCHDOG_TIMEOUT_S,
                 position_window_rad: tuple[float, float] | None = None, clock: Any = time.monotonic,
                 max_command_gap_s: float | None = None,
                 reply_timeout_s: float = QUERY_REPLY_TIMEOUT_S, console_timeout_s: float = CONSOLE_TIMEOUT_S,
                 telemetry_timeout_s: float = TELEMETRY_TIMEOUT_S, firmware_cache: Path | None = None) -> None:
        if _backend(backend) != "real":
            raise ValueError(f"{type(self).__name__} is the real-board part; got backend {backend!r}")
        config = config or MoteusConfig()
        if transport is None and not config.fdcanusb:
            # WHY: with no adapter named, moteus autodetect takes whichever fdcanusb sorts first (skill moteus-fdcanusb)
            raise ValueError("the real backend needs its adapter named: MoteusConfig(fdcanusb=<by-id path or serial>) "
                             "or transport=")
        self.period_s = float(period_s)
        if not read_only:
            # WHY the caps are required, never defaulted to the board's ceiling: a part that moves the metal says in
            # the caller's code how hard and how fast it may (the board's own ceiling is checked at the first command).
            for what, value in (("max_effort_nm", max_effort_nm), ("max_velocity_rad_s", max_velocity_rad_s)):
                if value is None or not math.isfinite(float(value)) or float(value) <= 0.0:
                    raise ValueError(f"a commanding real part (read_only=False) needs a finite {what} > 0, got {value!r}")
            _check_watchdog(watchdog_timeout_s, self.period_s)
        ActuatorBase.__init__(self, name)
        from .driver import MoteusServo, _LazyFdcanusb, adapter_path  # noqa: PLC0415

        self.read_only = bool(read_only)
        self._config, self._can_id = config, can_id
        self.reply_timeout_s, self.console_timeout_s = float(reply_timeout_s), float(console_timeout_s)
        self.telemetry_timeout_s = float(telemetry_timeout_s)
        self.firmware_cache = firmware_cache if firmware_cache is not None else _default_firmware_cache()
        self._owns_transport = transport is None
        self._adapter = transport if transport is not None else _LazyFdcanusb(adapter_path(config.fdcanusb))
        self._clock = clock
        # a caller that times its cycles sets a list here: every transaction appends (perf_counter start, end, attempt,
        # answered); off (None) by default. WHY: the 2026-12-10 stall hunt needs the wire's own share of each cycle
        self.exchange_log: list | None = None
        # and here: every command() / read() appends (kind "c"/"r", perf_counter in, out, how it ended)
        self.timing_log: list | None = None
        self._loop = asyncio.new_event_loop()
        self._seq = 0
        # the commanding half (unused while read-only)
        self.max_effort = None if read_only else float(max_effort_nm)
        self.max_velocity = None if read_only else float(max_velocity_rad_s)
        self.watchdog_timeout = None if read_only else float(watchdog_timeout_s)
        self.position_window: tuple[float, float] | None = None
        if position_window_rad is not None:
            self.set_position_window(*position_window_rad)
        self._board: dict[str, float] | None = None  # the board's ceilings and gains, read once at the first command
        self._last_target: float | None = None
        self._last_sent_at: float | None = None
        # WHY a gap limit: a host that runs late is a host the board's watchdog is about to catch; past this gap since
        # the last position frame the part stops the board and raises, rather than send a target the board may ignore.
        self.max_command_gap_s = None if max_command_gap_s is None else float(max_command_gap_s)
        self.worst_gap_s = 0.0  # the longest time between two position frames this part sent (its clock)
        self.commanded = False  # True once a position frame went out: close() then sends the board's stop
        self.stop_sent = 0
        self.clamps: dict[str, int] = {"window": 0, "slew": 0, "velocity": 0, "effort": 0, "feedforward": 0}
        self.command_errors: list[str] = []
        # WHY one period, one attempt, for a commanding part's frames (2026-12-10, the coordinator's 19:20Z run: a lost
        # reply cost 0.1 s, a lost retry 0.2 s, four in a row 0.49 s, all inside the 10 ms loop): a silent board is
        # skipped to the next cycle, whose frame queries it again, and counted here; never waited for past one period.
        self.lost_replies = 0
        self._cycle: tuple[str, Any] | None = None  # this cycle's command reply, until read() takes it
        self.last_sent: Any = None  # the MoteusCommand of the last position frame (what went on the wire)
        if read_only:
            # WHY the query-only wire under the driver's own guard: the driver judges frame sizes, this judges intent.
            wire: Any = QueryOnlyTransport(self._adapter)
        else:
            wire = CommandGuardTransport(self._adapter, self._wire_limits)
        self.servo = MoteusServo(config, can_id, transport=wire)

    # ---- the commanding half's limits
    def _wire_limits(self) -> dict[str, Any]:
        return {"max_effort": self.max_effort, "max_velocity": self.max_velocity,
                "watchdog_timeout": self.watchdog_timeout, "position_window": self.position_window}

    def set_position_window(self, low_rad: float, high_rad: float) -> None:
        """Targets outside [low, high] (output rad, the board's frame) are CLAMPED to the nearer edge, as the rack's
        bus box does (like_keras examples/pendulum bus.py); ``clamps["window"]`` counts each one."""

        low, high = float(low_rad), float(high_rad)
        if not (math.isfinite(low) and math.isfinite(high) and low < high):
            raise ValueError(f"a position window needs finite low < high, got ({low_rad!r}, {high_rad!r})")
        self.position_window = (low, high)

    # ---- bounded awaits
    def _run(self, coroutine: Any, timeout_s: float | None = None) -> Any:
        bound = self.telemetry_timeout_s + 4 * self.console_timeout_s if timeout_s is None else timeout_s
        return self._loop.run_until_complete(asyncio.wait_for(coroutine, bound))

    async def _query(self, make: Any) -> Any:
        """One query transaction, bounded; retried once on silence. WHY the retry: fdcanusb firmware 0.1-20260216+
        drops the reply to the first frame after 1 s without USB traffic (skill moteus-fdcanusb)."""

        from .hardware import MoteusCommunicationError  # noqa: PLC0415

        controller = self.servo._guarded_controller()
        log = self.exchange_log
        for attempt in (1, 2):
            began = time.perf_counter()
            try:
                reply = await asyncio.wait_for(controller.execute(make(controller)), self.reply_timeout_s)
                if log is not None:
                    log.append((began, time.perf_counter(), attempt, True))
                return reply
            except (asyncio.TimeoutError, TimeoutError):
                if log is not None:
                    log.append((began, time.perf_counter(), attempt, False))
                if attempt == 2:
                    raise MoteusCommunicationError(
                        f"CAN {self._can_id} did not answer a query within {self.reply_timeout_s:g} s (twice)") from None
        raise AssertionError("unreachable")

    async def _send_once(self, make: Any, bound_s: float) -> Any:
        """One transaction, ONE attempt, bounded by ``bound_s``: the reply, or None on silence (logged, not retried)."""

        controller = self.servo._guarded_controller()
        log = self.exchange_log
        began = time.perf_counter()
        try:
            reply = await asyncio.wait_for(controller.execute(make(controller)), bound_s)
        except (asyncio.TimeoutError, TimeoutError):
            reply = None
        if log is not None:
            log.append((began, time.perf_counter(), 1, reply is not None))
        return reply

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

    async def _conf_read_raw(self, keys: tuple[str, ...]) -> dict[str, str | None]:
        """``conf get`` of each key, as the board said it (stripped), None for an ``ERR`` (no such key); bracketed by two
        ``conf get id.id`` that must both answer this board's id (``_conf_read``'s WHY)."""

        from .hardware import MoteusCommunicationError  # noqa: PLC0415

        stream = await self._console()
        values: dict[str, str | None] = {}
        for index, key in enumerate((ID_KEY, *keys, ID_KEY)):
            if index in (0, len(keys) + 1):
                value = await self._conf_get(stream, ID_KEY)
                if value != float(self._can_id):
                    raise MoteusCommunicationError(f"conf get {ID_KEY} answered {value:g}, not {self._can_id}: the "
                                                   "console is out of step or another board answered")
                continue
            raw = await asyncio.wait_for(stream.command(f"conf get {key}".encode("ascii"), allow_any_response=True),
                                         self.console_timeout_s)
            text = (raw.decode("ascii", "replace") if isinstance(raw, (bytes, bytearray)) else str(raw)).strip()
            values[key] = None if text.startswith("ERR") else text
        return values

    def get_conf(self, keys: Any) -> dict[str, Any]:
        """A raw ``conf get`` of each key plus the board's uuid: ``{"can_id", "uuid", "values": {key: raw string or
        None}}``. READ-ONLY on any part (read-only or commanding): the UUID register query, ``tel stop`` and ``conf get``
        lines, nothing else, and the wire (QueryOnlyTransport / CommandGuardTransport) refuses any other console line.
        Every key is checked (``conf_keys``) before anything is sent. WHY the UUID registers: moteus has no
        ``id.uuid`` conf key; ``moteus_tool`` and discovery read 0x150-0x153 (``identity`` does the same)."""

        from .diagnostics import _uuid_of, _uuid_query  # noqa: PLC0415

        keys = conf_keys(keys)
        moteus_module = self.servo._moteus
        reply = self._run(self._query(lambda controller: _uuid_query(controller, moteus_module)))
        board_uuid = _uuid_of(reply) if reply is not None else ""
        bound = FLUSH_TIMEOUT_S + (len(keys) + 3) * self.console_timeout_s
        values = self._run(self._conf_read_raw(keys), bound)
        return {"can_id": self._can_id, "uuid": board_uuid, "values": values}

    # ---- the stream
    def _read(self) -> ServoState:
        from .hardware import MoteusCommunicationError  # noqa: PLC0415

        timing = self.timing_log
        began = time.perf_counter() if timing is not None else 0.0
        if self.read_only or not self.commanded:
            # before the first frame (opening the adapter, a preflight): the robust read, retried once on silence; the
            # fdcanusb drops the first reply after 1 s of quiet (skill moteus-fdcanusb), and no loop is running yet
            reply = self._run(self._query(lambda controller: controller.make_query()))
            how = "query"
        else:
            # WHY the command's own reply: a position frame already asks the board for its state (query=True), so the
            # cycle needs ONE transaction, not two; and a cycle whose reply was lost says so at once instead of
            # spending a second wait on the same silent board (at most one period lost per cycle)
            cycle, self._cycle = self._cycle, None
            if cycle is not None and cycle[0] == "reply":
                reply, how = cycle[1], "command reply"
            elif cycle is not None:
                if timing is not None:
                    timing.append(("r", began, time.perf_counter(), "lost"))
                raise MoteusCommunicationError(f"CAN {self._can_id}: no reply to this cycle's frame (lost, counted; the "
                                               "next frame queries again)")
            else:
                reply = self._run(self._send_once(lambda controller: controller.make_query(), self.period_s))
                how = "query"
                if reply is None:
                    self.lost_replies += 1
                    if timing is not None:
                        timing.append(("r", began, time.perf_counter(), "lost"))
                    raise MoteusCommunicationError(f"CAN {self._can_id} did not answer a query within one period "
                                                   f"({self.period_s:g} s; lost, counted)")
        feedback = feedback_from_result(reply, can_id=self._can_id)
        self._seq += 1
        if timing is not None:
            timing.append(("r", began, time.perf_counter(), how))
        return messages.to_servo_state(self.name, feedback, seq=self._seq, stamp=self._clock())

    def command(self, command: Any) -> None:
        # WHY kept: a like_keras part component logs a refused command once and carries on, so a script driving the
        # part through ports reads what went wrong here (``command_errors``), not from a raise it never sees.
        try:
            super().command(command)
        except Exception as error:
            self.command_errors.append(f"{type(error).__name__}: {error}")
            raise

    def _command(self, command: ServoCommand) -> None:
        if self.read_only:
            raise ValueError(f"{self.name!r} is read-only: command refused, nothing sent")
        try:
            mode = messages.command_mode(command)  # "brake" and anything else outside the board's set: refused
        except ValueError as error:
            raise ValueError(f"{self.name!r}: {error}") from None
        position = _first(command.position)
        asked_effort = _first(command.max_effort)
        # WHY fail closed (sim2real hardware/commands.py servo_mode, the JCC stop tick): a non-finite position or a
        # max_effort of 0 is a stop, never a target clamped to some edge and driven to.
        if mode == "stop" or not math.isfinite(position) or asked_effort == 0.0:
            self.stop()
            return
        board = self._board_limits()
        self._check_caps(board)
        now = self._clock()
        if self._last_sent_at is not None:
            gap = now - self._last_sent_at
            self.worst_gap_s = max(self.worst_gap_s, gap)
            if self.max_command_gap_s is not None and gap > self.max_command_gap_s:
                self.stop()
                raise RuntimeError(f"{self.name!r}: late: {gap:.3f} s since the last position frame > "
                                   f"{self.max_command_gap_s:g} s: sent the board's stop")
        if self._last_target is None:
            # WHY seed from a measurement: the first step is slew-limited from where the joint IS, not from 0
            self._last_target = self._measured_position()
        target = position
        if self.position_window is not None:
            low, high = self.position_window
            if not low <= target <= high:
                target = min(high, max(low, target))
                self.clamps["window"] += 1
        # WHY a slew limit on the target, on the host: the board's PD jumps to whatever target it is given, so a
        # max_velocity that only clamps the velocity field would let a step command move the joint at the PD's speed.
        elapsed = self.period_s if self._last_sent_at is None else min(max(now - self._last_sent_at, 0.0),
                                                                     2.0 * self.period_s)
        step = self.max_velocity * elapsed
        if abs(target - self._last_target) > step:
            target = self._last_target + math.copysign(step, target - self._last_target)
            self.clamps["slew"] += 1
        velocity = _first(command.velocity, 0.0)
        if abs(velocity) > self.max_velocity:
            velocity = math.copysign(self.max_velocity, velocity)
            self.clamps["velocity"] += 1
        cap = self.max_effort
        if math.isfinite(asked_effort) and asked_effort > 0.0:
            if asked_effort > cap:
                self.clamps["effort"] += 1
            cap = min(cap, asked_effort)
        feedforward = _first(command.feedforward_effort, 0.0)
        if abs(feedforward) > cap:
            feedforward = math.copysign(cap, feedforward)
            self.clamps["feedforward"] += 1
        kp_scale = self._gain_scale(_first(command.stiffness), board["kp"])
        kd_scale = self._gain_scale(_first(command.damping), board["kd"])
        sent = MoteusCommand(position_rad=target, velocity_rad_s=velocity, feedforward_torque_nm=feedforward,
                             kp_scale=kp_scale, kd_scale=kd_scale, ilimit_scale=0.0, maximum_torque_nm=cap,
                             watchdog_timeout_s=self.watchdog_timeout)
        kwargs = command_to_python_kwargs(sent)
        timing = self.timing_log
        began = time.perf_counter() if timing is not None else 0.0
        reply = self._run(self._send_once(lambda controller: controller.make_position(**kwargs), self.period_s))
        # the frame went out (the write precedes the wait): the board runs it whether or not its reply came back
        self.commanded, self.last_sent = True, sent
        self._last_target, self._last_sent_at = target, now
        if reply is None:
            self.lost_replies += 1
            self._cycle = ("lost", None)
            if timing is not None:
                timing.append(("c", began, time.perf_counter(), "lost"))
            return
        feedback = feedback_from_result(reply, can_id=self._can_id)
        self._cycle = ("reply", reply)
        if timing is not None:
            timing.append(("c", began, time.perf_counter(), "reply"))
        if (feedback.fault and feedback.fault not in LIMITER_CODES) or feedback.mode in (MODE_FAULT, MODE_TIMEOUT):
            # WHY stop at once: a faulted board, or one whose watchdog expired (timeout mode ignores position
            # commands until a stop), is not following this part; say so rather than keep writing targets.
            # WHY not on a limit code (96-105, e.g. 102 at the torque cap): the board is in position mode doing what
            # it was told, inside the cap this part sent; a homing sweep reaches the cap on purpose (Milestone 2).
            self.stop()
            raise RuntimeError(f"{self.name!r}: board answered mode {feedback.mode} fault {feedback.fault}: "
                               "sent the board's stop")

    def stop(self) -> None:
        """The board's stop (moteus ``make_stop``: limp, mode 0), bounded. A read-only part refuses it: its wire
        refuses every MODE write, and it never moved the board."""

        if self.read_only:
            raise ValueError(f"{self.name!r} is read-only: stop refused, nothing sent")
        self._run(self._query(lambda controller: controller.make_stop(query=True)))
        self.stop_sent += 1
        self._last_target = self._last_sent_at = None
        self._cycle = None

    def _measured_position(self) -> float:
        reply = self._run(self._query(lambda controller: controller.make_query()))
        return feedback_from_result(reply, can_id=self._can_id).position_rad

    @staticmethod
    def _gain_scale(gain: float, board_gain_per_rev: float) -> float:
        """A ServoCommand stiffness/damping (per rad) as a moteus kp/kd scale of the board's gain (per rev), in [0, 1].

        WHY at most 1: the board's configured gains are the ceiling; a command may soften the joint, never stiffen
        it past the gains of record (no gain changes on the board, and none by the back door)."""

        if not math.isfinite(gain) or board_gain_per_rev <= 0.0:
            return 1.0
        return min(1.0, max(0.0, gain / (board_gain_per_rev / TAU)))

    def prepare(self) -> dict[str, float]:
        """Read the board's ceilings and gains now (console reads only), so the first command does no console work.

        WHY (2026-12-10, a real-time loop on a loaded host): the first ``command()`` would otherwise spend several bounded
        console round trips inside the loop's first cycle; a caller that times its cycles calls this before the loop."""

        if self.read_only:
            raise ValueError(f"{self.name!r} is read-only: nothing to prepare for commanding")
        board = self._board_limits()
        self._check_caps(board)
        return dict(board)

    def _board_limits(self) -> dict[str, float]:
        """The board's ceilings (max_effort, max_velocity, SI) and position gains, read once (console reads only)."""

        if self._board is None:
            conf = self._run(self._conf_read(SETTINGS_KEYS + GAIN_KEYS))
            settings = self._board_servo_settings(conf)
            self._board = {"max_effort": settings.max_effort, "max_velocity": settings.max_velocity,
                           "watchdog_timeout": settings.watchdog_timeout, "kp": conf["servo.pid_position.kp"],
                           "kd": conf["servo.pid_position.kd"], "ki": conf["servo.pid_position.ki"]}
        return self._board

    def _check_caps(self, board: dict[str, float]) -> None:
        for what, mine in (("max_effort", self.max_effort), ("max_velocity", self.max_velocity)):
            if mine > board[what] * (1.0 + FLOAT32_SLACK):
                raise ValueError(f"{self.name!r}: {what} {mine:g} is above the board's own {board[what]:g}: "
                                 "command refused, nothing sent")

    # ---- settings
    def _board_servo_settings(self, conf: dict[str, float]) -> ServoConfig:
        kv = conf["motor.Kv"]
        # WHY the board's own Kt rule (board.py _update_config): Kt = TORQUE_FACTOR / Kv, the firmware default at Kv 0
        board = SimpleNamespace(torque_constant=fw.TORQUE_FACTOR / kv if kv != 0.0 else fw.DEFAULT_TORQUE_CONSTANT,
                                rotor_to_output_ratio=conf["motor_position.rotor_to_output_ratio"])
        return messages.servo_settings(conf, board)

    def board_settings(self) -> ServoConfig:
        """The board's own settings (``conf get``): its ceilings. A read-only part's ``settings()`` is this."""

        return self._board_servo_settings(self._run(self._conf_read(SETTINGS_KEYS)))

    def _settings(self) -> ServoConfig:
        if self.read_only:
            return self.board_settings()
        # A commanding part's settings are ITS limits, applied to every frame it sends (see configure).
        return ServoConfig(max_effort=self.max_effort, max_velocity=self.max_velocity,
                             watchdog_timeout=self.watchdog_timeout)

    def configure(self, changes: Any) -> Any:
        """Read-only: refused, nothing sent. Commanding: sets the PART's limits (max_effort, max_velocity at most the
        board's own; watchdog_timeout per ``_check_watchdog``), applied to every frame from then on.

        WHY never ``conf set`` on the metal: the board's config of record belongs to its commissioning schedule, and a
        RAM change would outlive this part until the next power cycle, unseen by everything that reads the schedule."""

        if self.read_only:
            # WHY before the base's read-back: a read-only part refuses without touching the bus at all.
            raise ValueError(f"{self.name!r} is read-only: configure refused, nothing sent")
        return super().configure(changes)

    def _apply(self, changes: dict[str, Any]) -> None:
        if self.read_only:
            raise ValueError(f"{self.name!r} is read-only: configure refused, nothing sent")
        board = None
        for name, value in changes.items():
            value = float(value)
            if name == "watchdog_timeout":
                _check_watchdog(value, self.period_s)
                continue
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{self.name!r}: {name} must be finite and > 0, got {value!r}")
            board = board or self._board_limits()
            if value > board[name] * (1.0 + FLOAT32_SLACK):
                raise ValueError(f"{self.name!r}: {name} {value:g} is above the board's own {board[name]:g}")
        for name, value in changes.items():
            setattr(self, name, float(value))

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
        # WHY refused on a commanding part too: identify is a fixed 5 deg x 3 wiggle that ignores the caller's window;
        # on the metal a motion is a command the caller plans and this part clamps, not a utility.
        what = "is read-only" if self.read_only else "offers no identify on the real board"
        raise ValueError(f"{self.name!r} {what}: identify (a wiggle) refused, nothing sent")

    def _reset(self) -> None:
        # Nothing on the board to reset. A commanding part stops the board first; the adapter closes and reopens at
        # the next read, and the board's ceilings are read again at the next command.
        if self.commanded:
            self.stop()
        self._close_adapter()
        self._seq = 0
        self._board, self._last_target, self._last_sent_at = None, None, None

    def _close_adapter(self) -> None:
        if self._owns_transport:
            self._adapter.close()

    def _close(self) -> None:
        stop_error: Exception | None = None
        if self.commanded:
            # WHY on close: the part that moved the board leaves it stopped (limp), not holding its last target until
            # the watchdog notices. A caller who wants it somewhere first (a pendulum's rest) commands it there first.
            try:
                self.stop()
            except Exception as error:  # noqa: BLE001  WHY: still close the adapter and the loop; raised below
                stop_error = error
        self._close_adapter()
        pending = [task for task in asyncio.all_tasks(self._loop) if not task.done()]
        for task in pending:
            task.cancel()
        if pending:
            self._loop.run_until_complete(asyncio.gather(*pending, return_exceptions=True))
        self._loop.close()
        if stop_error is not None:
            raise RuntimeError(f"{self.name!r}: the board's stop on close failed ({type(stop_error).__name__}: "
                               f"{stop_error}); its watchdog ({self.watchdog_timeout:g} s) stops it") from stop_error


__all__ = ["GET_CONF", "CommandGuardTransport", "CommandRefusal", "MoteusServoPart", "QueryOnlyTransport",
           "ReadOnlyRefusal", "RealMoteusServoPart", "conf_keys", "parse_conf_keys"]
