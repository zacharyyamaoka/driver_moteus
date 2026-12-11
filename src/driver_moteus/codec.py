"""D1, the message codec: robot_msgs' servo messages <-> what the mjbots ``moteus`` library sends and receives, and back.

    from driver_moteus import firmware_twin
    from driver_moteus.codec import MoteusCodec

    board = firmware_twin.initial_state().board
    codec = MoteusCodec.for_board({"hinge": 11}, board.conf, board.config)
    vendor = codec.to_vendor(command)                  # {11: ("make_position", {"position": 0.0637, ...})}
    assert same(codec.from_vendor(vendor, ServoCommand), command)

The robot_msgs side is ``robot_models``' SERVO contract (``ServoCommand``, ``ServoState``, ``ServoSettings``), SI. The
vendor side is plain data, in the library's own units, addressed by CAN id (the joint name -> CAN id map is the codec's
one deployment fact):

- ``ServoCommand`` -> ``{can_id: ("make_position", kwargs)}`` (``moteus.Controller.make_position`` keyword arguments:
  rev, rev/s, N.m, kp/kd scales) or ``{can_id: ("make_stop", {})}`` for a stop or a limp row.
- ``ServoState`` -> ``{can_id: {register: value}}``, as ``moteus.Result.values`` holds a query reply (register numbers:
  1 POSITION rev, 2 VELOCITY rev/s, 3 TORQUE N.m, 13 VOLTAGE V, 14 TEMPERATURE C, 15 FAULT).
- ``ServoSettings`` -> ``{conf key: value}``, the ``conf set`` lines (``servo.max_current_A`` A, ``servo.max_velocity``
  rev/s, ``servo.default_timeout_s`` s).

Every function is pure: the board's gains and current sense are passed in as data (``for_board`` snapshots them once).
The conversions themselves are the driver's own, reused, never rewritten: ``messages`` (robot_msgs <-> the board's SI
types) and ``hardware.command_to_python_kwargs`` / ``feedback_from_result`` (the board's SI types <-> the library's rev
units), so D1 judges the code the real backend runs.

What does not survive the trip, and how it is handled (never silently):

- ``header``, ``ServoState.seq``, ``ServoCommand.state_stamp`` / ``state_seq``: the driver's own bookkeeping (stamp,
  counter, latency link); no register carries them. The ladder's ``same_message`` does not compare the header either.
- ``stiffness`` / ``damping`` travel as scales of the board's gains, so an unset (None / NaN) gain comes back as the
  board's gain, made explicit; a limp row (NaN position or ``max_effort`` 0) comes back as an explicit ``stop``.
- A ``ServoState`` without a finite ``position`` or ``velocity`` is refused: every query reply carries both.
- ``mode`` ``brake`` and a nonzero ``d_axis_current`` (heat) are refused: this driver's command set has neither.
- A ``max_effort`` beyond the current the board can sense is refused (the board would clamp it silently), on a
  command and on settings alike (``messages.settings_writes``' rule).
- A limit code (96-105) rides in ``header.meta`` (``messages.to_servo_state``); on a multi-joint state as
  ``"<joint>.limit_code"``.

WHY a codec on top of ``messages`` (Zach, Daily Note 2026-12-10, "Releasing the drivers"): "Our Driver: here you go from
robot_msgs to the vendor types and back again; each robot model has a standard set of msg types you need to support
writing/reading". The ladder's D1 rung (robot_drivers ``ladder.MessageCodec``) runs this round trip on every driver.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from types import MappingProxyType, SimpleNamespace
from typing import Any

import numpy as np
from robot_msgs.control import ServoCommand, ServoSettings, ServoState
from robot_msgs.std import Header

from . import firmware as fw
from . import messages
from .hardware import command_to_python_kwargs, feedback_from_result
from .types import TAU, MoteusCommand, MoteusFeedback

MAKE_POSITION = "make_position"
MAKE_STOP = "make_stop"

# moteus ``Register`` numbers (moteus fw/register.h; the library's ``moteus.Register``), as hardware._register_value.
POSITION, VELOCITY, TORQUE, VOLTAGE, TEMPERATURE, FAULT = 1, 2, 3, 13, 14, 15

# ServoSettings field -> the conf key its value is written to (messages.settings_writes' keys).
SETTINGS_KEYS = {"max_effort": "servo.max_current_A", "max_velocity": "servo.max_velocity",
                 "watchdog_timeout": "servo.default_timeout_s"}
# The board's conf values the conversions read: the current sense for the max_effort refusal.
CONF_KEYS = ("drv8323_conf.csa_gain", "servo.current_sense_ohm", "servo.max_current_A", "servo.max_velocity",
             "servo.default_timeout_s")


def _row(values: Any, index: int) -> float | None:
    return None if values is None else float(np.asarray(values, dtype=float)[index])


def _column(values: Sequence[float | None]) -> np.ndarray | None:
    """One field across the rows: None when no row has it, else NaN where a row lacks it."""
    if all(value is None for value in values):
        return None
    return np.array([math.nan if value is None else value for value in values], dtype=float)


@dataclass(frozen=True)
class MoteusCodec:
    """robot_msgs <-> the moteus library's data for the boards in ``joints`` (joint name -> CAN id)."""

    joints: Mapping[str, int]
    board: fw.ServoConfig
    conf: Mapping[str, float]
    _names: Mapping[int, str] = field(init=False, repr=False)

    def __post_init__(self) -> None:
        joints = {str(name): int(can_id) for name, can_id in self.joints.items()}
        if len(set(joints.values())) != len(joints):
            raise ValueError(f"two joints share a CAN id: {joints}")
        for can_id in joints.values():
            if not 1 <= can_id <= 127:
                raise ValueError(f"CAN id {can_id} is outside moteus' 1-127")
        missing = [key for key in CONF_KEYS if key not in self.conf]
        if missing:
            raise ValueError(f"the board's conf lacks {missing}")
        object.__setattr__(self, "joints", MappingProxyType(joints))
        object.__setattr__(self, "conf", MappingProxyType({key: float(self.conf[key]) for key in CONF_KEYS}))
        object.__setattr__(self, "_names", MappingProxyType({can_id: name for name, can_id in joints.items()}))

    @classmethod
    def for_board(cls, joints: Mapping[str, int], conf: Mapping[str, Any], board: fw.ServoConfig) -> MoteusCodec:
        """Snapshot a board's conf (``MoteusBoard.conf`` or a ``conf get`` dump) and its ``ServoConfig``."""
        return cls(joints, board, {key: float(conf[key]) for key in CONF_KEYS})

    # ------------------------------------------------------------------ the two directions D1 judges

    def to_vendor(self, message: Any) -> Any:
        if isinstance(message, ServoCommand):
            return self.command_to_vendor(message)
        if isinstance(message, ServoState):
            return self.state_to_vendor(message)
        if isinstance(message, ServoSettings):
            return self.settings_to_vendor(message)
        raise TypeError(f"{type(message).__name__} is not a servo message (ServoCommand, ServoState, ServoSettings)")

    def from_vendor(self, vendor: Any, kind: type) -> Any:
        if kind is ServoCommand:
            return self.command_from_vendor(vendor)
        if kind is ServoState:
            return self.state_from_vendor(vendor)
        if kind is ServoSettings:
            return self.settings_from_vendor(vendor)
        raise TypeError(f"{kind.__name__} is not a servo message (ServoCommand, ServoState, ServoSettings)")

    # ------------------------------------------------------------------ ServoCommand <-> make_position / make_stop

    def command_to_vendor(self, command: ServoCommand) -> dict[int, tuple[str, dict[str, Any]]]:
        heat = command.d_axis_current
        if heat is not None and np.any(np.isfinite(np.asarray(heat, dtype=float))):
            raise ValueError("d_axis_current (heat) is not in this driver's command set")
        out: dict[int, tuple[str, dict[str, Any]]] = {}
        for index, name in enumerate(command.name):
            row = ServoCommand(
                name=(name,), position=[_row(command.position, index)],
                **{key: None if getattr(command, key) is None else [_row(getattr(command, key), index)]
                   for key in ("velocity", "feedforward_effort", "stiffness", "damping", "max_effort")},
                mode=None if command.mode is None else (command.mode[index],))
            can_id = self._can_id(name)
            if messages.command_mode(row) == "stop":
                out[can_id] = (MAKE_STOP, {})
                continue
            moteus = messages.to_moteus_command(row, self.board)
            if moteus.maximum_torque_nm is not None:
                self._refuse_unsensable_effort(moteus.maximum_torque_nm)
            out[can_id] = (MAKE_POSITION, command_to_python_kwargs(moteus))
        return out

    def command_from_vendor(self, vendor: Mapping[int, tuple[str, Mapping[str, Any]]]) -> ServoCommand:
        names, rows = [], []
        for can_id, (call, kwargs) in vendor.items():
            names.append(self._name(can_id))
            if call == MAKE_STOP:
                rows.append(None)
            elif call == MAKE_POSITION:
                rows.append(messages.from_moteus_command(names[-1], _moteus_command(kwargs), self.board))
            else:
                raise ValueError(f"CAN id {can_id}: {call!r} is neither {MAKE_POSITION} nor {MAKE_STOP}")
        stops = [row is None for row in rows]
        if all(stops):
            return ServoCommand(name=tuple(names), position=np.full(len(names), math.nan), mode=("stop",) * len(names))

        def column(key: str) -> np.ndarray | None:
            values = [None if row is None else _row(getattr(row, key), 0) for row in rows]
            if key != "max_effort":  # every position row has these; a stop row is NaN
                return np.array([math.nan if value is None else value for value in values])
            return _column(values)

        return ServoCommand(
            name=tuple(names), position=column("position"), velocity=column("velocity"),
            feedforward_effort=column("feedforward_effort"), stiffness=column("stiffness"), damping=column("damping"),
            max_effort=column("max_effort"),
            mode=tuple("stop" if stop else "position" for stop in stops) if any(stops) else None)

    # ------------------------------------------------------------------ ServoState <-> query registers

    def state_to_vendor(self, state: ServoState) -> dict[int, dict[int, float]]:
        out: dict[int, dict[int, float]] = {}
        for index, name in enumerate(state.name):
            position = _row(state.position, index)
            velocity = _row(state.velocity, index)
            for key, value in (("position", position), ("velocity", velocity)):
                if value is None or not math.isfinite(value):
                    raise ValueError(f"{name}: a query reply always carries a finite {key}, got {value}")
            meta = state.header.meta
            limit = meta.get(f"{name}.limit_code") or (meta.get("limit_code") if len(state.name) == 1 else None)
            # WHY field by field, not messages.from_servo_state: a reply simply leaves an unqueried register out
            # (no voltage / temperature key at all), and this covers every joint, not only the first.
            registers = {POSITION: position / TAU, VELOCITY: velocity / TAU}
            for register, key in ((TORQUE, "effort"), (VOLTAGE, "voltage"), (TEMPERATURE, "temperature")):
                value = _row(getattr(state, key), index)
                if value is not None and math.isfinite(value):
                    registers[register] = value
            fault = _row(state.fault, index)
            if fault is not None and math.isfinite(fault) and int(fault):
                registers[FAULT] = int(fault)  # a real fault outranks a limit, as the board's one register
            elif limit:
                registers[FAULT] = int(limit)
            elif fault is not None and math.isfinite(fault):
                registers[FAULT] = 0
            out[self._can_id(name)] = registers
        return out

    def state_from_vendor(self, vendor: Mapping[int, Mapping[int, float]]) -> ServoState:
        names, replies = [], []
        for can_id, registers in vendor.items():
            names.append(self._name(can_id))
            replies.append((feedback_from_result(SimpleNamespace(values=dict(registers)), can_id=can_id), registers))
        meta: dict[str, str] = {}
        faults: list[float | None] = []
        for name, (feedback, registers) in zip(names, replies, strict=True):
            code = None if FAULT not in registers else int(feedback.fault)
            if code in messages.LIMIT_NAMES:
                prefix = "" if len(names) == 1 else f"{name}."
                meta[f"{prefix}limit_code"], meta[f"{prefix}limit"] = str(code), messages.LIMIT_NAMES[code]
                code = 0
            faults.append(code)
        fault = _column(faults)
        return ServoState(
            name=tuple(names), position=np.array([feedback.position_rad for feedback, _ in replies]),
            velocity=np.array([feedback.velocity_rad_s for feedback, _ in replies]),
            effort=_column([feedback.torque_nm if TORQUE in registers else None for feedback, registers in replies]),
            temperature=_column([feedback.temperature_c for feedback, _ in replies]),
            voltage=_column([feedback.voltage_v for feedback, _ in replies]),
            fault=fault if fault is None or np.isnan(fault).any() else fault.astype(int), header=Header(meta=meta))

    # ------------------------------------------------------------------ ServoSettings <-> conf set

    def settings_to_vendor(self, settings: ServoSettings) -> dict[str, float]:
        changes = {name: getattr(settings, name) for name in SETTINGS_KEYS if getattr(settings, name) is not None}
        return messages.settings_writes(changes, self.conf, self.board)

    def settings_from_vendor(self, conf: Mapping[str, float]) -> ServoSettings:
        unknown = sorted(set(conf) - set(SETTINGS_KEYS.values()))
        if unknown:
            raise ValueError(f"conf keys {unknown} are not ServoSettings fields")
        values: dict[str, float] = {}
        if "servo.max_current_A" in conf:
            values["max_effort"] = float(conf["servo.max_current_A"]) * messages.torque_per_amp(self.board)
        if "servo.max_velocity" in conf:
            values["max_velocity"] = float(conf["servo.max_velocity"]) * TAU
        if "servo.default_timeout_s" in conf:
            values["watchdog_timeout"] = float(conf["servo.default_timeout_s"])
        return ServoSettings(**values)

    # ------------------------------------------------------------------ helpers

    def _can_id(self, name: str) -> int:
        if name not in self.joints:
            raise ValueError(f"joint {name!r} has no CAN id here (joints: {sorted(self.joints)})")
        return self.joints[name]

    def _name(self, can_id: int) -> str:
        if can_id not in self._names:
            raise ValueError(f"CAN id {can_id} is no joint here (ids: {sorted(self._names)})")
        return self._names[can_id]

    def _refuse_unsensable_effort(self, effort_nm: float) -> None:
        # WHY the settings rule on a command too: the board clamps a maximum_torque its current sense cannot reach,
        # silently; settings_writes refuses it, and a command is no different.
        messages.settings_writes({"max_effort": effort_nm}, self.conf, self.board)


def standard_samples(codec: MoteusCodec) -> tuple[Any, ...]:
    """One of each SERVO standard message for ``codec``'s first joint, in the canonical shape that round-trips exactly
    (every field set, finite): the ladder's D1 samples. Gains are fractions of the board's, efforts under its sense."""
    joint = next(iter(codec.joints))
    kp, kd = codec.board.kp / TAU, codec.board.kd / TAU
    return (
        ServoCommand(name=(joint,), position=[0.4], velocity=[0.2], feedforward_effort=[0.05],
                     stiffness=[0.5 * kp], damping=[2.0 * kd], max_effort=[0.7]),
        ServoState(name=(joint,), position=[0.3], velocity=[-0.1], effort=[0.02], temperature=[31.5],
                   voltage=[24.1], fault=[0]),
        ServoSettings(max_effort=0.7, max_velocity=250.0 * TAU, watchdog_timeout=0.2),
    )


def _moteus_command(kwargs: Mapping[str, Any]) -> MoteusCommand:
    """``make_position`` kwargs (rev, rev/s) back as the board's SI command: ``command_to_python_kwargs`` inverted."""
    position = float(kwargs.get("position", math.nan))
    return MoteusCommand(
        position_rad=None if math.isnan(position) else position * TAU,
        velocity_rad_s=float(kwargs.get("velocity", 0.0)) * TAU,
        feedforward_torque_nm=float(kwargs.get("feedforward_torque", 0.0)),
        kp_scale=float(kwargs.get("kp_scale", 1.0)), kd_scale=float(kwargs.get("kd_scale", 1.0)),
        ilimit_scale=float(kwargs.get("ilimit_scale", 1.0)), maximum_torque_nm=kwargs.get("maximum_torque"),
        watchdog_timeout_s=kwargs.get("watchdog_timeout"))


def board_feedback(registers: Mapping[int, float]) -> MoteusFeedback:
    """One query reply's registers as the board's SI feedback (``hardware.feedback_from_result``)."""
    return feedback_from_result(SimpleNamespace(values=dict(registers)))


__all__ = ["FAULT", "MAKE_POSITION", "MAKE_STOP", "POSITION", "SETTINGS_KEYS", "TEMPERATURE", "TORQUE", "VELOCITY",
           "VOLTAGE", "MoteusCodec", "board_feedback", "standard_samples"]
