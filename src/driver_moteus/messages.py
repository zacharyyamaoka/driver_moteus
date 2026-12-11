"""The contract as data: robot_msgs' servo messages <-> the board's own types, as pure functions.

    from robot_msgs.control import ServoCommand
    from driver_moteus.messages import to_moteus_command, to_servo_state

    moteus_command = to_moteus_command(ServoCommand(name=("hinge",), position=np.array([0.1])), board_config)
    state = to_servo_state("hinge", feedback, seq=1, stamp=0.01)

The types a servo driver accepts and produces are robot_msgs' (``ServoCommand``, ``ServoState``, ``ServoSettings``:
robot_models' ``SERVO`` contract), never redefined here; the board's are this package's frozen ``MoteusCommand`` /
``MoteusFeedback`` and the firmware's ``ServoConfig``. Every function here is pure (Zach, 2026-12-10: "the contract
than is just like the data types that the driver needs to accept and produce"). ``part.MoteusServoPart`` and the
success ladder's D1 rung are built on them.

Where the shapes do not line up on their own (docs/explanation/robot-models.md):

- ``stiffness`` / ``damping`` (N.m/rad, N.m.s/rad) become kp/kd *scales* of the board's gains: moteus has no absolute
  per-command gains. Back from the board they are those scales times the board's gains.
- ``ServoState`` has no mode register: ``from_servo_state`` reads mode back as 0 (unknown); ``fault`` carries it.
- A limp (position-mode command with a non-finite position, or a ``max_effort`` of 0: robot_msgs' JointCommandController
  sends limp as position NaN, cap 0) is the board's stop: ``command_mode`` says ``"stop"`` for it.
- The board's FAULT register shows limit codes 96-105 ("presented while in a control mode if some factor is limiting
  the total output", moteus ``fw/error.h``) beside real faults. ``fault`` carries only real faults (robot_msgs: any
  nonzero fault ends a sequence); a limit goes to ``header.meta`` as ``limit_code`` (``"102"``) and ``limit``
  (``"kLimitMaxTorque"``), and ``from_servo_state`` puts it back in the register.
- ``ServoSettings.max_effort`` is ``servo.max_current_A`` x Kt / ``rotor_to_output_ratio``; ``max_velocity`` is
  ``servo.max_velocity`` (rev/s) in rad/s; ``watchdog_timeout`` is ``servo.default_timeout_s``.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from typing import Any

import numpy as np
from robot_msgs.control import ServoCommand, ServoSettings, ServoState
from robot_msgs.std import Header

from . import firmware as fw
from .safety import LIMITER_CODES
from .types import TAU, MoteusCommand, MoteusFeedback

MOTEUS_MODES = ("position", "stop")
# moteus ``fw/error.h`` (v1.0.0 l.59-68; mjbots/moteus main the same, 2026-12-10, plus 106
# kLimitFetJunctionTemperature, which v1.0.0 lacks): codes a control mode shows while a limit acts, not faults.
LIMIT_NAMES = {
    96: "kLimitMaxVelocity",  # servo.max_velocity
    97: "kLimitMaxPower",  # servo.max_power_W
    98: "kLimitMaxVoltage",
    99: "kLimitMaxCurrent",  # servo.max_current_A
    100: "kLimitFetTemperature",  # servo.fault_temperature
    101: "kLimitMotorTemperature",  # servo.motor_fault_temperature
    102: "kLimitMaxTorque",  # the command's maximum_torque
    103: "kLimitPositionBounds",  # servopos.position_min / position_max
    104: "kLimitFluxBraking",
    105: "kLimitFieldWeakening",
}
assert set(LIMIT_NAMES) == set(LIMITER_CODES)


def _first(values: Any, default: float = math.nan) -> float:
    return default if values is None else float(np.asarray(values, dtype=float)[0])


def command_mode(command: ServoCommand) -> str:
    """``"position"`` or ``"stop"``; ValueError for a mode this driver's command set lacks (``brake``, ...).

    A position command that is limp (a non-finite position, or a ``max_effort`` of 0) is ``"stop"``.
    WHY (Milestone 2, 2026-12-10): the real commanding part already sends the board's stop for exactly these (part.py,
    fail closed); the firmware-twin part held a NaN position at zero velocity and read a cap of 0 as "no cap", so a
    limp release held a pendulum still at full torque. One rule here makes both backends the same.
    """

    mode = command.mode[0] if command.mode is not None else "position"
    if mode not in MOTEUS_MODES:
        raise ValueError(f"mode {mode!r} is not in this driver's command set {MOTEUS_MODES}")
    if mode == "position" and (not math.isfinite(_first(command.position)) or _first(command.max_effort) == 0.0):
        return "stop"
    return mode


def to_moteus_command(command: ServoCommand, board: fw.ServoConfig) -> MoteusCommand:
    """A position-mode ``ServoCommand`` (one joint) as the board's command, its gains as scales of ``board``'s."""

    if command_mode(command) != "position":
        raise ValueError("a stop is not a MoteusCommand: send the board's stop")
    position = _first(command.position)
    stiffness, damping = _first(command.stiffness), _first(command.damping)
    max_effort = _first(command.max_effort)
    return MoteusCommand.combined(
        position_rad=position if math.isfinite(position) else None,
        velocity_rad_s=_first(command.velocity, 0.0),
        feedforward_torque_nm=_first(command.feedforward_effort, 0.0),
        # WHY scales: moteus takes per-command gains only as kp/kd scales of servo.pid_position.kp/kd (per rev).
        kp_scale=stiffness / (board.kp / TAU) if math.isfinite(stiffness) and board.kp else 1.0,
        kd_scale=damping / (board.kd / TAU) if math.isfinite(damping) and board.kd else 1.0,
        maximum_torque_nm=max_effort if math.isfinite(max_effort) and max_effort > 0 else None,
    )


def from_moteus_command(name: str, command: MoteusCommand, board: fw.ServoConfig) -> ServoCommand:
    """The board's position command back as a ``ServoCommand`` (absolute gains = scale x the board's gains)."""

    position = command.position_rad if command.position_rad is not None else math.nan
    kp_scale = command.kp_scale if command.kp_scale is not None else 1.0
    kd_scale = command.kd_scale if command.kd_scale is not None else 1.0
    return ServoCommand(
        name=(name,), position=np.array([position]), velocity=np.array([command.velocity_rad_s or 0.0]),
        feedforward_effort=np.array([command.feedforward_torque_nm or 0.0]),
        stiffness=np.array([kp_scale * board.kp / TAU]), damping=np.array([kd_scale * board.kd / TAU]),
        max_effort=None if command.maximum_torque_nm is None else np.array([command.maximum_torque_nm]))


def to_servo_state(name: str, feedback: MoteusFeedback, *, seq: int = 0, stamp: float = 0.0) -> ServoState:
    """The board's reply as a ``ServoState``: a limit code (96-105) goes to ``header.meta``, never to ``fault``."""

    code = int(feedback.fault)
    limited = code in LIMIT_NAMES
    meta = {"limit_code": str(code), "limit": LIMIT_NAMES[code]} if limited else {}
    return ServoState(name=(name,), position=np.array([feedback.position_rad]),
                      velocity=np.array([feedback.velocity_rad_s]), effort=np.array([feedback.torque_nm]),
                      temperature=np.array([feedback.temperature_c]), voltage=np.array([feedback.voltage_v]),
                      fault=np.array([0 if limited else code]), seq=seq, header=Header(stamp=stamp, meta=meta))


def limit_code(state: ServoState) -> int:
    """The limit the board reported active in ``state`` (96-105, ``LIMIT_NAMES``), or 0 for none."""

    return int(state.header.meta.get("limit_code", "0"))


def from_servo_state(state: ServoState) -> MoteusFeedback:
    """The first joint of a ``ServoState`` as the board's feedback (mode 0: a ServoState carries no mode); a limit in
    ``header.meta`` goes back into the fault register, where the board reports it."""

    fault = int(_first(state.fault, 0.0)) or limit_code(state)
    return MoteusFeedback(position_rad=_first(state.position), velocity_rad_s=_first(state.velocity, 0.0),
                          torque_nm=_first(state.effort, 0.0), mode=0, fault=fault,
                          voltage_v=_reading(state.voltage), temperature_c=_reading(state.temperature))


def _reading(values: Any) -> float | None:
    """An optional register: None when the state carries no reading. WHY: MoteusFeedback's None means "not queried"
    and it refuses NaN, so a ServoState without voltage/temperature must not become NaN (D1 codec lane, 2026-12-10)."""

    return None if values is None else _first(values)


def torque_per_amp(board: fw.ServoConfig) -> float:
    return board.torque_constant / board.rotor_to_output_ratio


def servo_settings(conf: Mapping[str, float], board: fw.ServoConfig) -> ServoSettings:
    """``ServoSettings`` from the board's config values (``conf get``) and its derived ``ServoConfig``."""

    return ServoSettings(max_effort=float(conf["servo.max_current_A"]) * torque_per_amp(board),
                         max_velocity=float(conf["servo.max_velocity"]) * TAU,
                         watchdog_timeout=float(conf["servo.default_timeout_s"]))


def settings_writes(changes: Mapping[str, float], conf: Mapping[str, float], board: fw.ServoConfig) -> dict[str, float]:
    """The ``conf set`` lines (key -> value) that make the board's settings ``changes``.

    WHY a refusal the board never makes: the board clamps ``max_current_A`` to the current it can sense, silently
    (conf_table.py); this contract refuses that instead, so a caller never believes in effort it does not have.
    """

    writes: dict[str, float] = {}
    for name, value in changes.items():
        value = float(value)
        if name == "max_effort":
            current = value / torque_per_amp(board)
            gain = float(conf["drv8323_conf.csa_gain"])
            sensable = fw.SENSABLE_CURRENT_MARGIN * (0.5 * (3.3 - 0.5) / gain) / float(conf["servo.current_sense_ohm"])
            if current > sensable:
                raise ValueError(f"max_effort {value:g} N.m needs {current:g} A; the board senses at most "
                                 f"{sensable:g} A (it would clamp it silently)")
            writes["servo.max_current_A"] = current
        elif name == "max_velocity":
            writes["servo.max_velocity"] = value / TAU
        elif name == "watchdog_timeout":
            writes["servo.default_timeout_s"] = value
        else:
            raise KeyError(f"{name!r} is not a ServoSettings field")
    return writes


__all__ = ["LIMIT_NAMES", "MOTEUS_MODES", "command_mode", "from_moteus_command", "from_servo_state", "limit_code",
           "servo_settings",
           "settings_writes", "to_moteus_command", "to_servo_state", "torque_per_amp"]
