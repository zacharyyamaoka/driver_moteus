"""``MoteusServoPart``: robot_models' ``Servo`` outside (synchronous, robot_msgs in and out) over the moteus twin.

    from driver_moteus.part import MoteusServoPart
    servo = MoteusServoPart("hinge")                     # a MoteusServoTwin on a virtual clock
    servo.command(ServoCommand(name=("hinge",), position=np.array([0.1])))   # one period_s of board + plant
    servo.read()                                          # ServoState: position, velocity, effort, fault, ...

It is how this driver joins robot_models' conformance grid (``robot_models.interfaces.conformance``, the ``SERVO``
contract). Needs the ``robot-models`` extra (robot_models + robot_msgs); the driver itself does not.

The mapping, and the two places the shapes do not line up on their own (both handled here, written down in
docs/explanation/robot-models.md):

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
"""

from __future__ import annotations

import asyncio
import copy
import math
from typing import Any

import numpy as np
from robot_models.interfaces import servo as _servo
from robot_models.interfaces.base import ActuatorBase, wiggle
from robot_msgs.control import ServoCommand, ServoSettings, ServoState
from robot_msgs.std import Header

from . import firmware as fw
from .config import MoteusConfig
from .firmware_twin import MoteusServoTwin, VirtualClock
from .types import TAU, MoteusCommand

MODE_FAULT = 1


def _first(values: Any, default: float = math.nan) -> float:
    return default if values is None else float(np.asarray(values, dtype=float)[0])


class MoteusServoPart(ActuatorBase):
    settings_type = ServoSettings
    command_type = ServoCommand
    UTILITIES = _servo.UTILITIES

    def __init__(self, name: str, config: MoteusConfig | None = None, *, can_id: int = 1, period_s: float = 0.01,
                 **twin_options: Any) -> None:
        super().__init__(name)
        self.period_s = float(period_s)
        self._config, self._can_id, self._twin_options = config, can_id, dict(twin_options)
        self._loop = asyncio.new_event_loop()
        self._build()

    def _build(self) -> None:
        options = dict(self._twin_options)
        if "plant" in options:
            # WHY a copy per build: reset must bring the joint back where it started, and a plant is mutable.
            options["plant"] = copy.deepcopy(options["plant"])
        self.clock = options.pop("clock", None) or VirtualClock()
        self.twin = MoteusServoTwin(self._config, self._can_id, clock=self.clock, **options)
        self._seq = 0

    def _run(self, coroutine: Any) -> Any:
        return self._loop.run_until_complete(coroutine)

    # ---- the stream
    def _read(self) -> ServoState:
        feedback = self._run(self.twin.query())
        self._seq += 1
        return ServoState(name=(self.name,), position=np.array([feedback.position_rad]),
                          velocity=np.array([feedback.velocity_rad_s]), effort=np.array([feedback.torque_nm]),
                          temperature=np.array([feedback.temperature_c]), voltage=np.array([feedback.voltage_v]),
                          fault=np.array([feedback.fault]), seq=self._seq,
                          header=Header(stamp=self.clock.monotonic()))

    def _command(self, command: ServoCommand) -> None:
        mode = command.mode[0] if command.mode is not None else "position"
        if mode == "stop":
            self._run(self.twin.stop())
        elif mode == "position":
            self._run(self.twin.cycle(self._moteus_command(command)))
        else:
            raise ValueError(f"{self.name!r}: mode {mode!r} is not in this driver's command set (position, stop)")
        self.clock.advance(self.period_s)

    def _moteus_command(self, command: ServoCommand) -> MoteusCommand:
        config = self.twin.board.config
        position = _first(command.position)
        stiffness, damping = _first(command.stiffness), _first(command.damping)
        max_effort = _first(command.max_effort)
        return MoteusCommand.combined(
            position_rad=position if math.isfinite(position) else None,
            velocity_rad_s=_first(command.velocity, 0.0),
            feedforward_torque_nm=_first(command.feedforward_effort, 0.0),
            # WHY scales: moteus takes per-command gains only as kp/kd scales of servo.pid_position.kp/kd (per rev).
            kp_scale=stiffness / (config.kp / TAU) if math.isfinite(stiffness) and config.kp else 1.0,
            kd_scale=damping / (config.kd / TAU) if math.isfinite(damping) and config.kd else 1.0,
            maximum_torque_nm=max_effort if math.isfinite(max_effort) and max_effort > 0 else None,
        )

    # ---- settings
    def _torque_per_amp(self) -> float:
        config = self.twin.board.config
        return config.torque_constant / config.rotor_to_output_ratio

    def _settings(self) -> ServoSettings:
        board = self.twin.board
        return ServoSettings(max_effort=float(board.conf["servo.max_current_A"]) * self._torque_per_amp(),
                             max_velocity=float(board.conf["servo.max_velocity"]) * TAU,
                             watchdog_timeout=float(board.conf["servo.default_timeout_s"]))

    def _apply(self, changes: dict[str, Any]) -> None:
        board = self.twin.board
        if "max_effort" in changes:
            current = changes["max_effort"] / self._torque_per_amp()
            gain = float(board.conf["drv8323_conf.csa_gain"])
            sensable = fw.SENSABLE_CURRENT_MARGIN * (0.5 * (3.3 - 0.5) / gain) / float(board.conf["servo.current_sense_ohm"])
            if current > sensable:
                raise ValueError(f"{self.name!r}: max_effort {changes['max_effort']:g} N.m needs {current:g} A; the board "
                                 f"senses at most {sensable:g} A (it would clamp it silently)")
        writes = {"max_effort": ("servo.max_current_A", lambda v: v / self._torque_per_amp()),
                  "max_velocity": ("servo.max_velocity", lambda v: v / TAU),
                  "watchdog_timeout": ("servo.default_timeout_s", lambda v: v)}
        for name, value in changes.items():
            key, convert = writes[name]
            self._run(self.twin.conf_set(key, convert(float(value))))

    # ---- utilities
    def _reset(self) -> None:
        self.twin.close()
        self._build()

    def _identify(self) -> dict[str, Any]:
        return wiggle(self, amplitude_rad=math.radians(5.0), cycles=3, hz=1.0, period_s=self.period_s)

    def _close(self) -> None:
        self.twin.close()


__all__ = ["MoteusServoPart"]
