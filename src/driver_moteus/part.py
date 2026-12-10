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
"""

from __future__ import annotations

import asyncio
import math
from typing import Any

from robot_models.interfaces import servo as _servo
from robot_models.interfaces.base import ActuatorBase, wiggle
from robot_models.joint_model import JointSnapshot, restore_joint, snapshot_joint
from robot_msgs.control import ServoCommand, ServoSettings, ServoState

from . import messages
from .config import MoteusConfig
from .firmware_twin import MoteusServoTwin, VirtualClock

MODE_FAULT = 1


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


__all__ = ["MoteusServoPart"]
