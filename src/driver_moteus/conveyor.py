"""``ConveyorPart``: robot_models' ``CONVEYOR`` outside (belt speed in, travel and speed out, in m and m/s) over one moteus
board in velocity mode, on the firmware twin or on the real board.

    from driver_moteus.conveyor import ConveyorPart
    belt = ConveyorPart("belt")                                  # firmware twin, READ-ONLY (the default)
    belt = ConveyorPart("belt", read_only=False, max_speed_m_s=0.05, max_accel_m_s2=0.5, max_effort_nm=1.0)
    belt.command(ServoCommand(name=("belt",), position=np.array([math.nan]), velocity=np.array([0.02])))
    belt.read()        # JointState: position = travel (m), velocity = speed (m/s), effort = belt drive force (N)

    # tomorrow, the cell's sorting belt (CAN 51 behind its 20:1 gearmotor, fdcanusb 12038DC8):
    belt = ConveyorPart("belt", MoteusConfig(fdcanusb="12038DC8"), backend="real")            # read-only

**One code path for both backends.** The part is ``RealMoteusServoPart``'s machinery (bounded awaits, the query-only
wire, one transaction per cycle, ``close()`` stops what it moved) with a velocity-mode command on top. The firmware-twin
backend is that exact part over ``FirmwareTwinWire``: the frames the twin runs are the frames the metal will get.

**What the part guarantees, on both backends** (the servo part's rules, said for a belt):

- **Read-only by default.** ``command``, ``configure``, ``identify`` and the board's stop are refused, and the wire under
  the part (``QueryOnlyTransport``) refuses every frame that writes a register.
- **Caps are required to command**: ``max_speed_m_s``, ``max_accel_m_s2``, ``max_effort_nm`` (roller-shaft torque, the
  board's output N.m). Never defaulted. A commanded speed above the cap is CLAMPED (``clamps["velocity"]``); the
  acceleration is the cap, run by the board's own trajectory limiter (``accel_limit`` on every frame).
- **Velocity mode only.** A ``ServoCommand`` with a finite position is refused (nothing sent); under the part,
  ``ConveyorGuardTransport`` refuses any frame with a finite position, without an accel / velocity limit inside the caps,
  or outside the servo wire's checks (torque cap, watchdog, ``ilimit_scale`` 0). WHY: a belt has no position window,
  so the servo part's out-of-window clamp becomes "no position target at all".
- **Watchdog on every frame** (0.25 s default, as hyper_rgb's belt and the servo part): a dead host stops the belt; the
  real board's ``servo.timeout_mode = 12`` then holds zero velocity (hyper_rgb belt/README.md, read 2026-11-14).
- **Stop** (``mode=("stop",)``, a NaN-position + max_effort 0, or ``stop()``) ramps the belt to 0 at the accel cap; once
  the belt is still (|v| <= 2 mm/s, hyper_rgb ``stop_velocity_tolerance_mm_s``) it sends the board's stop (limp).
- **A fault stops it.** A reply in fault mode (the board's outputs are already off) LATCHES the fault: the part raises,
  sends no stop (a moteus stop clears the fault code; hyper_rgb belt/real.py's lesson), refuses every command until
  ``clear_fault()``. A watchdog-timeout reply sends the board's stop and raises, as the servo part does.

**Units.** The board reports gearbox-OUTPUT revolutions (``motor_position.rotor_to_output_ratio = 0.05``, the 20:1
gearmotor, read from controller 51 on 2026-11-14). Belt travel is robot_models' conveyor ladder kinematics
(``conveyors/conveyor/models.py``: ``x = theta * drum_radius / gear_ratio``), with ``gear_ratio`` = output revolutions per
roller revolution. ``direction`` +1 means the part's +m is hyper_rgb's +mm: belt-net ``move +N`` moves items toward
arm-base -y (measured 4x on 2026-11-16; memory ``belt-sign-and-items-in-view``).

NOTE for whoever wires robot_components after A75 ("Component abstraction strategy"): a ``ConveyorComponent`` there is
``robot_components.hardware.part_component(ConveyorPart(...))``, exactly as tests/test_conveyor_part.py's D3 test builds it; nothing
in this module imports robot_components or like_keras.
"""

from __future__ import annotations

import asyncio
import math
import time
from dataclasses import replace
from typing import Any

import numpy as np
from robot_models.conveyors.conveyor.models import CoulombViscousConveyor, belt_position, drive_force, motor_angle
from robot_drivers import conveyor as _conveyor
try:  # WHY both (robot_drivers e2af3a7, Settings -> Config): the deployed runner stack has ConveyorConfig, this repo's pinned robot_drivers ConveyorSettings
    from robot_drivers.conveyor import ConveyorConfig  # noqa: E402
except ImportError:  # pragma: no cover - the older pin
    from robot_drivers.conveyor import ConveyorSettings as ConveyorConfig  # noqa: E402
from robot_models.joint_model import RigidJointModel
from robot_msgs.control import ServoCommand
from robot_msgs.sensor import JointState
from robot_msgs.std import Header

from .config import MoteusConfig
from .firmware_twin import MoteusServoTwin, VirtualClock
from .hardware import feedback_from_result
from .part import (DEFAULT_WATCHDOG_TIMEOUT_S, FLOAT32_SLACK, MODE_FAULT, MODE_TIMEOUT, REGISTER_ACCEL_LIMIT,
                   REGISTER_MODE, REGISTER_POSITION, REGISTER_VELOCITY_LIMIT, TAU, CommandGuardTransport,
                   CommandRefusal, RealMoteusServoPart, _backend, _first, _register_values)
from .safety import LIMITER_CODES
from .types import MoteusPidConfig

# ---------------------------------------------------------------------------------------------------- the cell's belt

# The cell's sorting belt as robot_models' conveyor ladder (M2.coulomb_viscous) sees it, at the board's OUTPUT shaft.
# - drum_radius 0.025 m: hyper_rgb belt/belt_config.workstation.json ``roller_diameter_mm: 50.0`` (flagged a placeholder
#   there, but its mm/rev, pi x 50 = 157.08 mm, matched the belt to 2-4 % in four measured belt-net moves on 2026-11-16:
#   +20 -> 19.5, -65 -> 61.7, -45 -> 45.2, +60 -> 59.2 mm; memory belt-sign-and-items-in-view). Calibrate with
#   ``python -m belt calibrate`` (hyper_rgb belt/README.md) and change it here.
# - gear_ratio 1.0: the same config's ``gear_ratio`` (output revolutions per roller revolution; the 20:1 gearbox is
#   already inside the board's rotor_to_output_ratio 0.05).
# - max_belt_speed 0.25 m/s: its ``hard_max_speed_mm_s: 250``.
# - moving_mass 5 kg, coulomb 10 N, viscous 20 N.s/m: ASSUMED (not measured): they only set the twin's load. A real run
#   fits them with robot_models' ``fit_*`` on a ConveyorRecord.
CELL_BELT = CoulombViscousConveyor(drum_radius=0.025, gear_ratio=1.0, moving_mass=5.0, coulomb_friction=10.0,
                                   viscous_friction=20.0, max_belt_speed=0.25)
CELL_BELT_CAN_ID = 51  # hyper_rgb belt_config ``can_id``
CELL_BELT_FDCANUSB = "12038DC8"  # its ``port``: /dev/serial/by-id/usb-mjbots_fdcanusb_12038DC8-if00
STILL_M_S = 0.002  # hyper_rgb ``stop_velocity_tolerance_mm_s: 2.0``


def belt_m_per_rev(belt: Any = CELL_BELT) -> float:
    """Belt travel per board output revolution (m): 2 pi x drum_radius / gear_ratio (0.15708 m for the cell's belt)."""

    return belt_position(belt, TAU)


def reflected_joint_model(belt: Any = CELL_BELT) -> RigidJointModel:
    """The belt's load seen at the board's output shaft (the joint the twin pushes): J = m (r/N)^2, b = c (r/N)^2,
    coulomb = F (r/N). WHY the ladder's own parameters: one description of the belt for the twin and for a later fit."""

    lever = belt.drum_radius / belt.gear_ratio
    return RigidJointModel(inertia_kg_m2=belt.moving_mass * lever ** 2,
                           damping_nm_s_rad=getattr(belt, "viscous_friction", 0.0) * lever ** 2,
                           coulomb_nm=getattr(belt, "coulomb_friction", 0.0) * lever)


# WHY these twin gains: ASSUMED for a 3 g.m^2 load (the real board's gains are read by the read-only run tomorrow and
# belong in this config then). 15 A and 0.05 are controller 51's ``servo.max_current_A`` / ``rotor_to_output_ratio``
# (hyper_rgb belt/README.md, read 2026-11-14); timeout_mode 12 is its ``servo.timeout_mode``.
TWIN_CONFIG = MoteusConfig(max_current_a=15.0, rotor_to_output_ratio=0.05, timeout_mode=12,
                           pid=MoteusPidConfig(kp=20.0, ki=0.0, kd=1.0, ilimit=0.0))


# ---------------------------------------------------------------------------------------------------- the wire


class ConveyorGuardTransport(CommandGuardTransport):
    """The conveyor's wire: a VELOCITY-mode frame (NaN position) inside the caps, or the board's stop; nothing else.

    On top of ``CommandGuardTransport`` (torque cap, watchdog, ``ilimit_scale`` 0, |velocity| <= max, console reads only):
    the position register must be written and NaN, and ``accel_limit`` / ``velocity_limit`` must be written, finite and
    in (0, cap]. WHY at the wire as well as in the part: code that reaches past the part (its ``servo``, a moteus
    Controller on its transport) cannot send a position target or an unlimited ramp to the belt either."""

    def _judge_writes(self, writes: list[Any], data: bytes) -> None:
        values = _register_values(writes)
        if values.get(REGISTER_MODE) not in (None, 0):
            position = values.get(REGISTER_POSITION)
            if position is None or not math.isnan(position):
                raise CommandRefusal(f"refused: a conveyor frame must be velocity mode (a NaN position), got position "
                                     f"{position!r}: {data.hex()}")
            limits = self._limits()
            for register, cap, what in ((REGISTER_ACCEL_LIMIT, limits["accel_limit"], "accel_limit (rev/s^2)"),
                                        (REGISTER_VELOCITY_LIMIT, limits["max_velocity"] / TAU, "velocity_limit (rev/s)")):
                value = values.get(register)
                if value is None or not math.isfinite(value) or value <= 0.0:
                    raise CommandRefusal(f"refused: a conveyor frame without a finite {what} > 0: {data.hex()}")
                if value > cap * (1.0 + FLOAT32_SLACK):
                    raise CommandRefusal(f"refused: {what} {value:g} above the cap {cap:g}: {data.hex()}")
        super()._judge_writes(writes, data)


# ---------------------------------------------------------------------------------------------------- the part


class ConveyorFault(RuntimeError):
    """The belt's board reported a fault; it is latched until ``clear_fault()`` (see the module docstring)."""


class ConveyorPart(RealMoteusServoPart):
    """robot_models' ``Conveyor`` over one moteus board (module docstring). ``backend="firmware_twin"`` (default) or
    ``"real"``; ``read_only=True`` by default on both."""

    settings_type = ConveyorConfig
    command_type = ServoCommand
    UTILITIES = _conveyor.UTILITIES

    def __new__(cls, *args: Any, **options: Any) -> ConveyorPart:
        return object.__new__(cls)

    def __init__(self, name: str, config: MoteusConfig | None = None, *, can_id: int = CELL_BELT_CAN_ID,
                 backend: str = "firmware_twin", belt: Any = CELL_BELT, direction: int = 1, read_only: bool = True,
                 max_speed_m_s: float | None = None, max_accel_m_s2: float | None = None,
                 max_effort_nm: float | None = None, watchdog_timeout_s: float = DEFAULT_WATCHDOG_TIMEOUT_S,
                 period_s: float = 0.01, transport: Any | None = None, clock: Any = time.monotonic,
                 model: Any = None, twin_options: dict[str, Any] | None = None, **real_options: Any) -> None:
        backend = _backend(backend)
        if direction not in (1, -1):
            raise ValueError(f"direction is +1 or -1, got {direction!r}")
        self.belt, self.direction = belt, int(direction)
        self.twin: MoteusServoTwin | None = None
        self.wire: Any = None
        if backend == "firmware_twin":
            if transport is not None:
                raise ValueError("the firmware-twin conveyor builds its own wire; transport= is the real backend's")
            from .twin_wire import FirmwareTwinWire  # noqa: PLC0415

            config = config or TWIN_CONFIG
            # WHY id.id: the part brackets its console reads with ``conf get id.id`` (the servo part's guard against an
            # out-of-step console), so the twin's flash must carry the board's own id, as the real board's does
            config = replace(config, extra={**config.extra, "id.id": can_id})
            self.twin = MoteusServoTwin(config, can_id, clock=VirtualClock(), model=model or reflected_joint_model(belt),
                                        joint_name=name, **(twin_options or {}))
            self.wire = transport = FirmwareTwinWire(self.twin, period_s=period_s)
            clock = self.wire.clock.monotonic
        elif model is not None or twin_options:
            raise ValueError("model= and twin_options= belong to the firmware-twin backend")
        if not read_only:
            # WHY all three required, never defaulted (as the servo part's caps): a part that moves the belt says in
            # the caller's code how fast, how hard and how quickly it may.
            for what, value in (("max_speed_m_s", max_speed_m_s), ("max_accel_m_s2", max_accel_m_s2),
                                ("max_effort_nm", max_effort_nm)):
                if value is None or not math.isfinite(float(value)) or float(value) <= 0.0:
                    raise ValueError(f"a commanding conveyor (read_only=False) needs a finite {what} > 0, got {value!r}")
        self.max_speed = None if read_only else float(max_speed_m_s)
        self.max_accel = None if read_only else float(max_accel_m_s2)
        self._caps = None if read_only else (self.max_speed, self.max_accel)
        super().__init__(name, config, can_id=can_id, period_s=period_s, backend="real", read_only=read_only,
                         transport=transport, max_effort_nm=max_effort_nm,
                         max_velocity_rad_s=None if read_only else motor_angle(belt, self.max_speed),
                         watchdog_timeout_s=watchdog_timeout_s, clock=clock, **real_options)
        self.simulated = backend == "firmware_twin"
        if not read_only:
            from .driver import MoteusServo  # noqa: PLC0415

            self.servo = MoteusServo(self._config, can_id, transport=ConveyorGuardTransport(self._adapter, self._wire_limits))
        self.fault_latched = 0
        self.speed_goal = 0.0  # m/s, the speed the last command asked for (after the clamp)
        self._last_feedback: Any = None
        self.clamps["accel"] = 0

    # ---- units
    def _rad(self, metres: float) -> float:
        """Belt metres (this part's sign) -> board output radians."""

        return self.direction * motor_angle(self.belt, metres)

    def _metres(self, radians: float) -> float:
        return self.direction * belt_position(self.belt, radians)

    @property
    def m_per_rev(self) -> float:
        return belt_m_per_rev(self.belt)

    def _wire_limits(self) -> dict[str, Any]:
        limits = super()._wire_limits()
        limits["position_window"] = None
        limits["accel_limit"] = None if self.max_accel is None else self.max_accel / self.m_per_rev
        return limits

    # ---- the stream
    def _reply(self) -> Any:
        """This cycle's reply: the command's own (one transaction per cycle), else one bounded query."""

        from .hardware import MoteusCommunicationError  # noqa: PLC0415

        cycle, self._cycle = self._cycle, None
        if cycle is not None and cycle[0] == "reply":
            return cycle[1]
        if cycle is not None:
            raise MoteusCommunicationError(f"CAN {self._can_id}: no reply to this cycle's frame (lost, counted)")
        if self.read_only or not self.commanded:
            return self._run(self._query(lambda controller: controller.make_query()))
        reply = self._run(self._send_once(lambda controller: controller.make_query(), self.period_s))
        if reply is None:
            self.lost_replies += 1
            raise MoteusCommunicationError(f"CAN {self._can_id} did not answer a query within one period (lost)")
        return reply

    def _read(self) -> JointState:
        feedback = feedback_from_result(self._reply(), can_id=self._can_id)
        self._last_feedback = feedback
        if feedback.mode == MODE_FAULT and feedback.fault:
            self.fault_latched = self.fault_latched or int(feedback.fault)
        self._seq += 1
        code = int(feedback.fault or 0)
        meta = {"mode": str(feedback.mode), "fault": str(0 if code in LIMITER_CODES else code),
                "fault_latched": str(self.fault_latched), "torque_nm": f"{feedback.torque_nm:.6g}",
                "m_per_rev": f"{self.m_per_rev:.9g}"}
        if code in LIMITER_CODES:
            meta["limit_code"] = str(code)
        for key, value in (("temperature_c", feedback.temperature_c), ("voltage_v", feedback.voltage_v)):
            if value is not None:
                meta[key] = f"{value:.6g}"
        force = self.direction * drive_force(self.belt, feedback.torque_nm)
        return JointState(name=(self.name,), position=np.array([self._metres(feedback.position_rad)]),
                          velocity=np.array([self._metres(feedback.velocity_rad_s)]), effort=np.array([force]),
                          header=Header(stamp=self._clock(), meta=meta))

    # ---- commands
    def _command(self, command: ServoCommand) -> None:
        if self.read_only:
            raise ValueError(f"{self.name!r} is read-only: command refused, nothing sent")
        if self.fault_latched:
            raise ConveyorFault(f"{self.name!r}: fault {self.fault_latched} latched: command refused, nothing sent "
                                "(look at the belt, then clear_fault())")
        mode = command.mode[0] if command.mode is not None else "position"
        if mode not in ("position", "stop"):
            raise ValueError(f"{self.name!r}: mode {mode!r} refused (a conveyor takes a speed or a stop), nothing sent")
        if mode == "position" and math.isfinite(_first(command.position)):
            raise ValueError(f"{self.name!r}: a position target refused, nothing sent: a conveyor runs in velocity mode "
                             "only (position NaN, velocity m/s)")
        if mode == "stop" or _first(command.max_effort) == 0.0:
            self._stop_belt()
            return
        speed = _first(command.velocity, 0.0)
        if abs(speed) > self.max_speed:
            speed = math.copysign(self.max_speed, speed)
            self.clamps["velocity"] += 1
        force = _first(command.max_effort)
        cap = self.max_effort
        if math.isfinite(force) and force > 0.0:
            # ServoCommand.max_effort for a belt is a drive force (N): the roller-shaft torque that makes it
            asked = force * self.belt.drum_radius / self.belt.gear_ratio
            if asked > cap:
                self.clamps["effort"] += 1
            cap = min(cap, asked)
        self._send_speed(speed, cap)

    def _send_speed(self, speed_m_s: float, cap_nm: float) -> None:
        board = self._board_limits()
        self._check_caps(board)
        now = self._clock()
        if self._last_sent_at is not None:
            gap = now - self._last_sent_at
            self.worst_gap_s = max(self.worst_gap_s, gap)
            if self.max_command_gap_s is not None and gap > self.max_command_gap_s:
                self.stop()
                raise RuntimeError(f"{self.name!r}: late: {gap:.3f} s since the last frame > {self.max_command_gap_s:g} s: "
                                   "sent the board's stop")
        kwargs = {"position": math.nan, "velocity": self._rad(speed_m_s) / TAU, "maximum_torque": cap_nm,
                  "watchdog_timeout": self.watchdog_timeout, "accel_limit": self.max_accel / self.m_per_rev,
                  "velocity_limit": self.max_speed / self.m_per_rev, "ilimit_scale": 0.0, "query": True}
        reply = self._run(self._send_once(lambda controller: controller.make_position(**kwargs), self.period_s))
        self.commanded, self.last_sent, self._last_sent_at = True, dict(kwargs), now
        self.speed_goal = speed_m_s
        if reply is None:
            self.lost_replies += 1
            self._cycle = ("lost", None)
            return
        self._cycle = ("reply", reply)
        feedback = feedback_from_result(reply, can_id=self._can_id)
        self._last_feedback = feedback
        if feedback.mode == MODE_FAULT or (feedback.fault and feedback.fault not in LIMITER_CODES):
            # WHY no stop: in fault the board's outputs are already off (the belt coasts to rest), and a moteus stop
            # would clear the fault code a person needs to read (hyper_rgb belt/real.py, BeltFault).
            self.fault_latched = int(feedback.fault or MODE_FAULT)
            raise ConveyorFault(f"{self.name!r}: board fault {self.fault_latched} (mode {feedback.mode}): outputs off, "
                                "fault latched, no stop sent; clear_fault() after looking at the belt")
        if feedback.mode == MODE_TIMEOUT:
            self.stop()
            raise RuntimeError(f"{self.name!r}: the board's watchdog expired (mode {feedback.mode}): sent the board's stop")

    def _still(self) -> bool:
        feedback = self._last_feedback
        return feedback is not None and abs(self._metres(feedback.velocity_rad_s)) <= STILL_M_S

    def _stop_belt(self) -> None:
        """A stop: ramp to 0 at the accel cap while the belt moves, then the board's stop (limp) once it is still."""

        if self.commanded and self.speed_goal == 0.0 and self._still():
            self.stop()
            self._cycle = None
            return
        if not self.commanded and self._still():
            self.stop()
            return
        self._send_speed(0.0, self.max_effort)

    def stop(self) -> None:
        super().stop()
        self.speed_goal = 0.0
        self.commanded = False

    def clear_fault(self) -> None:
        """A person has looked at the belt: the board's stop clears its latched fault; the part takes commands again."""

        if self.read_only:
            raise ValueError(f"{self.name!r} is read-only: clear_fault refused, nothing sent")
        self._run(self._query(lambda controller: controller.make_stop(query=True)))
        self.stop_sent += 1
        self.fault_latched = 0
        self._last_target = self._last_sent_at = None
        self._cycle, self.commanded, self.speed_goal = None, False, 0.0

    # ---- settings
    def _settings(self) -> ConveyorConfig:
        if self.read_only:
            board = self.board_settings()
            return ConveyorConfig(max_speed=belt_position(self.belt, board.max_velocity))
        return ConveyorConfig(max_speed=self.max_speed, acceleration=self.max_accel)

    def _apply(self, changes: dict[str, Any]) -> None:
        if self.read_only:
            raise ValueError(f"{self.name!r} is read-only: configure refused, nothing sent")
        hard_speed, hard_accel = self._caps
        for name, value, hard in (("max_speed", changes.get("max_speed"), hard_speed),
                                  ("acceleration", changes.get("acceleration"), hard_accel)):
            if value is None:
                continue
            value = float(value)
            if not math.isfinite(value) or value <= 0.0 or value > hard * (1.0 + FLOAT32_SLACK):
                # WHY at most the constructor's caps: configure may slow the belt down, never past what the caller's
                # code allowed when it built the part
                raise ValueError(f"{self.name!r}: {name} {value!r} must be in (0, {hard:g}] (the part's cap)")
        if "max_speed" in changes:
            self.max_speed = float(changes["max_speed"])
            self.max_velocity = motor_angle(self.belt, self.max_speed)
        if "acceleration" in changes:
            self.max_accel = float(changes["acceleration"])

    # ---- utilities
    def utilities(self) -> tuple[Any, ...]:
        # WHY identify (a jog) only on the twin: on the metal a motion is a command the caller plans, not a utility.
        return tuple(utility for utility in self.UTILITIES if utility.name != "identify" or self.simulated)

    def _identify(self) -> dict[str, Any]:
        if self.read_only or not self.simulated:
            what = "is read-only" if self.read_only else "offers no identify on the real board"
            raise ValueError(f"{self.name!r} {what}: identify (a jog) refused, nothing sent")
        start = float(self.read().position[0])
        jog = ServoCommand(name=(self.name,), position=np.array([math.nan]), velocity=np.array([min(0.02, self.max_speed)]))
        stop = ServoCommand(name=(self.name,), position=np.array([math.nan]), mode=("stop",))
        for command, seconds in ((jog, 1.0), (stop, 0.5)):
            for _ in range(int(round(seconds / self.period_s))):
                self.command(command)
                self.read()
        return {"travel_m": round(float(self.read().position[0]) - start, 6)}

    def _check_comms(self) -> dict[str, Any]:
        if not self.simulated:
            return super()._check_comms()
        started = time.perf_counter()
        self.read()
        return {"read_ms": round((time.perf_counter() - started) * 1e3, 3), "can_id": self._can_id}

    def _reset(self) -> None:
        if self._loop.is_closed():
            self._loop = asyncio.new_event_loop()
        if self.fault_latched:
            self.commanded = False  # WHY: a latched fault is a person's to clear, never a reset's
        super()._reset()
        self.speed_goal, self._cycle = 0.0, None
        if self._caps is not None:
            self.max_speed, self.max_accel = self._caps
            self.max_velocity = motor_angle(self.belt, self.max_speed)

    def _close(self) -> None:
        if self.fault_latched:
            self.commanded = False  # WHY: no stop on close either; it would clear the fault code (see _send_speed)
        super()._close()


__all__ = ["CELL_BELT", "CELL_BELT_CAN_ID", "CELL_BELT_FDCANUSB", "ConveyorFault", "ConveyorGuardTransport",
           "ConveyorPart", "STILL_M_S", "TWIN_CONFIG", "belt_m_per_rev", "reflected_joint_model"]
