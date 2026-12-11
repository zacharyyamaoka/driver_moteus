"""``MoteusBoard``: one simulated moteus controller board, the firmware's side of the twin.

It holds what a real board holds and answers the way it answers:

- **the config table** (``conf_table.ConfTable``, seeded from a real board's dump): ``conf get / set / enumerate``
  with the board's own ``OK`` / ``ERR`` lines; after every accepted set the group's update callback runs
  (``BldcServo::UpdateConfig``: ``pwm_rate_hz`` and ``max_current_A`` clamped and written back), and the new value
  is what the next tick reads, so a change takes effect on the next command. ``conf write`` saves to its flash.
- **the mode machine**: STOPPED (0) at power-up; a position command enters POSITION (10) unless the start is outside
  ``servopos`` bounds (FAULT 1, ``kStartOutsideLimit`` 39) or the bounds are invalid (``kInvalidLimits`` 48); a
  command the firmware refuses faults with its code (``kBemfFeedforwardNoAccelLimit`` 47); the watchdog
  (``servo.default_timeout_s`` or the command's) enters POSITION_TIMEOUT (11), left only by a stop; over/under
  voltage (34/40) and over-temperature (38) fault; FAULT is left only by a stop; a ``motor_position.*`` change while
  controlling faults ``kConfigChanged`` (41), as the encoder epoch check does.
- **the fault register**: 0 while healthy; in a control mode, the limiter acting this tick (96-103); in FAULT, the
  fault's code.
- **one control tick** (``tick``): ``firmware.position_common`` with the latched command, the timeout action of
  ``servo.timeout_mode`` (0 stopped, 10 decelerate and hold, 12 zero velocity, 15 brake), or zero torque.

Units at its edge: output radians and N.m (``MoteusCommand`` / ``MoteusFeedback``); inside, output revolutions as on
the board.

Not modelled (each a documented edge, see firmware.py): enabling/calibration ticks, the d axis, power and voltage
limits, the current loop, the encoder PLL. Brake mode (15) is the phase-short damping ``-Kt^2 / R x speed`` (rotor
side), an approximation: the board's brake current also depends on inductance and back-EMF shape.
"""

from __future__ import annotations

import copy
import math
from collections import deque
from dataclasses import dataclass
from pathlib import Path

from . import firmware as fw
from .conf_table import ConfError, ConfTable
from .types import TAU, MoteusCommand

CONTROL_MODES = (fw.MODE_POSITION, fw.MODE_POSITION_TIMEOUT, fw.MODE_ZERO_VELOCITY, fw.MODE_BRAKE)


@dataclass(frozen=True)
class BoardTick:
    """What one tick produced: the torque the board drives (output N.m) and the registers a query would read."""

    torque_nm: float
    mode: int
    fault: int
    control_position_rad: float | None
    control_velocity_rad_s: float | None


class MoteusBoard:
    """One simulated moteus: config table, mode machine, fault register, position loop; no physics model."""

    def __init__(self, image: str | Path | ConfTable | None = None, *, bus_voltage_v: float = 24.0,
                 temperature_c: float = 30.0, csa_gain: float | None = None):
        self.conf = image if isinstance(image, ConfTable) else ConfTable.from_image(image)
        self.bus_voltage_v = float(bus_voltage_v)
        self.temperature_c = float(temperature_c)
        self._csa_gain = csa_gain
        self.status = fw.Status()
        self._command: fw.Command | None = None
        self._last_moteus_command: MoteusCommand | None = None
        # WHY a queue (one entry per received frame, each seen by at least one tick): on the real board frames are
        # milliseconds apart and the ISR runs every 33 us, so a stop followed by a command is never merged into one;
        # on a virtual clock they can arrive with no time between them.
        self._pending: deque[fw.Command] = deque()
        self._update_config()

    # ------------------------------------------------------------------ config (the console)

    def _f(self, key: str) -> float:
        return float(self.conf[key])

    def _update_config(self) -> None:
        """``BldcServo::UpdateConfig``: clamp what it clamps (writing it back), then snapshot what a tick reads."""

        # WHY [15000, 60000] even (RateConfig): the board's PWM timer; written back so ``conf get`` shows it.
        pwm = int(self.conf["servo.pwm_rate_hz"])
        pwm = (max(15000, min(60000, pwm)) // 2) * 2
        self.conf.store("servo.pwm_rate_hz", pwm)
        # MotorPosition::UpdateConfig normalizes the stored sign, including zero, before the encoder uses it.
        self.output_sign = 1
        if "motor_position.output.sign" in self.conf:
            self.output_sign = 1 if self._f("motor_position.output.sign") >= 0 else -1
            self.conf.store("motor_position.output.sign", self.output_sign)
        int_rate_hz = pwm // 2 if pwm > 30000 else pwm
        # WHY the sense limit (UpdateConfig): the drv8323 reads +-0.5 x 2.8 V / gain across the shunt.
        csa_gain = self._csa_gain if self._csa_gain is not None else (
            float(self.conf["drv8323_conf.csa_gain"]) if "drv8323_conf.csa_gain" in self.conf else math.nan)
        max_current = self._f("servo.max_current_A")
        if math.isfinite(csa_gain) and csa_gain > 0.0 and self._f("servo.current_sense_ohm") > 0.0:
            sensable = fw.SENSABLE_CURRENT_MARGIN * (0.5 * (3.3 - 0.5) / csa_gain) / self._f("servo.current_sense_ohm")
            if max_current > sensable:
                max_current = sensable
                self.conf.store("servo.max_current_A", max_current)
        kv = self._f("motor.Kv") if "motor.Kv" in self.conf else 0.0
        ratio = self._f("motor_position.rotor_to_output_ratio")
        self.config = fw.ServoConfig(
            period_s=1.0 / int_rate_hz,
            kp=self._f("servo.pid_position.kp"), ki=self._f("servo.pid_position.ki"),
            kd=self._f("servo.pid_position.kd"), iratelimit=self._f("servo.pid_position.iratelimit"),
            ilimit=self._f("servo.pid_position.ilimit"),
            max_desired_rate=self._f("servo.pid_position.max_desired_rate"),
            sign=self._f("servo.pid_position.sign"),
            velocity_threshold=self._f("servo.velocity_threshold"),
            velocity_zero_capture_threshold=self._f("servo.velocity_zero_capture_threshold"),
            default_velocity_limit=self._f("servo.default_velocity_limit"),
            default_accel_limit=self._f("servo.default_accel_limit"),
            default_timeout_s=self._f("servo.default_timeout_s"),
            timeout_max_torque_nm=self._f("servo.timeout_max_torque_Nm"),
            timeout_mode=int(self.conf["servo.timeout_mode"]),
            max_velocity=self._f("servo.max_velocity"), max_velocity_derate=self._f("servo.max_velocity_derate"),
            max_current_a=max_current, derate_current_a=self._f("servo.derate_current_A"),
            fault_temperature=self._f("servo.fault_temperature"),
            temperature_margin=self._f("servo.temperature_margin"), max_voltage=self._f("servo.max_voltage"),
            position_min=self._f("servopos.position_min"), position_max=self._f("servopos.position_max"),
            position_derate=self._f("servo.position_derate"),
            max_position_slip=self._f("servo.max_position_slip"),
            max_velocity_slip=self._f("servo.max_velocity_slip"),
            fault_position_error=self._f("servo.fault_position_error"),
            fault_velocity_error=self._f("servo.fault_velocity_error"),
            inertia_feedforward=self._f("servo.inertia_feedforward"),
            bemf_feedforward=self._f("servo.bemf_feedforward"),
            bemf_feedforward_override=bool(self.conf["servo.bemf_feedforward_override"]),
            rotor_to_output_ratio=ratio,
            torque_constant=fw.TORQUE_FACTOR / kv if kv != 0.0 else fw.DEFAULT_TORQUE_CONSTANT,
            rotation_current_cutoff_a=self._f("motor.rotation_current_cutoff_A"),
            rotation_current_scale=self._f("motor.rotation_current_scale"),
            rotation_torque_scale=self._f("motor.rotation_torque_scale"),
        )

    def conf_get(self, key: str) -> float | int:
        """``conf get <key>``; ConfError (``ERR unknown group`` / ``ERR error reading``) for a key the board lacks."""

        return self.conf.get(key)

    def conf_set(self, key: str, value: object) -> float | int:
        """``conf set <key> <value>``: what the board would store, after its update callback. ConfError, with
        nothing changed, for a key the board lacks; any value text is accepted the way mjlib parses it."""

        stored = self.conf.set(key, _render_value(value))
        if key.startswith("motor_position.") and self.status.mode in CONTROL_MODES:
            # WHY: a motor_position change bumps the encoder epoch; ISR_CalculatePhaseVoltage faults kConfigChanged
            # when the epoch moves under an active control mode.
            self.status.mode, self.status.fault = fw.MODE_FAULT, fw.CONFIG_CHANGED
        self._update_config()
        return self.conf[key] if key in ("servo.pwm_rate_hz", "servo.max_current_A", "motor_position.output.sign") else stored

    def conf_enumerate(self) -> list[str]:
        return self.conf.enumerate()

    def conf_write(self) -> None:
        self.conf.write_flash()

    def power_cycle(self) -> None:
        """RAM back to flash, board STOPPED: what unplugging it does."""

        self.conf.restore_flash()
        self._update_config()
        self.status = fw.Status()
        self._command = None
        self._last_moteus_command = None
        self._pending.clear()

    def copy(self) -> MoteusBoard:
        """An independent board in the same state: what ``firmware_twin``'s pure functions change instead of this one.

        WHY a deep copy with the read-only parts shared: the key table (frozen ``ConfKey`` rows), the flash (replaced,
        never mutated in place) and the tick's ``ServoConfig`` snapshot (frozen) never change under a board, so sharing
        them keeps a copy to one RAM dict, the status and the queued commands.
        """

        conf = self.conf
        shared = {id(conf._keys): conf._keys, id(conf._groups): conf._groups, id(conf.flash): conf.flash,
                  id(self.config): self.config}
        return copy.deepcopy(self, shared)

    # ------------------------------------------------------------------ commands (the CAN registers)

    @property
    def mode(self) -> int:
        return self.status.mode

    @property
    def fault(self) -> int:
        return self.status.fault

    def stop(self) -> None:
        self._last_moteus_command = None
        self._pending.append(fw.Command(mode=fw.MODE_STOPPED, timeout_s=math.nan))

    def command(self, command: MoteusCommand) -> None:
        """Latch a position-mode command (applied at the next tick), after ``PrepareCommand``."""

        data = fw.Command(
            mode=fw.MODE_POSITION,
            position=math.nan if command.position_rad is None else command.position_rad / TAU,
            velocity=command.velocity_rad_s / TAU,
            feedforward_nm=command.feedforward_torque_nm,
            kp_scale=command.kp_scale, kd_scale=command.kd_scale, ilimit_scale=command.ilimit_scale,
            max_torque_nm=(fw.COMMAND_DEFAULT_MAX_TORQUE_NM if command.maximum_torque_nm is None
                           else command.maximum_torque_nm),
            velocity_limit=_limit_register(command.velocity_limit_rad_s, command.firmware_limits),
            accel_limit=_limit_register(command.accel_limit_rad_s2, command.firmware_limits),
            ignore_position_bounds=not command.firmware_limits,
            timeout_s=0.0 if command.watchdog_timeout_s is None else command.watchdog_timeout_s,
        )
        error = fw.prepare_command(data, self.config)
        self._last_moteus_command = command
        if error != fw.SUCCESS:
            # WHY at once (BldcServo::Impl::Command): a refused command faults the board from the main loop.
            self.status.mode, self.status.fault = fw.MODE_FAULT, error
            return
        self._pending.append(data)

    # ------------------------------------------------------------------ the control tick

    def _maybe_change_mode(self, position_rev: float) -> None:
        wanted = self._command.mode
        if wanted == self.status.mode:
            return
        if wanted == fw.MODE_STOPPED:
            self.status.mode = fw.MODE_STOPPED
            self.status.clear_pid()
            self.status.timeout_s = math.nan
            return
        if self.status.mode in (fw.MODE_FAULT, fw.MODE_POSITION_TIMEOUT):
            return  # only a stop leaves these
        command = self._command
        if not command.ignore_position_bounds and fw.is_outside_limits(self.config, position_rev):
            self.status.mode, self.status.fault = fw.MODE_FAULT, fw.START_OUTSIDE_LIMIT
        elif not command.ignore_position_bounds and fw.invalid_limits(self.config):
            self.status.mode, self.status.fault = fw.MODE_FAULT, fw.INVALID_LIMITS
        else:
            self.status.mode = wanted
            self.status.clear_pid()

    def tick(self, position_rad: float, velocity_rad_s: float) -> BoardTick:
        """One control period (``config.period_s``) of ``ISR_DoControl`` on the measured output state."""

        status, config = self.status, self.config
        position, velocity = position_rad / TAU, velocity_rad_s / TAU
        if self._pending:
            self._command = self._pending.popleft()
            # WHY here: ISR_DoSense loads a new command's timeout into the status before ISR_DoControl runs.
            if math.isnan(self._command.timeout_s) or self._command.timeout_s != 0.0:
                status.timeout_s = self._command.timeout_s
        if not math.isnan(status.timeout_s) and status.timeout_s > 0.0:
            status.timeout_s = max(0.0, status.timeout_s - config.period_s)
        if self._command is not None and self._command.mode != status.mode:
            self._maybe_change_mode(position)
        if status.mode not in (fw.MODE_STOPPED, fw.MODE_FAULT):
            if self.bus_voltage_v > config.max_voltage:
                status.mode, status.fault = fw.MODE_FAULT, fw.OVER_VOLTAGE
            if self.bus_voltage_v < fw.UNDER_VOLTAGE_V:
                status.mode, status.fault = fw.MODE_FAULT, fw.UNDER_VOLTAGE
            if self.temperature_c > config.fault_temperature:
                status.mode, status.fault = fw.MODE_FAULT, fw.OVER_TEMPERATURE
        if (status.mode == fw.MODE_POSITION and not math.isnan(status.timeout_s) and status.timeout_s <= 0.0):
            status.mode = fw.MODE_POSITION_TIMEOUT
        if status.mode != fw.MODE_FAULT:
            status.fault = fw.SUCCESS

        torque = 0.0
        if status.mode in (fw.MODE_STOPPED, fw.MODE_FAULT):
            status.clear_pid()
            status.torque_nm = status.q_a = 0.0
        elif status.mode == fw.MODE_POSITION:
            command = self._command
            torque = fw.position_common(
                status, command, config, position=position, velocity=velocity, temperature_c=self.temperature_c,
                kp_scale=command.kp_scale, kd_scale=command.kd_scale, ilimit_scale=command.ilimit_scale,
                max_torque_nm=command.max_torque_nm, feedforward_nm=command.feedforward_nm,
                velocity_in=command.velocity)
        elif status.mode == fw.MODE_POSITION_TIMEOUT:
            torque = self._timeout_action(position, velocity)
        if status.mode == fw.MODE_FAULT:
            torque = 0.0
            status.torque_nm = 0.0
        return BoardTick(
            torque_nm=torque, mode=status.mode, fault=status.fault,
            control_position_rad=None if status.control_position is None else status.control_position * TAU,
            control_velocity_rad_s=None if status.control_velocity is None else status.control_velocity * TAU)

    def _timeout_action(self, position: float, velocity: float) -> float:
        status, config = self.status, self.config
        mode = config.timeout_mode
        if mode == fw.MODE_POSITION:
            data = fw.Command(mode=fw.MODE_POSITION, velocity=0.0, velocity_limit=config.default_velocity_limit,
                              accel_limit=config.default_accel_limit, timeout_s=math.nan)
            return fw.position_common(status, data, config, position=position, velocity=velocity,
                                      temperature_c=self.temperature_c, kp_scale=1.0, kd_scale=1.0, ilimit_scale=1.0,
                                      max_torque_nm=data.max_torque_nm, feedforward_nm=0.0, velocity_in=0.0)
        if mode == fw.MODE_ZERO_VELOCITY:
            kd_scale = self._command.kd_scale if self._command is not None else 1.0
            data = fw.Command(mode=fw.MODE_POSITION, velocity=0.0, timeout_s=math.nan)
            return fw.position_common(status, data, config, position=position, velocity=velocity,
                                      temperature_c=self.temperature_c, kp_scale=0.0, kd_scale=kd_scale,
                                      ilimit_scale=0.0, max_torque_nm=config.timeout_max_torque_nm,
                                      feedforward_nm=0.0, velocity_in=0.0)
        if mode == fw.MODE_BRAKE:
            resistance = self._f("motor.resistance_ohm") if "motor.resistance_ohm" in self.conf else 0.0
            if resistance <= 0.0:
                return 0.0
            ratio = config.rotor_to_output_ratio
            rotor_speed_rad_s = velocity * TAU / ratio
            rotor_torque = -(config.torque_constant ** 2) / resistance * rotor_speed_rad_s
            status.torque_nm = rotor_torque / ratio
            return status.torque_nm
        status.torque_nm = 0.0  # 0 (stopped) and any other value: ISR_DoStopped
        return 0.0


def _limit_register(value_rad: float | None, firmware_limits: bool) -> float:
    """The register value the real driver sends (``hardware.command_to_python_kwargs``), in rev units.

    An explicit limit is sent; with ``firmware_limits`` an unset one is left out (NaN: the board's default applies);
    otherwise -1 turns it off, as the lifted driver always did.
    """

    if value_rad is not None:
        return value_rad / TAU
    return math.nan if firmware_limits else -1.0


def _render_value(value: object) -> str:
    if isinstance(value, bool):
        return "1" if value else "0"
    if isinstance(value, float):
        return "nan" if math.isnan(value) else repr(value)
    return str(value)


__all__ = ["BoardTick", "ConfError", "MoteusBoard"]
