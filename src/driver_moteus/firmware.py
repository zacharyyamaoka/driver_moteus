"""What runs on the board, one control tick at a time: the moteus position mode with its limits and fault codes.

A line-for-line port of the parts of moteus firmware e158ce7 a servo caller can observe, in output revolutions (the
firmware's own units after ``motor_position.rotor_to_output_ratio``):

- ``prepare_command``  ``BldcServoControl::PrepareCommand`` (``fw/bldc_servo_control.h``): config defaults for an
  unset velocity/accel limit or timeout, a negative limit turned off, the limit capped at ``servo.max_velocity``,
  the commanded velocity clamped to it, and the commands the firmware refuses (``kStopPositionDeprecated`` is not
  reachable from a MoteusCommand; ``kBemfFeedforwardNoAccelLimit`` is).
- ``update_command``  ``BldcServoPosition::UpdateCommand`` (``fw/bldc_servo_position.h``): the control position and
  velocity, including the trajectory limiter (``DoVelocityModeLimits``, ``DoVelocityOnlyLimit``,
  ``CalculateAcceleration``, ``DoVelocityAndAccelLimits``), the slip clamps and the position-bound saturation.
- ``pid_apply``  ``PID::Apply`` (``fw/pid.h``), with ``max_desired_rate``.
- ``position_common``  ``ISR_DoPositionCommon`` and the q-axis part of ``ISR_DoCurrent``: the PID torque plus
  feedforwards, ``kPositionControlError`` / ``kVelocityControlError``, the command's maximum torque (``kLimitMaxTorque``),
  then the current the torque needs (``TorqueModel``, through ``rotor_to_output_ratio``) limited by the position-bound
  derate (``kLimitPositionBounds``), the over-speed derate (``kLimitMaxVelocity``), and ``servo.max_current_A`` with its
  temperature derate (``kLimitMaxCurrent`` / ``kLimitFetTemperature``), back to the torque that current makes.

Left out, on purpose (each changes what a caller sees only at the edges named): the int64 fixed-point position (the
twin is float64), the d axis, field weakening and flux braking (``servo.fw.*``, high speed / regen), the power limit
(``servo.max_power_W``: needs the phase voltages), the voltage limit, the current loop and its slew limit
(``servo.pid_dq_hz``, ``servo.max_current_desired_rate``: the twin's torque arrives the tick it is asked for),
``motor_max_velocity`` (computed from bus voltage and Kv), the encoder PLL and the velocity filter (the twin's PID reads
the joint model exactly), and the enabling/calibrating ticks between STOP and position mode (entry is immediate).

WHY a port and not the lifted ``model.step_moteus_controller``: that function is the no-limits branch only ("mirror
... the no-trajectory-limits branch of fw/bldc_servo_position.h"). The board needs the whole of ``UpdateCommand``.
``model.py`` stays as lifted, and ``tests/test_firmware.py`` holds this port to it bit for bit wherever no limit acts.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

# fw/bldc_servo_structs.h BldcServoMode
MODE_STOPPED = 0
MODE_FAULT = 1
MODE_POSITION = 10
MODE_POSITION_TIMEOUT = 11
MODE_ZERO_VELOCITY = 12
MODE_BRAKE = 15

# fw/error.h errc
SUCCESS = 0
OVER_VOLTAGE = 34
OVER_TEMPERATURE = 38
START_OUTSIDE_LIMIT = 39
UNDER_VOLTAGE = 40
CONFIG_CHANGED = 41
BEMF_FEEDFORWARD_NO_ACCEL_LIMIT = 47
INVALID_LIMITS = 48
POSITION_CONTROL_ERROR = 49
VELOCITY_CONTROL_ERROR = 50
LIMIT_MAX_VELOCITY = 96
LIMIT_MAX_CURRENT = 99
LIMIT_FET_TEMPERATURE = 100
LIMIT_MAX_TORQUE = 102
LIMIT_POSITION_BOUNDS = 103

# fw/bldc_servo_structs.h BldcServoCommandData: max_torque_Nm's default when a command names none.
COMMAND_DEFAULT_MAX_TORQUE_NM = 100.0
# fw/bldc_servo_control.h: the torque constant used while motor.Kv is 0 (not configured).
DEFAULT_TORQUE_CONSTANT = 0.1
# fw/bldc_servo.cc UpdateConfig: (3/2) (1/sqrt 3) (60 / 2 pi), so Kt = this / Kv.
TORQUE_FACTOR = 1.5 / math.sqrt(3.0) * 60.0 / (2.0 * math.pi)
SENSABLE_CURRENT_MARGIN = 0.95
UNDER_VOLTAGE_V = 4.0
POSITION_LIMIT_MAX_REV = 32768.0


def limit(value: float, lower: float, upper: float) -> float:
    return lower if value < lower else upper if value > upper else value


def threshold(value: float, lower: float, upper: float) -> float:
    """fw/math.h Threshold: 0 strictly inside (lower, upper), the value otherwise."""

    return 0.0 if lower < value < upper else value


def _copysign(magnitude: float, sign_of: float) -> float:
    return math.copysign(magnitude, sign_of)


@dataclass(frozen=True)
class ServoConfig:
    """The config values one tick reads, snapshotted from the table whenever it changes (the firmware's
    ``UpdateConfig``); output units (rev, rev/s, N.m) as on the board."""

    period_s: float
    kp: float
    ki: float
    kd: float
    iratelimit: float
    ilimit: float
    max_desired_rate: float
    sign: float
    velocity_threshold: float
    velocity_zero_capture_threshold: float
    default_velocity_limit: float
    default_accel_limit: float
    default_timeout_s: float
    timeout_max_torque_nm: float
    timeout_mode: int
    max_velocity: float
    max_velocity_derate: float
    max_current_a: float
    derate_current_a: float
    fault_temperature: float
    temperature_margin: float
    max_voltage: float
    position_min: float
    position_max: float
    position_derate: float
    max_position_slip: float
    max_velocity_slip: float
    fault_position_error: float
    fault_velocity_error: float
    inertia_feedforward: float
    bemf_feedforward: float
    bemf_feedforward_override: bool
    rotor_to_output_ratio: float
    torque_constant: float
    rotation_current_cutoff_a: float
    rotation_current_scale: float
    rotation_torque_scale: float


@dataclass
class Command:
    """``BldcServoCommandData`` after ``PrepareCommand``: NaN means "none", as on the board."""

    mode: int
    position: float = math.nan
    velocity: float = 0.0
    feedforward_nm: float = 0.0
    kp_scale: float = 1.0
    kd_scale: float = 1.0
    ilimit_scale: float = 1.0
    max_torque_nm: float = COMMAND_DEFAULT_MAX_TORQUE_NM
    velocity_limit: float = math.nan
    accel_limit: float = math.nan
    ignore_position_bounds: bool = False
    timeout_s: float = 0.0


@dataclass
class Status:
    """The firmware status a tick reads and writes (``BldcServoStatus`` and the position PID's state)."""

    mode: int = MODE_STOPPED
    fault: int = SUCCESS
    control_position: float | None = None
    control_velocity: float | None = None
    control_acceleration: float = 0.0
    trajectory_done: bool = True
    timeout_s: float = math.nan
    integral: float = 0.0
    desired: float = math.nan
    error: float = 0.0
    error_rate: float = 0.0
    p: float = 0.0
    d: float = 0.0
    pd: float = 0.0
    pid_command: float = 0.0
    torque_nm: float = 0.0
    unlimited_torque_nm: float = 0.0
    q_a: float = 0.0
    effective_max_current_a: float = 0.0

    def clear_pid(self) -> None:
        """``ISR_ClearPid(kAlwaysClear)`` for the position loop: integral and desired reset, control state dropped."""

        self.integral = 0.0
        self.desired = math.nan
        self.error = self.error_rate = self.p = self.d = self.pd = self.pid_command = 0.0
        self.control_position = None
        self.control_velocity = None
        self.control_acceleration = 0.0
        self.trajectory_done = True


# ------------------------------------------------------------------------------------------------ PrepareCommand


def prepare_command(command: Command, config: ServoConfig) -> int:
    """Apply the config defaults to ``command`` in place, as ``PrepareCommand`` does; returns an errc (0 = accepted)."""

    if command.timeout_s == 0.0:
        command.timeout_s = config.default_timeout_s
    if math.isnan(command.velocity_limit):
        command.velocity_limit = config.default_velocity_limit
    elif command.velocity_limit < 0.0:
        command.velocity_limit = math.nan
    if math.isnan(command.accel_limit):
        command.accel_limit = config.default_accel_limit
    elif command.accel_limit < 0.0:
        command.accel_limit = math.nan
    if not math.isnan(command.velocity_limit) or not math.isnan(command.accel_limit):
        if math.isnan(command.velocity_limit):
            command.velocity_limit = config.max_velocity
        else:
            command.velocity_limit = min(command.velocity_limit, config.max_velocity)
    if not math.isnan(command.velocity_limit) and not math.isnan(command.velocity):
        command.velocity = limit(command.velocity, -command.velocity_limit, command.velocity_limit)
    if (config.bemf_feedforward != 0.0 and not math.isfinite(command.accel_limit)
            and not config.bemf_feedforward_override):
        return BEMF_FEEDFORWARD_NO_ACCEL_LIMIT
    return SUCCESS


# ------------------------------------------------------------------------------------------------ UpdateCommand


def _calculate_acceleration(command: Command, a: float, v0: float, vf: float, dx: float, dt: float) -> float:
    v0_abs = abs(v0)
    if math.isfinite(command.velocity_limit) and v0_abs > command.velocity_limit:
        return _copysign(a, -v0)
    v_frame = v0 - vf
    v_frame_abs = abs(v_frame)
    if v_frame * dx >= 0.0 and dx != 0.0:
        inv_2a = 1.0 / (2.0 * a)
        stop_distance = v_frame * v_frame * inv_2a
        dx_abs = abs(dx)
        inv_2dx = 1.0 / (2.0 * dx_abs)
        if dx_abs > stop_distance:
            v_next = v_frame_abs + a * dt
            dx_step = (v_frame_abs + v_next) * 0.5 * dt
            dx_after = dx_abs - dx_step
            stop_distance_next = v_next * v_next * inv_2a
            if dx_after < stop_distance_next:
                required_decel = v_frame_abs * v_frame_abs * inv_2dx
                if required_decel > a:
                    return _copysign(a, -v_frame)
                return _copysign(required_decel, -v_frame)
            if math.isnan(command.velocity_limit) or v0_abs < command.velocity_limit:
                return _copysign(a, dx)
            return 0.0
        required_decel = v_frame_abs * v_frame_abs * inv_2dx
        if required_decel > a:
            return _copysign(a, -v_frame)
        return _copysign(required_decel, -v_frame)
    return _copysign(a, -v_frame)


def _velocity_mode_limits(status: Status, command: Command, period_s: float, velocity: float) -> None:
    if not math.isnan(command.velocity_limit):
        velocity = limit(velocity, -command.velocity_limit, command.velocity_limit)
    if not math.isnan(command.accel_limit):
        dv = velocity - status.control_velocity
        initial_sign = 1.0 if dv > 0.0 else -1.0
        acceleration = command.accel_limit * initial_sign
        status.control_acceleration = acceleration
        status.control_velocity += acceleration * period_s
        final_sign = 1.0 if velocity > status.control_velocity else -1.0
        if final_sign != initial_sign:
            status.control_acceleration = 0.0
            status.control_velocity = velocity
            status.trajectory_done = True
    else:
        status.control_acceleration = 0.0
        status.control_velocity = velocity
        status.trajectory_done = True


def _velocity_only_limit(status: Status, dx: float, command: Command, velocity: float, period_s: float) -> None:
    initial_sign = 1.0 if dx < 0.0 else -1.0
    status.control_acceleration = 0.0
    status.control_velocity = -initial_sign * command.velocity_limit
    next_dx = dx - status.control_velocity * period_s
    final_sign = 1.0 if next_dx < 0.0 else -1.0
    if final_sign != initial_sign:
        command.position = math.nan
        status.control_velocity = velocity
        status.trajectory_done = True


def _velocity_and_accel_limits(status: Status, command: Command, period_s: float, velocity: float) -> None:
    a = command.accel_limit
    v0 = status.control_velocity
    vf = velocity
    dx = command.position - status.control_position
    if math.isnan(command.accel_limit):
        _velocity_only_limit(status, dx, command, velocity, period_s)
        return
    acceleration = _calculate_acceleration(command, a, v0, vf, dx, period_s)
    status.control_acceleration = acceleration
    status.control_velocity += acceleration * period_s
    v1 = status.control_velocity
    vel_lower, vel_upper = min(abs(v0), abs(v1)), max(abs(v0), abs(v1))
    if math.isfinite(command.velocity_limit) and vel_lower < command.velocity_limit < vel_upper:
        status.control_acceleration = 0.0
        status.control_velocity = _copysign(command.velocity_limit, v1)
    v1_final = status.control_velocity
    signed_lower, signed_upper = min(v0, v1_final), max(v0, v1_final)
    dx_abs = abs(dx)
    v_frame_final_abs = abs(v1_final - vf)
    target_cross = signed_lower <= vf <= signed_upper
    target_near = v_frame_final_abs < a * 0.5 * period_s
    v_for_threshold = max(v_frame_final_abs, abs(vf))
    position_near = dx_abs <= v_for_threshold * 10.0 * period_s
    if (target_cross or target_near) and position_near:
        command.position = math.nan
        status.control_acceleration = 0.0
        status.control_velocity = vf
        status.trajectory_done = True


def update_command(status: Status, command: Command, config: ServoConfig, measured_position: float,
                   measured_velocity: float, velocity: float) -> float:
    """``BldcServoPosition::UpdateCommand``: advance the control position/velocity one tick; return the velocity
    command the PID tracks. Mutates ``status`` and (as the firmware does) ``command``'s position once it is reached."""

    period_s = config.period_s
    if math.isnan(velocity):
        velocity = 0.0
    has_target = not math.isnan(command.position)
    if math.isnan(command.velocity_limit) and math.isnan(command.accel_limit):
        status.trajectory_done = True
        status.control_acceleration = 0.0
        status.control_velocity = velocity
    elif has_target or not math.isnan(velocity):
        status.trajectory_done = False

    if has_target and math.isnan(command.velocity_limit) and math.isnan(command.accel_limit):
        status.control_position = command.position
        command.position = math.nan
        status.control_acceleration = 0.0
        status.control_velocity = velocity
    elif status.control_position is None:
        status.control_position = measured_position
        status.control_acceleration = 0.0
        if abs(measured_velocity) < config.velocity_zero_capture_threshold:
            status.control_velocity = 0.0
        else:
            status.control_velocity = measured_velocity

    v0 = status.control_velocity if status.control_velocity is not None else 0.0
    if not status.trajectory_done:
        if not math.isnan(command.velocity_limit):
            velocity = limit(velocity, -command.velocity_limit, command.velocity_limit)
        if math.isnan(command.position):
            _velocity_mode_limits(status, command, period_s, velocity)
        else:
            _velocity_and_accel_limits(status, command, period_s, velocity)
    v1 = status.control_velocity if status.control_velocity is not None else 0.0

    velocity_command = status.control_velocity
    if status.control_acceleration != 0.0:
        step = (v0 + v1) * 0.5 * period_s
    else:
        step = velocity_command * period_s
    status.control_position += step
    if not math.isnan(command.position) and not math.isnan(velocity):
        command.position += velocity * period_s

    if math.isfinite(config.max_position_slip):
        error = measured_position - status.control_position
        if error < -config.max_position_slip:
            status.control_position = measured_position + config.max_position_slip
        if error > config.max_position_slip:
            status.control_position = measured_position - config.max_position_slip
    if math.isfinite(config.max_velocity_slip):
        error = measured_velocity - status.control_velocity
        if error < -config.max_velocity_slip:
            status.control_acceleration = 0.0
            status.control_velocity = measured_velocity + config.max_velocity_slip
        if error > config.max_velocity_slip:
            status.control_acceleration = 0.0
            status.control_velocity = measured_velocity - config.max_velocity_slip

    hit_limit = False
    if not command.ignore_position_bounds:
        if not math.isnan(config.position_min) and status.control_position < config.position_min:
            status.control_position = config.position_min
            hit_limit = True
        if not math.isnan(config.position_max) and status.control_position > config.position_max:
            status.control_position = config.position_max
            hit_limit = True
    if hit_limit:
        velocity_command = 0.0
        status.control_acceleration = 0.0
        status.control_velocity = 0.0
    return velocity_command


# ------------------------------------------------------------------------------------------------ PID, torque, current


def pid_apply(status: Status, config: ServoConfig, measured: float, measured_rate: float, desired_rate_in: float,
              kp_scale: float, kd_scale: float, ilimit_scale: float) -> float:
    """``PID::Apply(measured, 0.0, measured_rate, desired_rate, period)`` for the position loop."""

    period_s = config.period_s
    if config.max_desired_rate != 0.0 and math.isfinite(status.desired):
        max_step = config.max_desired_rate * period_s
        desired = status.desired + limit(0.0 - status.desired, -max_step, max_step)
        desired_rate = limit(desired_rate_in, -config.max_desired_rate, config.max_desired_rate)
    else:
        desired, desired_rate = 0.0, desired_rate_in
    status.desired = desired
    status.error = measured - desired
    status.error_rate = measured_rate - desired_rate
    max_i_update = config.iratelimit * period_s
    to_update_i = status.error * config.ki * period_s
    if max_i_update > 0.0:
        to_update_i = limit(to_update_i, -max_i_update, max_i_update)
    status.integral += to_update_i
    ilimit = config.ilimit * ilimit_scale
    if status.integral > ilimit:
        status.integral = ilimit
    elif status.integral < -ilimit:
        status.integral = -ilimit
    status.p = kp_scale * config.kp * status.error
    status.d = kd_scale * config.kd * status.error_rate
    status.pd = status.p + status.d
    status.pid_command = config.sign * (status.pd + status.integral)
    return status.pid_command


def _log2_approx(x: float) -> float:
    return math.log2(x)


def current_to_torque(config: ServoConfig, current: float) -> float:
    """``TorqueModel::current_to_torque`` (rotor N.m). WHY exact log2/pow2: the firmware's ``_approx`` versions are
    within 1e-4 of them and only act above ``motor.rotation_current_cutoff_A`` (10000 A on the rack's boards)."""

    kt = config.torque_constant
    cutoff_torque = config.rotation_current_cutoff_a * kt
    if abs(current) < config.rotation_current_cutoff_a:
        return current * kt
    extra = config.rotation_torque_scale * _log2_approx(
        1.0 + max(0.0, abs(current) - config.rotation_current_cutoff_a) * config.rotation_current_scale)
    return _copysign(cutoff_torque + extra, current)


def torque_to_current(config: ServoConfig, torque: float) -> float:
    kt = config.torque_constant
    cutoff_torque = config.rotation_current_cutoff_a * kt
    if abs(torque) < cutoff_torque:
        return torque / kt if kt != 0.0 else 0.0
    inv_torque_scale = 1.0 / config.rotation_torque_scale if config.rotation_torque_scale else 0.0
    inv_current_scale = 1.0 / config.rotation_current_scale if config.rotation_current_scale else 0.0
    a = (abs(torque) - cutoff_torque) * inv_torque_scale
    return _copysign(config.rotation_current_cutoff_a + (2.0 ** a - 1.0) * inv_current_scale, torque)


def _limit_code(value: float, lower: float, upper: float, code_limit: int, code_nolimit: int) -> tuple[float, int]:
    if value < lower:
        return lower, code_limit
    if value > upper:
        return upper, code_limit
    return value, code_nolimit


def limit_q_current(status: Status, config: ServoConfig, q_a: float, position: float, velocity: float,
                    temperature_c: float, ignore_position_bounds: bool) -> tuple[float, int]:
    """The q-axis chain of ``ISR_DoCurrent``: position-bound derate, over-speed derate, max current with its
    temperature derate. Returns (current, limiter code or 0)."""

    code = SUCCESS
    if not ignore_position_bounds:
        if not math.isnan(config.position_max) and position > config.position_max and q_a > 0.0:
            q_a *= max(0.0, 1.0 - (position - config.position_max) / config.position_derate)
            code = LIMIT_POSITION_BOUNDS
        elif not math.isnan(config.position_min) and position < config.position_min and q_a < 0.0:
            q_a *= max(0.0, 1.0 - (config.position_min - position) / config.position_derate)
            code = LIMIT_POSITION_BOUNDS
    abs_velocity = abs(velocity)
    if not (abs_velocity < config.max_velocity or velocity * q_a < 0.0):
        derate_fraction = 1.0 - (abs_velocity - config.max_velocity) / config.max_velocity_derate
        current_limit = max(0.0, derate_fraction * config.max_current_a)
        maybe = LIMIT_MAX_VELOCITY if derate_fraction < 1.0 else LIMIT_MAX_CURRENT
        q_a, code = _limit_code(q_a, -current_limit, current_limit, maybe, code)
    derate_temperature = config.fault_temperature - config.temperature_margin
    derate_fraction = (temperature_c - derate_temperature) / config.temperature_margin
    derate_fault = LIMIT_FET_TEMPERATURE if derate_fraction > 0.0 else LIMIT_MAX_CURRENT
    derate_current = max(0.0, derate_fraction * (config.derate_current_a - config.max_current_a) + config.max_current_a)
    temp_limit = min(config.max_current_a, derate_current)
    status.effective_max_current_a = temp_limit
    return _limit_code(q_a, -temp_limit, temp_limit, derate_fault, code)


def position_common(status: Status, command: Command, config: ServoConfig, *, position: float, velocity: float,
                    temperature_c: float, kp_scale: float, kd_scale: float, ilimit_scale: float, max_torque_nm: float,
                    feedforward_nm: float, velocity_in: float) -> float:
    """``ISR_DoPositionCommon`` + the q-axis of ``ISR_DoCurrent``: one tick's output torque (output N.m).

    Sets ``status.fault`` to the limiter code that acted (or a hard fault, with ``status.mode`` = FAULT)."""

    velocity_command = update_command(status, command, config, position, velocity, velocity_in)
    measured_velocity = velocity_command + threshold(velocity - velocity_command, -config.velocity_threshold,
                                                     config.velocity_threshold)
    inertia_ff = 2.0 * math.pi * status.control_acceleration * config.inertia_feedforward
    unlimited = (pid_apply(status, config, position - status.control_position, measured_velocity, velocity_command,
                           kp_scale, kd_scale, ilimit_scale) + feedforward_nm + inertia_ff)
    status.unlimited_torque_nm = unlimited
    if math.isfinite(config.fault_position_error) and abs(status.error) > config.fault_position_error:
        status.mode, status.fault = MODE_FAULT, POSITION_CONTROL_ERROR
        status.torque_nm = status.q_a = 0.0
        return 0.0
    if math.isfinite(config.fault_velocity_error) and abs(status.error_rate) > config.fault_velocity_error:
        status.mode, status.fault = MODE_FAULT, VELOCITY_CONTROL_ERROR
        status.torque_nm = status.q_a = 0.0
        return 0.0
    torque, code = _limit_code(unlimited, -max_torque_nm, max_torque_nm, LIMIT_MAX_TORQUE, SUCCESS)
    if code != SUCCESS:
        status.fault = code
    q_a = torque_to_current(config, torque * config.rotor_to_output_ratio)
    q_a, current_code = limit_q_current(status, config, q_a, position, velocity, temperature_c,
                                        command.ignore_position_bounds)
    if current_code != SUCCESS:
        status.fault = current_code
    status.q_a = q_a
    # WHY back through the torque model: the board makes (and reports) the torque its current makes, so a current
    # limit shows in the torque, exactly as kLimitMaxCurrent does on the real board.
    status.torque_nm = current_to_torque(config, q_a) / config.rotor_to_output_ratio
    return status.torque_nm


def is_outside_limits(config: ServoConfig, position: float) -> bool:
    return ((not math.isnan(config.position_min) and position < config.position_min)
            or (not math.isnan(config.position_max) and position > config.position_max))


def invalid_limits(config: ServoConfig) -> bool:
    return ((not math.isnan(config.position_min) and abs(config.position_min) > POSITION_LIMIT_MAX_REV)
            or (not math.isnan(config.position_max) and abs(config.position_max) > POSITION_LIMIT_MAX_REV))
