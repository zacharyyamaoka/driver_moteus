"""Pure Moteus outer-loop model plus a thin state-owning component.

The equations and update ordering mirror ``fw/pid.h`` and the no-trajectory-
limits branch of ``fw/bldc_servo_position.h`` at the pinned firmware revision.
The inner current PI/FOC loop is intentionally beyond this seam: its requested
torque becomes the output consumed by a physics adapter.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import replace

from .types import (
    TAU,
    MoteusCommand,
    MoteusControllerState,
    MoteusFeedback,
    MoteusPidConfig,
    MoteusTorqueOutput,
)

TorqueModel = Callable[[float, MoteusFeedback, float], float]


def identity_torque_model(
    requested_torque_nm: float,
    feedback: MoteusFeedback,
    dt_s: float,
) -> float:
    """Default actuator-dynamics seam: requested torque is applied torque."""

    del feedback, dt_s
    return requested_torque_nm


def accept_moteus_command(
    state: MoteusControllerState,
    command: MoteusCommand,
) -> MoteusControllerState:
    """Purely latch a command for consumption on the next controller tick."""

    return replace(state, command=command, command_pending=True)


def step_moteus_controller(
    state: MoteusControllerState,
    feedback: MoteusFeedback,
    config: MoteusPidConfig,
    dt_s: float,
    *,
    torque_model: TorqueModel = identity_torque_model,
) -> tuple[MoteusTorqueOutput, MoteusControllerState]:
    """Advance the no-limits Moteus position/velocity PID by one tick.

    Firmware-native PID signs are retained internally:
    ``measured_minus_control_*`` is what Moteus stores as its error, and the
    servo's fixed ``sign=-1`` turns that into the familiar target-minus-
    measured torque contribution.
    """

    dt_s = float(dt_s)
    if not math.isfinite(dt_s) or dt_s <= 0.0:
        raise ValueError("dt_s must be finite and > 0")

    command = state.command
    measured_position_rev = feedback.position_rad / TAU
    measured_velocity_rev_s = feedback.velocity_rad_s / TAU
    desired_velocity_rev_s = command.velocity_rad_s / TAU

    # fw/bldc_servo_position.h, no velocity/acceleration-limit branch.
    control_position_rev = state.control_position_rev
    control_velocity_rev_s = desired_velocity_rev_s
    if state.command_pending and command.position_rad is not None:
        control_position_rev = command.position_rad / TAU
        control_velocity_rev_s = desired_velocity_rev_s
    elif control_position_rev is None:
        control_position_rev = measured_position_rev
        if abs(measured_velocity_rev_s) < config.velocity_zero_capture_threshold_rev_s:
            control_velocity_rev_s = 0.0
        else:
            control_velocity_rev_s = measured_velocity_rev_s

    control_position_rev += control_velocity_rev_s * dt_s

    velocity_delta = measured_velocity_rev_s - control_velocity_rev_s
    if -config.velocity_threshold_rev_s < velocity_delta < config.velocity_threshold_rev_s:
        pid_measured_velocity_rev_s = control_velocity_rev_s
    else:
        pid_measured_velocity_rev_s = measured_velocity_rev_s

    error_rev = measured_position_rev - control_position_rev
    error_rate_rev_s = pid_measured_velocity_rev_s - control_velocity_rev_s

    # fw/pid.h. Integral rate limiting is applied to this tick's update,
    # followed by the scaled absolute integral clamp.
    integral_update_nm = error_rev * config.ki * dt_s
    max_integral_update_nm = config.iratelimit * dt_s
    if max_integral_update_nm > 0.0:
        integral_update_nm = _clamp(
            integral_update_nm,
            -max_integral_update_nm,
            max_integral_update_nm,
        )
    integral_nm = state.integral_nm + integral_update_nm
    integral_limit_nm = config.ilimit * command.ilimit_scale
    integral_nm = _clamp(integral_nm, -integral_limit_nm, integral_limit_nm)

    p_raw_nm = command.kp_scale * config.kp * error_rev
    d_raw_nm = command.kd_scale * config.kd * error_rate_rev_s
    pd_raw_nm = p_raw_nm + d_raw_nm

    # BldcServoConfig fixes PID::Config::sign to -1 for this loop.
    pid_torque_nm = -(pd_raw_nm + integral_nm)
    unlimited_torque_nm = pid_torque_nm + command.feedforward_torque_nm
    if command.maximum_torque_nm is None:
        requested_torque_nm = unlimited_torque_nm
    else:
        requested_torque_nm = _clamp(
            unlimited_torque_nm,
            -command.maximum_torque_nm,
            command.maximum_torque_nm,
        )

    applied_torque_nm = float(torque_model(requested_torque_nm, feedback, dt_s))
    if not math.isfinite(applied_torque_nm):
        raise ValueError("torque_model returned a non-finite torque")

    next_state = MoteusControllerState(
        command=command,
        command_pending=False,
        control_position_rev=control_position_rev,
        control_velocity_rev_s=control_velocity_rev_s,
        integral_nm=integral_nm,
        measured_minus_control_position_rev=error_rev,
        measured_minus_control_velocity_rev_s=error_rate_rev_s,
        p_raw_nm=p_raw_nm,
        d_raw_nm=d_raw_nm,
        pd_raw_nm=pd_raw_nm,
        pid_torque_nm=pid_torque_nm,
    )
    output = MoteusTorqueOutput(
        control_position_rad=control_position_rev * TAU,
        control_velocity_rad_s=control_velocity_rev_s * TAU,
        measured_minus_control_position_rev=error_rev,
        measured_minus_control_velocity_rev_s=error_rate_rev_s,
        p_raw_nm=p_raw_nm,
        integral_raw_nm=integral_nm,
        d_raw_nm=d_raw_nm,
        pid_torque_nm=pid_torque_nm,
        feedforward_torque_nm=command.feedforward_torque_nm,
        unlimited_torque_nm=unlimited_torque_nm,
        requested_torque_nm=requested_torque_nm,
        applied_torque_nm=applied_torque_nm,
    )
    return output, next_state


class MoteusDigitalTwin:
    """Stateful component wrapper around the pure outer-loop functions."""

    def __init__(
        self,
        config: MoteusPidConfig | None = None,
        *,
        torque_model: TorqueModel = identity_torque_model,
        state: MoteusControllerState | None = None,
    ):
        self.config = config or MoteusPidConfig()
        self.torque_model = torque_model
        self._state = state or MoteusControllerState()

    @property
    def state(self) -> MoteusControllerState:
        return self._state

    def set_command(self, command: MoteusCommand) -> None:
        self._state = accept_moteus_command(self._state, command)

    def step(self, feedback: MoteusFeedback, dt_s: float) -> MoteusTorqueOutput:
        output, self._state = step_moteus_controller(
            self._state,
            feedback,
            self.config,
            dt_s,
            torque_model=self.torque_model,
        )
        return output

    def cycle(
        self,
        command: MoteusCommand,
        feedback: MoteusFeedback,
        dt_s: float,
    ) -> MoteusTorqueOutput:
        """Latch a newly received command and run one controller tick."""

        self.set_command(command)
        return self.step(feedback, dt_s)

    def reset(
        self,
        *,
        state: MoteusControllerState | None = None,
        command: MoteusCommand | None = None,
    ) -> None:
        self._state = state or MoteusControllerState()
        if command is not None:
            self.set_command(command)

    def restore_state(self, state: MoteusControllerState) -> None:
        if not isinstance(state, MoteusControllerState):
            raise TypeError("state must be a MoteusControllerState")
        self._state = state


def _clamp(value: float, lower: float, upper: float) -> float:
    return min(max(value, lower), upper)
