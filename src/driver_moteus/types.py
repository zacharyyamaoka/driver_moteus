"""Public, simulator-independent Moteus data contracts.

The command and feedback boundary uses SI angular units (radians and
radians/second).  ``MoteusPidConfig`` deliberately retains Moteus's native
gain units so the exact same values can be written to a real controller and
used by the digital twin.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Any

MOTEUS_FIRMWARE_REFERENCE = "e158ce7e84b9e514611bdaa63b5e59a3aa8da01e"
TAU = 2.0 * math.pi


def _finite(name: str, value: float) -> float:
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def _optional_finite(name: str, value: float | None) -> float | None:
    return None if value is None else _finite(name, value)


@dataclass(frozen=True)
class MoteusCommand:
    """One transport-neutral command for all outer-loop combinations.

    ``position_rad=None`` has Moteus's NaN-position semantics: on entry it
    captures the measured position, then the control position advances at
    ``velocity_rad_s``.  Pure torque mode is represented by setting all
    three PID scales to zero.

    Velocity, acceleration, and position limits are intentionally absent.
    ``maximum_torque_nm`` is an explicit per-command safety request rather
    than an embedded trajectory policy.

    driver_moteus addition (2026-12-10): the board's own trajectory limiter and
    position bounds, OFF by default so a default command is sent exactly as
    before (velocity/accel limit -1, ``ignore_position_bounds``).
    ``velocity_limit_rad_s`` / ``accel_limit_rad_s2`` send that limit;
    ``firmware_limits=True`` leaves an unset limit to the board's
    ``servo.default_velocity_limit`` / ``servo.default_accel_limit`` and obeys
    ``servopos.position_min`` / ``position_max``.
    """

    position_rad: float | None = None
    velocity_rad_s: float = 0.0
    feedforward_torque_nm: float = 0.0
    kp_scale: float = 1.0
    kd_scale: float = 1.0
    ilimit_scale: float = 1.0
    maximum_torque_nm: float | None = None
    watchdog_timeout_s: float | None = None
    velocity_limit_rad_s: float | None = None
    accel_limit_rad_s2: float | None = None
    firmware_limits: bool = False

    def __post_init__(self) -> None:
        object.__setattr__(
            self, "position_rad", _optional_finite("position_rad", self.position_rad)
        )
        for name in (
            "velocity_rad_s",
            "feedforward_torque_nm",
            "kp_scale",
            "kd_scale",
            "ilimit_scale",
        ):
            object.__setattr__(self, name, _finite(name, getattr(self, name)))
        for name in ("kp_scale", "kd_scale", "ilimit_scale"):
            if getattr(self, name) < 0.0:
                raise ValueError(f"{name} must be >= 0")
        object.__setattr__(
            self,
            "maximum_torque_nm",
            _optional_finite("maximum_torque_nm", self.maximum_torque_nm),
        )
        if self.maximum_torque_nm is not None and self.maximum_torque_nm <= 0.0:
            raise ValueError("maximum_torque_nm must be > 0")
        object.__setattr__(
            self,
            "watchdog_timeout_s",
            _optional_finite("watchdog_timeout_s", self.watchdog_timeout_s),
        )
        if self.watchdog_timeout_s is not None and self.watchdog_timeout_s <= 0.0:
            raise ValueError("watchdog_timeout_s must be > 0")
        for name in ("velocity_limit_rad_s", "accel_limit_rad_s2"):
            value = _optional_finite(name, getattr(self, name))
            if value is not None and value <= 0.0:
                raise ValueError(f"{name} must be > 0 (leave it None for no limit)")
            object.__setattr__(self, name, value)
        object.__setattr__(self, "firmware_limits", bool(self.firmware_limits))

    @property
    def uses_firmware_trajectory(self) -> bool:
        """True when the board's limiter or bounds act on this command (driver_moteus addition)."""

        return (
            self.firmware_limits
            or self.velocity_limit_rad_s is not None
            or self.accel_limit_rad_s2 is not None
        )

    @classmethod
    def position(
        cls,
        position_rad: float,
        *,
        feedforward_torque_nm: float = 0.0,
        maximum_torque_nm: float | None = None,
        watchdog_timeout_s: float | None = None,
        velocity_limit_rad_s: float | None = None,
        accel_limit_rad_s2: float | None = None,
        firmware_limits: bool = False,
    ) -> MoteusCommand:
        """Position control with a zero desired velocity."""

        return cls(
            position_rad=position_rad,
            feedforward_torque_nm=feedforward_torque_nm,
            maximum_torque_nm=maximum_torque_nm,
            watchdog_timeout_s=watchdog_timeout_s,
            velocity_limit_rad_s=velocity_limit_rad_s,
            accel_limit_rad_s2=accel_limit_rad_s2,
            firmware_limits=firmware_limits,
        )

    @classmethod
    def velocity(
        cls,
        velocity_rad_s: float,
        *,
        feedforward_torque_nm: float = 0.0,
        maximum_torque_nm: float | None = None,
        watchdog_timeout_s: float | None = None,
        velocity_limit_rad_s: float | None = None,
        accel_limit_rad_s2: float | None = None,
        firmware_limits: bool = False,
    ) -> MoteusCommand:
        """Velocity control using Moteus's captured/integrated position."""

        return cls(
            position_rad=None,
            velocity_rad_s=velocity_rad_s,
            feedforward_torque_nm=feedforward_torque_nm,
            maximum_torque_nm=maximum_torque_nm,
            watchdog_timeout_s=watchdog_timeout_s,
            velocity_limit_rad_s=velocity_limit_rad_s,
            accel_limit_rad_s2=accel_limit_rad_s2,
            firmware_limits=firmware_limits,
        )

    @classmethod
    def torque(
        cls,
        torque_nm: float = 0.0,
        *,
        maximum_torque_nm: float | None = None,
        watchdog_timeout_s: float | None = None,
    ) -> MoteusCommand:
        """Pure torque control with the position-loop contributions disabled."""

        return cls(
            position_rad=None,
            velocity_rad_s=0.0,
            feedforward_torque_nm=torque_nm,
            kp_scale=0.0,
            kd_scale=0.0,
            ilimit_scale=0.0,
            maximum_torque_nm=maximum_torque_nm,
            watchdog_timeout_s=watchdog_timeout_s,
        )

    @classmethod
    def combined(
        cls,
        *,
        position_rad: float | None,
        velocity_rad_s: float = 0.0,
        feedforward_torque_nm: float = 0.0,
        kp_scale: float = 1.0,
        kd_scale: float = 1.0,
        ilimit_scale: float = 1.0,
        maximum_torque_nm: float | None = None,
        watchdog_timeout_s: float | None = None,
        velocity_limit_rad_s: float | None = None,
        accel_limit_rad_s2: float | None = None,
        firmware_limits: bool = False,
    ) -> MoteusCommand:
        """Combined position, velocity, and feedforward-torque control."""

        return cls(
            position_rad=position_rad,
            velocity_rad_s=velocity_rad_s,
            feedforward_torque_nm=feedforward_torque_nm,
            kp_scale=kp_scale,
            kd_scale=kd_scale,
            ilimit_scale=ilimit_scale,
            maximum_torque_nm=maximum_torque_nm,
            watchdog_timeout_s=watchdog_timeout_s,
            velocity_limit_rad_s=velocity_limit_rad_s,
            accel_limit_rad_s2=accel_limit_rad_s2,
            firmware_limits=firmware_limits,
        )


@dataclass(frozen=True)
class MoteusFeedback:
    """Measured actuator output state at the package boundary."""

    position_rad: float
    velocity_rad_s: float
    torque_nm: float = 0.0
    mode: int | None = None
    fault: int | None = None
    # DC bus voltage and controller temperature, both in the firmware's default
    # query set.  Bus voltage is the only *measured* signal that can catch
    # regenerative over-voltage while it is happening: on a bench supply with no
    # external capacitance or clamp, a decelerating joint charges the bus and
    # nothing else in the loop can see it.  ``None`` means the query did not
    # include the register rather than zero volts.
    voltage_v: float | None = None
    temperature_c: float | None = None

    def __post_init__(self) -> None:
        for name in ("position_rad", "velocity_rad_s", "torque_nm"):
            object.__setattr__(self, name, _finite(name, getattr(self, name)))
        for name in ("voltage_v", "temperature_c"):
            value = getattr(self, name)
            if value is not None:
                object.__setattr__(self, name, _finite(name, float(value)))
        for name in ("mode", "fault"):
            value = getattr(self, name)
            if value is not None:
                object.__setattr__(self, name, int(value))


@dataclass(frozen=True)
class MoteusPidConfig:
    """Moteus position-loop configuration in native firmware units.

    - ``kp``: Nm / revolution
    - ``ki``: Nm / (revolution * second)
    - ``kd``: Nm / (revolution / second)
    - ``iratelimit``: maximum integral change in Nm/s; <= 0 disables it
    - ``ilimit``: absolute integral contribution in Nm

    Defaults match the Moteus firmware revision named by
    :data:`MOTEUS_FIRMWARE_REFERENCE`.
    """

    kp: float = 4.0
    ki: float = 1.0
    kd: float = 0.05
    iratelimit: float = -1.0
    ilimit: float = 0.0
    velocity_threshold_rev_s: float = 0.0
    velocity_zero_capture_threshold_rev_s: float = 0.05

    def __post_init__(self) -> None:
        for name in (
            "kp",
            "ki",
            "kd",
            "iratelimit",
            "ilimit",
            "velocity_threshold_rev_s",
            "velocity_zero_capture_threshold_rev_s",
        ):
            object.__setattr__(self, name, _finite(name, getattr(self, name)))
        if self.ilimit < 0.0:
            raise ValueError("ilimit must be >= 0")
        if self.velocity_threshold_rev_s < 0.0:
            raise ValueError("velocity_threshold_rev_s must be >= 0")
        if self.velocity_zero_capture_threshold_rev_s < 0.0:
            raise ValueError("velocity_zero_capture_threshold_rev_s must be >= 0")


@dataclass(frozen=True)
class MoteusControllerState:
    """All persistent and firmware-style diagnostic outer-loop state."""

    command: MoteusCommand = field(default_factory=MoteusCommand.torque)
    command_pending: bool = False
    control_position_rev: float | None = None
    control_velocity_rev_s: float = 0.0
    integral_nm: float = 0.0
    measured_minus_control_position_rev: float = 0.0
    measured_minus_control_velocity_rev_s: float = 0.0
    p_raw_nm: float = 0.0
    d_raw_nm: float = 0.0
    pd_raw_nm: float = 0.0
    pid_torque_nm: float = 0.0


@dataclass(frozen=True)
class MoteusTorqueOutput:
    """Torque request and diagnostics produced by one controller tick."""

    control_position_rad: float
    control_velocity_rad_s: float
    measured_minus_control_position_rev: float
    measured_minus_control_velocity_rev_s: float
    p_raw_nm: float
    integral_raw_nm: float
    d_raw_nm: float
    pid_torque_nm: float
    feedforward_torque_nm: float
    unlimited_torque_nm: float
    requested_torque_nm: float
    applied_torque_nm: float


_OPTIONAL_FLOAT = float("nan")
MOTEUS_CONTROLLER_STATE_VECTOR_SIZE = 19


def controller_state_to_vector(state: MoteusControllerState) -> tuple[float, ...]:
    """Encode controller state into a stable float vector for simulator checkpoints."""

    command = state.command
    if command.uses_firmware_trajectory:
        # WHY refuse (driver_moteus): the 19-value checkpoint has no slot for the board's limits, and dropping
        # them silently would restore a different command.
        raise ValueError("a command with firmware limits does not fit the 19-value controller checkpoint")
    return (
        command.position_rad if command.position_rad is not None else _OPTIONAL_FLOAT,
        command.velocity_rad_s,
        command.feedforward_torque_nm,
        command.kp_scale,
        command.kd_scale,
        command.ilimit_scale,
        (command.maximum_torque_nm if command.maximum_torque_nm is not None else _OPTIONAL_FLOAT),
        (command.watchdog_timeout_s if command.watchdog_timeout_s is not None else _OPTIONAL_FLOAT),
        float(state.command_pending),
        (state.control_position_rev if state.control_position_rev is not None else _OPTIONAL_FLOAT),
        state.control_velocity_rev_s,
        state.integral_nm,
        state.measured_minus_control_position_rev,
        state.measured_minus_control_velocity_rev_s,
        state.p_raw_nm,
        state.d_raw_nm,
        state.pd_raw_nm,
        state.pid_torque_nm,
        float(MOTEUS_CONTROLLER_STATE_VECTOR_SIZE),
    )


def controller_state_from_vector(values: tuple[float, ...]) -> MoteusControllerState:
    """Inverse of :func:`controller_state_to_vector` with version/size checking."""

    if len(values) != MOTEUS_CONTROLLER_STATE_VECTOR_SIZE:
        raise ValueError(
            f"Moteus state vector has {len(values)} values; "
            f"expected {MOTEUS_CONTROLLER_STATE_VECTOR_SIZE}"
        )
    if values[-1] != float(MOTEUS_CONTROLLER_STATE_VECTOR_SIZE):
        raise ValueError("unsupported Moteus controller checkpoint version")

    def optional(value: float) -> float | None:
        return None if math.isnan(value) else float(value)

    command = MoteusCommand(
        position_rad=optional(values[0]),
        velocity_rad_s=values[1],
        feedforward_torque_nm=values[2],
        kp_scale=values[3],
        kd_scale=values[4],
        ilimit_scale=values[5],
        maximum_torque_nm=optional(values[6]),
        watchdog_timeout_s=optional(values[7]),
    )
    return MoteusControllerState(
        command=command,
        command_pending=bool(values[8]),
        control_position_rev=optional(values[9]),
        control_velocity_rev_s=float(values[10]),
        integral_nm=float(values[11]),
        measured_minus_control_position_rev=float(values[12]),
        measured_minus_control_velocity_rev_s=float(values[13]),
        p_raw_nm=float(values[14]),
        d_raw_nm=float(values[15]),
        pd_raw_nm=float(values[16]),
        pid_torque_nm=float(values[17]),
    )


def pid_config_from_mapping(value: Mapping[str, Any] | None) -> MoteusPidConfig:
    """Parse a strict mapping while giving configuration files a useful error."""

    if value is None:
        return MoteusPidConfig()
    try:
        return MoteusPidConfig(**dict(value))
    except TypeError as exc:
        raise ValueError(f"invalid Moteus PID configuration: {exc}") from exc
