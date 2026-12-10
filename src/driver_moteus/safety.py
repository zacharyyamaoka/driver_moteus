"""The safety vocabulary both fault-response layers share: abort classes, modes, fault codes.

Standard library only (never ``moteus`` or ``numpy``): ``bam_homing.arm_safety`` imports this
without taking a runtime dependency on the transport, and ``traj_integration_tests.safe_servo``
re-exports it as the same objects.

WHY one module (H3 wave 7, barrier B-W1; decision record
docs/peps/0003-arm-abort-classes-hold-not-brake.md): the pendulum's SafeServo and the arm's
ArmSafety each held a copy of these names, and the copies had already drifted
(``HARD_FAULT_CODES`` was 32-48 in one and 32-50 in the other).  A name belongs here only if both
layers give it the same meaning and value; a name with a per-layer value (``REQUIRED_TIMEOUT_MODE``
is 15 on the pendulum and 10 on the arm) stays in its layer.

Firmware numbers are moteus v1.0.0 (``fw/error.h``, ``fw/bldc_servo_structs.h``).
"""

from __future__ import annotations

import enum

__all__ = (
    "AbortClass",
    "BRAKE_MODE",
    "ENTRY_MODES",
    "FAULT_MODE",
    "FLUX_BRAKING_LIMITER",
    "HARD_FAULT_CODES",
    "HOLD_FEEDFORWARD_FRACTION",
    "LIMITER_CODES",
    "MAX_DECLARED_UNCERTAINTY",
    "MINIMUM_HOLDING_MARGIN",
    "POSITION_MODE",
    "TIMEOUT_MODE_KEY",
    "TORQUE_CAP_LIMITER",
)


class AbortClass(enum.Enum):
    """The four fault responses, in severity order; each layer decides what a class does."""

    A = "A"
    B = "B"
    C = "C"
    D = "D"


# ``fw/bldc_servo_structs.h`` ``BldcServoMode``: kPosition, kFault, kBrake.
POSITION_MODE = 10
FAULT_MODE = 1
BRAKE_MODE = 15
# WHY: a reply can predate the command it answers, and moteus enables and calibrates on leaving
# STOP, so these are the only modes a reply may show before the first one shows 10: kStopped,
# kEnabling, kCalibrating, kCalibrationComplete.
ENTRY_MODES = frozenset({0, 2, 3, 4})
# WHY 32-50 (item 47): ``fw/error.h`` l.36-54 are the v1.0.0 hard faults, 32 kCalibrationFault, 33
# kMotorDriverFault, 34 kOverVoltage, 35 kEncoderFault, 36 kMotorNotConfigured, 37 kPwmCycleOverrun,
# 38 kOverTemperature, 39 kStartOutsideLimit, 40 kUnderVoltage, 41 kConfigChanged, 42 kThetaInvalid,
# 43 kPositionInvalid, 44 kDriverEnableFault, 45 kStopPositionDeprecated, 46 kTimingViolation, 47
# kBemfFeedforwardNoAccelLimit, 48 kInvalidLimits, 49 kPositionControlError, 50
# kVelocityControlError.
HARD_FAULT_CODES = range(32, 51)
# ``fw/error.h`` l.59-68: codes a control mode shows while something limits its output (96
# kLimitMaxVelocity to 105 kLimitFieldWeakening), not hard faults.
LIMITER_CODES = range(96, 106)
TORQUE_CAP_LIMITER = 102  # kLimitMaxTorque
FLUX_BRAKING_LIMITER = 104  # kLimitFluxBraking

# WHY 0.8 and not 1.0: the weighed m*g*r is a ruler value with its own error, and an over-estimate
# would lift the arm off the pose it is meant to hold; 20 % short sags a little instead (brief W0c).
HOLD_FEEDFORWARD_FRACTION = 0.8
# WHY a ceiling of 20 %: the corner matrix behind the excursion formula was measured up to 20 %
# uncertainty (brief W0c); a larger declaration is refused, never extrapolated.
MAX_DECLARED_UNCERTAINTY = 0.2
# WHY 1.2: the floor on the margin between the capped shaft torque and the heaviest gravity the
# declarations admit (W0c round 3).
MINIMUM_HOLDING_MARGIN = 1.2
# The firmware's key for the watchdog fallback mode; each layer pins its own value for it.
TIMEOUT_MODE_KEY = "servo.timeout_mode"
