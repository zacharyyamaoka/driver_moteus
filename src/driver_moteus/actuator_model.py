"""Identified actuator behavior that the firmware equations leave out.

``ActuatorModel`` is a bag of optional knobs, each ``None`` meaning "the stock twin".  It plugs into
the existing ``TorqueModel`` seam, so ``MoteusDigitalTwin`` and ``step_moteus_controller`` stay
exactly as they are.  Standard library only: ``driver_moteus`` has zero runtime dependencies.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .model import TorqueModel, identity_torque_model
from .types import MoteusFeedback


@dataclass(frozen=True)
class ActuatorModel:
    """Optional, identified departures of the real actuator from its firmware command.

    ``torque_scale`` is delivered N.m per commanded (moteus) N.m, applied AFTER the firmware's
    maximum-torque clamp, because the clamp is firmware and the scale is the drive train.

    WHY every field defaults to None: "all-None knobs give a bit-identical twin" has to stay true
    as knobs are added, so an unidentified twin never silently inherits a made-up value.
    """

    torque_scale: float | None = None

    def __post_init__(self) -> None:
        if self.torque_scale is not None and (
            not math.isfinite(self.torque_scale) or self.torque_scale <= 0.0
        ):
            raise ValueError("torque_scale must be finite and > 0")

    def torque_model(self) -> TorqueModel:
        """The ``TorqueModel`` this model describes; the stock identity when nothing is set."""

        if self.torque_scale is None:
            return identity_torque_model
        torque_scale = float(self.torque_scale)

        def scaled_torque_model(
            requested_torque_nm: float, feedback: MoteusFeedback, dt_s: float
        ) -> float:
            del feedback, dt_s
            return torque_scale * requested_torque_nm

        return scaled_torque_model
