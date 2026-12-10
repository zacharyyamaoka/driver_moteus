"""``RigidJointPlant``: the joint a twin board drives when no richer plant is given. Pure Python, output units.

One rigid inertia on a hinge: ``J qdd = tau - b qd - Fc sign(qd) - G sin(q - q_bottom)``, integrated semi-implicitly
(velocity first, then position with the new velocity). Coulomb friction sticks: a joint at rest stays at rest while
the net torque is inside +-Fc, and a velocity that would cross zero under friction stops at zero.

WHY this small (and not bam_rack_twin's MuJoCo twin): the driver package must run anywhere its vendor SDK runs, and
its job is the board. The terms here are the ones the rack twin identified first (inertia, viscous damping, Coulomb,
gravity: bam_rack_twin.twin's JointTwin knobs ``damping_nm_s_rad``, frictionloss, ``gravity_nm`` /
``gravity_bottom_rad``). A plant is any object with ``position_rad``, ``velocity_rad_s`` and ``step(torque_nm, dt_s)``,
so a MuJoCo joint plugs in the same way.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class RigidJointPlant:
    inertia_kg_m2: float = 0.01
    damping_nm_s_rad: float = 0.0
    coulomb_nm: float = 0.0
    gravity_nm: float = 0.0
    gravity_bottom_rad: float = 0.0
    position_rad: float = 0.0
    velocity_rad_s: float = 0.0

    def __post_init__(self) -> None:
        if not math.isfinite(self.inertia_kg_m2) or self.inertia_kg_m2 <= 0.0:
            raise ValueError("inertia_kg_m2 must be finite and > 0")
        for name in ("damping_nm_s_rad", "coulomb_nm", "gravity_nm"):
            if not math.isfinite(getattr(self, name)) or getattr(self, name) < 0.0:
                raise ValueError(f"{name} must be finite and >= 0")

    def step(self, torque_nm: float, dt_s: float) -> None:
        q, v = self.position_rad, self.velocity_rad_s
        drive = torque_nm - self.damping_nm_s_rad * v - self.gravity_nm * math.sin(q - self.gravity_bottom_rad)
        friction = self.coulomb_nm
        if v == 0.0 and abs(drive) <= friction:
            self.velocity_rad_s = 0.0
            return
        direction = v if v != 0.0 else drive
        net = drive - math.copysign(friction, direction)
        v_new = v + net / self.inertia_kg_m2 * dt_s
        if v != 0.0 and friction > 0.0 and (v_new * v) < 0.0 and abs(drive) <= friction:
            v_new = 0.0
        self.velocity_rad_s = v_new
        self.position_rad = q + v_new * dt_s


__all__ = ["RigidJointPlant"]
