"""The plant plug: what the firmware twin needs from the physical world, and where its physics come from.

A plant is any object with ``position_rad``, ``velocity_rad_s`` and ``step(torque_nm, dt_s)`` (``Plant``, the same
protocol as robot_models' ``JointPlant``). The driver implements no physics: the default ``RigidJointPlant`` (one
rigid inertia with viscous damping, Coulomb friction and gravity) is robot_models' (``robot_models.joint_plant``), and a
richer one (a MuJoCo joint, bam_rack_twin's identified twins) plugs in the same way.

WHY (Zach, 2026-12-10: "it belongs to robot models not sim2real", of the physics behind the twin): the firmware twin
copies what runs on the board; the joint it pushes on is a model, and robot_models holds the models. This module held
the plant until then (moved unchanged, robot_models 4754c22); the name ``driver_moteus.RigidJointPlant`` still imports.
"""

from __future__ import annotations

from typing import Protocol, runtime_checkable


@runtime_checkable
class Plant(Protocol):
    """What the firmware twin needs from the physical world (robot_models ``JointPlant``, restated so the driver's
    types import with the standard library alone)."""

    position_rad: float
    velocity_rad_s: float

    def step(self, torque_nm: float, dt_s: float) -> None: ...


# WHY lazy (PEP 562): ``import driver_moteus`` stays stdlib-only (tests/lifted test_package_imports_with_the_standard_
# library_alone); robot_models is imported when a default plant is first needed.
_FROM_ROBOT_MODELS = ("JointMotion", "JointPlant", "RigidJoint", "RigidJointPlant", "step_rigid_joint")


def __getattr__(name: str):
    if name in _FROM_ROBOT_MODELS:
        from robot_models import joint_plant

        return getattr(joint_plant, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")

__all__ = ["JointMotion", "JointPlant", "Plant", "RigidJoint", "RigidJointPlant", "step_rigid_joint"]
