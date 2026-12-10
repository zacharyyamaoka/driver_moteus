"""The model plug: what the firmware twin needs from the physical world, and where its physics come from.

A model is any object with ``position_rad``, ``velocity_rad_s`` and ``step(torque_nm, dt_s)`` (``JointModel``, the
same protocol as robot_models' ``robot_models.joint_model.JointModel``). The driver implements no physics; hand one to
the twin with ``FirmwareTwin(model=...)``:

- ``RigidJointModel()`` (the default): one rigid inertia with viscous damping, Coulomb friction and gravity
  (``robot_models.joint_model``);
- a servo ladder rung's joint: ``IntegratedServo.m2.coulomb_viscous(...).joint_model()`` (a ``ServoJointModel``,
  ``robot_models.actuators.servo.joint_models``);
- one joint of a shared MuJoCo world: ``MujocoWorld.from_path(...).joint("elbow")`` (``robot_models.mujoco_world``,
  this package's ``sim`` extra), stepped on the world's tick contract.

WHY "model", never "plant" (Zach, 2026-12-10: "a twin copies software, a model approximates physics"): the firmware
twin copies what runs on the board; the joint it pushes on is a model, and robot_models holds the models ("it belongs
to robot models not sim2real"). This module was ``plant.py`` until robot_models 0.6.0 (PEP 0008).

WHY ``joint_model.py`` and not the package template's ``model.py``: ``driver_moteus.model`` already names the lifted
outer-loop equations of the board's firmware (``step_moteus_controller``, ``MoteusDigitalTwin``: software, so twin
side), and ``actuator_model.py`` the drivetrain's torque scale applied after the board's clamp. This plug is the joint,
so it carries robot_models' own module name.
"""

from __future__ import annotations

from typing import Protocol, runtime_checkable


@runtime_checkable
class JointModel(Protocol):
    """What the firmware twin needs from the physical world: where the joint is, and a way to push on it (robot_models
    ``JointModel``, restated so the driver's types import with the standard library alone)."""

    position_rad: float
    velocity_rad_s: float

    def step(self, torque_nm: float, dt_s: float) -> None: ...


def default_model() -> JointModel:
    """robot_models' ``RigidJointModel`` with its defaults: what the twin drives when it is handed no model."""

    from robot_models.joint_model import RigidJointModel

    return RigidJointModel()


# WHY lazy (PEP 562): ``import driver_moteus`` stays stdlib-only (tests/lifted test_package_imports_with_the_standard_
# library_alone); robot_models is imported when a default model is first needed.
_FROM_ROBOT_MODELS = ("JointMotion", "RigidJoint", "RigidJointModel", "step_rigid_joint")


def __getattr__(name: str):
    if name in _FROM_ROBOT_MODELS:
        from robot_models import joint_model

        return getattr(joint_model, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


__all__ = ["JointModel", "JointMotion", "RigidJoint", "RigidJointModel", "default_model", "step_rigid_joint"]
