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

**The inner seam** (Zach, 2026-12-10: "just like there is the contract between the outside world and the model there is
a contract between the driver and the physics model. That allows us to just switch in and out the model and the driver
doesn't care"): the twin never pushes a bare model. ``inner_joint`` puts it behind robot_models' ``JOINT_MODEL``
contract (``joint_model_part``, robot_models PEP 0011): robot_msgs ``JointCommand(mode="effort")`` in, ``JointState``
out, ``JointModelSettings``, ``reset``. The twin's hot loop takes that part's documented fast path,
``joint.step(torque_nm, joint.period_s)``, which is exactly one effort command without building the message (robot_models
measures ~8.5 us per message pair; this twin runs a physics step every 167 us). Everything else reads the messages.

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


def inner_joint(model, period_s: float, *, name: str | None = None):
    """``model`` behind robot_models' ``JOINT_MODEL`` contract, ticking every ``period_s`` (one physics step).

    ``model``: a float ``JointModel`` (wrapped with ``joint_model_part``; named ``name``, else the model's own name, a
    MuJoCo joint's, else "joint"), None (the default ``RigidJointModel``), or a part already built
    (``joint_model_part(...)``: pushed as it is; its ``period_s`` must be the twin's physics step)."""

    import math

    from robot_models.interfaces.joint_model import JointModelBehindContract, joint_model_part

    if isinstance(model, JointModelBehindContract):
        if not math.isclose(model.period_s, period_s, rel_tol=1e-12):
            raise ValueError(f"the joint part ticks every period_s {model.period_s} s, the twin's physics step is "
                             f"{period_s} s: build it with period_s=ticks_per_step / control rate")
        return model
    if model is None:
        model = default_model()
    return joint_model_part(model, name=name or getattr(model, "name", None) or "joint", period_s=period_s)


# WHY lazy (PEP 562): ``import driver_moteus`` stays stdlib-only (tests/lifted test_package_imports_with_the_standard_
# library_alone); robot_models is imported when a default model is first needed.
_FROM_ROBOT_MODELS = ("JointMotion", "RigidJoint", "RigidJointModel", "step_rigid_joint")


def __getattr__(name: str):
    if name in _FROM_ROBOT_MODELS:
        from robot_models import joint_model

        return getattr(joint_model, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


__all__ = ["JointModel", "JointMotion", "RigidJoint", "RigidJointModel", "default_model", "inner_joint",
           "step_rigid_joint"]
