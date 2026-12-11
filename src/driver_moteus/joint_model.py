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
out, robot_msgs ``JointPhysics`` settings, ``reset``. The twin's hot loop takes that part's documented fast path,
``joint.step(torque_nm, joint.period_s)``, which is exactly one effort command without building the message (robot_models
measures ~8.5 us per message pair; this twin runs a physics step every 167 us). Everything else reads the messages.

**A model given as the signature** (robot_models PEP 0013, Zach, 2026-12-10: the inside is "a plain function or
callable, something going in and something coming out"): ``model=`` also takes anything shaped like robot_models'
``joint_model`` signature, ``model(JointCommand, dt_s=...) -> JointState``, stepped by the twin once per physics step
(a ``SteppedRigidJoint``, a plain function), or a free-running one on its own clock (``FreeRunning``: the twin writes
the command, reads the latest state). ``SignatureJoint`` pushes on it through robot_models' one adapter,
``InnerModel.of``, and offers the twin the same surface as the part, so the twin's code does not change.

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


class SignatureJoint:
    """A model given as robot_models' ``joint_model`` signature, with the surface the firmware twin pushes on (the same
    as the ``JOINT_MODEL`` part's: ``position_rad``, ``velocity_rad_s``, ``step(torque, dt)``, ``read()``,
    ``command(JointCommand)``, ``settings()``, ``run("reset")``, ``period_s``).

    ``mode`` says how it is pushed (robot_models ``InnerModel.of``): ``"stepped"``, one ``model(JointCommand(mode=
    "effort"), dt_s=period_s)`` per physics step; ``"free_running"``, ``write`` the command and ``read`` the latest
    state, its own clock running; ``"part"``, any other part with ``command`` / ``read``. Before the model has computed
    anything it reads as at rest at 0, as robot_models' generic firmware does.

    WHY copy.deepcopy on a fork, not copy.copy: a stepped model holds its joint (a ``SteppedRigidJoint``'s ``model``),
    and the twin forks a state with ``copy.copy`` before it moves; a shallow copy would push the original's joint. A
    plain function's closure cannot be copied, and a free-running model runs on its own clock, so for those a fork is a
    second handle on the SAME model (as a joint of a shared MujocoWorld): step such twins forward only."""

    def __init__(self, model, period_s: float, *, name: str = "joint"):
        from robot_models.interfaces.signatures import InnerModel

        self.inner = InnerModel.of(model)
        self.name, self.period_s = name, float(period_s)
        self._state = None  # the model's last JointState; for a free-running model, read fresh every time
        self._effort = 0.0
        self._closed = False

    @property
    def model(self):
        """The model as it was handed in (the stepped callable, the ``FreeRunning``, the part)."""
        return self.inner.model

    @property
    def mode(self) -> str:
        return self.inner.mode

    def __copy__(self) -> SignatureJoint:
        import copy

        from robot_models.interfaces.signatures import InnerModel

        fork = object.__new__(type(self))
        fork.__dict__.update(self.__dict__)
        if self.mode == "stepped":
            fork.inner = InnerModel.of(copy.deepcopy(self.inner.model))
        return fork

    # ---- what the twin's hot loop reads and pushes
    def _latest(self):
        if self.mode != "stepped":
            return self.inner.read()
        return self._state

    @property
    def position_rad(self) -> float:
        state = self._latest()
        return 0.0 if state is None else float(state.position[0])

    @property
    def velocity_rad_s(self) -> float:
        state = self._latest()
        return 0.0 if state is None else float(state.velocity[0])

    def step(self, torque_nm: float, dt_s: float) -> None:
        """One physics step of ``torque_nm``: exactly ``command(JointCommand(mode="effort", feedforward_effort=...))``."""
        from robot_msgs.control import JointCommand

        if self._closed:
            raise RuntimeError(f"{self.name!r} is closed")
        self._push(JointCommand(joint=self.name, mode="effort", feedforward_effort=float(torque_nm)), dt_s)

    def _push(self, command, dt_s: float) -> None:
        self.inner.push(command, dt_s=dt_s)
        self._effort = command.feedforward_effort
        if self.mode == "stepped":
            self._state = self.inner.read()

    # ---- the JOINT_MODEL surface everything else reads
    def read(self):
        """The model's latest robot_msgs ``JointState``; at rest at 0 before it has computed anything."""
        state = self._latest()
        if state is not None:
            return state
        from robot_msgs.sensor import JointState

        return JointState(name=(self.name,), position=[0.0], velocity=[0.0], effort=[0.0])

    def command(self, command) -> None:
        if command.mode != "effort":
            # WHY (robot_models PEP 0011): a model is pushed on, never servoed; a position or velocity loop is firmware.
            raise ValueError(f"{self.name!r} is a physics model: it takes mode 'effort' (feedforward_effort = torque), "
                             f"not {command.mode!r}; a position or velocity loop belongs to the firmware twin")
        if command.max_effort is not None:
            from dataclasses import replace

            torque = min(max(command.feedforward_effort, -command.max_effort), command.max_effort)
            command = replace(command, feedforward_effort=torque, max_effort=None)
        self._push(command, self.period_s)

    def settings(self):
        """The model's settings as it holds them (a stepped joint's robot_msgs ``JointPhysics``), None if it has none."""
        return self.inner.settings()

    def run(self, utility: str):
        """``"reset"``: the model's own reset (back where it was built); the latest state is forgotten."""
        if utility != "reset":
            raise ValueError(f"{self.name!r} runs 'reset' only, got {utility!r}")
        result = self.inner.reset()
        self._state, self._effort = None, 0.0
        return result

    def close(self) -> None:
        self._closed = True


def inner_joint(model, period_s: float, *, name: str | None = None):
    """``model`` behind robot_models' ``JOINT_MODEL`` contract, ticking every ``period_s`` (one physics step).

    The slot is the FOC driver's one slot, ``robot_drivers.foc.model_slot`` (robot_drivers docs/peps/0004, Zach,
    2026-12-11: "the driver moteus one needs to be updated to use the same model slot"), so this twin takes exactly what
    ``GenericFOCDriver`` takes: a float ``JointModel`` (put behind JOINT_MODEL, named ``name``, else the model's own name,
    a MuJoCo joint's, else "joint"), None (the default ``RigidJointModel``), a part already built (``joint_model_part(...)``:
    pushed as it is through its fast path; its ``period_s`` must be the twin's physics step, see
    ``firmware_twin.physics_ticks``), or a model given as the ``joint_model`` signature, stepped or free-running, or any
    other part (``SignatureJoint`` over the slot; named ``name``, else its own name, a function's name, else "joint")."""

    import math

    from robot_drivers.foc import model_slot
    from robot_models.interfaces.joint_model import JointModelBehindContract

    if isinstance(model, SignatureJoint):
        model.period_s = float(period_s)  # WHY: the twin hands it back on a rebuild; the seam ticks per physics step
        return model
    if model is None:
        model = default_model()
    own_name = getattr(model, "name", None) or getattr(model, "__name__", None)
    slot = model_slot(model, name=name or own_name or "joint", period_s=period_s)
    part_period_s = slot.period_s
    if part_period_s is not None and not math.isclose(part_period_s, period_s, rel_tol=1e-12):
        raise ValueError(f"the joint part ticks every period_s {part_period_s} s, the twin's physics step is "
                         f"{period_s} s: build it with period_s=ticks_per_step / control rate")
    if isinstance(slot.model, JointModelBehindContract):
        # WHY the part itself, not the slot's push: its float fast path (``joint.step``) is the same tick without the
        # message (robot_models PEP 0011 measured ~8.5 us a pair; this twin runs a physics step every 167 us)
        return slot.model
    return SignatureJoint(slot, period_s, name=name or own_name or "joint")


class ServoJoint:
    """A servo model (robot_models' ``servo_model`` signature, PEP 0015) with the surface the firmware twin pushes on:
    q-axis CURRENT in, not torque. ``position_rad``, ``velocity_rad_s``, ``step_current(q_axis_current_a, dt_s)``,
    ``read()``, ``command(JointCommand(mode="current"))``, ``run("reset")``, ``period_s``.

    WHY current (robot_models docs/peps/0015-the-servo-s-inner-seam-is-current-and.md): the q-axis current is the last
    number the firmware decides; the motor model owns current -> torque. The board keeps its belief (its config Kt,
    ``torque_to_current``) and the model its physics (the motor's Kt), so a wrong ``motor.Kv`` in a board config shows
    as a tracking gap in the twin, as it would on a real rig.

    The hot loop takes the model's float fast path when it has one (``step_current`` + ``position_rad`` /
    ``velocity_rad_s``, robot_models' ``ServoModelFromParts``): no message per physics step (PEP 0011 measured ~8.5 us
    a message pair). Any other ``ServoModel`` (a plain callable) is called with a ``JointCommand.current`` once per
    physics step and read from the ``JointState`` it returns. A fork (``copy.copy``) copies the model (``copy.copy``
    for a fast-path model, whose motion is an immutable value; ``copy.deepcopy`` otherwise, as ``SignatureJoint``)."""

    def __init__(self, model, period_s: float, *, name: str = "joint"):
        if not callable(model):
            raise TypeError(f"a servo model is callable as model(JointCommand, dt_s=...), got {type(model).__name__}")
        self.servo_model, self.period_s, self.name = model, float(period_s), name
        self._fast = callable(getattr(model, "step_current", None)) and hasattr(model, "position_rad")
        self._state = None  # the last JointState of a message-only model
        self._current = 0.0
        self._closed = False

    @property
    def model(self):
        """The servo model as it was handed in."""
        return self.servo_model

    def __copy__(self) -> ServoJoint:
        import copy

        fork = object.__new__(type(self))
        fork.__dict__.update(self.__dict__)
        fork.servo_model = copy.copy(self.servo_model) if self._fast else copy.deepcopy(self.servo_model)
        return fork

    @property
    def position_rad(self) -> float:
        if self._fast:
            return self.servo_model.position_rad
        return 0.0 if self._state is None else float(self._state.position[0])

    @property
    def velocity_rad_s(self) -> float:
        if self._fast:
            return self.servo_model.velocity_rad_s
        return 0.0 if self._state is None else float(self._state.velocity[0])

    def step_current(self, q_axis_current_a: float, dt_s: float) -> None:
        """One physics step under a held q-axis current (A): the model's fast path, or one ``JointCommand.current``."""
        if self._closed:
            raise RuntimeError(f"{self.name!r} is closed")
        self._current = q_axis_current_a
        if self._fast:
            self.servo_model.step_current(q_axis_current_a, dt_s)
            return
        from robot_msgs.control import JointCommand

        self._state = self.servo_model(JointCommand.current(self.name, q_axis_current_a), dt_s=dt_s)

    def step(self, torque_nm: float, dt_s: float) -> None:
        raise ValueError(f"{self.name!r} is a servo model: it takes a q-axis current (step_current / mode 'current'), "
                         "not a torque; the motor model owns current -> torque (robot_models PEP 0015)")

    def read(self):
        """The model's latest robot_msgs ``JointState`` (a message-only model's own reply); for a fast-path model, its
        position and velocity with effort 0 (WHY: the fast path computes no torque; the twin reports the board's)."""
        if self._state is not None and not self._fast:
            return self._state
        from robot_msgs.sensor import JointState

        return JointState(name=(self.name,), position=[self.position_rad], velocity=[self.velocity_rad_s],
                          effort=[0.0])

    def command(self, command) -> None:
        if command.mode != "current":
            raise ValueError(f"{self.name!r} is a servo model: it takes mode 'current' (q_axis_current, A), not "
                             f"{command.mode!r} (robot_models PEP 0015)")
        self._current = command.q_axis_current
        reply = self.servo_model(command, dt_s=self.period_s)
        self._state = None if self._fast else reply  # WHY: a fast-path model holds its own motion

    def settings(self):
        return None

    def run(self, utility: str):
        """``"reset"``: the model's own reset (back where it was built)."""
        if utility != "reset":
            raise ValueError(f"{self.name!r} runs 'reset' only, got {utility!r}")
        reset = getattr(self.servo_model, "reset", None)
        if not callable(reset):
            raise ValueError(f"{type(self.servo_model).__name__} has no reset (not a ResettableServoModel)")
        reset()
        self._state, self._current = None, 0.0
        return None

    def close(self) -> None:
        self._closed = True


# WHY lazy (PEP 562): ``import driver_moteus`` stays stdlib-only (tests/lifted test_package_imports_with_the_standard_
# library_alone); robot_models is imported when a default model is first needed.
_FROM_ROBOT_MODELS = ("JointMotion", "RigidJoint", "RigidJointModel", "step_rigid_joint")


def __getattr__(name: str):
    if name in _FROM_ROBOT_MODELS:
        from robot_models import joint_model

        return getattr(joint_model, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


__all__ = ["JointModel", "JointMotion", "RigidJoint", "RigidJointModel", "ServoJoint", "SignatureJoint",
           "default_model", "inner_joint", "step_rigid_joint"]
