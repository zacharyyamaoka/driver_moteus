"""``FirmwareTwin``: the moteus firmware twin, a pure core over data and the real driver's async API as its I/O shell.

The firmware twin copies what runs ON the board (the config key table and its answers, clamp / quantize, refusals,
the mode machine, limits, fault codes, the position loop: ``MoteusBoard`` over ``firmware.py``). The joint it pushes on
is not the board's: it is a **model** plugged in from robot_models (any ``robot_models.joint_model.JointModel``:
``position_rad``, ``velocity_rad_s`` and ``step(torque_nm, dt_s)``), ``RigidJointModel`` by default; a servo ladder
rung's ``.joint_model()`` or one joint of a shared ``MujocoWorld`` plug in the same way (``joint_model.py``).
WHY (Zach, 2026-12-10): "a twin copies software, a model approximates physics".

**The twin talks to its model across robot_models' inner seam, ``JOINT_MODEL``** (robot_models PEP 0011; this
package's PEP 0003, amended 2026-12-10): the state holds ``joint``, the model behind that contract (``joint.read()`` is a
robot_msgs ``JointState``, ``joint.command(JointCommand(mode="effort"))`` one physics step, ``joint.run("reset")``), and
the hot loop pushes it through the contract's fast path, ``joint.step(torque, joint.period_s)``: the same tick without
the message. Swapping rigid, a servo rung or a shared MuJoCo joint is the ``model=`` argument; the twin does not change.
A model given as robot_models' ``joint_model`` signature (PEP 0013) plugs in the same way: a stepped callable
(``SteppedRigidJoint``, a plain function) is called once per physics step, a ``FreeRunning`` one is written to and read
(``joint_model.SignatureJoint``). The slot is the FOC driver's one slot, ``robot_drivers.foc.model_slot`` (robot_drivers
docs/peps/0004): this twin takes exactly the model objects ``GenericFOCDriver`` takes, and a model with its own tick
(a part's ``period_s``) sets the physics step in whole board ticks (``physics_ticks``); the board's loop stays its own.

**A servo model takes current, not torque** (robot_models PEP 0015, opt-in: ``servo_model=`` instead of ``model=``):
the twin then pushes the q-axis current the board drove (its ``status.q_a``; the firmware's own belief of Kt is inside
the board) into a robot_models ``ServoModel`` (``servo_model_from_parts(motor, gearbox, load)``), whose motor model owns
current -> torque. A board config whose Kv/Kt is wrong then shows as a tracking gap, as on a real rig; at a matching Kt
the numbers are the torque path's (tests/test_current_seam.py). The hot loop uses the model's float fast path
(``step_current``) when it has one (``joint_model.ServoJoint``).

**The core is pure functions over a frozen ``FirmwareState``** (Zach, 2026-12-10: "we want to follow like functional
programming so really the contract than is just like the data types that the driver needs to accept and produce"):

    state = initial_state(MoteusConfig(), model=RigidJointModel())
    state, reply = step(state, MoteusCommand.position(0.5), 0.01)    # reply: MoteusFeedback at receipt
    state = conf_set(state, "servo.pid_position.kp", 40.0)            # ConfError as the board refuses
    value = conf_get(state, "servo.pid_position.kp")

Each returns a new state and leaves its input untouched (the board and the model are copied before they change; a
joint of a shared MuJoCo world is the exception: its copies share the one world, see ``FirmwareState``).
``FirmwareTwin`` (was ``MoteusServoTwin``, still importable under that name) is a thin shell: it holds one state, maps
its clock to ``advance_to`` and its coroutines to these functions.

Lifted from bam_ws ``bam_sim.twin_hardware.MoteusTwinHardware`` (docs/provenance.md): the same time model and reply
semantics, with its physics/controller seam (``MjcfEngine`` + ``MoteusMjcfAdapter``, which ran the lifted PID twin)
replaced by a ``MoteusBoard`` (the firmware: config table, mode machine, limits, faults) and any model with
``position_rad``, ``velocity_rad_s`` and ``step(torque_nm, dt_s)`` (``RigidJointModel`` by default).

Time model (as lifted): the model's time 0 is the clock's reading at construction. Every call first integrates the
model, under the command latched until then, over the whole physics steps that fit before the clock's present reading,
never past it; between clock readings nothing moves. A physics step samples the model once and runs the board's
control ticks that fit in it (``ticks_per_step`` x ``1 / control rate``) on that sample; the model gets their mean
torque. ``cycle`` samples the feedback first (the state at receipt), then latches the command, then spends
``reply_delay_s`` on the clock and returns the sample taken earlier.

WHY the reply is the state at receipt (lifted): a moteus answers a frame's reads while processing the frame (mjlib
``multiplex/micro_server.cc``, ``ProcessSubframeRead``), and a command write only fills ``command_``, applied at a
later ``Poll()`` (moteus ``fw/moteus_controller.cc``).

Configuration is the board's: ``conf_get`` / ``conf_set`` go to the simulated board's table and answer as the board
does (an unknown key is refused with its ERR line and changes nothing; any value text is accepted the way mjlib parses
it; ``pwm_rate_hz`` and ``max_current_A`` are clamped by the board's update callback). An accepted change takes effect
on the next control tick. ``persist=True`` is refused: the twin has no flash to write (its flash is the image it was
built from, plus the ``MoteusConfig`` it was given).
"""

from __future__ import annotations

import asyncio
import copy
import math
import time
from collections.abc import Callable
from dataclasses import dataclass, replace
from pathlib import Path
from typing import TYPE_CHECKING, Protocol

from . import firmware as fw
from .actuator_model import ActuatorModel
from .board import MoteusBoard
from .conf_table import ConfError, ConfTable
from .config import PID_KEYS, MoteusConfig
from .hardware import MoteusConfigError
from .joint_model import JointModel, ServoJoint, SignatureJoint, inner_joint
from .types import MoteusCommand, MoteusFeedback, MoteusPidConfig

if TYPE_CHECKING:  # WHY: ``import driver_moteus`` stays stdlib-only; robot_models is imported when a state is built
    from robot_models.interfaces.joint_model import JointModelBehindContract

# WHY: clock readings are large floats (a monotonic clock sits at thousands of seconds), so an elapsed time that is a
# whole number of physics steps can fall a few ulps short of it (lifted).
CLOCK_TOLERANCE_S = 1e-9
DEFAULT_TICKS_PER_STEP = 5


class TwinClock(Protocol):
    def monotonic(self) -> float: ...

    async def sleep(self, seconds: float) -> None: ...


class WallClock:
    """The machine's monotonic clock: the twin then runs in real time, like the board."""

    def monotonic(self) -> float:
        return time.monotonic()

    async def sleep(self, seconds: float) -> None:
        await asyncio.sleep(seconds)


class VirtualClock:
    """A clock whose time moves only when slept on (or ``advance``d): deterministic tests and faster-than-real runs."""

    def __init__(self, start_s: float = 1000.0):
        self.now_s = float(start_s)
        self.sleeps: list[float] = []

    def monotonic(self) -> float:
        return self.now_s

    async def sleep(self, seconds: float) -> None:
        self.sleeps.append(float(seconds))
        self.advance(seconds)

    def advance(self, seconds: float) -> None:
        if seconds > 0.0:
            self.now_s += float(seconds)


# ---------------------------------------------------------------------------------------------- the pure core

TorqueModel = Callable[[float, MoteusFeedback, float], float]


@dataclass(frozen=True)
class FirmwareState:
    """Everything the firmware twin is at one instant: the board (config table, mode, fault, loop state, queued frames),
    the model it drives (the joint: a robot_models ``JointModel``), the present (``time_s``, s since power-up) and how
    far the model has been integrated (``model_time_s``: whole physics steps, never past the present), the board's last
    mean torque (output N.m), the physics step's size in control ticks and the actuator's torque model (board torque ->
    applied torque).

    ``joint`` is the model behind robot_models' ``JOINT_MODEL`` contract (``joint_model.inner_joint``), ticking once per
    physics step; ``model`` is the model inside it (a float ``JointModel``, or a model given as the ``joint_model``
    signature: a ``joint_model.SignatureJoint``, stepped or free-running).

    Treat it as a value: the functions below never change a state they are given (they copy the board and the joint
    first: ``copy.copy`` of the part copies its model). WHY a model must survive ``copy.copy``: that is how a state
    forks it. A joint of a shared ``MujocoWorld``
    copies to a second handle on the SAME world (its state is the world's, which every twin on it shares), so for it a
    fork is not independent: step such twins forward only, one physics step per world tick
    (tests/test_shared_mujoco_world.py).
    """

    board: MoteusBoard
    joint: JointModelBehindContract | SignatureJoint | ServoJoint
    time_s: float = 0.0
    model_time_s: float = 0.0
    torque_nm: float = 0.0
    ticks_per_step: int = DEFAULT_TICKS_PER_STEP
    torque_model: TorqueModel | None = None

    @property
    def physics_dt_s(self) -> float:
        return self.ticks_per_step * self.board.config.period_s

    @property
    def model(self) -> JointModel:
        """The model behind the seam (``RigidJointModel``, a servo rung's joint, a MuJoCo joint, a stepped callable, a
        ``FreeRunning``)."""
        return self.joint.model


def initial_state(config: MoteusConfig | None = None, *, model: JointModel | None = None,
                  image: str | Path | ConfTable | None = None, bus_voltage_v: float = 24.0,
                  temperature_c: float = 30.0, ticks_per_step: int | None = None,
                  actuator_model: ActuatorModel | None = None, joint_name: str | None = None,
                  servo_model=None) -> FirmwareState:
    """A powered-up board flashed with ``config`` (the commissioned board it describes), STOPPED, at time 0.

    ``model``: a float ``JointModel``, a ``joint_model_part`` already built on the physics step's clock, a model given as
    the ``joint_model`` signature (a stepped callable or a ``FreeRunning``), or None (the default ``RigidJointModel``);
    either way the state pushes it through ``JOINT_MODEL`` (``joint_model.inner_joint``,
    named ``joint_name``). Raises ``ConfError`` for a config key the board's image lacks.

    ``servo_model`` (opt-in, instead of ``model``): a robot_models ``ServoModel`` (``servo_model_from_parts(...)``, or
    any callable of the ``servo_model`` signature). The twin then pushes the board's q-axis CURRENT into it, and the
    motor model owns current -> torque (robot_models PEP 0015); see ``joint_model.ServoJoint``. An
    ``actuator_model`` with a ``torque_scale`` is refused on that path: a drivetrain's departure from the firmware is
    the motor's (or gearbox's) model now, so it goes in its Kt (or efficiency). WHY a keyword of its own, not detected
    from ``model=``: a stepped ``joint_model`` callable and a ``servo_model`` callable look the same at run time.

    ``ticks_per_step`` (board control ticks per physics step): None takes the model's own tick when it has one (a
    part's ``period_s``, ``physics_ticks``), else ``DEFAULT_TICKS_PER_STEP``.
    """

    if ticks_per_step is not None and (not isinstance(ticks_per_step, int) or ticks_per_step < 1):
        raise ValueError("ticks_per_step must be an integer >= 1")
    board = MoteusBoard(image, bus_voltage_v=bus_voltage_v, temperature_c=temperature_c)
    for key, value in (config or MoteusConfig()).conf_items().items():
        try:
            board.conf_set(key, value)
        except ConfError as error:
            error.key = key  # the shell names the key in its MoteusConfigError
            raise
    board.conf_write()
    if ticks_per_step is None:
        ticks_per_step = physics_ticks(model if servo_model is None else None, board.config.period_s)
    period_s = ticks_per_step * board.config.period_s
    if servo_model is not None:
        if model is not None:
            raise ValueError("give model= (a joint pushed with torque) or servo_model= (a servo pushed with current), "
                             "not both")
        if actuator_model is not None and actuator_model.torque_scale is not None:
            raise ValueError("actuator_model.torque_scale is the drivetrain, which the servo model owns on the current "
                             "path (robot_models PEP 0015): fold it into the motor's kt, not the twin")
        joint = ServoJoint(servo_model, period_s, name=joint_name or getattr(servo_model, "name", None) or "joint")
    else:
        joint = inner_joint(model, period_s, name=joint_name)
    return FirmwareState(board=board, joint=joint, ticks_per_step=ticks_per_step,
                         torque_model=(actuator_model or ActuatorModel()).torque_model())


def physics_ticks(model, control_period_s: float) -> int:
    """Board control ticks per physics step for ``model``: its own tick in whole control ticks when it has one (a part's
    ``period_s``: rigid or a ladder rung at 1 ms is 30 ticks of a 30 kHz board, a MuJoCo joint its world timestep),
    else ``DEFAULT_TICKS_PER_STEP``. A tick that is no whole number of control ticks is refused (ValueError).

    WHY the model's tick sets the step (robot_drivers docs/peps/0004): every FOC driver takes the same model objects;
    ``GenericFOCDriver`` runs its loop once per model tick, this twin runs the board's own ticks inside one. The board's
    rate never changes for the model (it is the firmware's)."""

    if model is None:
        return DEFAULT_TICKS_PER_STEP
    from robot_drivers.foc import own_tick_s

    tick_s = own_tick_s(model)
    if tick_s is None:
        return DEFAULT_TICKS_PER_STEP
    ticks = round(tick_s / control_period_s)
    if ticks < 1 or not math.isclose(ticks * control_period_s, tick_s, rel_tol=1e-9):
        raise ValueError(f"the model ticks every {tick_s} s, not a whole number of the board's {control_period_s} s "
                         "control ticks: build it with period_s = n / control rate")
    return ticks


def feedback(state: FirmwareState) -> MoteusFeedback:
    """What a query reads now: the model's position and velocity, the board's torque, mode, fault and sensors."""

    board = state.board
    return MoteusFeedback(position_rad=board.output_sign * state.joint.position_rad,
                          velocity_rad_s=board.output_sign * state.joint.velocity_rad_s,
                          torque_nm=float(state.torque_nm), mode=board.mode, fault=board.fault,
                          voltage_v=board.bus_voltage_v, temperature_c=board.temperature_c)


def _fork(state: FirmwareState) -> tuple[MoteusBoard, JointModelBehindContract | SignatureJoint | ServoJoint]:
    return state.board.copy(), copy.copy(state.joint)


def advance_to(state: FirmwareState, time_s: float) -> FirmwareState:
    """Move the present to ``time_s``, integrating, under the command latched so far, every whole physics step that
    ends at or before it (never past it: the remainder waits for the next call).

    A physics step samples the model once, runs the board's ``ticks_per_step`` control ticks on that sample and pushes
    the model with their mean applied torque, one ``JOINT_MODEL`` effort tick (the contract's fast path,
    ``joint.step``). Nothing moves between steps.
    """

    present = max(state.time_s, float(time_s))
    if state.model_time_s + state.physics_dt_s > present + CLOCK_TOLERANCE_S:
        return state if present == state.time_s else replace(state, time_s=present)
    board, joint = _fork(state)
    if isinstance(joint, ServoJoint):
        return _advance_current(state, board, joint, present)
    torque_model = state.torque_model or ActuatorModel().torque_model()
    now, torque = state.model_time_s, state.torque_nm
    while True:
        dt = state.ticks_per_step * board.config.period_s
        if now + dt > present + CLOCK_TOLERANCE_S:
            break
        if dt != joint.period_s:
            # WHY: a ``conf set servo.pwm_rate_hz`` changes the board's control period, so one physics step; the seam
            # ticks once per physics step, so its clock follows (on this fork only).
            joint.period_s = dt
        # WHY: motor_position.h signs the output encoder and bldc_servo_control.h signs the drive current.
        # The board operates in output coordinates while the joint model integrates physical shaft torque.
        sign = board.output_sign
        position, velocity = sign * joint.position_rad, sign * joint.velocity_rad_s
        sample = MoteusFeedback(position_rad=position, velocity_rad_s=velocity)
        board_sum = applied_sum = 0.0
        for _ in range(state.ticks_per_step):
            tick = board.tick(position, velocity)
            board_sum += tick.torque_nm
            applied_sum += torque_model(tick.torque_nm, sample, dt)
        torque = board_sum / state.ticks_per_step
        # WHY the fast path, not a JointCommand message (robot_models PEP 0011 measured ~8.5 us per message pair; a
        # physics step here is 167 us of simulated time at the board's 30 kHz): the same tick, effort read back the same.
        joint.step(sign * applied_sum / state.ticks_per_step, dt)
        now += dt
    return replace(state, board=board, joint=joint, time_s=present, model_time_s=now, torque_nm=torque)


def _tick_current(board: MoteusBoard, torque_nm: float) -> float:
    """The q-axis current (rotor A) the board drove this tick: the firmware's own ``status.q_a`` when the tick's torque
    came from it (``position_common`` sets ``torque = current_to_torque(q_a) / ratio``, so that is an exact check), else
    the board's ``torque_to_current`` of the tick's torque (brake, a stopped timeout, a board that keeps no ``q_a``:
    the release core). WHY q_a first: it is the number the firmware decided; converting the torque back would round."""
    config = board.config
    if torque_nm == 0.0:
        return 0.0
    q_a = board.status.q_a
    if fw.current_to_torque(config, q_a) / config.rotor_to_output_ratio == torque_nm:
        return q_a
    return fw.torque_to_current(config, torque_nm * config.rotor_to_output_ratio)


def _advance_current(state: FirmwareState, board: MoteusBoard, joint: ServoJoint, present: float) -> FirmwareState:
    """``advance_to``'s loop on the current path: the same physics steps and board ticks, the model pushed with the mean
    q-axis current of each step's ticks (``joint.step_current``, a float, no message) instead of their mean torque.

    WHY no torque_model here: the firmware's belief (its config Kt) is in ``board.tick``; the physics (the motor's Kt)
    is the servo model's. — see robot_models docs/peps/0015-the-servo-s-inner-seam-is-current-and.md"""
    now, torque = state.model_time_s, state.torque_nm
    ticks = state.ticks_per_step
    while True:
        dt = ticks * board.config.period_s
        if now + dt > present + CLOCK_TOLERANCE_S:
            break
        if dt != joint.period_s:
            joint.period_s = dt
        # WHY the sign (as the torque path): the board drives output-signed current; the model integrates the shaft.
        sign = board.output_sign
        position, velocity = sign * joint.position_rad, sign * joint.velocity_rad_s
        board_sum = current_sum = 0.0
        for _ in range(ticks):
            tick = board.tick(position, velocity)
            board_sum += tick.torque_nm
            current_sum += _tick_current(board, tick.torque_nm)
        torque = board_sum / ticks
        joint.step_current(sign * current_sum / ticks, dt)
        now += dt
    return replace(state, board=board, joint=joint, time_s=present, model_time_s=now, torque_nm=torque)


def advance(state: FirmwareState, dt_s: float) -> FirmwareState:
    return advance_to(state, state.time_s + dt_s)


def receive(state: FirmwareState, command: MoteusCommand) -> tuple[FirmwareState, MoteusFeedback]:
    """A command frame arrives: the reply is the state at receipt; the command is latched for the next tick.

    WHY the reply is the state at receipt (lifted): a moteus answers a frame's reads while processing the frame (mjlib
    ``multiplex/micro_server.cc``, ``ProcessSubframeRead``), and a command write only fills ``command_``, applied at a
    later ``Poll()`` (moteus ``fw/moteus_controller.cc``).
    """

    reply = feedback(state)
    board = state.board.copy()
    board.command(command)
    return replace(state, board=board), reply


def step(state: FirmwareState, command: MoteusCommand, dt_s: float) -> tuple[FirmwareState, MoteusFeedback]:
    """``receive`` the command, then ``advance`` ``dt_s``: the next state and the reply the board sent at receipt."""

    state, reply = receive(state, command)
    return advance(state, dt_s), reply


def stop(state: FirmwareState) -> FirmwareState:
    board = state.board.copy()
    board.stop()
    return replace(state, board=board)


def conf_get(state: FirmwareState, key: str) -> float | int:
    """``conf get``: the value the board holds; ``ConfError`` (its ERR line) for a key it lacks."""

    return state.board.conf_get(key)


def conf_set(state: FirmwareState, key: str, value: float | int | bool | str) -> FirmwareState:
    """``conf set``: the state with the value the board would store (after its update callback's clamps). Raises
    ``ConfError`` for a key the board lacks; any value text is accepted the way mjlib parses it."""

    board = state.board.copy()
    board.conf_set(key, value)
    return replace(state, board=board)


def conf_enumerate(state: FirmwareState) -> list[str]:
    return state.board.conf_enumerate()


def with_environment(state: FirmwareState, *, bus_voltage_v: float | None = None,
                     temperature_c: float | None = None) -> FirmwareState:
    """What the board measures about its surroundings (the twin's only input a real board gets from physics)."""

    board = state.board.copy()
    if bus_voltage_v is not None:
        board.bus_voltage_v = float(bus_voltage_v)
    if temperature_c is not None:
        board.temperature_c = float(temperature_c)
    return replace(state, board=board)


# ---------------------------------------------------------------------------------------------- the I/O shell


class FirmwareTwin:
    """The firmware twin behind the real driver's constructor shape and async methods: one ``FirmwareState`` and a clock."""

    environment = "sim"
    edge = "twin"
    simulated = True

    def __init__(
        self,
        config: MoteusConfig | None = None,
        can_id: int = 1,
        *,
        clock: TwinClock | None = None,
        model: JointModel | None = None,
        image: str | Path | ConfTable | None = None,
        bus_voltage_v: float = 24.0,
        temperature_c: float = 30.0,
        reply_delay_s: float = 0.0,
        ticks_per_step: int | None = None,
        actuator_model: ActuatorModel | None = None,
        joint_name: str | None = None,
        servo_model=None,
    ):
        if not isinstance(can_id, int) or not 1 <= can_id <= 126:
            raise ValueError("can_id must be an integer in [1, 126]")
        if not math.isfinite(reply_delay_s) or reply_delay_s < 0.0:
            raise ValueError("reply_delay_s must be finite and >= 0")
        if ticks_per_step is not None and (not isinstance(ticks_per_step, int) or ticks_per_step < 1):
            raise ValueError("ticks_per_step must be an integer >= 1")
        self.config = config or MoteusConfig()
        self.can_id = can_id
        # WHY id.id = can_id (2026-12-10, Servo M1 CAN16 sim rung): a board's CAN id IS its id.id; the image's default
        # (11, the CAN 11 dump) made a twin on any other id answer the real part's id.id bracket with the wrong board.
        named = self.config.conf_items().get("id.id")
        if named is not None and int(named) != can_id:
            raise ValueError(f"config sets id.id {named} but the twin is CAN {can_id}")
        self.config = replace(self.config, extra={**dict(self.config.extra), "id.id": can_id})
        try:
            # WHY applied and flashed at construction: the twin's flash IS the commissioned board this config describes.
            self.state = initial_state(self.config, model=model, image=image, bus_voltage_v=bus_voltage_v,
                                       temperature_c=temperature_c, ticks_per_step=ticks_per_step,
                                       actuator_model=actuator_model, joint_name=joint_name,
                                       servo_model=servo_model)
        except ConfError as error:
            raise MoteusConfigError(getattr(error, "key", "?"), str(error)) from None
        self._clock = clock if clock is not None else WallClock()
        self._reply_delay_s = float(reply_delay_s)
        self._origin_s = self._clock.monotonic()
        self._closed = False

    # ------------------------------------------------------------------ views of the state

    @property
    def board(self) -> MoteusBoard:
        return self.state.board

    @property
    def model(self) -> JointModel:
        """The float model this twin pushes on (a robot_models ``JointModel``), inside ``joint``."""
        return self.state.model

    @property
    def joint(self) -> JointModelBehindContract | SignatureJoint:
        """The model behind robot_models' ``JOINT_MODEL`` contract: ``joint.read()`` is a robot_msgs ``JointState``
        (position, velocity, the effort applied in the last physics step, stamped in model time)."""
        return self.state.joint

    @property
    def physics_dt_s(self) -> float:
        return self.state.physics_dt_s

    @property
    def _model_time_s(self) -> float:
        return self.state.model_time_s

    def _advance_to_present(self) -> None:
        self.state = advance_to(self.state, self._clock.monotonic() - self._origin_s)

    def _feedback(self) -> MoteusFeedback:
        return feedback(self.state)

    # ------------------------------------------------------------------ the surface the real driver has

    @property
    def clock(self) -> TwinClock:
        return self._clock

    async def cycle(self, command: MoteusCommand) -> MoteusFeedback:
        self._advance_to_present()
        self.state, feedback_at_receipt = receive(self.state, command)
        if self._reply_delay_s > 0.0:
            await self._clock.sleep(self._reply_delay_s)
            self._advance_to_present()
        return feedback_at_receipt

    async def query(self) -> MoteusFeedback:
        self._advance_to_present()
        return self._feedback()

    async def stop(self, *, query: bool = False) -> MoteusFeedback | None:
        self._advance_to_present()
        self.state = stop(self.state)
        return self._feedback() if query else None

    async def read_pid_config(self) -> MoteusPidConfig:
        return MoteusPidConfig(**{name: float(self.board.conf_get(key)) for name, key in PID_KEYS.items()})

    async def read_control_rate_hz(self) -> float:
        # WHY the configured rate, as the real driver reads ``servo.pwm_rate_hz`` (the board's PWM rate).
        return float(self.board.conf_get("servo.pwm_rate_hz"))

    async def read_rotor_to_output_ratio(self) -> float:
        return float(self.board.conf_get("motor_position.rotor_to_output_ratio"))

    async def configure_rotor_to_output_ratio(self, ratio: float, *, persist: bool = False,
                                              stop_first: bool = True) -> None:
        ratio = float(ratio)
        if not math.isfinite(ratio) or ratio <= 0.0:
            raise ValueError("ratio must be finite and > 0")
        self._refuse_persist(persist)
        if stop_first:
            await self.stop()
        self._board_set("motor_position.rotor_to_output_ratio", ratio)

    async def configure_pid(self, config: MoteusPidConfig, *, persist: bool = False, stop_first: bool = True) -> None:
        """As the real driver: the modeled PID keys, then ``max_desired_rate`` 0; RAM only on the twin."""

        self._refuse_persist(persist)
        if stop_first:
            await self.stop()
        self._advance_to_present()
        for name, key in PID_KEYS.items():
            self._board_set(key, float(getattr(config, name)))
        self._board_set("servo.pid_position.max_desired_rate", 0.0)

    async def configure_external_trajectory_mode(self, *, persist: bool = False, stop_first: bool = True) -> None:
        self._refuse_persist(persist)
        if stop_first:
            await self.stop()
        for key, value in (("servo.default_velocity_limit", math.nan), ("servo.default_accel_limit", math.nan),
                           ("servo.max_position_slip", math.nan), ("servo.max_velocity_slip", math.nan),
                           ("servo.pid_position.max_desired_rate", 0.0)):
            self._board_set(key, value)

    async def conf_get(self, key: str) -> float:
        self._advance_to_present()
        try:
            return float(conf_get(self.state, key))
        except ConfError as error:
            raise MoteusConfigError(key, str(error)) from None

    async def conf_set(self, key: str, value: float | int | bool | str, *, persist: bool = False) -> None:
        self._refuse_persist(persist)
        self._advance_to_present()
        self._board_set(key, value)

    async def conf_write(self) -> None:
        self._refuse_persist(True)

    async def conf_enumerate(self) -> list[str]:
        """Every ``key value`` line, as ``conf enumerate`` (and ``moteus_tool --dump-config``) print them."""

        return conf_enumerate(self.state)

    async def apply_config(self, *, persist: bool = False) -> None:
        """Write this driver's ``MoteusConfig`` to the board (RAM)."""

        self._refuse_persist(persist)
        for key, value in self.config.conf_items().items():
            await self.conf_set(key, value)

    def set_environment(self, *, bus_voltage_v: float | None = None, temperature_c: float | None = None) -> None:
        """Change what the board measures about its surroundings (the twin's only: a real board's are physics)."""

        self.state = with_environment(self.state, bus_voltage_v=bus_voltage_v, temperature_c=temperature_c)

    def close(self) -> None:
        self._closed = True

    # ------------------------------------------------------------------ helpers

    def _board_set(self, key: str, value: float | int | bool | str) -> None:
        try:
            self.state = conf_set(self.state, key, value)
        except ConfError as error:
            raise MoteusConfigError(key, str(error)) from None

    @staticmethod
    def _refuse_persist(persist: bool) -> None:
        if persist:
            raise ValueError("the twin has no flash: configuration is RAM only (persist=False)")


# WHY kept: the name before the firmware-twin rename (2026-12-10); callers keep working.
MoteusServoTwin = FirmwareTwin

__all__ = ["FirmwareState", "FirmwareTwin", "JointModel", "MoteusServoTwin", "TwinClock", "VirtualClock", "WallClock",
           "advance", "advance_to", "conf_enumerate", "conf_get", "conf_set", "feedback", "initial_state", "physics_ticks",
           "receive",
           "step", "stop", "with_environment"]
