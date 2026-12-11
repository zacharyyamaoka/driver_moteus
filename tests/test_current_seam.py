"""The firmware twin pushes q-axis current into a servo model (robot_models PEP 0015 step 3). Frozen before the build.

- At a model Kt equal to the board's config Kt (and the model's gear the board's rotor_to_output_ratio), every reply
  and every model position is the one the torque path gives: bit for bit at ratio 1, to rounding through a gear.
- At a model Kt that differs from the board's, the twin tracks visibly differently: the firmware's belief and the
  motor's physics are two numbers now (the point of the change).
- The servo path is opt-in (`servo_model=`); `model=` and the torque path are unchanged.
"""

from __future__ import annotations

import copy
import math

import pytest

pytest.importorskip("robot_models")

from robot_models.actuators.servo.bldc.models import IdealMotor  # noqa: E402
from robot_models.actuators.servo.gearbox.models import IdealGearbox  # noqa: E402
from robot_models.actuators.servo.servo_model import servo_model_from_parts  # noqa: E402
from robot_models.joint_model import RigidJointModel  # noqa: E402
from robot_msgs.control import JointCommand, JointPhysics  # noqa: E402
from robot_msgs.sensor import JointState  # noqa: E402

from driver_moteus import ActuatorModel, MoteusCommand, MoteusConfig, MoteusPidConfig, VirtualClock  # noqa: E402
from driver_moteus import firmware_twin as core  # noqa: E402
from driver_moteus.firmware_twin import FirmwareTwin  # noqa: E402

PID = MoteusPidConfig(kp=200.0, ki=0.0, kd=4.0, ilimit=0.0)
INERTIA, DAMPING, COULOMB = 0.01, 0.05, 0.02

SCRIPT = (
    (MoteusCommand.position(0.5), 0.05),
    (MoteusCommand.position(0.5, maximum_torque_nm=0.3), 0.04),
    (MoteusCommand.velocity(-2.0), 0.03),
    (MoteusCommand.torque(0.15), 0.02),
    (MoteusCommand.position(-0.2, watchdog_timeout_s=0.01), 0.05),  # into the watchdog timeout
    (None, 0.01),  # the board's stop
    (MoteusCommand.position(0.1, velocity_limit_rad_s=3.0, accel_limit_rad_s2=40.0), 0.06),
)


def board_kt(config: MoteusConfig) -> float:
    return core.initial_state(config, model=RigidJointModel()).board.config.torque_constant


def servo(config: MoteusConfig, *, kt_scale: float = 1.0, inertia: float = INERTIA):
    ratio = core.initial_state(config, model=RigidJointModel()).board.config.rotor_to_output_ratio
    gearbox = None if ratio == 1.0 else IdealGearbox(gear_ratio=1.0 / ratio, gearbox_input_inertia=0.0)
    return servo_model_from_parts(IdealMotor(kt=board_kt(config) * kt_scale, rotor_inertia=0.0), gearbox,
                                  JointPhysics(inertia_kg_m2=inertia, damping_nm_s_rad=DAMPING, coulomb_nm=COULOMB))


def rigid(inertia: float = INERTIA):
    return RigidJointModel(inertia_kg_m2=inertia, damping_nm_s_rad=DAMPING, coulomb_nm=COULOMB)


def run(state):
    trace = []
    for command, dt in SCRIPT:
        if command is None:
            state = core.advance(core.stop(state), dt)
            reply = core.feedback(state)
        else:
            state, reply = core.step(state, command, dt)
        trace.append((reply, state.joint.position_rad, state.joint.velocity_rad_s, state.torque_nm))
    return trace


def test_matching_kt_at_ratio_1_is_the_torque_path_bit_for_bit():
    config = MoteusConfig(pid=PID)
    by_torque = run(core.initial_state(config, model=rigid()))
    by_current = run(core.initial_state(config, servo_model=servo(config)))
    assert by_current == by_torque
    assert abs(by_torque[0][1]) > 0.1  # it really moved


def test_matching_kt_through_a_gear_is_the_torque_path_to_rounding():
    config = MoteusConfig(pid=PID, rotor_to_output_ratio=0.1)
    by_torque = run(core.initial_state(config, model=rigid()))
    by_current = run(core.initial_state(config, servo_model=servo(config)))
    for (reply_t, q_t, v_t, tau_t), (reply_c, q_c, v_c, tau_c) in zip(by_torque, by_current, strict=True):
        assert q_c == pytest.approx(q_t, rel=1e-9, abs=1e-12)
        assert v_c == pytest.approx(v_t, rel=1e-9, abs=1e-9)
        assert tau_c == pytest.approx(tau_t, rel=1e-9, abs=1e-12)
        assert (reply_c.mode, reply_c.fault) == (reply_t.mode, reply_t.fault)


def test_a_model_kt_off_the_board_config_shows_as_a_tracking_gap():
    config = MoteusConfig(pid=PID)
    matching = run(core.initial_state(config, servo_model=servo(config)))
    weak = run(core.initial_state(config, servo_model=servo(config, kt_scale=0.7)))
    gap = max(abs(a[1] - b[1]) for a, b in zip(matching, weak, strict=True))
    assert gap > 1e-3, gap
    # the torque path cannot show it: its model only ever sees the board's own torque
    assert run(core.initial_state(config, model=rigid())) == matching


def test_the_twin_shell_takes_a_servo_model_and_steps_it():
    config = MoteusConfig(pid=PID)
    twin = FirmwareTwin(config, clock=VirtualClock(), servo_model=servo(config))
    state, _ = core.step(twin.state, MoteusCommand.position(0.3), 0.05)
    assert state.model.position_rad != 0.0


def test_step_is_pure_on_the_servo_path():
    config = MoteusConfig(pid=PID)
    state = core.initial_state(config, servo_model=servo(config))
    after, _ = core.step(state, MoteusCommand.position(0.5), 0.05)
    assert state.model.position_rad == 0.0 and after.model.position_rad != 0.0
    again, _ = core.step(state, MoteusCommand.position(0.5), 0.05)
    assert again.model.position_rad == after.model.position_rad


def test_a_servo_model_without_the_fast_path_is_pushed_by_message_with_the_same_result():
    config = MoteusConfig(pid=PID)
    fast = servo(config)

    class MessageOnly:
        """Only the `servo_model` signature: a JointCommand of mode "current" in, a JointState out."""

        def __init__(self, inner):
            self.inner = inner

        def __call__(self, current: JointCommand, /, *, dt_s: float) -> JointState:
            return self.inner(current, dt_s=dt_s)

    by_fast = run(core.initial_state(config, servo_model=fast))
    by_message = run(core.initial_state(config, servo_model=MessageOnly(servo(config))))
    assert by_message == by_fast


def test_a_torque_scale_on_the_current_path_is_refused():
    config = MoteusConfig(pid=PID)
    with pytest.raises(ValueError, match="torque_scale"):
        core.initial_state(config, servo_model=servo(config), actuator_model=ActuatorModel(torque_scale=0.9))


def test_model_and_servo_model_together_are_refused():
    config = MoteusConfig(pid=PID)
    with pytest.raises(ValueError, match="servo_model"):
        core.initial_state(config, model=rigid(), servo_model=servo(config))


def test_the_servo_joint_takes_current_only():
    config = MoteusConfig(pid=PID)
    joint = core.initial_state(config, servo_model=servo(config)).joint
    with pytest.raises(ValueError, match="current"):
        joint.step(0.1, 0.001)
    with pytest.raises(ValueError, match="current"):
        joint.command(JointCommand.effort("joint", 0.1))
    joint.command(JointCommand.current(joint.name, 1.0))
    state = joint.read()
    assert state.position[0] != 0.0 or state.velocity[0] != 0.0
    fork = copy.copy(joint)
    fork.command(JointCommand.current(joint.name, 1.0))
    assert fork.position_rad != joint.position_rad
    assert math.isfinite(joint.position_rad)


def test_matching_kt_on_the_can16_bench_rotor_config_is_the_torque_path_to_rounding():
    from driver_moteus.acceptance import CAN16_BENCH_ROTOR

    rec = CAN16_BENCH_ROTOR.config_of_record
    gains = MoteusPidConfig(kp=rec["servo.pid_position.kp"], ki=rec["servo.pid_position.ki"],
                            kd=rec["servo.pid_position.kd"], ilimit=rec["servo.pid_position.ilimit"],
                            iratelimit=rec["servo.pid_position.iratelimit"])
    config = MoteusConfig(rotor_to_output_ratio=rec["motor_position.rotor_to_output_ratio"], pid=gains)
    inertia = CAN16_BENCH_ROTOR.rotor_inertia_kg_m2
    by_torque = run(core.initial_state(config, model=rigid(inertia)))
    by_current = run(core.initial_state(config, servo_model=servo(config, inertia=inertia)))
    for (_, q_t, v_t, tau_t), (_, q_c, v_c, tau_c) in zip(by_torque, by_current, strict=True):
        assert q_c == pytest.approx(q_t, rel=1e-9, abs=1e-12)
        assert tau_c == pytest.approx(tau_t, rel=1e-9, abs=1e-12)
