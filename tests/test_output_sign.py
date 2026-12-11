"""The encoder frame and torque frame are reciprocal at the firmware / physical joint boundary."""

import pytest

from driver_moteus import MoteusCommand, MoteusConfig, MoteusPidConfig, RigidJointModel
from driver_moteus import firmware_twin as twin


@pytest.mark.parametrize(("configured", "sign"), [(1, 1), (-1, -1), (0, 1), (-7, -1)])
def test_output_sign_follows_vendor_config_and_keeps_joint_coordinates(configured, sign):
    state = twin.initial_state(model=RigidJointModel(position_rad=0.37, velocity_rad_s=-0.6))
    state = twin.conf_set(state, "motor_position.output.sign", configured)
    assert state.board.conf_get("motor_position.output.sign") == sign
    sample = twin.feedback(state)
    assert (sample.position_rad, sample.velocity_rad_s) == (sign * 0.37, sign * -0.6)
    assert (state.joint.position_rad, state.joint.velocity_rad_s) == (0.37, -0.6)


def test_reversed_output_tracks_same_board_target_with_mirrored_shaft_motion():
    config = MoteusConfig(pid=MoteusPidConfig(kp=200.0, ki=0.0, kd=4.0, ilimit=0.0))
    results = []
    for sign in (1, -1):
        state = twin.initial_state(config, model=RigidJointModel(inertia_kg_m2=0.01))
        state = twin.conf_set(state, "motor_position.output.sign", sign)
        state, _ = twin.step(state, MoteusCommand.position(0.25), 0.1)
        results.append((state, twin.feedback(state)))
    (direct, a), (reversed_joint, b) = results
    assert a.position_rad > 0.10
    assert b == a
    assert reversed_joint.joint.position_rad == pytest.approx(-direct.joint.position_rad)
    assert reversed_joint.joint.velocity_rad_s == pytest.approx(-direct.joint.velocity_rad_s)
