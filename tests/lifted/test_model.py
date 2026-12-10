from __future__ import annotations

import math
from dataclasses import replace

import pytest

from driver_moteus import (
    MOTEUS_CONTROLLER_STATE_VECTOR_SIZE,
    MoteusCommand,
    MoteusControllerState,
    MoteusDigitalTwin,
    MoteusFeedback,
    MoteusPidConfig,
    accept_moteus_command,
    controller_state_from_vector,
    controller_state_to_vector,
    step_moteus_controller,
)

TAU = 2.0 * math.pi


def test_outer_loop_matches_pinned_firmware_equation_and_update_order():
    config = MoteusPidConfig(
        kp=6.0,
        ki=2.0,
        kd=0.3,
        iratelimit=-1.0,
        ilimit=10.0,
        velocity_threshold_rev_s=0.0,
    )
    command = MoteusCommand.combined(
        position_rad=1.2,
        velocity_rad_s=0.4,
        feedforward_torque_nm=0.7,
        kp_scale=0.5,
        kd_scale=0.25,
        ilimit_scale=0.8,
    )
    feedback = MoteusFeedback(position_rad=0.2, velocity_rad_s=-0.1)
    state = accept_moteus_command(MoteusControllerState(), command)

    output, next_state = step_moteus_controller(state, feedback, config, dt_s=0.01)

    control_position_rad = 1.2 + 0.4 * 0.01
    firmware_error_rev = (0.2 - control_position_rad) / TAU
    firmware_error_rate_rev_s = (-0.1 - 0.4) / TAU
    integral_nm = firmware_error_rev * 2.0 * 0.01
    p_raw_nm = 0.5 * 6.0 * firmware_error_rev
    d_raw_nm = 0.25 * 0.3 * firmware_error_rate_rev_s
    pid_torque_nm = -(p_raw_nm + d_raw_nm + integral_nm)

    assert output.control_position_rad == pytest.approx(control_position_rad)
    assert output.measured_minus_control_position_rev == pytest.approx(firmware_error_rev)
    assert output.measured_minus_control_velocity_rev_s == pytest.approx(firmware_error_rate_rev_s)
    assert output.p_raw_nm == pytest.approx(p_raw_nm)
    assert output.integral_raw_nm == pytest.approx(integral_nm)
    assert output.d_raw_nm == pytest.approx(d_raw_nm)
    assert output.pid_torque_nm == pytest.approx(pid_torque_nm)
    assert output.requested_torque_nm == pytest.approx(pid_torque_nm + 0.7)
    assert output.applied_torque_nm == output.requested_torque_nm
    assert not next_state.command_pending


def test_integral_rate_limit_precedes_scaled_absolute_clamp():
    config = MoteusPidConfig(
        kp=0.0,
        ki=100.0,
        kd=0.0,
        iratelimit=0.25,
        ilimit=0.015,
    )
    state = accept_moteus_command(
        MoteusControllerState(integral_nm=0.014),
        MoteusCommand.position(-TAU),
    )

    first, state = step_moteus_controller(
        state,
        MoteusFeedback(position_rad=0.0, velocity_rad_s=0.0),
        config,
        dt_s=0.02,
    )
    # Raw update would be +2 Nm. iratelimit first makes it +0.005 Nm,
    # then ilimit clamps the accumulated value to +0.015 Nm.
    assert first.integral_raw_nm == pytest.approx(0.015)

    zero_scaled, _ = step_moteus_controller(
        accept_moteus_command(
            replace(state, integral_nm=0.01),
            MoteusCommand.combined(
                position_rad=-TAU,
                ilimit_scale=0.0,
            ),
        ),
        MoteusFeedback(position_rad=0.0, velocity_rad_s=0.0),
        config,
        dt_s=0.02,
    )
    assert zero_scaled.integral_raw_nm == 0.0


def test_new_position_packets_reset_target_but_ticks_between_packets_integrate():
    twin = MoteusDigitalTwin(MoteusPidConfig(kp=0.0, ki=0.0, kd=0.0))
    command = MoteusCommand.combined(position_rad=0.0, velocity_rad_s=1.0)
    feedback = MoteusFeedback(position_rad=0.0, velocity_rad_s=0.0)

    first = twin.cycle(command, feedback, 0.01)
    between_packets = twin.step(feedback, 0.01)
    resent = twin.cycle(command, feedback, 0.01)

    assert first.control_position_rad == pytest.approx(0.01)
    assert between_packets.control_position_rad == pytest.approx(0.02)
    assert resent.control_position_rad == pytest.approx(0.01)


def test_nan_position_velocity_mode_captures_once_then_integrates():
    config = MoteusPidConfig(
        kp=0.0,
        ki=0.0,
        kd=1.0,
        velocity_zero_capture_threshold_rev_s=0.05,
    )
    twin = MoteusDigitalTwin(config)
    feedback = MoteusFeedback(position_rad=0.7, velocity_rad_s=0.2)
    command = MoteusCommand.velocity(velocity_rad_s=1.0)

    first = twin.cycle(command, feedback, 0.01)
    second = twin.step(feedback, 0.01)

    # 0.2 rad/s is below the firmware's 0.05 rev/s capture threshold.
    assert first.control_position_rad == pytest.approx(0.7)
    assert first.control_velocity_rad_s == 0.0
    assert second.control_position_rad == pytest.approx(0.71)
    assert second.control_velocity_rad_s == pytest.approx(1.0)


def test_torque_position_velocity_and_combined_are_one_command_contract():
    config = MoteusPidConfig(kp=4.0, ki=0.0, kd=0.1)
    feedback = MoteusFeedback(position_rad=0.3, velocity_rad_s=-0.2)

    torque = MoteusDigitalTwin(config).cycle(MoteusCommand.torque(0.37), feedback, 0.001)
    assert torque.pid_torque_nm == 0.0
    assert torque.requested_torque_nm == pytest.approx(0.37)

    position = MoteusDigitalTwin(config).cycle(MoteusCommand.position(0.5), feedback, 0.001)
    assert position.requested_torque_nm > 0.0

    velocity_twin = MoteusDigitalTwin(config)
    velocity_twin.cycle(MoteusCommand.velocity(1.0), feedback, 0.001)
    velocity = velocity_twin.step(feedback, 0.001)
    assert velocity.control_velocity_rad_s == pytest.approx(1.0)

    combined = MoteusDigitalTwin(config).cycle(
        MoteusCommand.combined(
            position_rad=0.5,
            velocity_rad_s=0.1,
            feedforward_torque_nm=0.2,
        ),
        feedback,
        0.001,
    )
    assert combined.feedforward_torque_nm == pytest.approx(0.2)
    assert combined.requested_torque_nm == pytest.approx(combined.pid_torque_nm + 0.2)


def test_torque_model_is_a_pure_post_pid_seam_and_explicit_clamp_precedes_it():
    seen: list[tuple[float, MoteusFeedback, float]] = []

    def half_torque(requested_nm: float, feedback: MoteusFeedback, dt_s: float) -> float:
        seen.append((requested_nm, feedback, dt_s))
        return 0.5 * requested_nm

    twin = MoteusDigitalTwin(
        MoteusPidConfig(kp=100.0, ki=0.0, kd=0.0),
        torque_model=half_torque,
    )
    feedback = MoteusFeedback(0.0, 0.0)
    output = twin.cycle(
        MoteusCommand.position(1.0, maximum_torque_nm=0.4),
        feedback,
        0.002,
    )

    assert output.unlimited_torque_nm > 0.4
    assert output.requested_torque_nm == pytest.approx(0.4)
    assert output.applied_torque_nm == pytest.approx(0.2)
    assert seen == [(pytest.approx(0.4), feedback, pytest.approx(0.002))]


def test_checkpoint_vector_round_trips_every_causal_field():
    twin = MoteusDigitalTwin(MoteusPidConfig(kp=3.0, ki=2.0, kd=0.1, ilimit=1.0))
    twin.cycle(
        MoteusCommand.combined(
            position_rad=0.8,
            velocity_rad_s=0.2,
            feedforward_torque_nm=0.1,
            kp_scale=0.7,
            kd_scale=0.6,
            ilimit_scale=0.5,
            maximum_torque_nm=0.9,
            watchdog_timeout_s=0.08,
        ),
        MoteusFeedback(0.1, -0.2),
        0.001,
    )
    twin.set_command(MoteusCommand.velocity(0.4))

    vector = controller_state_to_vector(twin.state)
    assert len(vector) == MOTEUS_CONTROLLER_STATE_VECTOR_SIZE
    assert controller_state_from_vector(vector) == twin.state


@pytest.mark.parametrize(
    ("factory", "match"),
    [
        (lambda: MoteusCommand(position_rad=math.inf), "position_rad"),
        (lambda: MoteusCommand(kp_scale=-1.0), "kp_scale"),
        (lambda: MoteusCommand(maximum_torque_nm=0.0), "maximum_torque_nm"),
        (lambda: MoteusPidConfig(ilimit=-1.0), "ilimit"),
    ],
)
def test_invalid_nonphysical_contract_values_fail_early(factory, match):
    with pytest.raises(ValueError, match=match):
        factory()
