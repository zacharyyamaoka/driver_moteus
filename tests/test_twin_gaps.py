"""The four twin gaps Zach's brief named (2026-12-10), each against the public driver API on the twin.

Written before the board had them; each fails on the lifted twin (fault always 0, no velocity/accel limits, no
position bounds, no max-current clamp). The red run is recorded in docs/provenance.md ("Twin gaps, red first").

Each expectation is the firmware's (moteus e158ce7, cited per test), not a tuned number: a limit is checked against the
limit itself, with a margin for the plant's own lag behind the control trajectory.
"""

from __future__ import annotations

import asyncio
import math

import pytest

from driver_moteus import MoteusCommand, MoteusConfig, MoteusPidConfig, RigidJointPlant, Servo, VirtualClock

TAU = 2.0 * math.pi
PERIOD_S = 0.01
# A stiff, integral-free loop on a light joint (Zach's no-integral rule), so the joint follows the board closely.
PID = MoteusPidConfig(kp=200.0, ki=0.0, kd=4.0, ilimit=0.0)


def make(*, position_rad: float = 0.0, **config) -> tuple[object, VirtualClock]:
    clock = VirtualClock()
    plant = RigidJointPlant(inertia_kg_m2=0.01, damping_nm_s_rad=0.05, position_rad=position_rad)
    return Servo(MoteusConfig(pid=PID, **config), 11, backend="twin", clock=clock, plant=plant), clock


def run(servo, clock, command: MoteusCommand, seconds: float) -> list:
    async def go():
        seen = []
        for _ in range(round(seconds / PERIOD_S)):
            seen.append(await servo.cycle(command))
            await clock.sleep(PERIOD_S)
        seen.append(await servo.query())
        return seen

    return asyncio.run(go())


def conf_set(servo, key, value) -> None:
    asyncio.run(servo.conf_set(key, value))


# ------------------------------------------------------------------------------------------------ fault reporting


def test_a_torque_cap_that_acts_reports_kLimitMaxTorque_102():
    """fw/bldc_servo_control.h ISR_DoPositionCommon: LimitCode(..., errc::kLimitMaxTorque) sets status.fault."""

    servo, clock = make()
    seen = run(servo, clock, MoteusCommand.position(1.0, maximum_torque_nm=0.2), 0.3)
    limited = [f for f in seen if f.mode == 10]
    assert limited and all(f.fault == 102 for f in limited[1:10]), [f.fault for f in seen[:10]]
    assert max(abs(f.torque_nm) for f in seen) <= 0.2 + 1e-9


def test_a_healthy_board_reports_fault_0():
    servo, clock = make()
    seen = run(servo, clock, MoteusCommand.position(0.0), 0.2)
    assert {f.fault for f in seen} == {0}


def test_starting_outside_the_position_bounds_faults_39_until_a_stop():
    """ISR_MaybeChangeMode: position mode with bounds on and the joint outside them -> kFault, kStartOutsideLimit."""

    servo, clock = make(position_rad=1.0, position_min_rev=-0.05, position_max_rev=0.05)
    seen = run(servo, clock, MoteusCommand.position(0.0, firmware_limits=True), 0.1)
    assert (seen[-1].mode, seen[-1].fault) == (1, 39)
    assert seen[-1].torque_nm == 0.0
    asyncio.run(servo.stop())
    # Bounds ignored (the default command), holding where it is so no limiter acts: back to a healthy mode 10.
    after = run(servo, clock, MoteusCommand.position(1.0), 0.05)
    assert (after[-1].mode, after[-1].fault) == (10, 0)


def test_bounds_beyond_32768_rev_fault_kInvalidLimits_48():
    servo, clock = make(position_min_rev=-40000.0, position_max_rev=40000.0)
    seen = run(servo, clock, MoteusCommand.position(0.0, firmware_limits=True), 0.05)
    assert (seen[-1].mode, seen[-1].fault) == (1, 48)


def test_over_temperature_faults_38():
    """ISR_DoControl: filt_fet_temp_C > servo.fault_temperature -> kFault, kOverTemperature."""

    servo, clock = make()
    run(servo, clock, MoteusCommand.position(0.0), 0.05)
    servo.set_environment(temperature_c=float(asyncio.run(servo.conf_get("servo.fault_temperature"))) + 5.0)
    seen = run(servo, clock, MoteusCommand.position(0.0), 0.05)
    assert (seen[-1].mode, seen[-1].fault) == (1, 38)


def test_bemf_feedforward_without_an_accel_limit_is_refused_with_fault_47():
    """PrepareCommand: bemf_feedforward != 0, no accel limit, no override -> kBemfFeedforwardNoAccelLimit."""

    servo, clock = make()
    conf_set(servo, "servo.bemf_feedforward", 1.0)
    seen = run(servo, clock, MoteusCommand.position(0.0), 0.05)
    assert (seen[-1].mode, seen[-1].fault) == (1, 47)


# ------------------------------------------------------------------------------------------------ velocity / accel


def test_a_velocity_limit_caps_the_joint_speed_on_the_way_to_the_target():
    """fw/bldc_servo_position.h DoVelocityOnlyLimit: the control velocity is +-velocity_limit until the target."""

    servo, clock = make()
    seen = run(servo, clock, MoteusCommand.position(1.0, velocity_limit_rad_s=0.5), 3.0)
    # The cruise is the limit: mean speed from 0.5 s to 1.5 s (unlimited, the stiff loop peaks near 28 rad/s).
    cruise = (seen[150].position_rad - seen[50].position_rad) / 1.0
    assert abs(cruise - 0.5) < 0.5 * 0.03, cruise
    # WHY 1.3 and not 1.1 on the peak: with no accel limit the control velocity steps to 0.5 at once, and this PD
    # joint overshoots a velocity step by ~22 % before it settles on the cruise (plant dynamics, not the limiter).
    assert max(abs(f.velocity_rad_s) for f in seen) <= 0.5 * 1.3
    assert abs(seen[-1].position_rad - 1.0) < 0.01  # it still gets there, slowly


def test_an_accel_limit_ramps_the_speed():
    """CalculateAcceleration / DoVelocityAndAccelLimits: a trapezoid at accel_limit."""

    servo, clock = make()
    seen = run(servo, clock, MoteusCommand.position(2.0, velocity_limit_rad_s=1.0, accel_limit_rad_s2=2.0), 3.0)
    # At 2 rad/s^2 the speed is ~0.5 rad/s after 0.25 s (no limit: the stiff loop is at full speed within ~50 ms).
    assert 0.3 < seen[25].velocity_rad_s < 0.7, seen[25]
    assert max(abs(f.velocity_rad_s) for f in seen) <= 1.0 * 1.1
    assert abs(seen[-1].position_rad - 2.0) < 0.02


def test_firmware_limits_take_the_board_default_velocity_limit_from_its_config():
    """PrepareCommand: an unset limit takes servo.default_velocity_limit (rev/s); a conf change applies next command."""

    servo, clock = make()
    conf_set(servo, "servo.default_velocity_limit", 0.4 / TAU)
    conf_set(servo, "servo.default_accel_limit", math.nan)
    seen = run(servo, clock, MoteusCommand.position(1.0, firmware_limits=True), 1.0)
    cruise = (seen[80].position_rad - seen[30].position_rad) / 0.5
    assert abs(cruise - 0.4) < 0.4 * 0.03, cruise
    assert max(abs(f.velocity_rad_s) for f in seen) <= 0.4 * 1.3  # the velocity-step overshoot, as above


# ------------------------------------------------------------------------------------------------ position bounds


def test_position_bounds_hold_the_control_position_inside_them():
    """UpdateCommand's saturate(): the control position never leaves servopos.position_min / position_max."""

    servo, clock = make(position_min_rev=-0.05, position_max_rev=0.05)
    seen = run(servo, clock, MoteusCommand.position(1.0, firmware_limits=True), 1.0)
    assert seen[-1].mode == 10
    assert seen[-1].position_rad <= 0.05 * TAU + 0.005
    assert abs(seen[-1].position_rad - 0.05 * TAU) < 0.005


def test_bounds_are_ignored_by_a_default_command_as_the_real_driver_sends_it():
    servo, clock = make(position_min_rev=-0.05, position_max_rev=0.05)
    seen = run(servo, clock, MoteusCommand.position(1.0), 1.0)
    assert abs(seen[-1].position_rad - 1.0) < 0.01


# ------------------------------------------------------------------------------------------------ max current


def test_max_current_clamps_the_torque_and_reports_kLimitMaxCurrent_99():
    """ISR_DoCurrent: |i_q| <= servo.max_current_A; torque = Kt i_q / rotor_to_output_ratio (Kt = 8.27 / Kv)."""

    servo, clock = make()
    conf_set(servo, "servo.max_current_A", 1.0)
    kv = asyncio.run(servo.conf_get("motor.Kv"))
    ratio = asyncio.run(servo.conf_get("motor_position.rotor_to_output_ratio"))
    max_torque = 1.5 / math.sqrt(3.0) * 60.0 / TAU / kv * 1.0 / ratio
    seen = run(servo, clock, MoteusCommand.position(1.0), 0.3)
    assert max(abs(f.torque_nm) for f in seen) <= max_torque * (1 + 1e-6)
    assert max(abs(f.torque_nm) for f in seen) >= max_torque * 0.99  # the clamp acts, not some other limit
    assert 99 in {f.fault for f in seen}
