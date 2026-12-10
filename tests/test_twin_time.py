"""The twin's time model and reply semantics, ported from bam_ws ``bam_sim/tests/test_twin_hardware.py`` (provenance).

Same contract as there: the model's time 0 is the clock at construction; every call integrates whole physics steps up
to the clock's present and never past it; nothing moves between clock readings; ``cycle`` replies with the state at
receipt (sampled before the command latches) and spends ``reply_delay_s`` under the new command.

Oracle, independent of the twin's clock bookkeeping: ``HandStepped`` drives a second ``MoteusBoard`` + model by hand
(latch, step n times, read). Same operations in the same order give the same floats (tolerance 1e-12).
"""

from __future__ import annotations

import asyncio
import math

import pytest

from driver_moteus import (MoteusBoard, MoteusCommand, MoteusConfig, MoteusPidConfig, MoteusServoTwin,
                           RigidJointModel, VirtualClock)

PID = MoteusPidConfig(kp=12.0, ki=0.0, kd=0.6, ilimit=0.0)
OTHER_PID = MoteusPidConfig(kp=30.0, ki=0.0, kd=1.5, ilimit=0.0)
TICKS = 5
EXACT = 1e-12


def rigid_joint() -> RigidJointModel:
    return RigidJointModel(inertia_kg_m2=0.002, damping_nm_s_rad=0.01, gravity_nm=0.3, position_rad=0.4)


def make(clock: VirtualClock, *, reply_delay_s: float = 0.0, pid: MoteusPidConfig = PID) -> MoteusServoTwin:
    return MoteusServoTwin(MoteusConfig(pid=pid), 11, clock=clock, model=rigid_joint(), reply_delay_s=reply_delay_s,
                           ticks_per_step=TICKS)


class HandStepped:
    def __init__(self, pid: MoteusPidConfig = PID):
        self.twin_for_config = MoteusServoTwin(MoteusConfig(pid=pid), 11, clock=VirtualClock())
        self.board: MoteusBoard = self.twin_for_config.board
        self.model = rigid_joint()
        self.dt = TICKS * self.board.config.period_s

    def step(self, n: int) -> None:
        for _ in range(n):
            q, v = self.model.position_rad, self.model.velocity_rad_s
            torques = [self.board.tick(q, v).torque_nm for _ in range(TICKS)]
            self.model.step(sum(torques) / TICKS, self.dt)

    def read(self) -> tuple[float, float]:
        return self.model.position_rad, self.model.velocity_rad_s


def run(coroutine):
    return asyncio.run(coroutine)


def test_a_new_twin_is_stopped_and_falls_with_the_clock():
    clock = VirtualClock()
    twin = make(clock)
    first = run(twin.query())
    assert (first.mode, first.fault, first.torque_nm) == (0, 0, 0.0)
    assert first.position_rad == 0.4
    clock.advance(0.2)
    later = run(twin.query())
    assert later.position_rad < 0.4  # gravity pulls it toward 0 while stopped


def test_nothing_moves_between_clock_readings():
    clock = VirtualClock()
    twin = make(clock)
    clock.advance(0.05)
    a = run(twin.query())
    b = run(twin.query())
    assert (a.position_rad, a.velocity_rad_s) == (b.position_rad, b.velocity_rad_s)


def test_the_model_never_runs_ahead_of_the_clock():
    clock = VirtualClock()
    twin = make(clock)
    dt = twin.physics_dt_s
    clock.advance(dt * 2.5)
    run(twin.query())
    assert twin._model_time_s == pytest.approx(2 * dt, abs=EXACT)


def test_cycle_and_query_match_the_hand_stepped_oracle_at_receipt():
    clock = VirtualClock()
    twin = make(clock)
    oracle = HandStepped()
    steps_per_period = 30
    period = steps_per_period * twin.physics_dt_s
    for k in range(6):
        command = MoteusCommand.position(0.4 + 0.05 * k)
        reply = run(twin.cycle(command))
        assert reply.position_rad == pytest.approx(oracle.read()[0], abs=EXACT)
        assert reply.velocity_rad_s == pytest.approx(oracle.read()[1], abs=EXACT)
        oracle.board.command(command)
        clock.advance(period)
        oracle.step(steps_per_period)
    final = run(twin.query())
    assert (final.position_rad, final.velocity_rad_s) == pytest.approx(oracle.read(), abs=EXACT)


def test_a_delayed_reply_is_the_state_at_receipt_and_the_delay_runs_under_the_new_command():
    clock = VirtualClock()
    twin = make(clock, reply_delay_s=0.004)
    clock.advance(0.01)
    before = run(twin.query())
    reply = run(twin.cycle(MoteusCommand.position(1.0)))
    assert (reply.position_rad, reply.mode) == (before.position_rad, 0)  # stopped at receipt
    assert clock.sleeps == [0.004]
    after = run(twin.query())
    assert after.mode == 10 and after.position_rad != before.position_rad


def test_a_feedforward_step_at_command_k_shows_in_reply_k_plus_1_never_in_reply_k():
    clock = VirtualClock()
    twin = make(clock)
    pure_ff = MoteusCommand.torque
    run(twin.cycle(pure_ff(0.0)))
    clock.advance(0.01)
    reply_k = run(twin.cycle(pure_ff(0.5)))
    clock.advance(0.01)
    reply_k1 = run(twin.cycle(pure_ff(0.5)))
    assert reply_k.torque_nm == pytest.approx(0.0, abs=1e-12)
    assert reply_k1.torque_nm == pytest.approx(0.5, rel=1e-6)


def test_the_first_reply_after_stop_is_stopped_with_zero_torque():
    clock = VirtualClock()
    twin = make(clock)
    run(twin.cycle(MoteusCommand.torque(0.3)))
    clock.advance(0.01)
    run(twin.stop())
    clock.advance(0.01)
    reply = run(twin.cycle(MoteusCommand.torque(0.3)))
    assert (reply.mode, reply.torque_nm) == (0, 0.0)


def test_the_watchdog_enters_position_timeout_and_its_default_action():
    """servo.default_timeout_s with no new command: mode 11, timeout_mode 12 = kd-only zero velocity."""

    clock = VirtualClock()
    twin = make(clock)
    timeout = run(twin.conf_get("servo.default_timeout_s"))
    run(twin.cycle(MoteusCommand.position(0.4)))
    clock.advance(timeout * 0.5)
    assert run(twin.query()).mode == 10
    clock.advance(timeout)
    expired = run(twin.query())
    assert expired.mode == 11
    clock.advance(0.01)
    still = run(twin.cycle(MoteusCommand.position(0.4)))  # only a stop leaves 11
    assert run(twin.query()).mode == 11 and still.mode == 11
    run(twin.stop())
    clock.advance(0.01)
    assert run(twin.query()).mode == 0


def test_a_command_watchdog_overrides_the_default():
    clock = VirtualClock()
    twin = make(clock)
    run(twin.cycle(MoteusCommand.position(0.4, watchdog_timeout_s=0.02)))
    clock.advance(0.03)
    assert run(twin.query()).mode == 11


def test_the_twin_exposes_the_clock_it_runs_on():
    clock = VirtualClock()
    assert make(clock).clock is clock


def test_configure_pid_takes_effect_on_the_next_command_and_reads_back():
    clock = VirtualClock()
    twin = make(clock)
    run(twin.configure_pid(OTHER_PID))
    back = run(twin.read_pid_config())
    assert (back.kp, back.kd) == (30.0, 1.5)
    assert run(twin.conf_get("servo.pid_position.max_desired_rate")) == 0.0
    assert run(twin.query()).mode == 0  # stop_first


def test_configure_rotor_ratio_and_external_trajectory_mode_are_ram_writes():
    clock = VirtualClock()
    twin = make(clock)
    run(twin.configure_rotor_to_output_ratio(0.2))
    assert run(twin.read_rotor_to_output_ratio()) == pytest.approx(0.2, rel=1e-6)
    run(twin.configure_external_trajectory_mode())
    assert math.isnan(run(twin.conf_get("servo.default_accel_limit")))
    with pytest.raises(ValueError, match="no flash"):
        run(twin.configure_pid(OTHER_PID, persist=True))
