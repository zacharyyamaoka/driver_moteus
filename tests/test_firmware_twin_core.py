"""The firmware twin's pure core (``firmware_twin``): data in, data out, inputs untouched; the shell is a thin wrapper.

Oracles: the input state compared with a snapshot taken before the call (purity), the same call made twice
(determinism), and the shell ``FirmwareTwin`` on a virtual clock (the core must reproduce its replies bit for bit).
"""

from __future__ import annotations

import asyncio
import dataclasses
import math

import pytest

import driver_moteus
from driver_moteus import (BACKENDS, FirmwareState, FirmwareTwin, MoteusCommand, MoteusConfig, MoteusPidConfig,
                           MoteusServoTwin, Servo, VirtualClock)
from driver_moteus import firmware_twin as core
from driver_moteus.conf_table import ConfError

PID = MoteusPidConfig(kp=200.0, ki=0.0, kd=4.0, ilimit=0.0)


def rigid_joint():
    return driver_moteus.RigidJointModel(inertia_kg_m2=0.01, damping_nm_s_rad=0.05)


def snapshot(state: FirmwareState):
    board = state.board
    return (dict(board.conf.values()), board.mode, board.fault, dataclasses.asdict(board.status), len(board._pending),
            state.model.position_rad, state.model.velocity_rad_s, state.time_s, state.model_time_s, state.torque_nm)


def test_step_returns_a_new_state_and_leaves_the_one_it_was_given_alone():
    state = core.initial_state(MoteusConfig(pid=PID), model=rigid_joint())
    before = snapshot(state)
    after, reply = core.step(state, MoteusCommand.position(0.5), 0.05)
    assert snapshot(state) == before
    assert after is not state and after.board is not state.board and after.model is not state.model
    assert after.model.position_rad != 0.0 and after.board.mode == 10
    assert reply.position_rad == 0.0 and reply.mode == 0  # the reply is the state at receipt
    again, reply_again = core.step(state, MoteusCommand.position(0.5), 0.05)
    assert snapshot(again) == snapshot(after) and reply_again == reply


def test_conf_set_is_pure_and_a_refusal_changes_nothing():
    state = core.initial_state(MoteusConfig(pid=PID), model=rigid_joint())
    before = snapshot(state)
    clamped = core.conf_set(state, "servo.pwm_rate_hz", 40001)
    assert core.conf_get(clamped, "servo.pwm_rate_hz") == 40000  # the update callback evens it
    assert snapshot(state) == before
    with pytest.raises(ConfError, match="ERR error setting"):
        core.conf_set(state, "servo.pid_position.kpp", 50.0)
    assert snapshot(state) == before


def test_the_state_and_its_inputs_are_frozen_values():
    state = core.initial_state(model=rigid_joint())
    with pytest.raises(dataclasses.FrozenInstanceError):
        state.time_s = 1.0  # type: ignore[misc]


def test_the_shell_is_the_core_reply_for_reply():
    commands = [MoteusCommand.position(0.3, velocity_limit_rad_s=2.0), MoteusCommand.position(-0.2),
                MoteusCommand.position(0.1, maximum_torque_nm=0.3)]
    dt = 0.0125  # not a whole number of physics steps: the remainder carries over

    clock = VirtualClock()
    twin = FirmwareTwin(MoteusConfig(pid=PID), 11, clock=clock, model=rigid_joint())

    async def shell():
        replies = []
        for command in commands * 10:
            replies.append(await twin.cycle(command))
            await clock.sleep(dt)
        return replies

    state = core.initial_state(MoteusConfig(pid=PID), model=rigid_joint())
    pure = []
    for command in commands * 10:
        state, reply = core.step(state, command, dt)
        pure.append(reply)
    assert asyncio.run(shell()) == pure


def test_firmware_twin_is_the_name_and_the_old_names_still_work():
    from driver_moteus.twin import MoteusServoTwin as old_module_name

    assert MoteusServoTwin is FirmwareTwin is old_module_name
    assert BACKENDS == ("real", "firmware_twin")
    for backend in ("firmware_twin", "twin"):
        assert isinstance(Servo(None, 1, backend=backend, clock=VirtualClock()), FirmwareTwin)
    with pytest.raises(ValueError, match="backend"):
        Servo(None, 1, backend="sim")


def test_the_default_model_is_robot_models_rigid_joint():
    from robot_models.joint_model import JointModel, RigidJointModel

    state = core.initial_state()
    assert type(state.model) is RigidJointModel and driver_moteus.RigidJointModel is RigidJointModel
    assert isinstance(state.model, JointModel) and isinstance(state.model, driver_moteus.JointModel)
