"""D1, the codec (``driver_moteus.codec``): robot_msgs -> the moteus library's data -> robot_msgs.

Oracles: the round trip itself (what went in comes back, robot_drivers' ``same_message``), the moteus library's own
units (``make_position`` takes rev and rev/s; a query reply's registers are rev, rev/s, N.m; ``servo.max_velocity`` is
rev/s, ``servo.max_current_A`` A), and the board's current sense for the refusals. Property-style: seeded random sweeps
over the canonical message shape, not one hand-picked value.
"""

from __future__ import annotations

import dataclasses
import math
from collections.abc import Mapping

import numpy as np
import pytest
from robot_msgs.control import ServoCommand, ServoSettings, ServoState
from robot_msgs.std import Header

from driver_moteus import firmware_twin, messages
from driver_moteus.codec import (
    FAULT,
    MAKE_POSITION,
    MAKE_STOP,
    POSITION,
    TORQUE,
    VELOCITY,
    MoteusCodec,
    standard_samples,
)
from driver_moteus.types import TAU



def same_message(a, b) -> bool:
    """Field-by-field equality with NaN equal to NaN in the same slot (the same rule as robot_drivers'
    ladder.same_message: header skipped, rtol 1e-9; kept local so this public package's tests need no private dependency)."""

    if dataclasses.is_dataclass(a) and dataclasses.is_dataclass(b):
        return type(a) is type(b) and all(same_message(getattr(a, f.name), getattr(b, f.name))
                                          for f in dataclasses.fields(a) if f.name != "header")
    if isinstance(a, Mapping) and isinstance(b, Mapping):
        return a.keys() == b.keys() and all(same_message(a[k], b[k]) for k in a)
    if isinstance(a, str) or isinstance(b, str) or a is None or b is None:
        return a == b
    if isinstance(a, (tuple, list)) and isinstance(b, (tuple, list)) and not _numeric(a) and not _numeric(b):
        return len(a) == len(b) and all(same_message(x, y) for x, y in zip(a, b))
    try:
        x, y = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    except (TypeError, ValueError):
        return a == b
    return x.shape == y.shape and bool(np.allclose(x, y, rtol=1e-9, atol=1e-12, equal_nan=True))


def _numeric(values) -> bool:
    return all(isinstance(v, (int, float, np.number)) for v in values)

JOINTS = {"j1": 11, "j2": 12, "j3": 13}


@pytest.fixture(scope="module")
def board():
    return firmware_twin.initial_state().board


@pytest.fixture(scope="module")
def codec(board):
    return MoteusCodec.for_board(JOINTS, board.conf, board.config)


@pytest.fixture(scope="module")
def sensable_nm(codec):
    """The largest max_effort the board can sense (messages.settings_writes' rule), N.m."""
    low, high = 0.0, 1e4
    for _ in range(80):
        middle = 0.5 * (low + high)
        try:
            messages.settings_writes({"max_effort": middle}, codec.conf, codec.board)
            low = middle
        except ValueError:
            high = middle
    return low


def round_trip(codec, message):
    return codec.from_vendor(codec.to_vendor(message), type(message))


def same_with_nan(a, b) -> bool:
    """same_message, with NaN equal to NaN (a stop row's fields are NaN by contract)."""
    for key in ("name", "mode"):
        if getattr(a, key, None) != getattr(b, key, None):
            return False
    for key in ("position", "velocity", "feedforward_effort", "stiffness", "damping", "max_effort"):
        left, right = getattr(a, key), getattr(b, key)
        if (left is None) != (right is None):
            return False
        if left is not None and not np.allclose(left, right, rtol=1e-9, atol=1e-12, equal_nan=True):
            return False
    return True


def random_commands(codec, sensable_nm, count=50, seed=7):
    rng = np.random.default_rng(seed)
    kp, kd = codec.board.kp / TAU, codec.board.kd / TAU
    for _ in range(count):
        joints = tuple(rng.permutation(list(JOINTS))[: rng.integers(1, len(JOINTS) + 1)])
        n = len(joints)
        yield ServoCommand(name=joints, position=rng.uniform(-50, 50, n), velocity=rng.uniform(-30, 30, n),
                           feedforward_effort=rng.uniform(-2, 2, n), stiffness=kp * rng.uniform(0, 3, n),
                           damping=kd * rng.uniform(0, 3, n), max_effort=rng.uniform(0.01, sensable_nm, n))


def random_states(count=50, seed=11):
    rng = np.random.default_rng(seed)
    for _ in range(count):
        joints = tuple(rng.permutation(list(JOINTS))[: rng.integers(1, len(JOINTS) + 1)])
        n = len(joints)
        yield ServoState(name=joints, position=rng.uniform(-200, 200, n), velocity=rng.uniform(-60, 60, n),
                         effort=rng.uniform(-5, 5, n), temperature=rng.uniform(10, 90, n),
                         voltage=rng.uniform(10, 48, n), fault=rng.choice([0, 0, 0, 33, 39, 41], n))


# ------------------------------------------------------------------------------------------------ round trips


def test_the_ladder_samples_cover_the_servo_messages_and_round_trip(codec):
    samples = standard_samples(codec)
    assert {type(sample) for sample in samples} == {ServoCommand, ServoState, ServoSettings}
    for sample in samples:
        assert same_message(sample, round_trip(codec, sample)), sample


def test_commands_round_trip(codec, sensable_nm):
    for command in random_commands(codec, sensable_nm):
        assert same_message(command, round_trip(codec, command)), command


def test_states_round_trip(codec):
    for state in random_states():
        assert same_message(state, round_trip(codec, state)), state


def test_states_with_unmeasured_fields_round_trip_as_none(codec):
    state = ServoState(name=("j2",), position=[1.0], velocity=[0.5])
    back = round_trip(codec, state)
    assert same_message(state, back)
    assert (back.effort, back.temperature, back.voltage, back.fault) == (None, None, None, None)


def test_settings_round_trip_whole_and_partial(codec, sensable_nm):
    rng = np.random.default_rng(3)
    for _ in range(50):
        settings = ServoSettings(max_effort=float(rng.uniform(0.01, sensable_nm)),
                                 max_velocity=float(rng.uniform(0.1, 400.0)), watchdog_timeout=float(rng.uniform(0.01, 5)))
        assert same_message(settings, round_trip(codec, settings))
    for partial in (ServoSettings(max_velocity=3.0), ServoSettings(watchdog_timeout=0.5), ServoSettings()):
        assert same_message(partial, round_trip(codec, partial)), partial


def test_a_limit_code_rides_in_the_fault_register_and_comes_back_in_meta(codec):
    single = ServoState(name=("j1",), position=[0.1], velocity=[0.0], fault=[0],
                        header=Header(meta={"limit_code": "102", "limit": "kLimitMaxTorque"}))
    vendor = codec.to_vendor(single)
    assert vendor[11][FAULT] == 102
    back = codec.from_vendor(vendor, ServoState)
    assert back.header.meta == {"limit_code": "102", "limit": "kLimitMaxTorque"}
    assert back.fault.tolist() == [0]

    pair = ServoState(name=("j1", "j3"), position=[0.1, 0.2], velocity=[0.0, 0.0], fault=[0, 0],
                      header=Header(meta={"j3.limit_code": "96"}))
    vendor = codec.to_vendor(pair)
    assert (vendor[11][FAULT], vendor[13][FAULT]) == (0, 96)
    assert codec.from_vendor(vendor, ServoState).header.meta == {"j3.limit_code": "96", "j3.limit": "kLimitMaxVelocity"}


def test_stop_and_limp_rows_become_the_boards_stop_and_come_back_explicit(codec):
    stop = ServoCommand(name=("j1",), position=[math.nan], mode=("stop",))
    assert codec.to_vendor(stop) == {11: (MAKE_STOP, {})}
    assert same_with_nan(stop, round_trip(codec, stop))

    limp = ServoCommand(name=("j1", "j2"), position=[math.nan, 0.3], velocity=[0.0, 0.1],
                        feedforward_effort=[0.0, 0.0], stiffness=[1.0, 2.0], damping=[0.1, 0.2], max_effort=[0.5, 0.0])
    vendor = codec.to_vendor(limp)
    assert vendor == {11: (MAKE_STOP, {}), 12: (MAKE_STOP, {})}

    mixed = ServoCommand(name=("j1", "j2"), position=[math.nan, 0.3], velocity=[math.nan, 0.1],
                         feedforward_effort=[math.nan, 0.0], stiffness=[math.nan, 2.0], damping=[math.nan, 0.2],
                         max_effort=[math.nan, 0.5], mode=("stop", "position"))
    assert [call for call, _ in codec.to_vendor(mixed).values()] == [MAKE_STOP, MAKE_POSITION]
    assert same_with_nan(mixed, round_trip(codec, mixed))


def test_unset_gains_come_back_as_the_boards_gains(codec):
    command = ServoCommand(name=("j1",), position=[0.0], velocity=[0.0], feedforward_effort=[0.0])
    back = round_trip(codec, command)
    assert back.stiffness[0] == pytest.approx(codec.board.kp / TAU)
    assert back.damping[0] == pytest.approx(codec.board.kd / TAU)
    assert back.max_effort is None


# ------------------------------------------------------------------------------------------------ units at the edge


def test_the_vendor_side_is_in_the_moteus_librarys_units(codec, board):
    command = ServoCommand(name=("j2",), position=[TAU], velocity=[math.pi], feedforward_effort=[0.25],
                           stiffness=[board.config.kp / TAU], damping=[board.config.kd / TAU], max_effort=[0.5])
    call, kwargs = codec.to_vendor(command)[12]
    assert call == MAKE_POSITION
    assert kwargs["position"] == pytest.approx(1.0)  # rev
    assert kwargs["velocity"] == pytest.approx(0.5)  # rev/s
    assert (kwargs["feedforward_torque"], kwargs["maximum_torque"]) == (0.25, 0.5)  # N.m, as the library
    assert (kwargs["kp_scale"], kwargs["kd_scale"]) == pytest.approx((1.0, 1.0))

    registers = codec.to_vendor(ServoState(name=("j3",), position=[-TAU / 4], velocity=[2 * TAU], effort=[1.5]))[13]
    assert registers[POSITION] == pytest.approx(-0.25) and registers[VELOCITY] == pytest.approx(2.0)
    assert registers[TORQUE] == 1.5

    conf = codec.to_vendor(ServoSettings(max_velocity=10 * TAU, watchdog_timeout=0.1))
    assert conf == pytest.approx({"servo.max_velocity": 10.0, "servo.default_timeout_s": 0.1})  # rev/s, s
    current = codec.to_vendor(ServoSettings(max_effort=1.0))["servo.max_current_A"]
    assert current == pytest.approx(1.0 / messages.torque_per_amp(board.config))  # A


# ------------------------------------------------------------------------------------------------ refusals


@pytest.mark.parametrize("bad", [
    ServoCommand(name=("j1",), position=[0.0], mode=("brake",)),
    ServoCommand(name=("elbow",), position=[0.0]),
    ServoCommand(name=("j1",), position=[0.0], velocity=[math.inf]),
    ServoCommand(name=("j1",), position=[0.0], feedforward_effort=[math.inf]),
    ServoCommand(name=("j1",), position=[0.0], max_effort=[1e6]),
    ServoCommand(name=("j1",), position=[0.0], mode=("stop",), d_axis_current=[2.0]),
], ids=["brake", "unknown-joint", "infinite-velocity", "infinite-feedforward", "unsensable-effort", "heat"])
def test_commands_outside_the_boards_range_are_refused(codec, bad):
    with pytest.raises(ValueError):
        codec.to_vendor(bad)


def test_efforts_just_over_the_sense_are_refused_and_just_under_pass(codec, sensable_nm):
    over, under = sensable_nm * 1.001, sensable_nm * 0.999
    codec.to_vendor(ServoSettings(max_effort=under))
    codec.to_vendor(ServoCommand(name=("j1",), position=[0.0], max_effort=[under]))
    with pytest.raises(ValueError, match="senses at most"):
        codec.to_vendor(ServoSettings(max_effort=over))
    with pytest.raises(ValueError, match="senses at most"):
        codec.to_vendor(ServoCommand(name=("j1",), position=[0.0], max_effort=[over]))


@pytest.mark.parametrize("bad", [
    ServoState(name=("j1",), position=[math.nan], velocity=[0.0]),
    ServoState(name=("j1",), position=[0.0]),
    ServoState(name=("nope",), position=[0.0], velocity=[0.0]),
], ids=["nan-position", "no-velocity", "unknown-joint"])
def test_states_no_reply_could_carry_are_refused(codec, bad):
    with pytest.raises(ValueError):
        codec.to_vendor(bad)


@pytest.mark.parametrize("vendor, kind", [
    ({99: (MAKE_STOP, {})}, ServoCommand),
    ({11: ("make_brake", {})}, ServoCommand),
    ({11: ("make_position", {"position": 0.0, "kp_scale": -1.0})}, ServoCommand),
    ({"servo.pwm_rate_hz": 30000.0}, ServoSettings),
], ids=["unknown-can-id", "unknown-call", "negative-scale", "not-a-settings-key"])
def test_vendor_data_with_no_robot_msgs_meaning_is_refused(codec, vendor, kind):
    with pytest.raises(ValueError):
        codec.from_vendor(vendor, kind)


def test_a_codec_with_a_bad_joint_map_is_refused(board):
    with pytest.raises(ValueError, match="share"):
        MoteusCodec.for_board({"a": 11, "b": 11}, board.conf, board.config)
    with pytest.raises(ValueError, match="1-127"):
        MoteusCodec.for_board({"a": 0}, board.conf, board.config)


def test_the_same_message_always_gives_the_same_vendor_data(codec):
    for sample in standard_samples(codec):
        assert codec.to_vendor(sample) == codec.to_vendor(sample)
