"""A limp command is the board's stop on the firmware twin too, and a limiter code is not a fault.

Two asks from Milestone 2 (like_keras d8af487 examples/pendulum_bringup/adapter.py bridged both until now):

- Limp: robot_msgs' JointCommandController sends limp as a position-mode command with position NaN and max_effort 0.
  The real commanding part sends the board's stop for a non-finite position or a max_effort of 0 (part.py, fail
  closed). The firmware-twin part did not: it held a NaN position at zero velocity at full torque, so a released
  pendulum never swung. Oracle: the same part given an explicit ``mode="stop"`` (the board's stop), and the model
  alone (the joint must move under gravity, not hold).
- Limits: moteus ``fw/error.h`` codes 96-105 are "presented while in a control mode if some factor is limiting the
  total output", not hard faults. ``to_servo_state`` keeps them out of ``ServoState.fault`` and carries them in
  ``header.meta`` (robot_msgs' str -> str slot); a real fault (33) stays in ``fault``.
"""

from __future__ import annotations

import math

import numpy as np
import pytest
from robot_models.joint_model import RigidJointModel
from robot_msgs.control import ServoCommand

from driver_moteus import MoteusFeedback, messages
from driver_moteus.part import MoteusServoPart
from driver_moteus.safety import HARD_FAULT_CODES

START_RAD = 0.5  # off the gravity bottom (0 rad), so a limp joint swings and a held one does not


def pendulum_part() -> MoteusServoPart:
    model = RigidJointModel(inertia_kg_m2=0.06, gravity_nm=1.0, gravity_bottom_rad=0.0, position_rad=START_RAD)
    return MoteusServoPart("hinge", model=model)


def hold(part: MoteusServoPart, cycles: int = 20) -> None:
    for _ in range(cycles):
        part.command(ServoCommand(name=("hinge",), position=np.array([START_RAD]), max_effort=np.array([3.0])))


LIMPS = {
    "position NaN, max_effort 0": dict(position=np.array([math.nan]), max_effort=np.array([0.0])),
    "position NaN alone": dict(position=np.array([math.nan])),
    "max_effort 0 alone": dict(position=np.array([START_RAD]), max_effort=np.array([0.0])),
    "the JCC limp: position NaN, effort 0, cap 0": dict(position=np.array([math.nan]),
                                                       feedforward_effort=np.array([0.0]),
                                                       max_effort=np.array([0.0])),
}


@pytest.mark.parametrize("fields", LIMPS.values(), ids=LIMPS.keys())
def test_a_limp_command_is_the_boards_stop_on_the_firmware_twin(fields):
    limp, stopped = pendulum_part(), pendulum_part()
    hold(limp)
    hold(stopped)
    trace_limp, trace_stop = [], []
    for _ in range(30):
        limp.command(ServoCommand(name=("hinge",), **fields))
        stopped.command(ServoCommand(name=("hinge",), position=np.array([math.nan]), mode=("stop",)))
        trace_limp.append(limp.read())
        trace_stop.append(stopped.read())

    board = limp._run(limp.twin.query())
    assert board.mode == 0, f"the board is in mode {board.mode}, not stopped (0)"
    assert all(state.effort[0] == 0.0 for state in trace_limp), "a limp joint got torque"
    # the same as the board's own stop, sample for sample
    assert [s.position[0] for s in trace_limp] == [s.position[0] for s in trace_stop]
    # and it coasts under the model: gravity swings it toward the bottom, nothing holds it
    assert trace_limp[-1].position[0] < START_RAD - 0.05
    for part in (limp, stopped):
        part.close()


def test_to_moteus_command_refuses_a_limp_it_would_have_sent_uncapped():
    # WHY: a max_effort of 0 used to become "no cap" (maximum_torque None), the opposite of limp
    from driver_moteus import firmware_twin

    config = firmware_twin.initial_state().board.config
    for fields in LIMPS.values():
        command = ServoCommand(name=("hinge",), **fields)
        assert messages.command_mode(command) == "stop"
        with pytest.raises(ValueError, match="stop"):
            messages.to_moteus_command(command, config)


# moteus fw/error.h (mjbots/moteus main, fetched 2026-12-10): the limit codes and the config each names
LIMITS = {
    96: "kLimitMaxVelocity",
    97: "kLimitMaxPower",
    98: "kLimitMaxVoltage",
    99: "kLimitMaxCurrent",
    100: "kLimitFetTemperature",
    101: "kLimitMotorTemperature",
    102: "kLimitMaxTorque",
    103: "kLimitPositionBounds",
    104: "kLimitFluxBraking",
    105: "kLimitFieldWeakening",
}


def reply(fault: int, mode: int = 10) -> MoteusFeedback:
    return MoteusFeedback(position_rad=0.3, velocity_rad_s=-0.1, torque_nm=3.0, mode=mode, fault=fault,
                          voltage_v=24.1, temperature_c=31.5)


@pytest.mark.parametrize("code", sorted(LIMITS))
def test_a_limit_code_is_no_fault_and_stays_visible(code):
    state = messages.to_servo_state("hinge", reply(code), seq=3, stamp=0.5)
    assert state.fault[0] == 0 and not state.faulted
    assert state.header.meta["limit_code"] == str(code)
    assert state.header.meta["limit"] == LIMITS[code]
    assert messages.limit_code(state) == code
    # nothing lost: the board's register comes back on the way in
    assert messages.from_servo_state(state) == reply(code, mode=0)  # mode 0: a ServoState carries no mode


@pytest.mark.parametrize("code", [33, 32, 39, 50, 95, 106 + 1])
def test_a_true_fault_is_still_a_fault(code):
    state = messages.to_servo_state("hinge", reply(code, mode=1))
    assert state.fault[0] == code and state.faulted
    assert "limit_code" not in state.header.meta and messages.limit_code(state) == 0


def test_no_fault_no_limit():
    state = messages.to_servo_state("hinge", reply(0))
    assert state.fault[0] == 0 and dict(state.header.meta) == {} and messages.limit_code(state) == 0


def test_the_limit_list_matches_the_shared_safety_vocabulary():
    from driver_moteus.diagnostics import FAULT_NAMES
    from driver_moteus.safety import LIMITER_CODES

    assert set(LIMITS) == set(LIMITER_CODES)
    assert not set(LIMITS) & set(HARD_FAULT_CODES)
    assert {code: FAULT_NAMES[code] for code in LIMITS} == LIMITS
    assert messages.LIMIT_NAMES == LIMITS


def test_the_firmware_twin_at_its_torque_cap_reads_limited_not_faulted():
    # the Milestone 2 symptom: a sweep that reaches the cap on purpose ended "faulted" at 102
    part = pendulum_part()
    part.command(ServoCommand(name=("hinge",), position=np.array([START_RAD + 1.0]), max_effort=np.array([0.2])))
    state = part.read()
    assert not state.faulted
    assert messages.limit_code(state) == 102
    part.close()


# ============================================================================== the real commanding part, same rule
def test_the_real_part_keeps_commanding_through_a_limit_and_still_stops_on_a_fault(monkeypatch):
    """A reply at the torque cap (102, mode 10) is the board doing what it was told: no stop, no raise. A true fault
    (33, mode 1) still stops the board and raises (tests/test_part_real_command.py pins that one)."""

    real = pytest.importorskip("moteus")
    import test_part_real_command as ruler

    board = ruler.board_with_gains()
    original = board._reply
    code = {"fault": 102, "mode": 10}

    def limited(data):
        results = original(data)
        for result in results:
            if hasattr(result, "values") and real.Register.FAULT in result.values:
                result.values[real.Register.FAULT] = code["fault"]
                result.values[real.Register.MODE] = code["mode"]
        return results

    monkeypatch.setattr(board, "_reply", limited)
    servo = ruler.commanding(board)
    for _ in range(3):
        servo.command(ruler.command(ruler.START_RAD))
    assert ruler.stop_frames(board) == [] and len(ruler.position_frames(board)) == 3
    state = servo.read()
    assert not state.faulted and messages.limit_code(state) == 102
    code.update(fault=33, mode=1)
    with pytest.raises(RuntimeError, match="fault 33"):
        servo.command(ruler.command(ruler.START_RAD))
    assert len(ruler.stop_frames(board)) == 1
    servo.close()
