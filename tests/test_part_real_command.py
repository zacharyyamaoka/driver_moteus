"""``MoteusServoPart(backend="real", read_only=False)``: the commanding half of Pendulum Milestone 1, with no hardware.

Two benches:

- ``FakeBoardTransport`` (tests/test_part_real_backend.py): the real ``moteus.Controller`` builds every frame, and
  these tests decode what went on the wire (``frame_budget._parse_request``), so a clamp is proved on the bytes.
- ``FirmwareTwinWire``: the same part's frames answered by the firmware twin's position loop on a gravity pendulum
  model, served by ``robot_components.hardware.part_component`` in a deployment.

The rulers (written before the commanding half existed, red until it did):

- read-only stays the default and still refuses command / configure / stop, sending nothing;
- a commanding part needs its caps named; every position frame carries maximum_torque <= max_effort, a watchdog
  timeout, ilimit_scale 0 (PD + feed-forward only) and kp/kd scales <= 1; the target is slew-limited to max_velocity
  and an out-of-window target is CLAMPED to the window edge (documented in part.py);
- a stop command, a NaN position or max_effort 0 is the board's stop; ``brake`` is refused;
- close() sends the board's stop after the part commanded; a part that never commanded sends no write;
- configure sets the part's limits, never ``conf set``; above the board's ceiling is refused;
- the wire refuses a frame outside the limits even when the part is bypassed;
- every await is bounded; a faulted reply stops the board and raises.
"""

from __future__ import annotations

import asyncio
import math
import struct
import time

import numpy as np
import pytest

moteus = pytest.importorskip("moteus")

from robot_models.joint_model import RigidJointModel  # noqa: E402
from robot_msgs.control import ServoCommand, ServoSettings  # noqa: E402

from driver_moteus import MoteusConfig, MoteusPidConfig, VirtualClock  # noqa: E402
from driver_moteus import frame_budget  # noqa: E402
from driver_moteus.firmware_twin import MoteusServoTwin  # noqa: E402
from driver_moteus.part import CommandRefusal, MoteusServoPart, ReadOnlyRefusal  # noqa: E402
from driver_moteus.twin_wire import FirmwareTwinWire  # noqa: E402

from test_part_real_backend import CAN_ID, CONF, POSITION_REV, FakeBoardTransport, assert_only_reads  # noqa: E402

NAME = "can11_hinge"
TAU = 2.0 * math.pi
F32_RAD = 1e-6  # a position read off the wire is a float32 of revolutions: ~1.2e-7 rev near 0.25 rev
GAINS = {"servo.pid_position.kp": 400.0, "servo.pid_position.kd": 8.0, "servo.pid_position.ki": 0.0}
CAP_NM = 4.0  # pendulum_can11 settings cap_nm
SPEED = math.radians(10.0)
PERIOD_S = 0.01
START_RAD = POSITION_REV * TAU  # where the fake board reads


class Clock:
    """A host clock a test steps by hand (the part's slew limit reads it)."""

    def __init__(self) -> None:
        self.now = 100.0

    def __call__(self) -> float:
        return self.now


def command(position, **fields) -> ServoCommand:
    arrays = {key: np.array([value], dtype=object if key == "mode" else float) for key, value in fields.items()}
    if "mode" in arrays:
        arrays["mode"] = (fields["mode"],)
    return ServoCommand(name=(NAME,), position=np.array([position], dtype=float), **arrays)


def board_with_gains(**options) -> FakeBoardTransport:
    return FakeBoardTransport(conf={**CONF, **GAINS}, **options)


def commanding(transport, **options) -> MoteusServoPart:
    settings = {"max_effort_nm": CAP_NM, "max_velocity_rad_s": SPEED, "period_s": PERIOD_S, **options}
    return MoteusServoPart(NAME, MoteusConfig(), backend="real", can_id=CAN_ID, transport=transport, read_only=False,
                           **settings)


def written(payload: bytes) -> dict[int, float]:
    """register -> value of every register write in one frame."""

    values = {}
    for subframe in frame_budget._parse_request(payload):
        if subframe.kind != "write":
            continue
        for index, raw in enumerate(subframe.values):
            values[subframe.register + index] = (struct.unpack("<f", raw)[0] if subframe.value_kind == 3
                                                 else int.from_bytes(raw, "little", signed=True))
    return values


def position_frames(transport) -> list[dict[int, float]]:
    return [values for values in map(written, transport.frames) if values.get(0x000) == 10]


def stop_frames(transport) -> list[dict[int, float]]:
    return [values for values in map(written, transport.frames) if values.get(0x000) == 0]


# ============================================================================================ read-only stays the default

def test_read_only_is_still_the_default_and_refuses_every_motion(monkeypatch):
    board = board_with_gains()
    servo = MoteusServoPart(NAME, MoteusConfig(), backend="real", can_id=CAN_ID, transport=board)
    assert servo.read_only is True
    servo.read()
    with pytest.raises(ValueError, match="read-only"):
        servo.command(command(0.1))
    with pytest.raises(ValueError, match="read-only"):
        servo.stop()
    with pytest.raises(ValueError, match="read-only"):
        servo.configure(ServoSettings(max_effort=1.0))
    servo.close()
    assert_only_reads(board)
    with pytest.raises(ReadOnlyRefusal):
        asyncio.run(servo.servo._guarded_controller().transport.cycle(
            [moteus.Controller(id=CAN_ID).make_position(position=0.1, query=True)]))


@pytest.mark.parametrize("missing", ["max_effort_nm", "max_velocity_rad_s"])
def test_a_commanding_part_needs_both_caps(missing):
    with pytest.raises(ValueError, match=missing):
        commanding(board_with_gains(), **{missing: None})


@pytest.mark.parametrize("watchdog", [0.005, 0.01, 0.6, math.inf])
def test_the_watchdog_must_outlast_a_period_and_stop_a_dead_host_quickly(watchdog):
    with pytest.raises(ValueError, match="watchdog"):
        commanding(board_with_gains(), watchdog_timeout_s=watchdog)


# ============================================================================================ clamps, on the wire

def test_every_position_frame_carries_the_cap_the_watchdog_and_no_integrator():
    board = board_with_gains()
    servo = commanding(board)
    servo.command(command(START_RAD, velocity=0.0))
    [frame] = position_frames(board)
    assert 0.0 < frame[0x025] <= CAP_NM + 1e-6  # maximum_torque
    assert frame[0x027] == pytest.approx(0.25)  # watchdog_timeout
    assert frame[0x02B] == 0.0  # ilimit_scale: PD + feed-forward only
    assert frame[0x023] <= 1.0 and frame[0x024] <= 1.0
    assert not any(line.startswith((b"conf set", b"conf write")) for line in board.console_lines)
    servo.close()


def test_effort_feedforward_velocity_and_gains_are_clamped_before_the_wire():
    board, clock = board_with_gains(), Clock()
    servo = commanding(board, clock=clock)
    servo.command(command(START_RAD, velocity=10.0, feedforward_effort=-50.0, max_effort=99.0, stiffness=1e6,
                          damping=1e6))
    [frame] = position_frames(board)
    assert frame[0x025] == pytest.approx(CAP_NM)
    assert frame[0x022] == pytest.approx(-CAP_NM)
    assert frame[0x021] * TAU == pytest.approx(SPEED, rel=1e-6)
    assert frame[0x023] == 1.0 and frame[0x024] == 1.0
    assert servo.clamps["effort"] == servo.clamps["feedforward"] == servo.clamps["velocity"] == 1
    # a command asking for LESS than the cap gets what it asked for
    clock.now += PERIOD_S
    servo.command(command(START_RAD, max_effort=0.5, stiffness=GAINS["servo.pid_position.kp"] / TAU / 2))
    frame = position_frames(board)[-1]
    assert frame[0x025] == pytest.approx(0.5) and frame[0x023] == pytest.approx(0.5)
    servo.close()


def test_a_far_target_is_slew_limited_to_max_velocity_from_the_measured_position():
    board, clock = board_with_gains(), Clock()
    servo = commanding(board, clock=clock)
    targets = []
    for _ in range(20):
        servo.command(command(START_RAD + 1.0))
        targets.append(position_frames(board)[-1][0x020] * TAU)
        clock.now += PERIOD_S
    steps = np.diff([START_RAD, *targets])
    assert np.all(steps > 0) and np.all(steps <= SPEED * PERIOD_S + F32_RAD)
    assert targets[-1] == pytest.approx(START_RAD + 20 * SPEED * PERIOD_S, abs=F32_RAD)
    # a host that stalls does not earn a jump: the step is bounded by two periods
    clock.now += 5.0
    servo.command(command(START_RAD + 1.0))
    assert position_frames(board)[-1][0x020] * TAU - targets[-1] <= 2 * SPEED * PERIOD_S + F32_RAD
    servo.close()


def test_an_out_of_window_target_is_clamped_to_the_window_edge_never_beyond():
    board, clock = board_with_gains(), Clock()
    window = (START_RAD - math.radians(2.0), START_RAD + math.radians(2.0))
    servo = commanding(board, clock=clock, position_window_rad=window, max_velocity_rad_s=math.radians(100.0))
    for _ in range(10):
        servo.command(command(START_RAD + 3.0))
        clock.now += PERIOD_S
    sent = [frame[0x020] * TAU for frame in position_frames(board)]
    assert max(sent) == pytest.approx(window[1], abs=1e-6) and all(value <= window[1] + 1e-6 for value in sent)
    assert servo.clamps["window"] == 10
    servo.close()


def test_a_cap_above_the_boards_own_ceiling_is_refused_and_nothing_is_written():
    board = board_with_gains()  # CONF: 20 A x 0.1 N.m/A / 0.1 = 20 N.m
    servo = commanding(board, max_effort_nm=25.0)
    with pytest.raises(ValueError, match="above the board"):
        servo.command(command(START_RAD))
    assert position_frames(board) == [] and servo.command_errors
    servo.close()
    assert stop_frames(board) == []


# ============================================================================================ stop, fail closed, close

@pytest.mark.parametrize("stop", [dict(mode="stop"), dict(position=math.nan), dict(max_effort=0.0)])
def test_stop_nan_and_zero_effort_are_the_boards_stop(stop):
    board = board_with_gains()
    servo = commanding(board)
    fields = dict(stop)
    position = fields.pop("position", START_RAD)
    servo.command(command(position, **fields))
    assert position_frames(board) == [] and len(stop_frames(board)) == 1 and servo.stop_sent == 1
    servo.close()


def test_brake_is_refused_and_sends_nothing():
    board = board_with_gains()
    servo = commanding(board)
    with pytest.raises(ValueError, match="brake"):
        servo.command(command(START_RAD, mode="brake"))
    assert board.frames == []
    servo.close()


def test_close_sends_the_boards_stop_after_commanding():
    board = board_with_gains()
    servo = commanding(board)
    servo.command(command(START_RAD))
    assert stop_frames(board) == []
    servo.close()
    assert len(stop_frames(board)) == 1 and written(board.frames[-1]) == {0x000: 0}


def test_a_commanding_part_that_never_commanded_writes_nothing_on_close():
    board = board_with_gains()
    servo = commanding(board)
    servo.read()
    servo.close()
    assert_only_reads(board)


def test_a_faulted_reply_stops_the_board_and_raises(monkeypatch):
    board = board_with_gains()
    reply = board._reply

    def faulted(data):
        results = reply(data)
        for result in results:
            if hasattr(result, "values") and moteus.Register.FAULT in result.values:
                result.values[moteus.Register.FAULT] = 33
                result.values[moteus.Register.MODE] = 1
        return results

    monkeypatch.setattr(board, "_reply", faulted)
    servo = commanding(board)
    with pytest.raises(RuntimeError, match="fault 33"):
        servo.command(command(START_RAD))
    assert len(stop_frames(board)) == 1
    servo.close()


def test_a_late_command_stops_the_board_and_raises_with_the_gap():
    """A host under load: past max_command_gap_s since the last position frame, stop and say how late (2026-12-10)."""

    board, clock = board_with_gains(), Clock()
    servo = commanding(board, clock=clock, watchdog_timeout_s=0.5, max_command_gap_s=0.25)
    servo.command(command(START_RAD))
    clock.now += 0.1
    servo.command(command(START_RAD))
    assert servo.worst_gap_s == pytest.approx(0.1)
    clock.now += 0.3
    with pytest.raises(RuntimeError, match=r"late: 0\.300 s"):
        servo.command(command(START_RAD))
    assert len(position_frames(board)) == 2 and len(stop_frames(board)) == 1
    assert servo.worst_gap_s == pytest.approx(0.3)
    servo.close()


def test_prepare_reads_the_ceilings_before_the_loop_so_the_first_command_sends_no_console_line():
    board = board_with_gains()
    servo = commanding(board)
    assert servo.prepare()["max_effort"] == pytest.approx(20.0)
    lines = len(board.console_lines)
    servo.command(command(START_RAD))
    assert len(board.console_lines) == lines and len(position_frames(board)) == 1
    with pytest.raises(ValueError, match="above the board"):
        commanding(board_with_gains(), max_effort_nm=25.0).prepare()
    servo.close()


def test_a_lost_reply_costs_at_most_one_period_and_the_next_frame_queries_again():
    """2026-12-10 19:20Z (the coordinator's real run): each lost reply cost 0.1 s, a lost retry 0.2 s, four 0.49 s, inside
    a 10 ms loop. A commanding part sends ONE frame per command, waits at most one period, counts a silence and moves on;
    read() then says the cycle had no reply at once (no second wait), and the next command's frame queries again."""

    board, clock = board_with_gains(), Clock()
    servo = commanding(board, clock=clock)
    servo.prepare()
    servo.command(command(START_RAD))
    assert servo.read().position[0] == pytest.approx(START_RAD)  # the command's own reply: no second transaction
    real_cycle, dropped = board.cycle, []

    async def drop_once(commands, *args, **kwargs):
        if not dropped:
            dropped.append(True)
            board.frames.extend(bytes(command.data) for command in commands)
            await asyncio.Event().wait()  # this one reply never comes
        return await real_cycle(commands, *args, **kwargs)

    board.cycle = drop_once
    frames_before = len(board.frames)
    clock.now += PERIOD_S
    started = time.monotonic()
    servo.command(command(START_RAD))  # the dropped one: no raise, no retry
    spent = time.monotonic() - started
    assert spent < 0.09, f"a lost reply cost {spent * 1e3:.0f} ms (one period is {PERIOD_S * 1e3:.0f} ms)"
    assert len(board.frames) - frames_before == 1 and servo.lost_replies == 1
    started = time.monotonic()
    with pytest.raises(Exception, match="no reply"):
        servo.read()
    assert time.monotonic() - started < 0.05 and len(board.frames) - frames_before == 1  # read sent nothing
    clock.now += PERIOD_S
    servo.command(command(START_RAD))  # the next frame goes out and answers
    assert len(position_frames(board)) == 3 and servo.read().position[0] == pytest.approx(START_RAD)
    assert servo.command_errors == []
    servo.close()


def test_every_command_await_is_bounded():
    board = board_with_gains(hang=True)
    servo = commanding(board, reply_timeout_s=0.05, console_timeout_s=0.05)
    started = time.monotonic()
    with pytest.raises(Exception):
        servo.command(command(START_RAD))
    assert time.monotonic() - started < 3.0
    servo.close()


# ============================================================================================ configure

def test_configure_sets_the_parts_limits_and_never_writes_the_boards_config():
    board, clock = board_with_gains(), Clock()
    servo = commanding(board, clock=clock)
    back = servo.configure(ServoSettings(max_effort=1.5, max_velocity=math.radians(5.0), watchdog_timeout=0.1))
    assert back.max_effort == 1.5 and back.watchdog_timeout == 0.1
    servo.command(command(START_RAD + 1.0, max_effort=3.0))
    frame = position_frames(board)[-1]
    assert frame[0x025] == pytest.approx(1.5) and frame[0x027] == pytest.approx(0.1)
    assert (frame[0x020] * TAU - START_RAD) == pytest.approx(math.radians(5.0) * PERIOD_S, abs=F32_RAD)
    with pytest.raises(ValueError, match="above the board"):
        servo.configure(ServoSettings(max_effort=100.0))
    with pytest.raises(ValueError, match="watchdog"):
        servo.configure(ServoSettings(watchdog_timeout=1.0))
    assert servo.settings().max_effort == 1.5
    assert all(line.startswith((b"conf get ", b"tel stop")) for line in board.console_lines)
    servo.close()


# ============================================================================================ the wire, past the part

@pytest.mark.parametrize("frame", ["over cap", "no cap", "integrator", "fixed voltage", "conf set", "conf write",
                                   "outside window", "too fast"])
def test_the_command_wire_refuses_frames_outside_the_limits_even_past_the_part(frame):
    board = board_with_gains()
    servo = commanding(board, position_window_rad=(START_RAD - 0.1, START_RAD + 0.1))
    controller = moteus.Controller(id=CAN_ID)
    base = dict(position=POSITION_REV, maximum_torque=1.0, watchdog_timeout=0.25, ilimit_scale=0.0, query=True)
    built = {
        "over cap": lambda: controller.make_position(**{**base, "maximum_torque": CAP_NM * 1.1}),
        "no cap": lambda: controller.make_position(**{key: value for key, value in base.items()
                                                       if key != "maximum_torque"}),
        "integrator": lambda: controller.make_position(**{**base, "ilimit_scale": 1.0}),
        "fixed voltage": lambda: controller.make_position(**base, fixed_voltage_override=1.0),
        "conf set": lambda: controller.make_diagnostic_write(b"conf set servo.max_current_A 1\n"),
        "conf write": lambda: controller.make_diagnostic_write(b"conf write\n"),
        "outside window": lambda: controller.make_position(**{**base, "position": POSITION_REV + 0.5}),
        "too fast": lambda: controller.make_position(**base, velocity=1.0),
    }[frame]()
    wire = servo.servo._guarded_controller().transport
    with pytest.raises(ReadOnlyRefusal):  # CommandRefusal is one
        asyncio.run(wire.cycle([built]))
    assert board.frames == []
    servo.close()


def test_the_command_wire_passes_a_frame_inside_the_limits():
    board = board_with_gains()
    servo = commanding(board)
    wire = servo.servo._guarded_controller().transport
    frame = moteus.Controller(id=CAN_ID).make_position(position=POSITION_REV, maximum_torque=1.0,
                                                        watchdog_timeout=0.25, ilimit_scale=0.0, query=True)
    assert asyncio.run(wire.cycle([frame]))
    assert issubclass(CommandRefusal, ReadOnlyRefusal)
    servo.close()


# ============================================================================================ the firmware twin, on ports

def twin_bench(start_rad: float = 0.0):
    config = MoteusConfig(max_current_a=20.0, pid=MoteusPidConfig(kp=400.0, ki=0.0, kd=8.0, ilimit=0.0))
    # pendulum_can11 in round numbers (like_keras examples/pendulum bus.py STATIONS[11]): J 0.23, mgl 4.4 N.m
    model = RigidJointModel(inertia_kg_m2=0.23, damping_nm_s_rad=0.05, gravity_nm=4.4, gravity_bottom_rad=start_rad,
                            position_rad=start_rad)
    twin = MoteusServoTwin(config, CAN_ID, clock=VirtualClock(), model=model)
    wire = FirmwareTwinWire(twin, period_s=PERIOD_S)
    return wire, commanding(wire, clock=wire.clock.monotonic)


def test_the_firmware_twin_follows_a_slow_small_move_through_part_component():
    lk = pytest.importorskip("like_keras")
    from like_keras.data_recorder import DataRecorder
    from robot_components.hardware import part_component

    angle = math.radians(5.0)
    wire, servo = twin_bench()
    servo.set_position_window(-angle - math.radians(2.0), angle + math.radians(2.0))

    class Rows:
        def __init__(self):
            self.rows = []

        def open(self, *arguments, **keywords):
            pass

        def write(self, topic, value, time_s, *arguments, **keywords):
            self.rows.append((topic, value, time_s))

        def frame(self, *arguments, **keywords):
            pass

        def close(self):
            pass

    class StepOut(lk.Component):
        """A STEP to +5 deg: the part's slew limit is what makes it slow."""

        command = lk.Out(ServoCommand)

        def forward(self):
            return ServoCommand(name=(NAME,), position=np.array([angle]), velocity=np.zeros(1))

    joint = part_component(servo)
    rows = Rows()
    with lk.System("bench") as cell:
        target = StepOut()
        joint(command=target.command)
    deployment = lk.Deployment(cell, realtime=False, recorder=DataRecorder(rows))
    deployment.place(target, hz=1.0 / PERIOD_S)
    deployment.place(joint, hz=joint.params.hz)
    try:
        deployment.start(until=1.0)
    finally:
        deployment.stop()
        servo.close()
    positions = np.array([float(value.position[0]) for topic, value, _ in rows.rows
                          if topic.endswith(".read") and value is not None])
    sent = [frame[0x020] * TAU for frame in position_frames(wire)]
    assert servo.command_errors == []
    assert np.all(np.diff(sent) <= SPEED * PERIOD_S + F32_RAD)  # the step went out as a 10 deg/s ramp
    assert sent[-1] == pytest.approx(angle, abs=1e-6)
    assert abs(positions[-1] - angle) < math.radians(1.0)  # PD on gravity: a small steady-state sag
    assert positions.max() < angle + math.radians(1.0)
    assert stop_frames(wire) and written(wire.frames[-1]) == {0x000: 0}  # close sent the board's stop
