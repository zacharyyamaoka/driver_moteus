"""``ConveyorPart`` on the firmware twin: the cell's sorting belt (CAN 51, 20:1 gearmotor) as robot_models' CONVEYOR,
commanded in velocity mode through the exact frames the real board will get (``FirmwareTwinWire``).

Oracles that are not this module's code: the board's own trajectory limiter and velocity loop (``firmware.py``, lifted
from the moteus firmware) on robot_models' conveyor ladder reflected to the output shaft; robot_models' CONVEYOR
conformance grid; the wire's frames decoded the way the board decodes them (``frame_budget._parse_request``).

    cd ~/driver_moteus
    /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- env -u VIRTUAL_ENV uv run --group dev pytest -q tests/test_conveyor_part.py
"""

from __future__ import annotations

import asyncio
import json
import math
import struct
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip("moteus")
pytest.importorskip("robot_models")

from robot_drivers import CONVEYOR  # noqa: E402
from robot_drivers.conformance import Case, checks, run_case  # noqa: E402
try:  # WHY both (robot_drivers e2af3a7, Settings -> Config): the deployed runner stack has ConveyorConfig, this repo's pinned robot_drivers ConveyorSettings
    from robot_drivers.conveyor import ConveyorConfig  # noqa: E402
except ImportError:  # pragma: no cover - the older pin
    from robot_drivers.conveyor import ConveyorSettings as ConveyorConfig  # noqa: E402
from robot_msgs.control import ServoCommand  # noqa: E402

from driver_moteus.conveyor import (  # noqa: E402
    CELL_BELT,
    STILL_M_S,
    ConveyorFault,
    ConveyorPart,
    belt_m_per_rev,
)
from driver_moteus.frame_budget import _parse_request  # noqa: E402
from driver_moteus.part import CommandRefusal, ReadOnlyRefusal  # noqa: E402

NAME = "belt"
PERIOD_S = 0.01
MAX_SPEED = 0.05  # m/s: hyper_rgb's uncalibrated_max_speed_mm_s
MAX_ACCEL = 0.5  # m/s^2: its max_accel_mm_s2
MAX_EFFORT = 1.0  # N.m at the roller shaft
TAU = 2.0 * math.pi
HYPER_RGB_CONFIG = Path("/home/bam/hyper_rgb/belt/belt_config.workstation.json")


def speed(value: float) -> ServoCommand:
    return ServoCommand(name=(NAME,), position=np.array([math.nan]), velocity=np.array([value]))


STOP = ServoCommand(name=(NAME,), position=np.array([math.nan]), mode=("stop",))


def belt(**options) -> ConveyorPart:
    options = {"read_only": False, "max_speed_m_s": MAX_SPEED, "max_accel_m_s2": MAX_ACCEL,
               "max_effort_nm": MAX_EFFORT, **options}
    return ConveyorPart(NAME, **options)


def run(part: ConveyorPart, command: ServoCommand, seconds: float) -> list[tuple[float, float, float]]:
    """(t, position m, velocity m/s) after each command, ``seconds`` of the twin's clock."""

    rows = []
    for _ in range(int(round(seconds / PERIOD_S))):
        part.command(command)
        state = part.read()
        rows.append((state.header.stamp, float(state.position[0]), float(state.velocity[0])))
    return rows


def written(frame: bytes) -> dict[int, float]:
    values = {}
    for subframe in _parse_request(frame):
        if subframe.kind == "write":
            for index, raw in enumerate(subframe.values):
                values[subframe.register + index] = (struct.unpack("<f", raw)[0] if subframe.value_kind == 3
                                                     else int.from_bytes(raw, "little", signed=True))
    return values


def motion_frames(part: ConveyorPart) -> list[dict[int, float]]:
    return [values for values in map(written, part.wire.frames) if values.get(0x000) == 10]


def stop_frames(part: ConveyorPart) -> list[dict[int, float]]:
    return [values for values in map(written, part.wire.frames) if values.get(0x000) == 0]


# ============================================================================================ geometry and defaults


def test_the_belt_geometry_is_hyper_rgbs_belt_config():
    assert belt_m_per_rev() == pytest.approx(math.pi * 0.050)  # 157.08 mm per output rev
    if HYPER_RGB_CONFIG.exists():
        config = json.loads(HYPER_RGB_CONFIG.read_text())
        assert config["can_id"] == 51 and "12038DC8" in config["port"]
        assert CELL_BELT.drum_radius == pytest.approx(config["roller_diameter_mm"] / 2000.0)
        assert CELL_BELT.gear_ratio == config["gear_ratio"]
        assert CELL_BELT.max_belt_speed == pytest.approx(config["hard_max_speed_mm_s"] / 1000.0)


def test_read_only_is_the_default_and_refuses_every_motion():
    part = ConveyorPart(NAME)
    state = part.read()
    assert state.name == (NAME,) and float(state.velocity[0]) == 0.0
    for refused in (lambda: part.command(speed(0.01)), lambda: part.command(STOP), part.stop, part.clear_fault,
                    lambda: part.configure(ConveyorConfig(max_speed=0.01))):
        with pytest.raises(ValueError):
            refused()
    assert part.run("identify").ok is False
    assert not motion_frames(part) and not stop_frames(part)
    frame = SimpleNamespace(data=bytes.fromhex("01000a"))  # writes MODE = 10
    with pytest.raises(ReadOnlyRefusal):
        asyncio.run(part.servo._guarded_controller().transport.cycle([frame]))
    part.close()
    assert not stop_frames(part)


@pytest.mark.parametrize("missing", ["max_speed_m_s", "max_accel_m_s2", "max_effort_nm"])
def test_a_commanding_belt_needs_all_three_caps(missing):
    with pytest.raises(ValueError, match=missing):
        belt(**{missing: None})


def test_the_real_backend_needs_its_adapter_named_and_opens_nothing():
    with pytest.raises(ValueError, match="adapter"):
        ConveyorPart(NAME, backend="real")


# ============================================================================================ the twin's numbers


def test_a_speed_command_reaches_the_requested_belt_speed_within_tolerance():
    part = belt()
    rows = run(part, speed(0.04), 2.0)
    reached = [velocity for t, _, velocity in rows if t - rows[0][0] >= 1.0]
    error = max(abs(velocity - 0.04) for velocity in reached)
    assert error <= 0.002, f"speed error {error * 1e3:.2f} mm/s"  # 5 % of 40 mm/s, hyper_rgb's 2 mm/s stop band
    travel = rows[-1][1] - rows[0][1]
    assert travel == pytest.approx(0.04 * 2.0, abs=0.01)  # minus the 0.08 s ramp
    part.close()


def test_every_frame_is_velocity_mode_with_the_watchdog_the_caps_and_no_integrator():
    part = belt()
    run(part, speed(0.04), 0.5)
    frames = motion_frames(part)
    assert len(frames) == 50
    for values in frames:
        assert math.isnan(values[0x020])  # position: velocity mode
        assert values[0x021] == pytest.approx(0.04 / belt_m_per_rev(), rel=1e-6)  # rev/s
        assert values[0x027] == pytest.approx(0.25)  # watchdog_timeout (s)
        assert values[0x029] == pytest.approx(MAX_ACCEL / belt_m_per_rev(), rel=1e-6)  # accel_limit (rev/s^2)
        assert values[0x028] == pytest.approx(MAX_SPEED / belt_m_per_rev(), rel=1e-6)  # velocity_limit (rev/s)
        assert 0.0 < values[0x025] <= MAX_EFFORT and values[0x02B] == 0.0
    part.close()


def test_stop_decelerates_to_zero_at_the_accel_cap_then_sends_the_boards_stop():
    part = belt()
    run(part, speed(MAX_SPEED), 1.0)
    rows = run(part, STOP, 0.5)
    start = rows[0][0] - PERIOD_S
    still = next(t for t, _, velocity in rows if abs(velocity) <= STILL_M_S) - start
    assert still <= MAX_SPEED / MAX_ACCEL + 0.05, f"stop took {still:.3f} s"  # 0.1 s ramp at 0.5 m/s^2
    decel = max(abs(b[2] - a[2]) / PERIOD_S for a, b in zip(rows, rows[1:]))
    assert decel <= MAX_ACCEL * 1.5
    assert abs(rows[-1][2]) <= STILL_M_S
    assert stop_frames(part), "a still belt gets the board's stop (limp)"
    assert part._last_feedback.mode == 0
    part.close()


def test_a_fault_stops_the_belt_latches_and_sends_no_stop():
    part = belt()
    run(part, speed(MAX_SPEED), 1.0)
    stops = len(stop_frames(part))
    part.twin.set_environment(temperature_c=90.0)  # over servo.fault_temperature: the board faults (38)
    with pytest.raises(ConveyorFault, match="fault 38"):
        run(part, speed(MAX_SPEED), 0.1)
    assert part.fault_latched == 38
    with pytest.raises(ConveyorFault):
        part.command(speed(0.01))  # refused, nothing sent
    sent = len(part.wire.frames)
    part.wire.clock.advance(1.0)  # the belt coasts on its friction with the outputs off
    part.read()  # WHY twice: a reply is the board's state at receipt, sampled before this read's own catch-up
    state = part.read()
    assert abs(float(state.velocity[0])) <= STILL_M_S and state.header.meta["fault"] == "38"
    assert len(stop_frames(part)) == stops, "no stop: it would clear the fault code"
    part.close()
    assert len(stop_frames(part)) == stops and len([f for f in part.wire.frames[sent:] if written(f)]) == 0


def test_clear_fault_sends_the_boards_stop_and_the_belt_runs_again():
    part = belt()
    run(part, speed(0.02), 0.5)
    part.twin.set_environment(temperature_c=90.0)
    with pytest.raises(ConveyorFault):
        run(part, speed(0.02), 0.1)
    part.twin.set_environment(temperature_c=30.0)
    part.clear_fault()
    assert part.fault_latched == 0
    rows = run(part, speed(0.02), 1.0)
    assert rows[-1][2] == pytest.approx(0.02, abs=0.002)
    part.close()


def test_the_caps_clamp_speed_and_the_board_holds_the_accel_cap():
    part = belt()
    rows = run(part, speed(1.0), 1.0)
    assert part.clamps["velocity"] == 100
    assert max(abs(velocity) for _, _, velocity in rows) <= MAX_SPEED * 1.05
    assert rows[-1][2] == pytest.approx(MAX_SPEED, abs=0.002)
    accel = max(abs(b[2] - a[2]) / PERIOD_S for a, b in zip(rows, rows[1:]))
    # WHY 2x and not 1x: the cap is the board's ramp of its CONTROL velocity; the measured belt sticks on its Coulomb
    # friction for ~50 ms while the torque builds, then catches up with the ramp at up to ~1.7x (0.84 m/s^2 here)
    assert accel <= MAX_ACCEL * 2.0, f"accel {accel:.2f} m/s^2"
    for values in motion_frames(part):
        assert abs(values[0x021]) <= MAX_SPEED / belt_m_per_rev() * (1 + 1e-6)
    part.command(ServoCommand(name=(NAME,), position=np.array([math.nan]), velocity=np.array([0.02]),
                              max_effort=np.array([1000.0])))  # N of belt force: above the torque cap
    assert part.clamps["effort"] == 1 and motion_frames(part)[-1][0x025] == pytest.approx(MAX_EFFORT)
    part.close()


def test_a_direction_of_minus_one_flips_the_sign_on_the_wire_and_in_the_reading():
    part = belt(direction=-1)
    rows = run(part, speed(0.02), 1.0)
    assert rows[-1][2] == pytest.approx(0.02, abs=0.002)
    assert motion_frames(part)[-1][0x021] < 0.0
    part.close()


# ============================================================================================ refusals


@pytest.mark.parametrize("position", [0.0, 0.3])
def test_a_position_command_is_refused_and_nothing_is_sent(position):
    part = belt()
    with pytest.raises(ValueError, match="velocity mode"):
        part.command(ServoCommand(name=(NAME,), position=np.array([position]), velocity=np.array([0.01])))
    assert part.wire.frames == [] or not motion_frames(part)
    part.close()


def test_brake_is_refused():
    part = belt()
    with pytest.raises(ValueError, match="brake"):
        part.command(ServoCommand(name=(NAME,), position=np.array([math.nan]), mode=("brake",)))
    part.close()


def _frame(controller, **fields):
    return SimpleNamespace(data=controller.make_position(**fields).data)


@pytest.mark.parametrize("fields", [
    {"position": 0.1, "velocity": 0.0, "accel_limit": 1.0, "velocity_limit": 0.3},  # a position target, else in caps
    {"position": math.nan, "velocity": 0.1},  # no accel / velocity limit
    {"position": math.nan, "velocity": 0.1, "accel_limit": 100.0, "velocity_limit": 0.3},  # accel above the cap
    {"position": math.nan, "velocity": 1.0, "accel_limit": 1.0, "velocity_limit": 0.3},  # speed above the cap
])
def test_the_conveyor_wire_refuses_frames_outside_velocity_mode_and_the_caps_even_past_the_part(fields):
    import moteus

    part = belt()
    controller = moteus.Controller(id=51)
    wire = part.servo._guarded_controller().transport
    base = {"maximum_torque": 0.5, "watchdog_timeout": 0.25, "ilimit_scale": 0.0}
    with pytest.raises(CommandRefusal):
        asyncio.run(wire.cycle([_frame(controller, **base, **fields)]))
    assert part.wire.frames == []  # refused before the board saw it
    good = {**base, "position": math.nan, "velocity": 0.1, "accel_limit": 1.0, "velocity_limit": 0.3}
    before = len(part.wire.frames)
    asyncio.run(wire.cycle([_frame(controller, **good)]))
    assert len(part.wire.frames) == before + 1  # the guard let it through to the board
    part.close()


def test_configure_slows_the_belt_but_never_past_the_constructors_caps():
    part = belt()
    assert part.configure(ConveyorConfig(max_speed=0.02)) == ConveyorConfig(max_speed=0.02, acceleration=MAX_ACCEL)
    rows = run(part, speed(0.05), 1.0)
    assert rows[-1][2] == pytest.approx(0.02, abs=0.002)
    with pytest.raises(ValueError):
        part.configure(ConveyorConfig(max_speed=MAX_SPEED * 2))
    part.close()


# ============================================================================================ robot_models' CONVEYOR grid


def _case() -> Case:
    return Case("moteus conveyor on the firmware twin", CONVEYOR,
                lambda: belt(max_speed_m_s=0.2, max_accel_m_s2=0.5, max_effort_nm=2.0),
                change=ConveyorConfig(max_speed=0.15), refused=ConveyorConfig(max_speed=10.0))


@pytest.mark.parametrize("check", checks(CONVEYOR), ids=lambda c: c.name)
def test_the_conveyor_part_passes_robot_models_conveyor_conformance(check):
    outcome = next(o for o in run_case(_case()) if o.check == check.name)
    assert outcome.result in ("pass", "n/a"), f"{check.name}: {outcome.result}: {outcome.detail}"
    if check.name == "command":
        assert outcome.result == "pass"
