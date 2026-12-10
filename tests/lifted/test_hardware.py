from __future__ import annotations

import asyncio
import math
from dataclasses import dataclass

import pytest

from driver_moteus import (
    MoteusCommand,
    MoteusHardware,
    MoteusPidConfig,
    command_to_python_kwargs,
)

TAU = 2.0 * math.pi


@dataclass(frozen=True)
class _Register:
    name: str


@dataclass
class _Result:
    values: dict[object, float]


class _FakeController:
    def __init__(self):
        self.position_kwargs: list[dict[str, object]] = []
        self.stop_queries: list[bool] = []
        self.result = _Result(
            {
                _Register("POSITION"): 0.25,
                _Register("VELOCITY"): -0.5,
                _Register("TORQUE"): 0.12,
                _Register("MODE"): 10,
                _Register("FAULT"): 0,
            }
        )

    def make_position(self, **kwargs):
        self.position_kwargs.append(kwargs)
        return ("position", kwargs)

    async def execute(self, command):
        assert command[0] == "position"
        return self.result

    async def query(self):
        return self.result

    async def set_stop(self, *, query=False):
        self.stop_queries.append(query)
        return self.result if query else None


class _FakeStream:
    def __init__(self):
        self.commands: list[bytes] = []
        self.messages: list[bytes] = []
        self.flush_count = 0
        self.values = {
            "servo.pid_position.kp": 8.0,
            "servo.pid_position.ki": 0.5,
            "servo.pid_position.kd": 0.2,
            "servo.pid_position.iratelimit": -1.0,
            "servo.pid_position.ilimit": 0.4,
            "servo.velocity_threshold": 0.03,
            "servo.velocity_zero_capture_threshold": 0.07,
            "servo.pwm_rate_hz": 30_000.0,
            "motor_position.rotor_to_output_ratio": 0.1,
        }

    async def write_message(self, data: bytes):
        self.messages.append(data)

    async def flush_read(self):
        self.flush_count += 1

    async def command(self, data: bytes, allow_any_response: bool = False):
        self.commands.append(data)
        text = data.decode("ascii")
        if text.startswith("conf get "):
            assert allow_any_response
            return f"{self.values[text.removeprefix('conf get ')]}\n".encode()
        assert not allow_any_response
        return b""


def test_si_command_conversion_always_disables_internal_trajectory_limits():
    kwargs = command_to_python_kwargs(
        MoteusCommand.combined(
            position_rad=math.pi,
            velocity_rad_s=TAU,
            feedforward_torque_nm=0.3,
            kp_scale=0.7,
            kd_scale=0.8,
            ilimit_scale=0.9,
            maximum_torque_nm=0.5,
            watchdog_timeout_s=0.08,
        )
    )
    assert kwargs == {
        "position": pytest.approx(0.5),
        "velocity": pytest.approx(1.0),
        "feedforward_torque": pytest.approx(0.3),
        "kp_scale": pytest.approx(0.7),
        "kd_scale": pytest.approx(0.8),
        "ilimit_scale": pytest.approx(0.9),
        "maximum_torque": pytest.approx(0.5),
        "watchdog_timeout": pytest.approx(0.08),
        "velocity_limit": -1.0,
        "accel_limit": -1.0,
        "ignore_position_bounds": True,
        "query": True,
    }
    assert math.isnan(command_to_python_kwargs(MoteusCommand.velocity(1.0))["position"])


def test_real_cycle_uses_official_controller_and_returns_si_feedback():
    controller = _FakeController()
    hardware = MoteusHardware(can_id=16, controller=controller)

    feedback = asyncio.run(hardware.cycle(MoteusCommand.torque(0.2)))

    sent = controller.position_kwargs[-1]
    assert math.isnan(sent["position"])
    assert sent["kp_scale"] == sent["kd_scale"] == sent["ilimit_scale"] == 0.0
    assert sent["velocity_limit"] == sent["accel_limit"] == -1.0
    assert sent["ignore_position_bounds"] is True
    assert feedback.position_rad == pytest.approx(0.25 * TAU)
    assert feedback.velocity_rad_s == pytest.approx(-0.5 * TAU)
    assert feedback.torque_nm == pytest.approx(0.12)
    assert (feedback.mode, feedback.fault) == (10, 0)


def test_real_feedback_accepts_integer_keys_returned_by_official_parser():
    controller = _FakeController()
    controller.result = _Result({0: 10, 1: 0.25, 2: -0.5, 3: 0.12, 15: 0})
    hardware = MoteusHardware(can_id=16, controller=controller)

    feedback = asyncio.run(hardware.query())

    assert feedback.position_rad == pytest.approx(0.25 * TAU)
    assert feedback.velocity_rad_s == pytest.approx(-0.5 * TAU)
    assert feedback.torque_nm == pytest.approx(0.12)
    assert (feedback.mode, feedback.fault) == (10, 0)


def test_pid_configuration_round_trip_is_transient_unless_persisted():
    controller = _FakeController()
    stream = _FakeStream()
    hardware = MoteusHardware(
        can_id=16,
        controller=controller,
        stream_factory=lambda _controller: stream,
    )

    read = asyncio.run(hardware.read_pid_config())
    assert read == MoteusPidConfig(
        kp=8.0,
        ki=0.5,
        kd=0.2,
        iratelimit=-1.0,
        ilimit=0.4,
        velocity_threshold_rev_s=0.03,
        velocity_zero_capture_threshold_rev_s=0.07,
    )
    assert asyncio.run(hardware.read_control_rate_hz()) == 30_000.0
    assert asyncio.run(hardware.read_rotor_to_output_ratio()) == pytest.approx(0.1)
    assert stream.messages == [b"tel stop"] * 3
    assert stream.flush_count == 3

    stream.commands.clear()
    asyncio.run(hardware.configure_rotor_to_output_ratio(0.125))
    assert controller.stop_queries[-1] is False
    assert stream.commands == [
        b"conf set motor_position.rotor_to_output_ratio 0.125"
    ]

    stream.commands.clear()
    asyncio.run(
        hardware.configure_pid(
            MoteusPidConfig(
                kp=3.0,
                ki=0.0,
                kd=0.1,
                iratelimit=0.2,
                ilimit=0.4,
                velocity_threshold_rev_s=0.01,
                velocity_zero_capture_threshold_rev_s=0.02,
            )
        )
    )
    assert controller.stop_queries[-1] is False
    assert b"conf set servo.pid_position.kp 3" in stream.commands
    assert b"conf set servo.pid_position.max_desired_rate 0" in stream.commands
    assert b"conf write" not in stream.commands

    stream.commands.clear()
    asyncio.run(hardware.configure_external_trajectory_mode(persist=True))
    assert b"conf set servo.default_accel_limit nan" in stream.commands
    assert b"conf set servo.max_position_slip nan" in stream.commands
    assert stream.commands[-1] == b"conf write"


def test_rotor_to_output_ratio_rejects_nonpositive_or_nonfinite_values():
    hardware = MoteusHardware(
        can_id=16,
        controller=_FakeController(),
        stream_factory=lambda _controller: _FakeStream(),
    )

    for value in (0.0, -0.1, math.nan, math.inf):
        with pytest.raises(ValueError, match="ratio must be finite and > 0"):
            asyncio.run(hardware.configure_rotor_to_output_ratio(value))
