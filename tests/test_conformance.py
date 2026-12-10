"""One conformance suite for both backends: the same checks on the twin and on a real board.

The twin half always runs. The real half runs only with ``DRIVER_MOTEUS_REAL=1`` (and ``DRIVER_MOTEUS_CAN_ID``,
``DRIVER_MOTEUS_FDCANUSB`` naming the board and its adapter); without it every real case is skipped. Even then the
checks that move the joint run only with ``DRIVER_MOTEUS_REAL_MOTION=1`` as well: the config checks write RAM and
restore it, the motion checks command a small position hold where the joint already is.

    DRIVER_MOTEUS_REAL=1 DRIVER_MOTEUS_CAN_ID=11 DRIVER_MOTEUS_FDCANUSB=<serial> uv run pytest tests/test_conformance.py
"""

from __future__ import annotations

import asyncio
import inspect
import math
import os

import pytest

from driver_moteus import (MoteusCommand, MoteusConfig, MoteusConfigError, MoteusFeedback, MoteusPidConfig,
                           MoteusServo, MoteusServoTwin, RigidJointPlant, Servo, VirtualClock)

REAL = os.environ.get("DRIVER_MOTEUS_REAL") == "1"
REAL_MOTION = REAL and os.environ.get("DRIVER_MOTEUS_REAL_MOTION") == "1"
SAFE_KEY = "servo.velocity_zero_capture_threshold"  # read by the board only when position mode starts
SURFACE = ("cycle", "query", "stop", "conf_get", "conf_set", "conf_write", "apply_config", "read_pid_config",
           "read_control_rate_hz", "read_rotor_to_output_ratio", "configure_pid", "configure_rotor_to_output_ratio",
           "configure_external_trajectory_mode")


class Backend:
    """A servo plus how to let time pass on it (a virtual clock on the twin, the wall on a board)."""

    def __init__(self, name: str):
        self.name = name
        if name == "twin":
            self.clock = VirtualClock()
            pid = MoteusPidConfig(kp=200.0, ki=0.0, kd=4.0, ilimit=0.0)
            self.servo = Servo(MoteusConfig(pid=pid), 11, backend="twin", clock=self.clock,
                               plant=RigidJointPlant(inertia_kg_m2=0.01, damping_nm_s_rad=0.05))
        else:
            config = MoteusConfig(fdcanusb=os.environ.get("DRIVER_MOTEUS_FDCANUSB") or None)
            self.servo = Servo(config, int(os.environ.get("DRIVER_MOTEUS_CAN_ID", "1")), backend="real")
            self.clock = None

    def run(self, coroutine):
        return asyncio.run(coroutine)

    def wait(self, seconds: float) -> None:
        if self.clock is not None:
            self.clock.advance(seconds)
        else:
            import time

            time.sleep(seconds)


@pytest.fixture(params=["twin", pytest.param("real", marks=pytest.mark.real)])
def backend(request):
    if request.param == "real" and not REAL:
        pytest.skip("real board: set DRIVER_MOTEUS_REAL=1 (and DRIVER_MOTEUS_CAN_ID, DRIVER_MOTEUS_FDCANUSB)")
    made = Backend(request.param)
    yield made
    made.servo.close()


def needs_motion(backend: Backend) -> None:
    if backend.name == "real" and not REAL_MOTION:
        pytest.skip("moves the joint: also set DRIVER_MOTEUS_REAL_MOTION=1")


# ------------------------------------------------------------------------------------------------ one API


def test_both_backends_have_the_same_constructor_head_and_coroutines():
    for name in SURFACE:
        real, twin = getattr(MoteusServo, name), getattr(MoteusServoTwin, name)
        assert inspect.iscoroutinefunction(real) and inspect.iscoroutinefunction(twin), name
        real_params = list(inspect.signature(real).parameters.values())
        twin_params = list(inspect.signature(twin).parameters.values())
        assert [(p.name, p.kind) for p in real_params] == [(p.name, p.kind) for p in twin_params], name
    head = lambda cls: [p.name for p in inspect.signature(cls.__init__).parameters.values()][:3]  # noqa: E731
    assert head(MoteusServo) == head(MoteusServoTwin) == ["self", "config", "can_id"]
    assert (MoteusServo.simulated, MoteusServoTwin.simulated) == (False, True)


def test_the_backend_word_is_required_and_checked():
    with pytest.raises(TypeError):
        Servo(MoteusConfig(), 1)  # type: ignore[call-arg]
    with pytest.raises(ValueError, match="backend"):
        Servo(MoteusConfig(), 1, backend="sim")


def test_building_the_real_driver_opens_nothing():
    servo = Servo(MoteusConfig(fdcanusb="/dev/null-not-an-adapter"), 11, backend="real")
    assert servo._lazy_transport is not None and servo._lazy_transport._transport is None
    servo.close()


# ------------------------------------------------------------------------------------------------ reads


def test_query_returns_si_feedback_with_mode_and_fault(backend):
    feedback = backend.run(backend.servo.query())
    assert isinstance(feedback, MoteusFeedback)
    assert isinstance(feedback.mode, int) and isinstance(feedback.fault, int)
    assert math.isfinite(feedback.position_rad)


def test_conf_get_reads_a_known_key_and_refuses_an_unknown_one(backend):
    assert backend.run(backend.servo.conf_get("servo.pid_position.kp")) > 0.0
    with pytest.raises(MoteusConfigError):
        backend.run(backend.servo.conf_get("servo.no_such_key"))


def test_read_helpers_agree_with_conf_get(backend):
    servo = backend.servo
    assert backend.run(servo.read_control_rate_hz()) == backend.run(servo.conf_get("servo.pwm_rate_hz"))
    assert backend.run(servo.read_rotor_to_output_ratio()) == backend.run(
        servo.conf_get("motor_position.rotor_to_output_ratio"))
    assert backend.run(servo.read_pid_config()).kp == backend.run(servo.conf_get("servo.pid_position.kp"))


# ------------------------------------------------------------------------------------------------ config writes (RAM)


def test_an_accepted_ram_change_reads_back_and_is_restored(backend):
    servo = backend.servo
    before = backend.run(servo.conf_get(SAFE_KEY))
    try:
        backend.run(servo.conf_set(SAFE_KEY, 0.0625))  # float32-exact
        assert backend.run(servo.conf_get(SAFE_KEY)) == 0.0625
    finally:
        backend.run(servo.conf_set(SAFE_KEY, before))
    assert backend.run(servo.conf_get(SAFE_KEY)) == before


def test_a_refused_key_changes_nothing(backend):
    servo = backend.servo
    before = backend.run(servo.conf_get(SAFE_KEY))
    with pytest.raises(MoteusConfigError) as error:
        backend.run(servo.conf_set("servo.no_such_key", 1.0))
    assert error.value.reply.startswith("ERR")
    assert backend.run(servo.conf_get(SAFE_KEY)) == before


# ------------------------------------------------------------------------------------------------ motion


def test_stop_reports_mode_0(backend):
    needs_motion(backend)
    feedback = backend.run(backend.servo.stop(query=True))
    assert feedback.mode == 0


def test_holding_where_it_is_enters_position_mode_and_stays_put(backend):
    needs_motion(backend)
    servo = backend.servo
    start = backend.run(servo.query()).position_rad
    hold = MoteusCommand.position(start, maximum_torque_nm=0.5, watchdog_timeout_s=0.2)
    seen = []
    for _ in range(20):
        seen.append(backend.run(servo.cycle(hold)))
        backend.wait(0.01)
    backend.run(servo.stop())
    assert seen[-1].mode == 10
    assert abs(seen[-1].position_rad - start) < math.radians(1.0)
