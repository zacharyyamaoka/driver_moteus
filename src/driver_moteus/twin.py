"""``MoteusServoTwin``: the real driver's async API over a simulated board (``MoteusBoard``) driving a plant.

Lifted from bam_ws ``bam_sim.twin_hardware.MoteusTwinHardware`` (docs/provenance.md): the same time model and reply
semantics, with its plant/controller seam (``MjcfEngine`` + ``MoteusMjcfAdapter``, which ran the lifted PID twin) replaced
by a ``MoteusBoard`` (the firmware: config table, mode machine, limits, faults) and any plant with ``position_rad``,
``velocity_rad_s`` and ``step(torque_nm, dt_s)`` (``RigidJointPlant`` by default).

Time model (as lifted): the plant's time 0 is the clock's reading at construction. Every call first integrates the
plant, under the command latched until then, over the whole physics steps that fit before the clock's present reading,
never past it; between clock readings nothing moves. A physics step samples the plant once and runs the board's
control ticks that fit in it (``ticks_per_step`` x ``1 / control rate``) on that sample; the plant gets their mean
torque. ``cycle`` samples the feedback first (the state at receipt), then latches the command, then spends
``reply_delay_s`` on the clock and returns the sample taken earlier.

WHY the reply is the state at receipt (lifted): a moteus answers a frame's reads while processing the frame (mjlib
``multiplex/micro_server.cc``, ``ProcessSubframeRead``), and a command write only fills ``command_``, applied at a
later ``Poll()`` (moteus ``fw/moteus_controller.cc``).

Configuration is the board's: ``conf_get`` / ``conf_set`` go to the simulated board's table and answer as the board
does (an unknown key is refused with its ERR line and changes nothing; any value text is accepted the way mjlib parses
it; ``pwm_rate_hz`` and ``max_current_A`` are clamped by the board's update callback). An accepted change takes effect
on the next control tick. ``persist=True`` is refused: the twin has no flash to write (its flash is the image it was
built from, plus the ``MoteusConfig`` it was given).
"""

from __future__ import annotations

import asyncio
import math
import time
from pathlib import Path
from typing import Protocol

from .actuator_model import ActuatorModel
from .board import MoteusBoard
from .conf_table import ConfError, ConfTable
from .config import PID_KEYS, MoteusConfig
from .hardware import MoteusConfigError
from .plant import RigidJointPlant
from .types import MoteusCommand, MoteusFeedback, MoteusPidConfig

# WHY: clock readings are large floats (a monotonic clock sits at thousands of seconds), so an elapsed time that is a
# whole number of physics steps can fall a few ulps short of it (lifted).
CLOCK_TOLERANCE_S = 1e-9
DEFAULT_TICKS_PER_STEP = 5


class TwinClock(Protocol):
    def monotonic(self) -> float: ...

    async def sleep(self, seconds: float) -> None: ...


class WallClock:
    """The machine's monotonic clock: the twin then runs in real time, like the board."""

    def monotonic(self) -> float:
        return time.monotonic()

    async def sleep(self, seconds: float) -> None:
        await asyncio.sleep(seconds)


class VirtualClock:
    """A clock whose time moves only when slept on (or ``advance``d): deterministic tests and faster-than-real runs."""

    def __init__(self, start_s: float = 1000.0):
        self.now_s = float(start_s)
        self.sleeps: list[float] = []

    def monotonic(self) -> float:
        return self.now_s

    async def sleep(self, seconds: float) -> None:
        self.sleeps.append(float(seconds))
        self.advance(seconds)

    def advance(self, seconds: float) -> None:
        if seconds > 0.0:
            self.now_s += float(seconds)


class Plant(Protocol):
    position_rad: float
    velocity_rad_s: float

    def step(self, torque_nm: float, dt_s: float) -> None: ...


class MoteusServoTwin:
    """A moteus board on a simulated joint, with the real driver's constructor shape and async methods."""

    environment = "sim"
    edge = "twin"
    simulated = True

    def __init__(
        self,
        config: MoteusConfig | None = None,
        can_id: int = 1,
        *,
        clock: TwinClock | None = None,
        plant: Plant | None = None,
        image: str | Path | ConfTable | None = None,
        bus_voltage_v: float = 24.0,
        temperature_c: float = 30.0,
        reply_delay_s: float = 0.0,
        ticks_per_step: int = DEFAULT_TICKS_PER_STEP,
        actuator_model: ActuatorModel | None = None,
    ):
        if not isinstance(can_id, int) or not 1 <= can_id <= 126:
            raise ValueError("can_id must be an integer in [1, 126]")
        if not math.isfinite(reply_delay_s) or reply_delay_s < 0.0:
            raise ValueError("reply_delay_s must be finite and >= 0")
        if not isinstance(ticks_per_step, int) or ticks_per_step < 1:
            raise ValueError("ticks_per_step must be an integer >= 1")
        self.config = config or MoteusConfig()
        self.can_id = can_id
        self.board = MoteusBoard(image, bus_voltage_v=bus_voltage_v, temperature_c=temperature_c)
        # WHY applied and flashed at construction: the twin's flash IS the commissioned board this config describes.
        for key, value in self.config.conf_items().items():
            self._board_set(key, value)
        self.board.conf_write()
        self.plant = plant if plant is not None else RigidJointPlant()
        self._clock = clock if clock is not None else WallClock()
        self._reply_delay_s = float(reply_delay_s)
        self._ticks_per_step = ticks_per_step
        self._torque_model = (actuator_model or ActuatorModel()).torque_model()
        self._origin_s = self._clock.monotonic()
        self._plant_time_s = 0.0
        self._torque_nm = 0.0
        self._closed = False

    # ------------------------------------------------------------------ the plant

    @property
    def physics_dt_s(self) -> float:
        return self._ticks_per_step * self.board.config.period_s

    def _advance_to_present(self) -> None:
        elapsed_s = self._clock.monotonic() - self._origin_s
        while True:
            dt = self.physics_dt_s
            if self._plant_time_s + dt > elapsed_s + CLOCK_TOLERANCE_S:
                return
            self._physics_step(dt)
            self._plant_time_s += dt

    def _physics_step(self, dt: float) -> None:
        position, velocity = self.plant.position_rad, self.plant.velocity_rad_s
        board_sum = applied_sum = 0.0
        for _ in range(self._ticks_per_step):
            tick = self.board.tick(position, velocity)
            board_sum += tick.torque_nm
            applied_sum += self._torque_model(tick.torque_nm, self._sample(position, velocity), dt)
        self._torque_nm = board_sum / self._ticks_per_step
        self.plant.step(applied_sum / self._ticks_per_step, dt)

    @staticmethod
    def _sample(position: float, velocity: float) -> MoteusFeedback:
        return MoteusFeedback(position_rad=position, velocity_rad_s=velocity)

    def _feedback(self) -> MoteusFeedback:
        return MoteusFeedback(
            position_rad=float(self.plant.position_rad),
            velocity_rad_s=float(self.plant.velocity_rad_s),
            torque_nm=float(self._torque_nm),
            mode=self.board.mode,
            fault=self.board.fault,
            voltage_v=self.board.bus_voltage_v,
            temperature_c=self.board.temperature_c,
        )

    # ------------------------------------------------------------------ the surface the real driver has

    @property
    def clock(self) -> TwinClock:
        return self._clock

    async def cycle(self, command: MoteusCommand) -> MoteusFeedback:
        self._advance_to_present()
        feedback_at_receipt = self._feedback()
        self.board.command(command)
        if self._reply_delay_s > 0.0:
            await self._clock.sleep(self._reply_delay_s)
            self._advance_to_present()
        return feedback_at_receipt

    async def query(self) -> MoteusFeedback:
        self._advance_to_present()
        return self._feedback()

    async def stop(self, *, query: bool = False) -> MoteusFeedback | None:
        self._advance_to_present()
        self.board.stop()
        return self._feedback() if query else None

    async def read_pid_config(self) -> MoteusPidConfig:
        return MoteusPidConfig(**{name: float(self.board.conf_get(key)) for name, key in PID_KEYS.items()})

    async def read_control_rate_hz(self) -> float:
        # WHY the configured rate, as the real driver reads ``servo.pwm_rate_hz`` (the board's PWM rate).
        return float(self.board.conf_get("servo.pwm_rate_hz"))

    async def read_rotor_to_output_ratio(self) -> float:
        return float(self.board.conf_get("motor_position.rotor_to_output_ratio"))

    async def configure_rotor_to_output_ratio(self, ratio: float, *, persist: bool = False,
                                              stop_first: bool = True) -> None:
        ratio = float(ratio)
        if not math.isfinite(ratio) or ratio <= 0.0:
            raise ValueError("ratio must be finite and > 0")
        self._refuse_persist(persist)
        if stop_first:
            await self.stop()
        self._board_set("motor_position.rotor_to_output_ratio", ratio)

    async def configure_pid(self, config: MoteusPidConfig, *, persist: bool = False, stop_first: bool = True) -> None:
        """As the real driver: the modeled PID keys, then ``max_desired_rate`` 0; RAM only on the twin."""

        self._refuse_persist(persist)
        if stop_first:
            await self.stop()
        self._advance_to_present()
        for name, key in PID_KEYS.items():
            self._board_set(key, float(getattr(config, name)))
        self._board_set("servo.pid_position.max_desired_rate", 0.0)

    async def configure_external_trajectory_mode(self, *, persist: bool = False, stop_first: bool = True) -> None:
        self._refuse_persist(persist)
        if stop_first:
            await self.stop()
        for key, value in (("servo.default_velocity_limit", math.nan), ("servo.default_accel_limit", math.nan),
                           ("servo.max_position_slip", math.nan), ("servo.max_velocity_slip", math.nan),
                           ("servo.pid_position.max_desired_rate", 0.0)):
            self._board_set(key, value)

    async def conf_get(self, key: str) -> float:
        self._advance_to_present()
        try:
            return float(self.board.conf_get(key))
        except ConfError as error:
            raise MoteusConfigError(key, str(error)) from None

    async def conf_set(self, key: str, value: float | int | bool | str, *, persist: bool = False) -> None:
        self._refuse_persist(persist)
        self._advance_to_present()
        self._board_set(key, value)

    async def conf_write(self) -> None:
        self._refuse_persist(True)

    async def conf_enumerate(self) -> list[str]:
        """Every ``key value`` line, as ``conf enumerate`` (and ``moteus_tool --dump-config``) print them."""

        return self.board.conf_enumerate()

    async def apply_config(self, *, persist: bool = False) -> None:
        """Write this driver's ``MoteusConfig`` to the board (RAM)."""

        self._refuse_persist(persist)
        for key, value in self.config.conf_items().items():
            await self.conf_set(key, value)

    def set_environment(self, *, bus_voltage_v: float | None = None, temperature_c: float | None = None) -> None:
        """Change what the board measures about its surroundings (the twin's only: a real board's are physics)."""

        if bus_voltage_v is not None:
            self.board.bus_voltage_v = float(bus_voltage_v)
        if temperature_c is not None:
            self.board.temperature_c = float(temperature_c)

    def close(self) -> None:
        self._closed = True

    # ------------------------------------------------------------------ helpers

    def _board_set(self, key: str, value: float | int | bool | str) -> None:
        try:
            self.board.conf_set(key, value)
        except ConfError as error:
            raise MoteusConfigError(key, str(error)) from None

    @staticmethod
    def _refuse_persist(persist: bool) -> None:
        if persist:
            raise ValueError("the twin has no flash: configuration is RAM only (persist=False)")


__all__ = ["MoteusServoTwin", "Plant", "TwinClock", "VirtualClock", "WallClock"]
