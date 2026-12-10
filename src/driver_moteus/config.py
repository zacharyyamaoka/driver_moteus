"""``MoteusConfig``: this driver's own configuration type (robotparts PEP 0008 §4).

The part's ``driver_config()`` builds one: standard terms from the model (a calibrated model flows into the driver),
maker-only terms from the part's raw specs. This package never imports robotparts; the arrow is part -> driver config,
one way.

Every field is optional (None = leave the board's own value). ``conf_items()`` is the board config it stands for, key
by key; ``extra`` carries any other moteus key verbatim (the models never capture everything a maker offers).

Applying it is explicit (``await servo.apply_config()``), never a side effect of building a driver: a driver node is
restarted at any moment (docs/drivers.md, "A restart changes nothing anyone can see"). The twin is the exception that
proves it: its board is built with this config already in its flash, the way a commissioned board is found.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Any

from .types import MoteusPidConfig

PID_KEYS = {
    "kp": "servo.pid_position.kp",
    "ki": "servo.pid_position.ki",
    "kd": "servo.pid_position.kd",
    "iratelimit": "servo.pid_position.iratelimit",
    "ilimit": "servo.pid_position.ilimit",
    "velocity_threshold_rev_s": "servo.velocity_threshold",
    "velocity_zero_capture_threshold_rev_s": "servo.velocity_zero_capture_threshold",
}


@dataclass(frozen=True)
class MoteusConfig:
    """One moteus board's settings for this driver, in the board's own units.

    - ``fdcanusb``: the adapter, as a ``/dev/serial/by-id`` path or a bare serial (``fdcanusb_path.by_id_path``);
      None = mjbots' default transport discovery (see the moteus-fdcanusb skill before relying on it).
    - ``can_fd_data_rate``: bit/s on the bus; the adapter's setting, recorded here, not written to the board.
    - ``pwm_rate_hz``, ``max_current_a``, ``max_voltage_v``, ``default_timeout_s``, ``timeout_mode``,
      ``rotor_to_output_ratio``: the ``servo.*`` / ``motor_position.*`` keys of the same names.
    - ``position_min_rev`` / ``position_max_rev``: ``servopos.*`` (output revolutions; NaN = no bound).
    - ``pid``: the position loop (``MoteusPidConfig``, native units).
    - ``extra``: any other key -> value, written as given.
    """

    fdcanusb: str | None = None
    can_fd_data_rate: int | None = None
    pwm_rate_hz: int | None = None
    max_current_a: float | None = None
    max_voltage_v: float | None = None
    default_timeout_s: float | None = None
    timeout_mode: int | None = None
    rotor_to_output_ratio: float | None = None
    position_min_rev: float | None = None
    position_max_rev: float | None = None
    pid: MoteusPidConfig | None = None
    extra: Mapping[str, float | int] = field(default_factory=dict)

    def __post_init__(self) -> None:
        for name in ("max_current_a", "max_voltage_v", "default_timeout_s", "rotor_to_output_ratio"):
            value = getattr(self, name)
            if value is not None and (not math.isfinite(float(value)) or float(value) <= 0.0):
                raise ValueError(f"{name} must be finite and > 0, got {value!r}")
        if self.pwm_rate_hz is not None and int(self.pwm_rate_hz) <= 0:
            raise ValueError(f"pwm_rate_hz must be > 0, got {self.pwm_rate_hz!r}")
        object.__setattr__(self, "extra", dict(self.extra))

    @classmethod
    def from_servo(cls, servo: Any, **board: Any) -> MoteusConfig:
        """The board's limits from a composed servo (robot_models ``compose_servo(motor, gearbox, drive)``), so they
        come from the parts' datasheets instead of being typed in. Duck-typed: robot_models is never imported.

        - ``max_current_a`` = ``servo.max_phase_current`` (already the lower of the motor's and the drive's);
        - ``max_voltage_v`` = ``servo.voltage_max`` (the lower of the motor's and the drive's);
        - ``rotor_to_output_ratio`` = ``1 / servo.gear_ratio``.

        A value the servo does not state stays None (the board keeps its own). Everything else, the adapter, the
        timeouts and ``pid``, is passed in ``board``: gains are a tuning result, never a datasheet value.

        WHY here (robotparts docs/explanation/part-to-component.md, 2026-12-10): only the driver knows its board's
        units and keys, and robot_models never imports a driver.
        """

        def stated(name: str) -> float | None:
            value = getattr(servo, name, None)
            return None if value is None else float(value)

        ratio = stated("gear_ratio")
        derived = {"max_current_a": stated("max_phase_current"), "max_voltage_v": stated("voltage_max"),
                   "rotor_to_output_ratio": None if ratio is None else 1.0 / ratio}
        clash = sorted(set(derived) & set(board))
        if clash:
            raise TypeError(f"MoteusConfig.from_servo sets {', '.join(clash)} from the servo; pass the servo you mean "
                            f"or build MoteusConfig(...) directly")
        return cls(**derived, **board)

    def conf_items(self) -> dict[str, float | int]:
        """The board keys this config sets, in a stable order (named fields first, then ``extra``)."""

        items: dict[str, float | int] = {}
        for key, value in (
            ("servo.pwm_rate_hz", self.pwm_rate_hz),
            ("servo.max_current_A", self.max_current_a),
            ("servo.max_voltage", self.max_voltage_v),
            ("servo.default_timeout_s", self.default_timeout_s),
            ("servo.timeout_mode", self.timeout_mode),
            ("motor_position.rotor_to_output_ratio", self.rotor_to_output_ratio),
            ("servopos.position_min", self.position_min_rev),
            ("servopos.position_max", self.position_max_rev),
        ):
            if value is not None:
                items[key] = value
        if self.pid is not None:
            for name, key in PID_KEYS.items():
                items[key] = getattr(self.pid, name)
        items.update(self.extra)
        return items


__all__ = ["MoteusConfig", "PID_KEYS"]
