"""``MoteusConfig``: this driver's own configuration type (robotparts PEP 0008 §4).

Two ways to fill one, both kept (Zach, 2026-12-11: "the config is just data, so you can take it from a datasheet or
from a servo or basically anything"): ``MoteusConfig.from_part(*parts)`` reads the parts' datasheets through each
part's own ``parameter_mapping``, and ``MoteusConfig.from_servo(servo)`` reads a composed robot_models servo. The part
fills the model and the driver config independently ("The model should not fill the driver"). This package never
imports robotparts or robot_models; the arrow is part -> driver config, one way.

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

    @classmethod
    def from_part(cls, *parts: Any, mapping: Mapping[str, str] | None = None, **board: Any) -> MoteusConfig:
        """The board's limits read straight from robotparts parts' datasheets, each through the part's own
        ``parameter_mapping`` ({standard parameter: datasheet key}); ``mapping=`` lays explicit entries over it. The
        standard parameters are robot_models' canonical names, so one entry on the part serves its model and this:

        - ``max_current_a`` = the lowest ``max_phase_current`` any part states (A);
        - ``max_voltage_v`` = the lowest ``voltage_max`` any part states (V);
        - ``rotor_to_output_ratio`` = ``1 / gear_ratio``, the product of every stated ratio (a reducer chain).

        ``MoteusConfig.from_part(c1)`` is the board's own limits; ``from_part(c1, gim4305)`` is the joint's, the same
        numbers ``from_servo`` reads from ``with_drive(servo, drive)``. A unit this driver cannot read refuses, naming
        the part and the key. Everything else (adapter, timeouts, ``pid``) goes in ``board``, as for ``from_servo``.

        WHY both paths (Zach, 2026-12-11): "the config is just data, so you can take it from a datasheet or from a
        servo or basically anything", and "the part should fill both the model and the driver. The model should not
        fill the driver." Duck-typed: robotparts is never imported (a part is anything with ``datasheet`` or
        ``specs``, and ``parameter_mapping``).
        """

        currents: list[float] = []
        voltages: list[float] = []
        ratio: float | None = None
        for part in parts:
            if part.__class__.__name__ == "Datasheet":
                raise TypeError("MoteusConfig.from_part takes the part (it carries the parameter_mapping), not its "
                                "datasheet; pass mapping= to read a bare datasheet's keys under other names")
            read = {**dict(getattr(part, "parameter_mapping", None) or {}), **dict(mapping or {})}
            for name, into, unit in (("max_phase_current", currents, "A"), ("voltage_max", voltages, "V")):
                value = _stated(part, read.get(name, name), unit)
                if value is not None:
                    into.append(value)
            stated_ratio = _stated(part, read.get("gear_ratio", "gear_ratio"), "")
            if stated_ratio is not None:
                ratio = stated_ratio if ratio is None else ratio * stated_ratio
        derived = {"max_current_a": min(currents, default=None), "max_voltage_v": min(voltages, default=None),
                   "rotor_to_output_ratio": None if ratio is None else 1.0 / ratio}
        clash = sorted(set(derived) & set(board))
        if clash:
            raise TypeError(f"MoteusConfig.from_part sets {', '.join(clash)} from the parts; pass the parts you mean "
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


# The units from_part reads each standard parameter in: the board's own (A, V, a bare ratio). WHY a table and no unit
# library: this package never imports robotparts or robot_models, and these three are all a moteus limit needs.
_UNITS = {"A": {"A": 1.0, "mA": 1e-3}, "V": {"V": 1.0, "mV": 1e-3}, "": {"": 1.0, ":1": 1.0, None: 1.0}}


def _stated(part: Any, key: str, unit: str) -> float | None:
    """``key`` as ``part``'s datasheet states it, in ``unit``; None when it states nothing."""

    sheet = getattr(part, "datasheet", None)
    specs = getattr(sheet, "specs", None) if sheet is not None else getattr(part, "specs", None)
    value = (specs or {}).get(key)
    if value is None:
        return None
    number, stated_unit = getattr(value, "value", value), getattr(value, "unit", unit)
    if isinstance(number, bool) or not isinstance(number, (int, float)):
        raise TypeError(f"{getattr(part, 'id', 'part')}: {key} is {number!r}, not one number")
    factors = _UNITS[unit]
    if stated_unit not in factors:
        raise ValueError(f"{getattr(part, 'id', 'part')}: {key} is in {stated_unit!r}; MoteusConfig reads "
                         f"{', '.join(repr(u) for u in factors if u is not None)}")
    return float(number) * factors[stated_unit]


__all__ = ["MoteusConfig", "PID_KEYS"]
