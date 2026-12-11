"""The moteus firmware's configuration table, as the board itself keeps it: keys, types, values, and how ``conf`` answers.

A moteus keeps its configuration as groups of C structs (``servo``, ``servopos``, ``motor``, ``motor_position``,
``drv8323_conf``, ``aux1``...). The console's ``conf`` command reads and writes single fields of them by dotted key.
This module is that table for the twin, with the board's own answers:

- ``conf get <key>`` prints the value, or ``ERR unknown group`` / ``ERR error reading``;
- ``conf set <key> <value>`` answers ``OK``, or ``ERR unknown group`` / ``ERR error setting`` for a key the board does
  not have. **A value is never refused**: mjlib parses it with ``strtof`` / ``strtoll`` / ``strtoull`` and ignores
  the end pointer, so ``abc`` sets 0, ``12abc`` sets 12, and an integer too wide for its field wraps. The range checks
  the board does have happen afterwards, in the group's update callback (``BldcServo::UpdateConfig``: ``pwm_rate_hz``
  is clamped to an even 15-60 kHz, ``max_current_A`` to what the current sense can measure) or when the value is used
  (a position bound beyond +-32768 faults ``kInvalidLimits`` when position mode starts). The twin does exactly that.
- ``conf enumerate`` prints every ``key value`` line; ``conf write`` saves RAM to flash.

WHY this behaviour and not a stricter one (Zach, 2026-12-10: "we need to be able to set config, and have it reject it,
update it internally etc"): the twin is useful only if it refuses what the board refuses and accepts what the board
accepts. A twin that rejected ``servo.pid_position.kp abc`` would pass a caller the real board would silently zero.
Source: mjlib 0dacef30 (the commit moteus e158ce7 pins), ``micro/persistent_config.cc`` and
``micro/serializable_handler_detail.h`` (``SetArchive`` / ``ParseValue``); docs/provenance.md.

The table's keys and values come from a real board's dump (``moteus_tool --dump-config``, which is ``conf enumerate``),
shipped as ``data/r4_11_can11_2026-11-15.cfg``. Field types for ``servo``, ``servopos``, ``motor`` and
``motor_position``'s top level are the firmware's C types at e158ce7 (``fw/bldc_servo_structs.h``, ``fw/pid.h``,
``fw/motor_position.h``); every other key's type is inferred from how the dump prints it (a ``.``, ``e``, ``nan`` or
``inf`` makes it a float, else an integer) and marked ``inferred``.
"""

from __future__ import annotations

import math
import re
import struct
from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from importlib import resources
from pathlib import Path

DEFAULT_IMAGE = "r4_11_can11_2026-11-15.cfg"
# A board image by board type: the twin impersonates THAT board's config table (its motor, gate drive and current-sense shunt).
# WHY (2026-12-10, five-bar Milestone 1 + io-diagnostics lane moteus-parts): a moteus c1 is not an r4.11 with another name. Same
# firmware schema (the two dumps have the same 2116 keys), different board: current_sense_ohm 0.002 vs 0.0005, so the firmware's
# sensable-current clamp (moteus e158ce7 fw/bldc_servo.cc UpdateConfig) keeps 33.25 A where the r4.11 keeps 133 A; max_voltage 44
# vs 46; and the five-bar's c1s drive a 28-pole GIM4305-10SHS (Kv 157.5), not a 10-pole JMC. A c1 twin seeded from the r4.11 dump
# answers conf get with another board's numbers. The c1 image is the five-bar's W1 (CAN 14, c1, firmware 6f063a9) as
# `moteus_tool --dump-config` saved it before a write on 2026-11-22 (/archive/datasets/bam_rig/rack_2026-11-22/config_backups/
# can14-20261122T162830Z-before.cfg), its uuid.uuid.N zeroed as the r4.11's are (docs/provenance.md).
C1_IMAGE = "c1_can14_2026-11-22.cfg"
BOARD_IMAGES = {"r4.11": DEFAULT_IMAGE, "c1": C1_IMAGE}  # read_image("c1") / FirmwareTwin(image="c1")
# robotparts id (what diagnostics.board_model_id reads off the board's own family / hwrev) -> the shipped dump of that board type
IMAGE_OF_MODEL = {"mjbots-moteus-r4-11": DEFAULT_IMAGE, "mjbots-moteus-c1": C1_IMAGE}


def image_for_model(model_id: str | None) -> Path:
    """The shipped dump a twin of this board type starts from: ``IMAGE_OF_MODEL[model_id]``, else the r4.11 default (a board
    whose type is unknown gets the image the twin always had)."""

    name = IMAGE_OF_MODEL.get(model_id or "", DEFAULT_IMAGE)
    return Path(str(resources.files("driver_moteus.data").joinpath(name)))

# C types the console can set. ``bool`` parses like an unsigned integer (mjlib has no bool branch) and keeps "!= 0".
FLOAT, BOOL, U8, U16, U32, I8, I16, I32, I64 = "float", "bool", "u8", "u16", "u32", "i8", "i16", "i32", "i64"
_INT_BITS = {U8: (8, False), U16: (16, False), U32: (32, False), I8: (8, True), I16: (16, True), I32: (32, True),
             I64: (64, True)}

# fw/bldc_servo_structs.h BldcServoConfig / BldcServoPositionConfig / FieldWeakeningConfig, fw/pid.h PID::Config,
# at moteus e158ce7 (field: C type, firmware default or None when the default depends on the board family).
_SERVO: dict[str, tuple[str, float | None]] = {
    "pwm_rate_hz": (U16, 30000), "current_sense_ohm": (FLOAT, None), "max_voltage": (FLOAT, None),
    "max_power_W": (FLOAT, math.nan), "override_board_max_power": (BOOL, 0), "temperature_margin": (FLOAT, None),
    "fault_temperature": (FLOAT, None), "enable_motor_temperature": (BOOL, 0), "motor_thermistor_ohm": (FLOAT, 10000.0),
    "motor_temperature_margin": (FLOAT, 20.0), "motor_fault_temperature": (FLOAT, math.nan),
    "fault_position_error": (FLOAT, math.nan), "fault_velocity_error": (FLOAT, math.nan),
    "velocity_threshold": (FLOAT, 0.0), "position_derate": (FLOAT, 0.02), "adc_cur_cycles": (U16, 2),
    "adc_aux_cycles": (U16, 47), "pid_dq_hz": (FLOAT, 100.0), "max_current_desired_rate": (FLOAT, 10000.0),
    "pid_position.kp": (FLOAT, 4.0), "pid_position.ki": (FLOAT, 1.0), "pid_position.kd": (FLOAT, 0.05),
    "pid_position.iratelimit": (FLOAT, -1.0), "pid_position.ilimit": (FLOAT, 0.0),
    "pid_position.max_desired_rate": (FLOAT, 0.0), "pid_position.sign": (I8, -1),
    "current_feedforward": (FLOAT, 1.0), "bemf_feedforward": (FLOAT, 0.0), "bemf_feedforward_override": (BOOL, 0),
    "cross_coupling_feedforward": (FLOAT, 1.0), "inertia_feedforward": (FLOAT, 0.0),
    "default_velocity_limit": (FLOAT, math.nan), "default_accel_limit": (FLOAT, 50.0),
    "voltage_mode_control": (BOOL, 0), "fixed_voltage_mode": (BOOL, 0), "fixed_voltage_control_V": (FLOAT, 0.0),
    "max_position_slip": (FLOAT, math.nan), "max_velocity_slip": (FLOAT, math.nan), "default_timeout_s": (FLOAT, 0.1),
    "timeout_max_torque_Nm": (FLOAT, 5.0), "timeout_mode": (U8, 12), "flux_brake_margin_voltage": (FLOAT, 3.0),
    "flux_brake_resistance_ohm": (FLOAT, 0.025), "max_regen_power_W": (FLOAT, math.nan), "fw.enable": (BOOL, 0),
    "fw.modulation_margin": (FLOAT, 0.15), "fw.bandwidth_hz": (FLOAT, 100.0), "fw.max_current_ratio": (FLOAT, 0.5),
    "max_current_A": (FLOAT, None), "derate_current_A": (FLOAT, None), "max_velocity": (FLOAT, 500.0),
    "max_velocity_derate": (FLOAT, 2.0), "cooldown_cycles": (U16, 256), "cooldown_brake": (U16, 64),
    "velocity_zero_capture_threshold": (FLOAT, 0.05), "timing_fault": (BOOL, 0), "emit_debug": (U32, 0),
}
_SERVOPOS = {"position_min": (FLOAT, -0.01), "position_max": (FLOAT, 0.01)}
_MOTOR = {"poles": (U8, 0), "phase_invert": (U8, 0), "resistance_ohm": (FLOAT, 0.0), "inductance_d_H": (FLOAT, 0.0),
          "inductance_q_H": (FLOAT, 0.0), "inductance_d_scale": (FLOAT, 0.0), "Kv": (FLOAT, 0.0),
          "rotation_current_cutoff_A": (FLOAT, 10000.0), "rotation_current_scale": (FLOAT, 0.05),
          "rotation_torque_scale": (FLOAT, 14.7), "cogging_dq_scale": (FLOAT, 0.0)}
_MOTOR_POSITION = {"commutation_source": (I8, 0), "output.source": (I8, 0), "output.offset": (FLOAT, 0.0),
                   "output.sign": (I8, 1), "output.reference_source": (I8, -1), "rotor_to_output_ratio": (FLOAT, 1.0),
                   "rotor_to_output_override": (BOOL, 0)}

SOURCE_TYPES: dict[str, tuple[str, float | None]] = {
    **{f"servo.{k}": v for k, v in _SERVO.items()},
    **{f"servopos.{k}": v for k, v in _SERVOPOS.items()},
    **{f"motor.{k}": v for k, v in _MOTOR.items()},
    **{f"motor_position.{k}": v for k, v in _MOTOR_POSITION.items()},
}
_SOURCE_ARRAYS = {"motor.offset": FLOAT, "motor.cogging_dq_comp": I8}

# Ranges the board enforces after a set (BldcServo::UpdateConfig) or at use; documented so a caller can see them.
RANGES: dict[str, str] = {
    "servo.pwm_rate_hz": "clamped to an even value in [15000, 60000] Hz by UpdateConfig (u16: 70000 wraps first)",
    "servo.max_current_A": "clamped to 0.95 x max_sense_V / current_sense_ohm by UpdateConfig "
                           "(max_sense_V = 0.5 x 2.8 V / drv8323_conf.csa_gain)",
    "servopos.position_min": "|value| > 32768 faults kInvalidLimits (48) when position mode starts with bounds on",
    "servopos.position_max": "|value| > 32768 faults kInvalidLimits (48) when position mode starts with bounds on",
    "servo.timeout_mode": "0 stopped, 10 decelerate and hold, 12 zero velocity, 15 brake; anything else stops",
}


class ConfError(ValueError):
    """The board answered ``ERR ...`` (the message is the board's own line)."""


@dataclass(frozen=True)
class ConfKey:
    """One key of the table: its C type, the firmware's default (None: board-family dependent or unknown), and
    whether the type was read from firmware source or inferred from the dump."""

    name: str
    ctype: str
    default: float | None
    inferred: bool


def _strtod_prefix(text: str) -> float:
    """``strtof`` with the end pointer ignored: the longest numeric prefix, else 0."""

    match = re.match(r"\s*([+-]?(?:inf(?:inity)?|nan(?:\([^)]*\))?|(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?|"
                     r"0[xX][0-9a-fA-F]+))", text, re.IGNORECASE)
    if not match:
        return 0.0
    token = match.group(1)
    lowered = token.lower().lstrip("+-")
    if lowered.startswith("0x"):
        return float(int(token, 16))
    if lowered.startswith("nan"):
        return math.nan
    value = float(token.split("(")[0])
    # WHY round to float32: the field is a C float; strtof rounds to it.
    return struct.unpack("<f", struct.pack("<f", value))[0] if math.isfinite(value) else value


def _strtoll_prefix(text: str) -> int:
    """``strtoll(text, nullptr, 0)``: optional sign, then hex (0x), octal (leading 0) or decimal; else 0."""

    match = re.match(r"\s*([+-]?)(0[xX][0-9a-fA-F]+|0[0-7]*|[1-9]\d*)", text)
    if not match:
        return 0
    sign, digits = match.groups()
    if digits.lower().startswith("0x"):
        value = int(digits, 16)
    elif digits.startswith("0") and len(digits) > 1:
        value = int(digits, 8)
    else:
        value = int(digits)
    return -value if sign == "-" else value


def _wrap(value: int, bits: int, signed: bool) -> int:
    value &= (1 << bits) - 1
    if signed and value >= 1 << (bits - 1):
        value -= 1 << bits
    return value


def parse_like_mjlib(ctype: str, text: str) -> float | int:
    """What the board stores for ``conf set <key> <text>`` into a field of ``ctype``: never an error."""

    if ctype == FLOAT:
        return _strtod_prefix(text)
    parsed = _strtoll_prefix(text)
    if ctype == BOOL:
        return int(_wrap(parsed, 64, False) != 0)
    bits, signed = _INT_BITS[ctype]
    # WHY via 64 bits first: strtoull / strtoll return 64-bit values, then the C assignment narrows.
    return _wrap(_wrap(parsed, 64, signed), bits, signed)


def render(ctype: str, value: float | int) -> str:
    """How the board prints a value (``%g``-style floats, as the dump shows them)."""

    if ctype == FLOAT:
        value = float(value)
        if math.isnan(value):
            return "nan"
        if math.isinf(value):
            return "inf" if value > 0 else "-inf"
        return format(value, "g")
    return str(int(value))


def _infer(literal: str) -> str:
    return FLOAT if re.search(r"[.eE]|nan|inf", literal) else I64


def _source_type(key: str) -> tuple[str, float | None] | None:
    if key in SOURCE_TYPES:
        return SOURCE_TYPES[key]
    head, _, index = key.rpartition(".")
    if head in _SOURCE_ARRAYS and index.isdigit():
        return _SOURCE_ARRAYS[head], 0.0
    return None


def read_image(source: str | Path | None = None) -> list[tuple[str, str]]:
    """``key value`` lines of a dump (``moteus_tool --dump-config`` / ``conf enumerate``), in order. ``source`` is a dump's
    path, a board type in ``BOARD_IMAGES`` (``"r4.11"``, ``"c1"``) or None (the r4.11)."""

    if source is None or (isinstance(source, str) and source in BOARD_IMAGES):
        name = DEFAULT_IMAGE if source is None else BOARD_IMAGES[source]
        text = resources.files("driver_moteus.data").joinpath(name).read_text(encoding="utf-8")
    else:
        text = Path(source).read_text(encoding="utf-8")
    rows = []
    for line in text.splitlines():
        line = line.strip()
        if not line:
            continue
        key, _, value = line.partition(" ")
        rows.append((key, value.strip()))
    return rows


class ConfTable:
    """A board's RAM configuration: every key the board has, its type and its value; ``conf`` answered as it does.

    ``flash`` is what a power cycle restores (the image it was built from, plus any ``write``).
    """

    def __init__(self, rows: Iterable[tuple[str, str]]):
        self._keys: dict[str, ConfKey] = {}
        self._ram: dict[str, float | int] = {}
        for key, literal in rows:
            known = _source_type(key)
            ctype, default = known if known else (_infer(literal), None)
            self._keys[key] = ConfKey(key, ctype, default, inferred=known is None)
            self._ram[key] = parse_like_mjlib(ctype, literal)
        self._groups = {key.split(".", 1)[0] for key in self._keys}
        self.flash: dict[str, float | int] = dict(self._ram)

    @classmethod
    def from_image(cls, source: str | Path | None = None) -> ConfTable:
        return cls(read_image(source))

    # ---- the table
    def keys(self) -> tuple[str, ...]:
        return tuple(self._keys)

    def key(self, name: str) -> ConfKey:
        return self._keys[name]

    def __contains__(self, name: object) -> bool:
        return name in self._keys

    def __getitem__(self, name: str) -> float | int:
        return self._ram[name]

    def values(self) -> Mapping[str, float | int]:
        return dict(self._ram)

    def _check(self, name: str, *, reading: bool) -> None:
        group = name.split(".", 1)[0]
        if group not in self._groups:
            raise ConfError("ERR unknown group")
        if name not in self._keys:
            raise ConfError("ERR error reading" if reading else "ERR error setting")

    # ---- the console, line for line
    def get(self, name: str) -> float | int:
        """``conf get``: the value, or ConfError with the board's ERR line."""

        self._check(name, reading=True)
        return self._ram[name]

    def get_text(self, name: str) -> str:
        return render(self._keys[name].ctype, self.get(name))

    def set(self, name: str, text: str) -> float | int:
        """``conf set``: stores what the board would store (never refuses a value) and returns it; ConfError for a
        key the board does not have, with nothing changed."""

        self._check(name, reading=False)
        value = parse_like_mjlib(self._keys[name].ctype, str(text))
        self._ram[name] = value
        return value

    def store(self, name: str, value: float | int) -> None:
        """An update callback's own correction (UpdateConfig writes the clamped value back into the config)."""

        self._ram[name] = value

    def enumerate(self) -> list[str]:
        return [f"{name} {render(key.ctype, self._ram[name])}" for name, key in self._keys.items()]

    def write_flash(self) -> None:
        self.flash = dict(self._ram)

    def restore_flash(self) -> None:
        self._ram = dict(self.flash)
