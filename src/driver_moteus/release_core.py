"""The firmware twin's control tick on moteus 1.1.2's OWN control core, opt in per board.

``ReleaseCoreBoard`` is a ``MoteusBoard`` (same config table, console, conf write/flash, command queue, the same
``tick(position_rad, velocity_rad_s) -> BoardTick`` seam the firmware twin calls) whose command and tick run
``BldcServoControl`` from the moteus release 1.1.2 tree (git 657b5c5), compiled on the host by
``native/build_release_core.py`` behind ``native/release_core.cc``'s C ABI. Every board gets its own native instance
and its own config (``ReleaseCoreBoard.copy`` clones the instance, so the twin's value semantics hold).

What runs as release code: PrepareCommand, the mode machine (enabling / 256-sample calibration / position / timeout /
fault), the persistent fault checks, ISR_DoPositionCommon (BldcServoPosition, PID, LimitCode torque limits,
TorqueModel), ISR_DoCurrent (current, velocity, position-bound, temperature, power limits, field weakening, the dq PI).
What the shim supplies (bldc_servo.cc needs the STM32 HAL): UpdateConfig's arithmetic, the board's power curve, an
ideal ADC calibration, the encoder sample and the phase currents of an ideal current loop (see release_core.cc).

Frames still reach the board the normal way: MoteusServoPart(backend="real") -> FirmwareTwinWire / SharedTwinBus ->
FirmwareTwin -> this board. ``use_release_core(twin)`` swaps a built twin's board for one of these; nothing in
firmware_twin.py or board.py changes.

The full firmware image is NOT executed: ``MISSING_FOR_FULL_IMAGE`` names what that would take.
"""

from __future__ import annotations

import ctypes
import json
import math
from collections import deque
from dataclasses import replace
from functools import lru_cache
from pathlib import Path

from . import firmware as fw
from .board import BoardTick, MoteusBoard
from .types import TAU, MoteusCommand

CORE = "release-657b5c5"
RELEASE_COMMIT = "657b5c5d1fdca6ceddd066752c2ba26f3d0b3629"
BUILD_ROOT = Path("/archive/datasets/bam_rig/pendulum_m1_sim/release-core-657b5c5")
LIBRARY = BUILD_ROOT / "release" / "librelease_core.so"

# What running the full 1.1.2 image on this host would need, checked 2026-12-10 (docs/evidence/
# pendulum-m1-rack-release-core-2026-12-10/full-image-gap.json). The first two are free user-space downloads; the third
# does not exist off the shelf.
MISSING_FOR_FULL_IMAGE = (
    "arm-none-eabi GCC toolchain: not installed (no sudo); the ARM GNU Toolchain tarball is a free user-space download",
    "bazel + rules_mbed (moteus's firmware build): not installed; bazelisk is a free single user-space binary",
    "an STM32G474 emulator that runs the image: none exists off the shelf. Renode 1.17.1 (free, user-space) has no "
    "STM32G4 platform, only an M_CAN model (the G4 FDCAN is an M_CAN variant with its own message RAM layout), and no "
    "DRV8323 or AS5047 SPI model; upstream QEMU has no STM32G4 machine. Missing: a G474 platform description with "
    "FDCAN, TIM1 + ADC1-5 injected current/voltage sampling, the DRV8323 gate driver, the encoder, and a bridge from "
    "the PWM duty to the plant's phase currents",
)

# moteus_hw.cc by board image: the detected (family, hw rev) and the power curve (power_V_l, power_P_l_W, power_V_h,
# power_P_h_W; moteus_hw.cc 317-321 family 0, 365-371 family 2).
HW_REV = {"r4.11": (0, 8), "c1": (2, 0)}
POWER_CURVES = {"r4.11": (30.0, 900.0, 38.0, 400.0), "c1": (28.0, 250.0, 41.0, 150.0)}

_GROUPS = ("servo.", "servopos.", "motor.", "motor_position.")
_POSITION_SCALE = float(1 << 48)


class _CommandIn(ctypes.Structure):
    _fields_ = [("mode", ctypes.c_int), *[(name, ctypes.c_float) for name in (
        "position", "velocity", "max_torque_Nm", "feedforward_Nm", "kp_scale", "kd_scale", "ilimit_scale",
        "velocity_limit", "accel_limit", "timeout_s")], ("ignore_position_bounds", ctypes.c_int)]


class _TickIn(ctypes.Structure):
    _fields_ = [("position_rev", ctypes.c_double), ("velocity_rev_s", ctypes.c_double), ("bus_V", ctypes.c_float),
                ("fet_temp_C", ctypes.c_float), ("motor_temp_C", ctypes.c_float)]


class _TickOut(ctypes.Structure):
    _fields_ = [("torque_Nm", ctypes.c_float), ("control_torque_Nm", ctypes.c_float), ("i_q_A", ctypes.c_float),
                ("i_d_A", ctypes.c_float), ("mode", ctypes.c_int), ("fault", ctypes.c_int),
                ("has_control_position", ctypes.c_int), ("control_position_rev", ctypes.c_double),
                ("control_velocity_rev_s", ctypes.c_float)]


@lru_cache(maxsize=None)
def load(library: str | Path = LIBRARY) -> ctypes.CDLL:
    """The compiled core; FileNotFoundError naming the build command when it has not been built."""

    path = Path(library)
    if not path.exists():
        raise FileNotFoundError(f"{path} not built: python3 /home/bam/driver_moteus/native/build_release_core.py")
    lib = ctypes.CDLL(str(path))
    vp = ctypes.c_void_p
    for name, res, args in (
            ("rc_new", vp, [ctypes.c_int, ctypes.c_int]), ("rc_free", None, [vp]), ("rc_clone", vp, [vp]),
            ("rc_set", ctypes.c_int, [vp, ctypes.c_char_p, ctypes.c_double]),
            ("rc_get", ctypes.c_int, [vp, ctypes.c_char_p, ctypes.POINTER(ctypes.c_double)]),
            ("rc_set_power_curve", None, [vp] + [ctypes.c_float] * 4), ("rc_update_config", None, [vp]),
            ("rc_period_s", ctypes.c_float, [vp]), ("rc_command_size", ctypes.c_size_t, []),
            ("rc_command", ctypes.c_int, [vp, ctypes.POINTER(_CommandIn), ctypes.c_char_p,
                                          ctypes.POINTER(ctypes.c_int)]),
            ("rc_bump_epoch", None, [vp]), ("rc_mode", ctypes.c_int, [vp]), ("rc_fault", ctypes.c_int, [vp]),
            ("rc_tick", None, [vp, ctypes.c_char_p, ctypes.POINTER(_TickIn), ctypes.POINTER(_TickOut)])):
        fn = getattr(lib, name)
        fn.restype, fn.argtypes = res, args
    return lib


def manifest(library: str | Path = LIBRARY) -> dict:
    """The build's manifest (sha256 of the library, the shim and every release file compiled)."""

    return json.loads((Path(library).parent / "manifest.json").read_text())


class _Native:
    """Owns one native board; freed with its owner."""

    def __init__(self, lib: ctypes.CDLL, handle: int):
        self.lib, self.handle = lib, handle

    def __del__(self):
        if self.handle:
            self.lib.rc_free(self.handle)
            self.handle = None


class ReleaseCoreBoard(MoteusBoard):
    """A ``MoteusBoard`` whose commands and control ticks run the compiled moteus 1.1.2 ``BldcServoControl``."""

    control_core = CORE

    def __init__(self, image=None, *, family: str = "r4.11", library: str | Path = LIBRARY, **kwargs):
        self._lib = load(library)
        self.library = Path(library)
        self.family = family
        self._native = _Native(self._lib, self._lib.rc_new(*HW_REV[self.family]))
        self._unknown_keys: list[str] = []
        super().__init__(image, **kwargs)
        self._pending_native: deque[bytes] = deque()
        self.last_tick: dict | None = None

    @classmethod
    def adopt(cls, board: MoteusBoard, *, family: str = "r4.11", library: str | Path = LIBRARY) -> ReleaseCoreBoard:
        """A release-core board with ``board``'s config table (RAM and flash), bus voltage and temperature, STOPPED."""

        new = cls(board.copy().conf, family=family, library=library, bus_voltage_v=board.bus_voltage_v,
                  temperature_c=board.temperature_c, csa_gain=board._csa_gain)
        return new

    # ------------------------------------------------------------------ config

    def _update_config(self) -> None:
        super()._update_config()  # clamps and writes back what UpdateConfig clamps; ``config`` feeds the twin's clock
        lib, handle = self._lib, self._native.handle
        unknown = []
        for key in self.conf.keys():
            if key.startswith(_GROUPS):
                try:
                    value = float(self.conf[key])
                except (TypeError, ValueError):
                    continue
                if not lib.rc_set(handle, key.encode(), value):
                    unknown.append(key)
        self._unknown_keys = unknown
        lib.rc_set_power_curve(handle, *POWER_CURVES[self.family])
        lib.rc_update_config(handle)
        period = lib.rc_period_s(handle)
        if not math.isclose(period, self.config.period_s, rel_tol=1e-6):
            raise RuntimeError(f"release core period {period} s != the board's {self.config.period_s} s")

    def release_conf(self, key: str) -> float:
        """A value as the release core's own struct holds it (KeyError when no release struct has the key)."""

        out = ctypes.c_double()
        if not self._lib.rc_get(self._native.handle, key.encode(), ctypes.byref(out)):
            raise KeyError(key)
        return out.value

    @property
    def keys_without_a_release_field(self) -> list[str]:
        """Image keys under servo./servopos./motor./motor_position. that no release struct field took (arrays)."""
        return list(self._unknown_keys)

    def conf_set(self, key: str, value: object) -> float | int:
        result = super().conf_set(key, value)
        if key.startswith("motor_position."):
            self._lib.rc_bump_epoch(self._native.handle)  # the release faults kConfigChanged itself, if controlling
        return result

    def power_cycle(self) -> None:
        self._native = _Native(self._lib, self._lib.rc_new(*HW_REV[self.family]))
        super().power_cycle()
        self._pending_native.clear()

    def copy(self) -> ReleaseCoreBoard:
        native, lib = self._native, self._lib
        self._native, self._lib = None, None
        try:
            new = super().copy()
        finally:
            self._native, self._lib = native, lib
        new._lib = lib
        new._native = _Native(lib, lib.rc_clone(native.handle))
        return new

    # ------------------------------------------------------------------ commands

    @property
    def mode(self) -> int:
        return self._lib.rc_mode(self._native.handle)

    @property
    def fault(self) -> int:
        return self._lib.rc_fault(self._native.handle)

    def _send(self, data: _CommandIn) -> int:
        buffer = ctypes.create_string_buffer(self._lib.rc_command_size())
        errc = ctypes.c_int()
        ignored = self._lib.rc_command(self._native.handle, ctypes.byref(data), buffer, ctypes.byref(errc))
        if not ignored:
            # WHY queued, one per frame (as MoteusBoard): frames on a virtual clock can arrive with no tick between.
            self._pending_native.append(buffer.raw)
        self.status.mode, self.status.fault = self.mode, self.fault
        return errc.value

    def stop(self) -> None:
        self._last_moteus_command = None
        nan = math.nan
        self._send(_CommandIn(mode=fw.MODE_STOPPED, position=nan, velocity=0.0, max_torque_Nm=100.0,
                              feedforward_Nm=0.0, kp_scale=1.0, kd_scale=1.0, ilimit_scale=1.0, velocity_limit=nan,
                              accel_limit=nan, timeout_s=nan, ignore_position_bounds=0))

    def command(self, command: MoteusCommand) -> None:
        """The same register mapping as ``MoteusBoard.command``; the release's PrepareCommand does the rest."""

        from .board import _limit_register

        self._last_moteus_command = command
        self._send(_CommandIn(
            mode=fw.MODE_POSITION,
            position=math.nan if command.position_rad is None else command.position_rad / TAU,
            velocity=command.velocity_rad_s / TAU, feedforward_Nm=command.feedforward_torque_nm,
            kp_scale=command.kp_scale, kd_scale=command.kd_scale, ilimit_scale=command.ilimit_scale,
            max_torque_Nm=(fw.COMMAND_DEFAULT_MAX_TORQUE_NM if command.maximum_torque_nm is None
                           else command.maximum_torque_nm),
            velocity_limit=_limit_register(command.velocity_limit_rad_s, command.firmware_limits),
            accel_limit=_limit_register(command.accel_limit_rad_s2, command.firmware_limits),
            ignore_position_bounds=int(not command.firmware_limits),
            timeout_s=0.0 if command.watchdog_timeout_s is None else command.watchdog_timeout_s))

    # ------------------------------------------------------------------ the control tick

    def tick(self, position_rad: float, velocity_rad_s: float) -> BoardTick:
        """One ISR of the release core on the measured OUTPUT state (output radians in, output N.m out)."""

        new = self._pending_native.popleft() if self._pending_native else None
        sample = _TickIn(position_rev=position_rad / TAU, velocity_rev_s=velocity_rad_s / TAU,
                         bus_V=self.bus_voltage_v, fet_temp_C=self.temperature_c, motor_temp_C=self.temperature_c)
        out = _TickOut()
        self._lib.rc_tick(self._native.handle, new, ctypes.byref(sample), ctypes.byref(out))
        self.last_tick = {name: getattr(out, name) for name, _ in _TickOut._fields_}
        self.status.mode, self.status.fault = out.mode, out.fault
        self.status.torque_nm = out.torque_Nm
        return BoardTick(
            torque_nm=float(out.torque_Nm), mode=out.mode, fault=out.fault,
            control_position_rad=out.control_position_rev * TAU if out.has_control_position else None,
            control_velocity_rad_s=(None if math.isnan(out.control_velocity_rev_s)
                                    else out.control_velocity_rev_s * TAU))


def use_release_core(twin, *, family: str, library: str | Path = LIBRARY):
    """Swap a built ``FirmwareTwin``'s board for a ``ReleaseCoreBoard`` with the same flashed config (the board starts
    STOPPED, so call it before the first command); returns the twin."""

    twin.state = replace(twin.state, board=ReleaseCoreBoard.adopt(twin.state.board, family=family, library=library))
    return twin
