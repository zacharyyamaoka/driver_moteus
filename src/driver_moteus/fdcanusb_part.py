"""``FdcanusbPart``: robot_models' ``can_bus`` outside over an mjbots fdcanusb, the adapter every moteus board hangs off.

    from driver_moteus.fdcanusb_part import FdcanusbPart
    bus = FdcanusbPart.twin("fdcanusb", serial="272813EF")   # the adapter's text line, simulated
    bus.read()            # robot_msgs CanBusStatus: state from `can status`, bitrates, the adapter's Usb address
    bus.settings()        # robot_msgs CanBusSettings, from `conf get can.*`
    bus.run("identify")   # which adapter: serial, by-id port, address key; nothing goes on the bus

    real = FdcanusbPart("fdcanusb", serial="272813EF")         # opens its by-id port only when asked something

Built over this driver's own adapter code, nothing new about the hardware:

- the port is ``fdcanusb_path.by_id_path(serial)`` (whichever ``-ifNN`` the tty got), never moteus's autodetect;
- the adapter's address is what ``discovery.discover()`` reads from sysfs (``Usb(0x0483, 0x5740 | 0x1209, 0x2323, ...)``);
- the status is ``diagnostics.read_can_status`` on a raw line (moteus's Fdcanusb transport stops on a line that is not
  rcv / OK / ERR) parsed by ``diagnostics.parse_can_status``; the serial line is ``diagnostics._open_pyserial``
  (exclusive) unless an ``open_serial`` seam is given.

The mapping (pure functions, below): ``can status`` prints protocol-status FLAGS (``err`` error-passive, ``warn``
error-warning, ``busoff``) and last-error codes, not counters, so the state comes from the flags and the four counts read
None (unreported, never a made-up 0); ``lec dlec pexc tdc`` ride in ``header.meta``. Settings are the adapter's persistent
config, one ``conf get`` per field; a key this adapter's firmware does not know (``ERR``) reads None, so the part says
"unsupported" instead of guessing.

WHY one exchange per open (moteus-fdcanusb skill): a second opener of an fdcanusb silently steals the owner's bytes, so
the part holds the port only for its own question and the exclusive open refuses a port another exclusive holder has.
Do not read it while a servo process drives the same adapter without RobotDx's bus gate (diagnostics.bus_gate).
"""

from __future__ import annotations

import time
from collections import deque
from collections.abc import Callable, Mapping
from typing import Any

from robot_models.interfaces import can_bus as _can_bus
from robot_models.interfaces.base import PartBase
from robot_msgs.control import CanBusSettings, CanBusStatus, DeviceAddress, Usb, address_key
from robot_msgs.std import Header

from .diagnostics import _open_pyserial, parse_can_status, read_can_status
from .discovery import discover
from .fdcanusb_path import by_id_path

# WHY a table: the fdcanusb's persistent-config keys (mjbots fdcanusb reference, `conf enumerate`), each mapped to one
# CanBusSettings field. A key the firmware lacks answers ERR and reads as None, so a wrong guess here shows up as
# "unsupported", never as a wrong value.
# WHY can.fd_bitrate (2026-12-10): the real fdcanusb 272813EF's `conf enumerate` lists can.fd_bitrate (5000000) and answers
# ERR to can.data_bitrate, the name first guessed here; the other three keys were confirmed on the same read.
CONF_KEYS: Mapping[str, str] = {
    "nominal_bitrate": "can.bitrate",
    "data_bitrate": "can.fd_bitrate",
    "fd": "can.fdcan_frame",
    "termination": "can.termination",
}
SWITCHES = ("fd", "termination")
STATUS_FLAGS = ("err", "warn", "busoff")
CONF_DEADLINE_S = 1.0
# WHY 1 Mbit/s: ISO 11898-1's ceiling for the arbitration phase. The adapter stores any number it is given (as a moteus
# board does, conf_table.py), so this outside refuses what the bus could never run instead.
MAX_NOMINAL_BITRATE = 1e6


# ---------------------------------------------------------------------------------------------------- pure mapping


def bus_state_from_flags(flags: Mapping[str, int]) -> str:
    """``can status`` flags -> CanBusStatus.state: busoff wins, then error-passive (``err``), then warning."""
    if flags.get("busoff"):
        return "bus_off"
    if flags.get("err"):
        return "passive"
    if flags.get("warn"):
        return "warning"
    return "active"


def status_from_flags(flags: Mapping[str, int], settings: CanBusSettings, *, adapter: DeviceAddress | None,
                      name: str, stamp: float) -> CanBusStatus:
    """One ``can status`` reading as a CanBusStatus; bitrates from `settings` (None data bitrate on a classic bus)."""
    extra = {key: str(value) for key, value in sorted(flags.items()) if key not in STATUS_FLAGS}
    return CanBusStatus(state=bus_state_from_flags(flags), nominal_bitrate=settings.nominal_bitrate,
                        data_bitrate=settings.data_bitrate if settings.fd is not False else None, adapter=adapter,
                        header=Header(stamp=stamp, frame_id=name, meta=extra))


def settings_from_conf(values: Mapping[str, str | None]) -> CanBusSettings:
    """``conf get`` answers by field (None = the key is unknown to this firmware) -> CanBusSettings."""
    out: dict[str, Any] = {}
    for field, text in values.items():
        if text is None:
            out[field] = None
        elif field in SWITCHES:
            out[field] = int(float(text)) != 0
        else:
            out[field] = float(text)
    return CanBusSettings(**out)


def conf_text(field: str, value: Any) -> str:
    """A CanBusSettings value as the ``conf set`` argument the adapter stores."""
    return str(int(bool(value))) if field in SWITCHES else str(int(round(float(value))))


def refusal(current: CanBusSettings, changes: Mapping[str, Any]) -> str | None:
    """Why `changes` cannot run on a bus, or None."""
    nominal = changes.get("nominal_bitrate", current.nominal_bitrate)
    data = changes.get("data_bitrate", current.data_bitrate)
    if nominal is not None and nominal > MAX_NOMINAL_BITRATE:
        return f"nominal_bitrate {nominal} bit/s is above CAN's 1 Mbit/s arbitration ceiling"
    if nominal is not None and data is not None and data < nominal:
        return f"data_bitrate {data} bit/s is slower than nominal_bitrate {nominal} bit/s"
    return None


# ---------------------------------------------------------------------------------------------------- the line


class ConfRefused(ValueError):
    """The adapter answered ``ERR ...``."""


def exchange(port: str, open_serial: Callable[[str], Any], command: str, *, deadline_s: float = CONF_DEADLINE_S) -> str:
    """Send one text command on a raw line and return its answer: the value line of ``conf get``, or ``OK``. Late
    ``rcv`` frames are skipped; ``ERR ...`` raises ConfRefused; no answer within `deadline_s` raises TimeoutError."""
    link = open_serial(port)
    try:
        link.reset_input_buffer()
        link.write(f"{command}\n".encode())
        deadline = time.monotonic() + deadline_s
        while time.monotonic() < deadline:
            line = link.readline().decode("latin1", "replace").strip()
            if not line or line.startswith("rcv"):
                continue
            if line.startswith("ERR"):
                raise ConfRefused(f"{command!r}: adapter answered {line}")
            return line
        raise TimeoutError(f"{command!r}: no answer within {deadline_s} s")
    finally:
        link.close()


# ---------------------------------------------------------------------------------------------------- the part


class FdcanusbPart(PartBase):
    settings_type = CanBusSettings
    UTILITIES = _can_bus.UTILITIES

    def __init__(self, name: str = "fdcanusb", *, serial: str, port: str | None = None,
                 adapter: DeviceAddress | None = None, open_serial: Callable[[str], Any] | None = None,
                 simulated: bool = False, clock: Callable[[], float] = time.time) -> None:
        super().__init__(name)
        self.serial = serial
        self.port = port if port is not None else by_id_path(serial)
        self.adapter = adapter if adapter is not None else _discovered(serial)
        self.simulated = bool(simulated)
        self._open_serial = open_serial if open_serial is not None else _open_pyserial
        self._clock = clock
        self._cached: CanBusSettings | None = None

    @classmethod
    def twin(cls, name: str = "fdcanusb", *, serial: str = "272813EF", twin: FdcanusbTwin | None = None,
             **options: Any) -> FdcanusbPart:
        """This part over an `FdcanusbTwin`'s line: no device, simulated, the adapter a 1209:2323 unit on port 7-1."""
        twin = twin if twin is not None else FdcanusbTwin(serial)
        options.setdefault("adapter", Usb(0x1209, 0x2323, serial=serial, port_path="7-1"))
        options.setdefault("port", f"/dev/serial/by-id/usb-mjbots_fdcanusb_{serial}-if01")
        part = cls(name, serial=serial, open_serial=twin.open, simulated=True, **options)
        part.line_twin = twin
        return part

    # ---- the stream
    def _read(self) -> CanBusStatus:
        flags, note = read_can_status(self.port, self._open_serial)
        if flags is None:
            raise RuntimeError(f"{self.name!r}: can status failed: {note}")
        settings = self._cached if self._cached is not None else self._settings()
        return status_from_flags(flags, settings, adapter=self.adapter, name=self.name, stamp=self._clock())

    # ---- settings
    def _settings(self) -> CanBusSettings:
        answers: dict[str, str | None] = {}
        for field, key in CONF_KEYS.items():
            try:
                answers[field] = exchange(self.port, self._open_serial, f"conf get {key}")
            except ConfRefused:
                answers[field] = None  # WHY: this firmware has no such key -> unsupported, never a guess
        self._cached = settings_from_conf(answers)
        return self._cached

    def _apply(self, changes: dict[str, Any]) -> None:
        why = refusal(self._cached if self._cached is not None else self._settings(), changes)
        if why is not None:
            raise ValueError(f"{self.name!r}: {why}")
        for field, value in changes.items():
            exchange(self.port, self._open_serial, f"conf set {CONF_KEYS[field]} {conf_text(field, value)}")
        self._cached = None

    # ---- utilities
    def _reset(self) -> None:
        # WHY conf load: it brings the stored config back and the firmware re-applies it to the CAN controller, which
        # also clears its error counters (a bus-off controller rejoins).
        exchange(self.port, self._open_serial, "conf load")
        self._cached = None

    def _identify(self) -> dict[str, Any]:
        return {"serial": self.serial, "port": self.port,
                "adapter": address_key(self.adapter) if self.adapter is not None else ""}


def _discovered(serial: str) -> DeviceAddress | None:
    """The adapter's Usb address as sysfs shows it now (passive), or None when it is not plugged in."""
    for address in discover():
        if isinstance(address, Usb) and address.serial == serial:
            return address
    return None


# ---------------------------------------------------------------------------------------------------- the twin


class FdcanusbTwin:
    """The fdcanusb's text line, simulated: ``can status`` (from `flags`), ``conf get / set / load`` over a stored and a
    live config. `conf` defaults to moteus's bus: 1 Mbit/s arbitration, 5 Mbit/s data, FD on, terminated. A key left out
    of `conf` answers ``ERR unknown group``, as firmware without it does. ``open(port)`` returns a line object
    (reset_input_buffer / write / readline / close), the seam diagnostics.read_can_status takes."""

    def __init__(self, serial: str = "272813EF", *, conf: Mapping[str, str] | None = None) -> None:
        self.serial = serial
        self.stored = dict(conf) if conf is not None else {
            "can.bitrate": "1000000", "can.fd_bitrate": "5000000", "can.fdcan_frame": "1", "can.termination": "1"}
        self.live = dict(self.stored)
        self.flags = {"lec": 0, "dlec": 0, "err": 0, "warn": 0, "busoff": 0, "pexc": 0, "tdc": 0}
        self.written: list[str] = []
        self.opens = 0

    def answer(self, command: str) -> list[str]:
        self.written.append(command)
        words = command.split()
        if command == "can status":
            # a late frame first, as on the rig: the reader must skip it
            return ["rcv 100 2100002F01 e B F", " ".join(f"{k}={v}" for k, v in self.flags.items()), "OK"]
        if words[:2] == ["conf", "get"] and len(words) == 3:
            return [self.live[words[2]]] if words[2] in self.live else ["ERR unknown group"]
        if words[:2] == ["conf", "set"] and len(words) == 4:
            if words[2] not in self.live:
                return ["ERR unknown group"]
            self.live[words[2]] = words[3]
            return ["OK"]
        if command == "conf load":
            self.live = dict(self.stored)
            for flag in ("err", "warn", "busoff"):
                self.flags[flag] = 0
            return ["OK"]
        return ["ERR unknown command"]

    def open(self, port: str) -> _TwinLine:
        self.opens += 1
        return _TwinLine(self)


class _TwinLine:
    def __init__(self, twin: FdcanusbTwin) -> None:
        self.twin, self.lines = twin, deque()

    def reset_input_buffer(self) -> None:
        self.lines.clear()

    def write(self, data: bytes) -> None:
        self.lines.extend(f"{line}\r\n".encode() for line in self.twin.answer(data.decode().strip()))

    def readline(self) -> bytes:
        return self.lines.popleft() if self.lines else b""

    def close(self) -> None:
        pass


__all__ = [
    "CONF_KEYS", "ConfRefused", "FdcanusbPart", "FdcanusbTwin", "bus_state_from_flags", "exchange", "refusal",
    "settings_from_conf", "status_from_flags",
]
