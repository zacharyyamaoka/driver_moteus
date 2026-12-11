"""What hangs under one fdcanusb: the adapter itself, and one board per CAN id that answers a read-only scan.

    from driver_moteus.layout import layout, to_json
    layout("272813EF")              # Layout(children=(adapter, CAN 11, CAN 14, ...), note="")
    layout("272813EF", scan=False)  # the adapter alone; nothing is opened

    uv run python -m driver_moteus.layout 272813EF [--no-scan]    # one JSON line

RobotDx (io-diagnostics) draws its tree from this: the USB layer names the driver (an fdcanusb is this package's), and the
driver names the adapter's children. The tree is flat: the first child (``kind="adapter"``, ``path=""``) is the adapter
device's own row (read by FdcanusbPart, which reports the CAN-FD bus it drives), and every board hangs straight under it
(``path="can11"``, ``via=""``). WHY no bus row (Zach, 2026-12-11): "the bus doesn't really exist as a device. the only
devices are the canfd adapter and the FOC things ... just having them grouped under the canfd adapter device is
sufficient". Zach (2026-12-11): "the usb tells us the driver. and then I guess the driver can tell
us the layout for like it and any children that device may have". Each child names the robot_models part that reads it
(``part`` + ``args_list`` / ``args``, JSON-plain), so the host builds it without knowing moteus.

Nothing here is a new way to reach the bus; it is RobotDx's own diagnostics code:

- the gate is ``diagnostics.bus_gate`` (no other process holds the port AND this one holds the rack bus lock), so a held
  port is refused with its holder named, never read (a second reader of an fdcanusb silently steals the owner's bytes);
- the scan is ``diagnostics._scan`` (one plain query per id, each in its own bounded transaction) and the board's uuid
  is ``diagnostics._ask_uuid`` (one register read), over ONE guarded ``moteus.Fdcanusb`` built inside the running loop and
  closed before returning (``diagnostics._active_checks`` says why one);
- the whole scan is bounded by ``timeout_s``: a bus where nobody answers costs ids x 50 ms, never a hang.

Only query frames go on the wire: never a mode, stop or position frame.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import os
import sys
from collections.abc import Callable, Mapping
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING, Any

from .diagnostics import (
    DEFAULT_BUS_LOCK,
    QUERY_REPLY_BOUND_S,
    BusFindings,
    _ask_uuid,
    _bounded,
    _driver_tools,
    _scan,
    _uuid_query,  # noqa: F401 - the tests build the uuid read with it
    bus_gate,
)
from .fdcanusb_path import by_id_path
from .frame_budget import guard_transport

if TYPE_CHECKING:
    from .part import RealMoteusServoPart

BUS_PART = "driver_moteus.fdcanusb_part:FdcanusbPart"
BOARD_PART = "driver_moteus.layout:board_part"


@dataclass(frozen=True)
class Child:
    """One thing under the adapter. Paths are relative to the adapter device."""

    path: str  # "" (the adapter itself), "can11" (a board)
    name: str  # "fdcanusb 272813EF", "CAN 11" (also the built part's name)
    kind: str  # "adapter" | "board"
    via: str  # the parent's path: "" (every child hangs under the adapter)
    part: str  # "module:Callable" that builds the robot_models part reading it
    args_list: tuple = ()
    args: dict = field(default_factory=dict)  # JSON-plain kwargs for ``part``
    hardware_id: str = ""  # the board's uuid when the scan read it, else ""


@dataclass(frozen=True)
class Layout:
    children: tuple[Child, ...]
    note: str = ""  # why boards are missing (port held, timed out, no moteus lib, ...); "" when the scan ran


class ScanTimedOut(TimeoutError):
    """The scan ran out of time; ``found`` holds the boards that answered before it did."""

    def __init__(self, found: Mapping[int, str]) -> None:
        super().__init__("scan timed out")
        self.found = dict(found)


@dataclass
class Seams:
    """Everything that reaches outside the process, so tests run on fakes and never open a port."""

    port_holders: Callable[[str], list[str]] | None = None  # None = config_probe.find_port_holders (reads /proc)
    bus_lock: Path = DEFAULT_BUS_LOCK
    by_id_dir: Path | None = None  # None = /dev/serial/by-id
    moteus: Any = None  # the moteus module; None = import it
    # (by-id port, ids, timeout_s) -> {can_id: uuid or ""}; raises TimeoutError (ScanTimedOut for partial findings).
    # None = the real read-only scan below.
    scan: Callable[[str, range, float], Mapping[int, str]] | None = None


# ------------------------------------------------------------------------------------------------------------ the parts


def board_part(name: str, *, can_id: int, fdcanusb: str) -> RealMoteusServoPart:
    """The read-only real part of one board (it opens its adapter lazily, at the first read)."""

    from .config import MoteusConfig
    from .part import MoteusServoPart

    return MoteusServoPart(name, MoteusConfig(fdcanusb=fdcanusb), can_id=can_id, backend="real", read_only=True)


def adapter_name(serial: str) -> str:
    return f"fdcanusb {serial}"  # diagnostics.Adapter.name


def _adapter_child(serial: str) -> Child:
    return Child(path="", name=adapter_name(serial), kind="adapter", via="", part=BUS_PART,
                 args_list=(adapter_name(serial),), args={"serial": serial})


def _board_child(serial: str, can_id: int, uuid: str) -> Child:
    return Child(path=f"can{can_id}", name=f"CAN {can_id}", kind="board", via="", part=BOARD_PART,
                 args_list=(f"CAN {can_id}",), args={"can_id": can_id, "fdcanusb": serial}, hardware_id=uuid or "")


# ------------------------------------------------------------------------------------------------------------- the scan


def _found(findings: BusFindings) -> dict[int, str]:
    return {can_id: findings.board(can_id).uuid for can_id in findings.answering}


async def _scan_and_identify(findings: BusFindings, port: str, moteus: Any, ids: range) -> None:
    transport = guard_transport(moteus.Fdcanusb(path=port))
    try:
        await _scan(findings, transport, moteus, (ids.start, ids[-1]))
        for can_id in findings.answering:
            controller = moteus.Controller(id=can_id, transport=transport)
            findings.board(can_id).uuid = await _ask_uuid(transport, controller, moteus, QUERY_REPLY_BOUND_S) or ""
    finally:
        transport.close()


def read_only_scan(port: str, ids: range, timeout_s: float, *, moteus: Any = None) -> dict[int, str]:
    """``{can_id: uuid or ""}`` of every id in ``ids`` that answers a query on ``port``, within ``timeout_s``.

    Call it only behind ``bus_gate``. Raises ``ScanTimedOut`` (with what answered so far) when the time runs out."""

    if ids.step != 1 or not ids:
        raise ValueError(f"scan_range must be a non-empty step-1 range, got {ids!r}")
    if moteus is None:
        from .hardware import _load_moteus

        moteus = _load_moteus()
    findings = BusFindings(stamp=0.0)
    try:
        asyncio.run(_bounded(_scan_and_identify(findings, port, moteus, ids), timeout_s))
    except TimeoutError as error:
        raise ScanTimedOut(_found(findings)) from error
    return _found(findings)


# ----------------------------------------------------------------------------------------------------------- the layout


def layout(serial: str, *, scan: bool = True, scan_range: range = range(1, 128), timeout_s: float = 8.0,
           seams: Seams | None = None) -> Layout:
    """The adapter's children: the adapter's own row (always, passive) and, with ``scan``, one board per answering id.

    Never raises for the bus's state: a held port, a missing adapter, a timeout or a missing moteus library is the
    ``note``, with no boards (or the ones that answered before a timeout)."""

    seams = seams if seams is not None else Seams()
    adapter = _adapter_child(serial)
    if not scan:
        return Layout((adapter,), "not scanned")
    port = by_id_path(serial, seams.by_id_dir)
    if not os.path.exists(port):
        return Layout((adapter,), f"not scanned: adapter {serial} not plugged in (no {port})")
    try:
        port_holders = seams.port_holders or _driver_tools().config_probe.find_port_holders
    except ImportError as error:
        return Layout((adapter,), f"not scanned: the port-holder check is unavailable ({error})")
    found: Mapping[int, str] = {}
    note = ""
    with bus_gate(port, seams.bus_lock, port_holders) as gate:
        if not gate.free:
            return Layout((adapter,), f"not scanned: {gate.reason.removeprefix('blocked: ')}")
        try:
            if seams.scan is not None:
                found = seams.scan(port, scan_range, timeout_s)
            else:
                found = read_only_scan(port, scan_range, timeout_s, moteus=seams.moteus)
        except ImportError as error:
            note = f"not scanned: no moteus library ({error})"
        except TimeoutError as error:
            found = getattr(error, "found", {})
            note = f"scan timed out after {timeout_s:g} s" + (" (boards that answered before it are listed)" if found
                                                               else "")
        except Exception as error:  # noqa: BLE001 - a driver failure is a note, not a crash
            note = f"scan failed: {type(error).__name__}: {error}"
    boards = tuple(_board_child(serial, can_id, found[can_id]) for can_id in sorted(found))
    return Layout((adapter, *boards), note)


# ------------------------------------------------------------------------------------------------------------- the JSON


def to_json(value: Layout) -> dict:
    """JSON-plain dict: ``{"children": [{path, name, kind, via, part, args_list, args, hardware_id}, ...], "note"}``."""

    children = []
    for child in value.children:
        plain = asdict(child)
        plain["args_list"] = list(child.args_list)
        children.append(plain)
    return {"children": children, "note": value.note}


def from_json(data: Mapping[str, Any]) -> Layout:
    children = tuple(
        Child(**{**child, "args_list": tuple(child.get("args_list", ())), "args": dict(child.get("args", {}))})
        for child in data.get("children", ())
    )
    return Layout(children, data.get("note", ""))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m driver_moteus.layout", description=__doc__.splitlines()[0])
    parser.add_argument("serial", help="the fdcanusb's serial, e.g. 272813EF")
    parser.add_argument("--no-scan", action="store_true", help="the adapter alone; open nothing")
    parser.add_argument("--timeout", type=float, default=8.0, help="seconds for the whole scan (default 8)")
    options = parser.parse_args(argv)
    result = layout(options.serial, scan=not options.no_scan, timeout_s=options.timeout, seams=Seams())
    sys.stdout.write(json.dumps(to_json(result)) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
