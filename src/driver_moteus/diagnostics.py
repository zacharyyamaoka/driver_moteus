"""IO diagnostics plugin for an fdcanusb adapter and the moteus boards on its CAN bus.

Three verbs, each after the per-installation options (so a host appends the verb to one fixed
command): ``describe``; ``diagnose --device D [--passive] [--range LOW HIGH] [--queries N]``;
``act --device D --action NAME [--node ID] [--confirm TOKEN] [--dry-run] [--new-id N]
[--only-if-stopped]``. ``D`` is a serial, a ``/dev/serial/by-id`` path, a tty,
``usb:0483:5740:<serial>`` or a USB port such as ``1-3``. The options: ``--inventory DIR
--firmware-cache DIR --bus-lock FILE --expect-ids 1,14,15 --expected-period S --timeout S
--moteus-tool FILE --firmware-updater FILE --config-dir DIR --loaded-ids 1``.

    cd ~/driver_moteus
    env -u VIRTUAL_ENV uv run python -m driver_moteus.diagnostics describe

    cd ~/driver_moteus
    env -u VIRTUAL_ENV uv run python -m driver_moteus.diagnostics --inventory /archive/datasets/bam_rig/rack_inventory diagnose --device 272813EF --passive

The plugin protocol is io-diagnostics' ``docs/build-plan-v1.md`` ("Plugin boundary"): an
executable that speaks JSON lines on stdout. ``describe`` prints one object (name, version, schema,
matches, actions); ``diagnose`` and ``act`` print diagnostics-record v0 records, one per line, each
tagged by its ``record`` key (``entity`` / ``status`` / ``event``; never ``fault``, which the host
keeps). Human text goes to stderr. A blocked or failed check is a record, never a traceback.

Paths: the adapter is the host's device row. Its path is ``--path``, else the host's
``IO_DIAGNOSTICS_DEVICE_PATH``, else ``fdcanusb-<serial>`` (run by hand); the bus is ``<root>/can``
(part of the adapter) and each board ``<root>/can/<id>`` (reached via the bus).

WHY the records are built here as plain dicts: the driver must not depend on the host. The dicts
are exactly ``contract/record.py``'s ``to_dict()`` shape (``schema`` + ``record`` + every field
that differs from its default); io-diagnostics' conformance test and this package's tests parse
them back with the contract and compare.

What it reads, and the code it reuses (Zach: "for each sensor we already build drivers/SDKs ...
leverage the exact same code"):

- the adapter: ``utils/list_fdcanusb.py``'s by-id rule + sysfs descriptors, passive;
- the boards: an ADDRESSED scan as ``utils/can_bus_triage.py`` ``scan_bus`` makes it (no broadcast
  burst, which loses the high ids), one id per transaction (see ``_ask``), and can_bus_triage's
  ``NodeStats`` / ``BusStats`` for reply loss over N queries;
- config and identity: ``frame_budget.paced_stream`` on the guarded transport, ``tel stop`` +
  ``flush_read`` first, ``conf get`` with ``allow_any_response`` (moteus-live-config-access),
  bracketed by ``conf get id.id`` so a shifted answer is discarded, never shown; uuid / serial /
  firmware git the way ``moteus_tool --info`` reads them;
- ONE guarded ``moteus.Fdcanusb`` per check, built inside the check's event loop and shared by
  every stage (see ``_active_checks``);
- the adapter's own ``can status`` (``lec dlec err warn busoff pexc tdc``), on a raw serial line
  because moteus's Fdcanusb transport raises on any line that is not rcv / OK / ERR;
- last-known ids from a rack inventory directory and the latest release from the firmware cache,
  passive.

Safety: every bus check runs behind one gate: no process holds the port
(``config_probe.find_port_holders``; pyserial takes no lock, so a second reader silently steals
bytes) AND the rack bus lock is taken with LOCK_NB for the length of the check (held = a "blocked"
status: the experiment wins). Diagnose sends query frames and console reads only. ``act`` sends
nothing without a confirm token that names the action, the adapter and the board, and only through
the same gate.

Actions (io-diagnostics ``docs/actions-vocabulary-v0.1.md``, frozen 2026-10-22): the standard names
and labels, each running the rig's existing tool with the adapter's by-id path named explicitly
(never moteus's autodetect, which can grab the wrong fdcanusb). ``act ... --dry-run`` runs nothing
and prints one ``action-result`` line: ``command`` is the exact argv the button would run,
``steps`` every step in order (``runs`` = ``subprocess`` / ``in-process`` / ``detached``), and the
preconditions it would check. A subprocess runs in its own session with its output in a log under
``<bus-lock dir>/actions/``, so a host that kills this process mid-flash does not kill the flash.

Plain-words reasons: a status whose cause has a known checklist carries the value key
``what_to_check``: numbered lines ("1. ...\\n2. ...") in the order to check them. The adapter's
``: setup`` status (passive: sysfs, the udev database, file access) names what is missing on this
machine and carries ``fix_<check>`` values with the command that fixes it.
"""  # noqa: E501 - the second command is one paste-ready line

# TODO(robotdx-via-like_keras): RobotDx is to talk to the device THROUGH like_keras (Zach's daily note, 2026-12-10):
# on plug-in a registry maps the DeviceAddress (driver_moteus.discovery) to this part/driver, then either launches the
# like_keras component or attaches to the running one as a remote hardware interface; only host facts (sysfs, udev,
# permissions) stay direct. This plugin still opens the adapter itself (behind the port-free gate and the rack bus
# lock), as lifted; move its device reads onto the component when D3 (the like_keras component) exists.

from __future__ import annotations

import argparse
import asyncio
import calendar
import contextlib
import dataclasses
import fcntl
import glob
import hashlib
import importlib
import io
import json
import math
import os
import re
import shutil
import subprocess
import sys
import time
import uuid as uuid_module
from collections.abc import Callable, Iterable, Iterator, Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from . import firmware as fw
from .frame_budget import guard_transport, paced_stream
from .safety import FAULT_MODE, HARD_FAULT_CODES, LIMITER_CODES

# WHY still "moteus_servo" after the lift into driver_moteus: it is the host's plugin name
# (io-diagnostics plugins.d/moteus_servo.toml) and every record's source, so the host's history,
# inventory and faults keep one key across the move.
PLUGIN_NAME = "moteus_servo"
SOURCE = PLUGIN_NAME
# Bump only on a breaking change (contract/record.py SCHEMA, io-diagnostics c9784d0).
SCHEMA = "diagnostics-record/0"
PACKAGE_ROOT = Path(__file__).resolve().parents[2]
# WHY bam_ws's moteus_servo/utils, not a copy: those scripts (can_bus_triage, list_fdcanusb,
# config_probe, moteus_find_ids, moteus_with_targets, moteus_reassign_id) are the measuring code
# the rig trusts and were not lifted into driver_moteus (docs/provenance.md); each one puts bam_ws's
# moteus_servo/src on its own sys.path. Lift them here and this line points at the copy.
UTILS_DIR = Path.home() / "bam_ws" / "src" / "core" / "mdp" / "agent" / "actuators" / "moteus_servo" / "utils"

FDCANUSB_USB_ID = ("0483", "5740")
# WHY two ids: fdcanusb / mjcanfd-usb-1x firmware 0.1-20260108+ enumerates as 1209:2323 (gs_usb + CDC);
# older firmware as 0483:5740. Both are the same adapter. HOST_MATCHES keeps the legacy id only, because
# its by-id glob already finds both and it must match io-diagnostics plugins.d/moteus_servo.toml.
FDCANUSB_USB_IDS = (FDCANUSB_USB_ID, ("1209", "2323"))
BY_ID_GLOB = "/dev/serial/by-id/*fdcanusb*"
# What ``describe`` tells the host to match. WHY these exact strings: they are the host's match
# vocabulary (``<kind>:<glob>``, kinds usb / by-id / tty / ...; io-diagnostics plugins.d/README.md
# "Matches") and the same two lines plugins.d/moteus_servo.toml declares, so the host reads one
# spelling from either place. The host globs a by-id link's full path or its name, so the bare
# ``*fdcanusb*`` finds what BY_ID_GLOB finds.
HOST_MATCHES = (f"usb:{FDCANUSB_USB_ID[0]}:{FDCANUSB_USB_ID[1]}", "by-id:*fdcanusb*")
SYSFS_ROOT = Path("/sys")
# WHY these two defaults are per-user paths: the rack's own contract lives under the user's cache;
# the plugins.d entry passes the absolute paths, so a service running with another HOME reads the
# same files.
DEFAULT_BUS_LOCK = Path.home() / ".cache" / "rack-commissioning" / "bus.lock"
DEFAULT_FIRMWARE_CACHE = Path.home() / ".cache" / "moteus-firmware"
# update-moteus-firmware's transaction script (backup, checksum, skip-if-current, verify, restore).
DEFAULT_FIRMWARE_UPDATER = (
    Path.home()
    / "zach_brain"
    / "Settings"
    / "Skills"
    / "update-moteus-firmware"
    / "scripts"
    / "update_moteus_firmware.py"
)
# WHY a directory of can-<id>.cfg files: --restore-config takes exactly the file --dump-config
# writes, so the recorded config IS a dump (the bam_rack_twin record's config_history holds ten
# safety keys, not a restorable config). Backups of the config a board had go to <dir>/backups/.
DEFAULT_CONFIG_DIR = Path.home() / ".local" / "share" / "moteus-config"
# Seconds a step may take before it is called failed. WHY the flash gets 30 min: a flash must never
# be cut short; the updater bounds its own steps.
FIRMWARE_TIMEOUT_S = 1800.0
CALIBRATE_TIMEOUT_S = 600.0
TOOL_TIMEOUT_S = 120.0
DOWNLOAD_TIMEOUT_S = 300.0
OUTPUT_TAIL_LINES = 30

# WHY 1-32 for the periodic check (can_bus_triage's scan default): every absent id costs one
# SCAN_REPLY_BOUND_S, so 1-32 is ~1.5 s each period where 1-126 would be ~6 s. Expected boards
# outside it are asked one by one, and the check_comms button sweeps the whole id space.
SCAN_RANGE = (1, 32)
FULL_SCAN_RANGE = (1, 126)
# WHY these bounds are the plugin's own: moteus 1.0.0 puts no bound on a reply from a real fdcanusb
# (see _ask). A reply takes ~1 ms on the rack; 50 ms is moteus_find_ids' 30 ms plus host jitter, and
# a reply-loss query gets 100 ms because a slow reply there would be counted as a lost one.
SCAN_REPLY_BOUND_S = 0.05
QUERY_REPLY_BOUND_S = 0.1
DEFAULT_QUERIES = 20
SILENT_BOARD_QUERIES = 3  # re-asks of an expected board the scan did not find, one id per cycle
SILENT_CYCLES_BEFORE_GIVING_UP = 3
# UUID reads of one id in a row: two boards sharing it answer with two UUIDs, or collide on the
# wire (their replies differ, so CAN arbitration cannot settle them) and lose replies.
ID_PROBE_QUERIES = 5
CONF_GET_TIMEOUT_S = 1.5  # bam_rack_twin configcheck's
COMMAND_TIMEOUT_S = 1.5
TELEMETRY_TIMEOUT_S = 3.0
FLUSH_CEILING_S = 1.2  # flush_read waits 0.2 s by itself; this bounds its transport flush too
CAN_STATUS_DEADLINE_S = 1.0
QUERY_TIMEOUT_S = 1.0
DEFAULT_TIMEOUT_S = 25.0  # the whole bus check; partial findings are still reported
CONFIRM_WINDOW_S = 300  # a confirm token is valid in its 5-minute window and the one after

# ``fw/error.h`` (moteus v1.0.0) names for the codes the FAULT register can show; safety.py holds
# the ranges.
FAULT_NAMES = {
    32: "kCalibrationFault",
    33: "kMotorDriverFault",
    34: "kOverVoltage",
    35: "kEncoderFault",
    36: "kMotorNotConfigured",
    37: "kPwmCycleOverrun",
    38: "kOverTemperature",
    39: "kStartOutsideLimit",
    40: "kUnderVoltage",
    41: "kConfigChanged",
    42: "kThetaInvalid",
    43: "kPositionInvalid",
    44: "kDriverEnableFault",
    45: "kStopPositionDeprecated",
    46: "kTimingViolation",
    47: "kBemfFeedforwardNoAccelLimit",
    48: "kInvalidLimits",
    49: "kPositionControlError",
    50: "kVelocityControlError",
    96: "kLimitMaxVelocity",
    97: "kLimitMaxPower",
    98: "kLimitMaxVoltage",
    99: "kLimitMaxCurrent",
    100: "kLimitFetTemperature",
    101: "kLimitMotorTemperature",
    102: "kLimitMaxTorque",
    103: "kLimitPositionBounds",
    104: "kLimitFluxBraking",
    105: "kLimitFieldWeakening",
}
FAULT_MEANING = {
    33: "the motor driver reported a fault",
    34: "bus over-voltage",
    38: "over-temperature",
    40: "bus under-voltage",
    35: "encoder fault",
    32: "calibration fault",
    36: "motor not configured",
    44: "driver enable fault",
}
# STM32G4 FDCAN PSR.LEC / DLEC, what the fdcanusb prints as lec= / dlec= in `can status`.
LAST_ERROR_CODES = {
    0: "no error",
    1: "stuff error",
    2: "form error",
    3: "ACK error",
    4: "bit1 error",
    5: "bit0 error",
    6: "CRC error",
    7: "no change since the last read",
}
INITIALIZING_MODES = {2, 3, 4}  # enabling, calibrating, calibration complete


def _driver_tools() -> Any:
    """The package's own CLI tools, imported as modules (WHY: they are the measuring code the rig
    trusts; ``utils/`` is not in the wheel, so this needs the source tree, which ``uv run
    --project`` gives)."""

    if str(UTILS_DIR) not in sys.path:
        sys.path.insert(0, str(UTILS_DIR))
    return argparse.Namespace(
        triage=importlib.import_module("can_bus_triage"),
        list_fdcanusb=importlib.import_module("list_fdcanusb"),
        config_probe=importlib.import_module("config_probe"),
        find_ids=importlib.import_module("moteus_find_ids"),
    )


def _load_moteus() -> Any:
    from .hardware import _load_moteus as load

    return load()


# ================================================================= records (contract to_dict shape)


def _plain(value: Any) -> Any:
    if isinstance(value, tuple):
        return [_plain(item) for item in value]
    if isinstance(value, list):
        return [_plain(item) for item in value]
    if isinstance(value, Mapping):
        return {key: _plain(item) for key, item in value.items()}
    return value


def _record(
    kind: str, defaults: Mapping[str, Any], fields: Mapping[str, Any], always: Iterable[str] = ()
) -> dict:
    """``{"schema", "record", ...}`` with every field that differs from the contract's default (K8s
    omitempty); ``always`` fields are written even when they equal it (``level``, and an Action's
    required fields)."""

    out: dict[str, Any] = {"schema": SCHEMA, "record": kind}
    keep = set(always)
    for name, value in fields.items():
        value = _plain(value)
        if name in keep or value != _plain(defaults.get(name, dataclasses.MISSING)):
            out[name] = value
    return out


_STATUS_DEFAULTS = {
    "name": "",
    "message": "",
    "hardware_id": "",
    "values": [],
    "path": "",
    "code": "",
    "mode": None,
    "stamp": None,
    "received": None,
    "expected_period_s": None,
    "uptime_s": None,
    "source": "",
    "measurements": [],
}
_MEASUREMENT_DEFAULTS = {
    "value": None,
    "unit": "",
    "stamp": None,
    "warn_low": None,
    "warn_high": None,
    "error_low": None,
    "error_high": None,
}
_ENTITY_DEFAULTS = {
    "name": "",
    "kind": "",
    "via": None,
    "part_of": None,
    "hardware_id": "",
    "identity": {},
    "owner": "",
    "actions": [],
    "assembly": [],
    "declared_by": "",
}
_EVENT_DEFAULTS = {
    "stamp": None,
    "severity": "info",
    "message": "",
    "path": "",
    "hardware_id": "",
    "args": {},
    "seq": None,
    "source": "",
}
_ACTION_DEFAULTS = {"preconditions": [], "kind": "changes"}


def measurement(key: str, value: Any, unit: str = "", **limits: float | None) -> dict:
    """A typed value: number + UCUM unit + limits in the same unit. Non-finite numbers become None
    (unreadable now), because the contract admits only finite numbers, bools and None."""

    if isinstance(value, float) and not math.isfinite(value):
        value = None
    fields = {"key": key, "value": value, "unit": unit, **limits}
    return {
        name: _plain(item)
        for name, item in fields.items()
        if name == "key" or item != _MEASUREMENT_DEFAULTS.get(name)
    }


def status(
    *,
    level: str,
    name: str,
    path: str,
    message: str = "",
    code: str = "",
    hardware_id: str = "",
    values: Iterable[tuple[str, str]] = (),
    measurements: Iterable[dict] = (),
    mode: str | None = None,
    stamp: float | None = None,
    expected_period_s: float | None = None,
    source: str = SOURCE,
) -> dict:
    fields = {
        "level": level,
        "name": name,
        "message": message,
        "hardware_id": hardware_id,
        "values": [{"key": key, "value": str(value)} for key, value in values],
        "path": path,
        "code": code,
        "mode": mode,
        "stamp": stamp,
        "expected_period_s": expected_period_s,
        "source": source,
        "measurements": list(measurements),
    }
    return _record("status", _STATUS_DEFAULTS, fields, always=("level",))


def entity(
    *,
    path: str,
    name: str,
    kind: str,
    via: str | None = None,
    part_of: str | None = None,
    hardware_id: str = "",
    identity: Mapping[str, str] | None = None,
    actions: Iterable[dict] = (),
    icon: str | None = None,
    assembly: Iterable[dict] = (),
    declared_by: str = "",
) -> dict:
    fields = {
        "path": path,
        "name": name,
        "kind": kind,
        "via": via,
        "part_of": part_of,
        "hardware_id": hardware_id,
        "identity": dict(identity or {}),
        "owner": SOURCE,
        "actions": [_action_fields(a) for a in actions],
        # io-diagnostics record 0.2 addendum (docs/peps/0008): a joint's parts, and the file that declares an undiscovered entity
        "assembly": list(assembly),
        "declared_by": declared_by,
    }
    record = _record("entity", _ENTITY_DEFAULTS, fields, always=("path",))
    if icon:
        # WHY outside the contract: a display hint the io-diagnostics runner reads off an entity
        # line (V6's icon set); readers that do not know it ignore it (open world).
        record["icon"] = icon
    return record


def event(
    *,
    code: str,
    stamp: float,
    severity: str = "info",
    message: str = "",
    path: str = "",
    hardware_id: str = "",
    args: Mapping[str, Any] | None = None,
    seq: int | None = None,
) -> dict:
    fields = {
        "code": code,
        "stamp": stamp,
        "severity": severity,
        "message": message,
        "path": path,
        "hardware_id": hardware_id,
        "args": dict(args or {}),
        "seq": seq,
        "source": SOURCE,
    }
    return _record("event", _EVENT_DEFAULTS, fields, always=("code",))


@dataclass(frozen=True)
class ActionSpec:
    """One registered utility (contract ``Action``); the host shows it, this driver runs it."""

    name: str
    title: str
    description: str
    danger: str  # query / interrupts / changes / moves (record v0.1)
    scope: str  # device (the adapter) / node (one board)
    confirm: str
    preconditions: tuple[tuple[str, str], ...]
    kind: str  # passive / touches / changes


def _action_fields(action: ActionSpec) -> dict:
    fields = dataclasses.asdict(action)
    return {
        name: _plain(value)
        for name, value in fields.items()
        if name not in _ACTION_DEFAULTS or _plain(value) != _ACTION_DEFAULTS[name]
    }


def action_record(action: ActionSpec) -> dict:
    return {"schema": SCHEMA, "record": "action", **_action_fields(action)}


_GATED = (
    ("port_free", "No other process has the adapter open (tview, moteus_tool, a peer)"),
    ("bus_lock_free", "The rack bus lock is free (no experiment running)"),
)
_BOARD_ANSWERS = (("board_answers", "CAN {id} answers a query on this bus"),)
# WHY these are not host-evaluable: a person confirms them (the joint) or the action checks them on
# the bus right before it writes (the ids); they are listed so the confirm dialog can show them.
_JOINT_FREE = (
    (
        "joint_free",
        "CAN {id}'s joint is free to spin: no load on it and no hard stop in reach",
    ),
)
_CONFIG_RECORDED = (
    ("config_recorded", "A recorded config for CAN {id} exists (can-{id}.cfg in the config dir)"),
)
_SET_ID_CHECKS = (
    (
        "source_id_unique",
        "Exactly one board answers CAN {id} (a new board ships as CAN 1: connect it alone)",
    ),
    ("new_id_free", "No board answers the new CAN id yet"),
)

# WHY the titles are the host's labels verbatim (io-diagnostics docs/actions-vocabulary-v0.1.md,
# frozen 2026-10-22): same name, same label, on every driver; its validator checks them.
ACTIONS = {
    action.name: action
    for action in (
        ActionSpec(
            name="check_comms",
            title="Check communication",
            description=(
                "Ask every CAN id (1-126) who is there, count lost replies, and read each board's "
                "config and firmware and the bus's health. Reads only: no board changes mode."
            ),
            danger="query",
            scope="device",
            confirm="Query every id on {name} and read bus health? No board changes mode.",
            preconditions=_GATED,
            kind="touches",
        ),
        ActionSpec(
            name="check_firmware",
            title="Check firmware",
            description=(
                "Fetch the latest official moteus release and compare each board's installed "
                "firmware with it. Reads only."
            ),
            danger="query",
            scope="device",
            confirm=(
                "Fetch the latest official release and read every board's firmware on {name}? "
                "No board changes mode."
            ),
            preconditions=_GATED,
            kind="touches",
        ),
        ActionSpec(
            name="update_firmware",
            title="Update firmware…",
            description=(
                "Install the latest official firmware on one board: its config is backed up, "
                "then it is flashed, verified and its config restored."
            ),
            danger="changes",
            scope="node",
            confirm=(
                "Update CAN {id} on {name} to the latest official firmware? Every board on this "
                "bus is stopped first, so joints under gravity fall. Do not unplug power or USB "
                "while it flashes."
            ),
            preconditions=_GATED + _BOARD_ANSWERS,
            kind="changes",
        ),
        ActionSpec(
            name="calibrate",
            title="Run calibration…",
            description=(
                "Run moteus's motor and encoder calibration on one board. The rotor spins for "
                "about 30 seconds."
            ),
            danger="moves",
            scope="node",
            confirm=(
                "Calibrate CAN {id} on {name}? The rotor spins for about 30 s. Only when its "
                "joint is free to spin: no load on it and no hard stop in reach."
            ),
            preconditions=_GATED + _BOARD_ANSWERS + _JOINT_FREE,
            kind="changes",
        ),
        ActionSpec(
            name="update_config",
            title="Update configuration…",
            description=(
                "Write this board's recorded configuration to it, after saving a backup of the "
                "one it has now."
            ),
            danger="changes",
            scope="node",
            confirm=(
                "Write the recorded config to CAN {id} on {name}? Its current config is saved "
                "first, then the recorded file replaces it."
            ),
            preconditions=_GATED + _BOARD_ANSWERS + _CONFIG_RECORDED,
            kind="changes",
        ),
        # WHY stop clears a fault: moteus latches a fault until it is commanded to stop (mode 0);
        # the motor stays unpowered afterwards.
        ActionSpec(
            name="clear_faults",
            title="Clear faults",
            description=(
                "Send stop (mode 0) to one board; moteus clears a latched fault on stop. The "
                "motor stays unpowered."
            ),
            danger="changes",
            scope="node",
            confirm=(
                "Send stop to CAN {id} on {name}? A latched fault clears; the motor stays "
                "unpowered."
            ),
            preconditions=_GATED + _BOARD_ANSWERS,
            kind="changes",
        ),
        # WHY "d reset": the command moteus_tool sends after a config restore; the board restarts
        # and gives no answer.
        ActionSpec(
            name="reboot",
            title="Reboot…",
            description=(
                "Restart one board: it is back on the bus in about a second. Any session using "
                "it fails."
            ),
            danger="interrupts",
            scope="node",
            confirm=(
                "Reboot CAN {id} on {name}? It drops off the bus for about a second; any session "
                "using it fails."
            ),
            preconditions=_GATED + _BOARD_ANSWERS,
            kind="changes",
        ),
        ActionSpec(
            name="stop_all",
            title="Stop all",
            description=(
                "Send stop to every board that answers on this bus. Every motor goes limp at once."
            ),
            danger="interrupts",
            scope="device",
            confirm="Stop every board on {name}? Joints under gravity fall when their servo stops.",
            preconditions=_GATED,
            kind="changes",
        ),
        ActionSpec(
            name="set_id",
            title="Change CAN id…",
            description=(
                "Give one board a new CAN id and save it on the board. A new board ships as CAN "
                "1, like a board already here: connect it alone (or on another adapter), change "
                "its id, then join it to the bus."
            ),
            danger="changes",
            scope="node",
            confirm=(
                "Change the CAN id of CAN {id} on {name}? It is stopped, and afterwards answers "
                "only on its new id."
            ),
            preconditions=_GATED + _SET_ID_CHECKS,
            kind="changes",
        ),
        ActionSpec(
            name="open_console",
            title="Open console",
            description=(
                "Open tview, moteus's own console, on this adapter. It holds the port until you "
                "close it: checks and buttons wait until then."
            ),
            danger="interrupts",
            scope="device",
            confirm=(
                "Open tview on {name}? It holds the port until you close it; diagnostics and "
                "every button wait until then."
            ),
            preconditions=_GATED,
            kind="changes",
        ),
    )
}
DEVICE_ACTIONS = tuple(name for name, action in ACTIONS.items() if action.scope == "device")
NODE_ACTIONS = tuple(name for name, action in ACTIONS.items() if action.scope == "node")


# =========================================================================== the adapter (passive)


@dataclass(frozen=True)
class Adapter:
    """One fdcanusb, as the kernel shows it. Nothing here opens the port."""

    serial: str
    by_id: str | None = None  # /dev/serial/by-id/usb-mjbots_fdcanusb_<SERIAL>-if0N (N=0 legacy, 1 firmware 0.1-20260108+); None = absent
    tty: str | None = None
    usb_port: str | None = None  # sysfs device name, e.g. "1-3"
    usb: Mapping[str, str] = field(default_factory=dict)  # sysfs descriptor attributes

    @property
    def hardware_id(self) -> str:
        # WHY the USB descriptor triple: every observer (the OS skeleton included) reads it
        # identically.
        vid = self.usb.get("idVendor") or FDCANUSB_USB_ID[0]
        pid = self.usb.get("idProduct") or FDCANUSB_USB_ID[1]
        return f"usb:{vid}:{pid}:{self.serial}"

    @property
    def name(self) -> str:
        return f"fdcanusb {self.serial}"


# list_fdcanusb.SERIAL_RE (WHY a copy: resolving a device must work without importing utils/)
_SERIAL_IN_BY_ID = re.compile(r"usb-mjbots_fdcanusb_([0-9A-Fa-f]+)-if\d+$")


def _serial_of(path: str) -> str | None:
    match = _SERIAL_IN_BY_ID.search(path)
    return match.group(1) if match else None


def _read_text(path: Path) -> str:
    try:
        return path.read_text(errors="replace").strip()
    except OSError:
        return ""


def _usb_attributes(tty: str, sysfs_root: Path) -> tuple[str | None, dict[str, str]]:
    """The USB device a tty belongs to: ``/sys/class/tty/<tty>/device`` is the interface (1-3:1.0);
    its parent directory is the device (1-3), which carries the descriptors."""

    interface = sysfs_root / "class" / "tty" / tty / "device"
    try:
        device_dir = interface.resolve(strict=True).parent
    except OSError:
        return None, {}
    if not (device_dir / "idVendor").is_file():
        return None, {}
    names = (
        "idVendor",
        "idProduct",
        "manufacturer",
        "product",
        "serial",
        "bcdDevice",
        "speed",
        "version",
    )
    return device_dir.name, {
        name: _read_text(device_dir / name) for name in names if (device_dir / name).exists()
    }


_USB_PORT = re.compile(r"(?:usb[-:])?(\d+-[\d.]+)")  # a sysfs USB device name such as 1-3 or 7-1.3


def resolve_adapter(
    device: str, *, by_id_glob: str = BY_ID_GLOB, sysfs_root: Path = SYSFS_ROOT
) -> Adapter:
    """``device`` = a by-id path, a /dev/tty path, ``usb:VID:PID:SERIAL``, a USB port (``1-3``) or a
    bare serial."""

    candidates = sorted(glob.glob(by_id_glob))
    wanted_serial = None
    if port := _USB_PORT.fullmatch(device):
        wanted_serial = (
            _read_text(sysfs_root / "bus" / "usb" / "devices" / port[1] / "serial") or device
        )
    elif device.startswith("usb:"):
        wanted_serial = device.rsplit(":", 1)[-1]
    elif not device.startswith("/"):
        wanted_serial = device
    chosen = None
    for candidate in candidates:
        if candidate == device or (
            device.startswith("/dev/") and os.path.realpath(candidate) == os.path.realpath(device)
        ):
            chosen = candidate
            break
        serial = _serial_of(candidate)
        if wanted_serial and serial and serial.lower() == wanted_serial.lower():
            chosen = candidate
            break
    if chosen is None:
        return Adapter(serial=wanted_serial or _serial_of(device) or Path(device).name)
    tty = os.path.basename(os.path.realpath(chosen))
    usb_port, attributes = _usb_attributes(tty, sysfs_root)
    serial = _serial_of(chosen) or attributes.get("serial") or "?"
    return Adapter(
        serial=serial, by_id=chosen, tty=f"/dev/{tty}", usb_port=usb_port, usb=attributes
    )


def usb_adapter_without_tty(serial: str, sysfs_root: Path = SYSFS_ROOT) -> str | None:
    """The sysfs USB device name (``1-3``) of an fdcanusb with this serial that the kernel lists
    but gave no tty (cdc_acm did not bind it), else None. Passive: sysfs only."""

    for device in sorted((sysfs_root / "bus" / "usb" / "devices").glob("*")):
        if ":" in device.name:  # an interface (1-3:1.0), not a device
            continue
        ids = (_read_text(device / "idVendor"), _read_text(device / "idProduct"))
        if ids not in FDCANUSB_USB_IDS or _read_text(device / "serial").lower() != serial.lower():
            continue
        if any(device.glob("*:*/tty/*")) or any(device.glob("*:*/tty*")):
            return None
        return device.name
    return None


# ============================================================================= machine setup

UDEV_RULES_DIRS = (
    Path("/etc/udev/rules.d"),
    Path("/run/udev/rules.d"),
    Path("/usr/lib/udev/rules.d"),
    Path("/lib/udev/rules.d"),
)
UDEV_DATA_DIR = Path("/run/udev/data")
# The rule installed on the rack PC (/etc/udev/rules.d/70-fdcanusb.rules, mjbots' own rule).
UDEV_RULE = (
    'SUBSYSTEM=="tty", ATTRS{manufacturer}=="mjbots", ATTRS{product}=="fdcanusb", MODE="0666", '
    'SYMLINK+="fdcanusb", ENV{ID_MM_DEVICE_IGNORE}="1"'
)
UDEV_RELOAD = "sudo udevadm control --reload-rules && sudo udevadm trigger --subsystem-match=tty"
UDEV_RULE_FIX = (
    f"echo '{UDEV_RULE}' | sudo tee /etc/udev/rules.d/70-fdcanusb.rules && {UDEV_RELOAD}"
)


@dataclass(frozen=True)
class SetupCheck:
    key: str
    ok: bool | None  # None = could not be read (no tty, udev database unreadable)
    shown: str
    fix: str = ""  # the command that fixes it, when it is not ok
    why: str = ""  # what goes wrong without it, in plain words


def find_udev_rule(rules_dirs: Iterable[Path] = UDEV_RULES_DIRS) -> Path | None:
    """The first udev rules file with a rule naming the fdcanusb (a non-comment line)."""

    for directory in rules_dirs:
        for rules in sorted(Path(directory).glob("*.rules")):
            lines = _read_text(rules).splitlines()
            if any("fdcanusb" in line and not line.lstrip().startswith("#") for line in lines):
                return rules
    return None


def _moteus_version() -> str | None:
    # WHY metadata, not an import: passive, and the version is what the host tool is checked against
    from importlib import metadata

    try:
        return metadata.version("moteus")
    except metadata.PackageNotFoundError:
        return None


def _user_name() -> str:
    try:
        import pwd

        return pwd.getpwuid(os.getuid()).pw_name
    except (ImportError, KeyError):
        return str(os.getuid())


def setup_checks(adapter: Adapter, seams: Seams) -> list[SetupCheck]:
    """What this machine needs before a check or a button can reach the adapter: the udev rule,
    ModemManager leaving the port alone, read-write access for this user, and moteus in the driver
    env. Passive: rules files, the udev database, ``access()`` (which opens nothing), metadata."""

    rule = find_udev_rule(seams.udev_rules_dirs)
    checks = [
        SetupCheck("udev_rule", True, f"present: {rule}")
        if rule
        else SetupCheck(
            "udev_rule",
            False,
            "missing",
            UDEV_RULE_FIX,
            "no udev rule names the fdcanusb: its port may be root-only and ModemManager may "
            "probe it",
        )
    ]
    tty_name = Path(adapter.tty).name if adapter.tty else ""
    number = _read_text(seams.sysfs_root / "class" / "tty" / tty_name / "dev") if tty_name else ""
    if number:
        record = Path(seams.udev_data_dir) / f"c{number}"
        properties = _read_text(record).splitlines() if record.exists() else None
        if properties is None:
            checks.append(SetupCheck("modemmanager", None, f"unknown: no udev record {record}"))
        elif "E:ID_MM_DEVICE_IGNORE=1" in properties:
            checks.append(SetupCheck("modemmanager", True, "ignores it (ID_MM_DEVICE_IGNORE=1)"))
        else:
            checks.append(
                SetupCheck(
                    "modemmanager",
                    False,
                    "may probe it (no ID_MM_DEVICE_IGNORE=1)",
                    UDEV_RELOAD + " (then replug the fdcanusb)" if rule else UDEV_RULE_FIX,
                    "ModemManager may open the port and send it modem commands",
                )
            )
    if adapter.tty:
        user = _user_name()
        if seams.access(adapter.tty):
            checks.append(SetupCheck("node_access", True, f"read-write for {user}"))
        else:
            checks.append(
                SetupCheck(
                    "node_access",
                    False,
                    f"{user} may not open {adapter.tty}",
                    UDEV_RELOAD + " (then replug the fdcanusb)" if rule else UDEV_RULE_FIX,
                    f"this user cannot open {adapter.tty}: every check and button fails",
                )
            )
    version = seams.moteus_version()
    checks.append(
        SetupCheck("moteus", True, f"moteus {version} in the driver env")
        if version
        else SetupCheck(
            "moteus",
            False,
            "not installed in the driver env",
            f"uv sync --project {PACKAGE_ROOT}",  # moteus is driver_moteus's base dependency
            "the driver env cannot import moteus: no check or button can talk to the bus",
        )
    )
    return checks


def _numbered(items: Iterable[str]) -> str:
    """The ``what_to_check`` value: one numbered line per thing to check, in order."""

    return "\n".join(f"{index}. {item}" for index, item in enumerate(items, start=1))


def setup_status(adapter: Adapter, path: str, seams: Seams, common: Mapping[str, Any]) -> dict:
    checks = setup_checks(adapter, seams)
    missing = [check for check in checks if check.ok is False]
    values = [(check.key, check.shown) for check in checks]
    values += [(f"fix_{check.key}", check.fix) for check in missing]
    if missing:
        values.append(
            ("what_to_check", _numbered(f"{check.why}: run `{check.fix}`" for check in missing))
        )
        level, code = "warn", "SetupIncomplete"
        message = "this machine is missing: " + ", ".join(check.key for check in missing)
    else:
        level, code = "ok", ""
        message = "; ".join(check.shown for check in checks)
    return status(
        level=level,
        name=f"{adapter.name}: setup",
        path=path,
        code=code,
        message=message,
        hardware_id=adapter.hardware_id,
        values=values,
        **common,
    )


# =========================================================================== passive context


def expected_adapters(inventory: Path | None) -> list[dict]:
    """Every fdcanusb serial a rack inventory snapshot ever listed, with the newest stamp that
    listed it: ``describe``'s ``expected`` (the host shows an absent one as a row with the kernel's
    evidence). A pure file read: a snapshot that skipped a busy adapter still saw it on USB."""

    if inventory is None or not inventory.is_dir():
        return []
    last_seen: dict[str, str] = {}
    for snapshot in sorted(inventory.glob("*.json")):
        try:
            data = json.loads(snapshot.read_text())
        except (OSError, ValueError):
            continue
        adapters = data.get("adapters") if isinstance(data, dict) else None
        if not isinstance(adapters, dict):
            continue
        stamp = str(data.get("stamp") or snapshot.stem)
        for serial in adapters:
            if re.fullmatch(r"[0-9A-Fa-f]+", str(serial)) and stamp >= last_seen.get(serial, ""):
                last_seen[serial] = stamp
    return [
        {
            "hardware_id": f"usb:{FDCANUSB_USB_ID[0]}:{FDCANUSB_USB_ID[1]}:{serial}",
            "name": f"fdcanusb {serial}",
            "last_seen": stamp,
            "source": f"rack inventory {inventory}",
        }
        for serial, stamp in sorted(last_seen.items())
    ]


EXPECTED_ENV = "IO_DIAGNOSTICS_EXPECTED"
_CAN_NODE_PATH = re.compile(r"^can/(\d+)$")


def expected_from_env(text: str | None) -> tuple[tuple[int, ...] | None, str]:
    """The host's expected setup for this adapter (io-diagnostics docs/expected-setup.md):
    ``{"nodes": ["can/1", "can/14"], "rig": "1-DOF test rack"}`` -> ``((1, 14), "1-DOF test rack")``.
    ``(None, "")`` when it is absent, empty or unreadable: the rack inventory then decides, as before."""

    if not text or not text.strip():
        return None, ""
    try:
        data = json.loads(text)
    except ValueError:
        return None, ""
    if not isinstance(data, dict) or not isinstance(data.get("nodes"), list):
        return None, ""
    ids = set()
    for node in data["nodes"]:
        found = _CAN_NODE_PATH.match(str(node).strip("/"))
        if found and 1 <= int(found[1]) <= 126:
            ids.add(int(found[1]))
    return tuple(sorted(ids)), str(data.get("rig") or "")


def expected_boards(
    options: DiagnoseOptions, last_known: Mapping[int, Any], folder_boards: Mapping[int, tuple[str, str]] | None = None
) -> tuple[list[int], str]:
    """``(ids, source)`` of the boards this adapter should have. WHY the host's expected setup wins
    over the inventory when given: it is what the person said the rig is (Zach, 2026-10-23: "easily
    configure expected number of things"); the inventory only says what was last read, and stays
    the fallback. ``--expect-ids`` adds to either.

    ``folder_boards`` ({CAN id: (folder name, citation)}, ``folder_boards``): the boards the deployment's hardware folders wire to
    this adapter. They add to the host's setup and replace the inventory. WHY (2026-12-11, one-DOF rack, Pendulum M1 criterion 3):
    the inventory's newest read of 272813EF was 2026-10-23 (CAN 1 and 14), so CAN 11-13 and 15 were never asked for by name; the
    folder is the deployment's record of what is wired, the inventory only what a past run happened to read."""

    folder_boards = folder_boards or {}
    if options.expected_nodes is not None or folder_boards:
        by = [options.expected_by or "io-diagnostics expected setup"] if options.expected_nodes is not None else []
        if folder_boards:
            by.append("hardware folder " + ", ".join(dict.fromkeys(name for name, _ in folder_boards.values())))
        return (
            sorted(set(options.expect_ids) | set(options.expected_nodes or ()) | set(folder_boards)),
            " + ".join(by),
        )
    if last_known:
        return sorted(set(options.expect_ids) | set(last_known)), "rack inventory"
    return sorted(options.expect_ids), "--expect-ids" if options.expect_ids else ""


def folder_boards(options: DiagnoseOptions, adapter_serial: str) -> dict[int, tuple[str, str]]:
    """``{CAN id: (folder name, citation)}`` for every board a ``--hardware-folder`` puts on this adapter's bus (the first folder
    to name a board wins, as for its joint). The citation is the folder's own ``sources["name/can_id"]`` (or ``"can_id"``), ""
    when it gives none. A folder that does not load expects nothing (its warning is the joint pass's)."""

    out: dict[int, tuple[str, str]] = {}
    for folder in hardware_folders_of(options.hardware_folder):
        found, _ = hardware_joints(folder, adapter_serial)
        for can_id, spec in found.items():
            sources = getattr(spec, "sources", {}) or {}
            out.setdefault(can_id, (folder.name, str(sources.get("name/can_id") or sources.get("can_id") or "")))
    return out


def last_known_boards(
    inventory: Path | None, adapter_serial: str, *, newest: int = 40
) -> tuple[dict[int, dict], str]:
    """The newest rack inventory snapshot that actually read this adapter: ``({can_id: board},
    stamp)``. Snapshots taken while the port was busy say ``skipped`` and are passed over."""

    if inventory is None or not inventory.is_dir():
        return {}, ""
    snapshots = sorted(
        (path for path in inventory.glob("*.json") if path.name != "latest.json"), reverse=True
    )
    for snapshot in snapshots[:newest]:
        try:
            boards = json.loads(snapshot.read_text()).get("adapters", {}).get(adapter_serial)
        except (OSError, ValueError):
            continue
        if (
            isinstance(boards, dict)
            and boards
            and "skipped" not in boards
            and "error" not in boards
        ):
            known = {}
            for can_id, board in boards.items():
                if str(can_id).isdigit():
                    known[int(can_id)] = board if isinstance(board, dict) else {}
            if known:
                return known, snapshot.stem
    return {}, ""


_RELEASE_ELF = re.compile(r"moteus-fw-(?P<version>[\d.]+)\+g(?P<hash>[0-9a-f]+)\.elf$")


def _version_tuple(text: str) -> tuple[int, ...]:
    return tuple(int(part) for part in re.findall(r"\d+", text))


def firmware_releases(cache: Path | None) -> dict[str, str]:
    """``{git hash prefix: release version}`` from the offline firmware cache
    (update-moteus-firmware's)."""

    if cache is None:
        return {}
    found = {}
    for elf in glob.glob(str(cache / "releases" / "*" / "moteus-fw-*.elf")):
        if match := _RELEASE_ELF.search(elf):
            found[match["hash"]] = match["version"]
    return found


# =========================================================================== the gate


@dataclass(frozen=True)
class Gate:
    free: bool
    code: str = ""  # PortBusy / BusLockHeld when not free
    reason: str = ""
    holders: tuple[str, ...] = ()  # "pid command" of whoever blocks it


def lock_holders(lock_path: Path, proc_locks: Path = Path("/proc/locks")) -> list[str]:
    """``pid command`` of every holder of ``lock_path``, read from /proc/locks (never contends)."""

    try:
        info = lock_path.stat()
        lines = proc_locks.read_text().splitlines()
    except OSError:
        return []
    wanted = f"{os.major(info.st_dev):02x}:{os.minor(info.st_dev):02x}:{info.st_ino}"
    holders = []
    for line in lines:
        fields = line.split()
        if "->" in fields or len(fields) < 6 or fields[5] != wanted:
            continue
        command = _read_text(Path(f"/proc/{fields[4]}/comm")) or "?"
        holders.append(f"{fields[4]} {command}")
    return holders


@contextlib.contextmanager
def bus_gate(
    port: str, lock_path: Path, port_holders: Callable[[str], list[str]]
) -> Iterator[Gate]:
    """Free only while no process holds ``port`` AND this process holds the rack bus lock (LOCK_NB,
    for the length of the ``with``). Otherwise a ``Gate`` saying who blocks it: a shown state, never
    an exception.

    WHY the holder check is repeated under the lock: a peer can open the port between the first
    check and the lock; reading the bus then would steal its bytes.
    """

    holders = port_holders(port)
    if holders:
        yield Gate(False, "PortBusy", f"blocked: port held by {', '.join(holders)}", tuple(holders))
        return
    lock_path.parent.mkdir(parents=True, exist_ok=True)
    with open(lock_path, "a") as handle:  # WHY "a": never truncate a file another process locks
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            names = lock_holders(lock_path)
            yield Gate(
                False,
                "BusLockHeld",
                f"blocked: rack bus lock held by {', '.join(names) or 'another process'}",
                tuple(names),
            )
            return
        try:
            holders = port_holders(port)
            if holders:
                yield Gate(
                    False, "PortBusy", f"blocked: port held by {', '.join(holders)}", tuple(holders)
                )
                return
            yield Gate(True)
        finally:
            fcntl.flock(handle, fcntl.LOCK_UN)


# =========================================================================== bus findings


@dataclass
class BoardReading:
    """Everything this run learned about one CAN id."""

    can_id: int
    answered_scan: bool = False
    mode: int | None = None
    fault: int | None = None
    voltage: float | None = None
    temperature: float | None = None
    queries: int = 0
    replies: int = 0
    longest_miss_run: int = 0
    # moteus key -> float, or "ERR ..." (unread)
    config: dict[str, Any] = field(default_factory=dict)
    config_state: str = "not read"  # read / partial / misaligned / failed / not read
    config_note: str = ""
    uuid: str = ""
    serial_number: str = ""
    model: str = ""
    git_hash: str = ""
    git_dirty: bool | None = None
    # what the same query replies carry beside mode / fault / voltage / temperature, in moteus's own units (the output after
    # rotor_to_output_ratio): revolutions, revolutions per second, N.m; None = no reply had it. The servo reading converts
    # them to SI (servo_readings).
    position_rev: float | None = None
    velocity_rev_s: float | None = None
    torque_nm: float | None = None
    family: int | None = None  # the firmware telemetry's board family (0 moteus r4, 2 c1, ...)
    hw_rev: int | None = None  # its hardware revision within the family
    identity_note: str = ""  # why the identity could not be read; "" when it was
    # the id check: one entry per UUID-register query of this id, the UUID it answered with, ""
    # for a reply without readable UUID registers, None for no reply
    uuid_answers: list[str | None] = field(default_factory=list)

    @property
    def answered(self) -> bool:
        return self.answered_scan or self.replies > 0


@dataclass
class BusFindings:
    stamp: float
    gate: Gate | None = None  # None = the bus was not asked (passive run)
    scanned: tuple[int, int] | None = None
    boards: dict[int, BoardReading] = field(default_factory=dict)
    cycles: int = 0
    clean_cycles: int = 0
    single_miss_cycles: int = 0
    multi_miss_cycles: int = 0  # several ids, or every id, missing in one cycle
    cycle_ms: list[float] = field(default_factory=list)
    can_status: dict[str, int] | None = None
    can_status_note: str = ""
    port_holders: list[str] | None = None  # None = not checked
    timed_out: bool = False
    error: str = ""
    # The stage running ("adapter open", "scan", "reply loss", "config and identity"); left at the
    # one that failed or ran out of time, "" once every stage finished.
    stage: str = ""
    stages_done: list[str] = field(default_factory=list)

    def board(self, can_id: int) -> BoardReading:
        return self.boards.setdefault(can_id, BoardReading(can_id))

    @property
    def answering(self) -> list[int]:
        return sorted(can_id for can_id, board in self.boards.items() if board.answered)

    @property
    def interrupted(self) -> bool:
        """The check stopped early (an error or the time budget): some stage did not finish."""

        return bool(self.error) or self.timed_out

    def interruption(self) -> str:
        """``the bus check failed (<error>) during the <stage>`` / ``... ran out of time ...``."""

        how = "ran out of time" if self.timed_out else f"failed ({self.error})"
        return f"the bus check {how}" + (f" during the {self.stage}" if self.stage else "")


@dataclass(frozen=True)
class DiagnoseOptions:
    path_root: str | None = None  # the host's tree path for the adapter; default fdcanusb-<serial>
    scan_range: tuple[int, int] = SCAN_RANGE
    queries: int = DEFAULT_QUERIES
    read_config: bool = True
    read_identity: bool = True
    expect_ids: tuple[int, ...] = ()
    # the host's expected setup for this adapter (IO_DIAGNOSTICS_EXPECTED); None = not given: the inventory decides
    expected_nodes: tuple[int, ...] | None = None
    expected_by: str = ""  # who expects them, for the plain words ("1-DOF test rack (io-diagnostics expected setup)")
    inventory: Path | None = None
    firmware_cache: Path | None = DEFAULT_FIRMWARE_CACHE
    bus_lock: Path = DEFAULT_BUS_LOCK
    passive: bool = False
    expected_period_s: float | None = None
    # boards that drive a conveyor belt, "[ADAPTER:]ID[=M_PER_REV]" (conveyor_specs; belt metres per output revolution; negative flips the
    # sign; default CONVEYOR_M_PER_REV): each gets a conveyor entity and reading beside its servo one (conveyor_readings)
    conveyors: tuple[str, ...] = ()
    timeout_s: float = DEFAULT_TIMEOUT_S
    # the actions' tools and files
    moteus_tool: str | None = None  # None = moteus_tool on PATH, else ~/.local/bin/moteus_tool
    firmware_updater: Path = DEFAULT_FIRMWARE_UPDATER
    config_dir: Path = DEFAULT_CONFIG_DIR
    loaded_ids: tuple[int, ...] = ()  # boards whose joint has a hard stop or a gravity load
    # a deployment's hardware folder (robot_msgs hwc/1): the motor wired to each board it names, and its joint's name
    hardware_folder: Path | tuple[Path, ...] | None = None
    # the robot description's parts list, "MODULE:ATTRIBUTE" (each entry has .part_id and .role), and the directory that module
    # is imported from: the joint's bolted parts and the adapter, which the hardware folder does not name (io-diagnostics PEP 0009)
    description_parts: str = ""
    description_path: Path | None = None
    # the hardware folder (its directory name) the description's parts belong to; "" = every folder's joints. WHY (2026-12-10): with
    # a second folder (the five-bar arm beside the pendulum) the pendulum's parts list must not be listed on the arm's joints
    description_for: str = ""


def moteus_tool_of(options: DiagnoseOptions) -> str:
    """The official moteus_tool (pipx). WHY not ``python -m moteus.moteus_tool`` in this env: the
    firmware updater gates on the PATH tool's version against the firmware, so calibrate and config
    must use that same tool, not this env's older moteus."""

    if options.moteus_tool:
        return options.moteus_tool
    return shutil.which("moteus_tool") or str(Path.home() / ".local" / "bin" / "moteus_tool")


@dataclass
class Seams:
    """Everything that reaches outside the process, so tests run on fakes and never open a port."""

    moteus: Any = None  # the moteus module; None = import it
    port_holders: Callable[[str], list[str]] | None = None  # None = config_probe.find_port_holders
    open_serial: Callable[[str], Any] | None = None  # raw serial for `can status`; None = pyserial
    by_id_glob: str = BY_ID_GLOB
    sysfs_root: Path = SYSFS_ROOT
    clock: Callable[[], float] = time.time
    # every state-changing action, inside the gate; None = the real one
    execute_action: Callable[..., dict] | None = None
    # a subprocess step: (argv, timeout_s, stdout_path or None, log_path) -> returncode; None = real
    run_command: Callable[..., int] | None = None
    # a detached step (tview): (argv, log_path) -> pid; None = the real one
    spawn_detached: Callable[..., int] | None = None
    # the host's OS skeleton dict for the device (IO_DIAGNOSTICS_DEVICE), if any
    skeleton: Mapping[str, Any] = field(default_factory=dict)
    # machine setup, read passively
    udev_rules_dirs: tuple[Path, ...] = UDEV_RULES_DIRS
    udev_data_dir: Path = UDEV_DATA_DIR
    access: Callable[[str], bool] = lambda path: os.access(path, os.R_OK | os.W_OK)
    moteus_version: Callable[[], str | None] = _moteus_version


def resolve(device: str, seams: Seams) -> Adapter:
    """``resolve_adapter`` on ``device``, then on whatever the host's skeleton dict says about it
    (its serial, by-id links and ttys), so any stable id the OS skeleton chose still finds the
    adapter."""

    adapter = resolve_adapter(device, by_id_glob=seams.by_id_glob, sysfs_root=seams.sysfs_root)
    if adapter.by_id is not None or not seams.skeleton:
        return adapter
    scopes = [seams.skeleton, *(seams.skeleton.get("functions") or [])]
    hints = [str(seams.skeleton.get("serial") or "")]
    for scope in scopes:
        attrs = scope.get("attrs") or {}
        for key in ("by_id", "ttys", "serial"):
            value = attrs.get(key)
            hints += (
                [str(item) for item in value]
                if isinstance(value, (list, tuple))
                else [str(value or "")]
            )
    for hint in filter(None, hints):
        found = resolve_adapter(hint, by_id_glob=seams.by_id_glob, sysfs_root=seams.sysfs_root)
        if found.by_id is not None:
            return found
    return adapter


# ======================================================================== the bus, behind the gate


async def _bounded(awaitable: Any, seconds: float) -> Any:
    return await asyncio.wait_for(awaitable, seconds)


async def _ask(transport: Any, controller: Any, bound_s: float) -> Any | None:
    """One query to one board, in a transaction of its own: its reply, or None within ``bound_s``.

    WHY one id per transaction: moteus 1.0.0 waits for every reply of a cycle sent to a real
    fdcanusb with no bound (``fdcanusb_device._transaction_unlocked``: ``asyncio.gather`` over the
    subscriptions when ``_is_fdcanusb``; ``response_timeout`` bounds only a UART). A batched cycle
    holding one absent id therefore runs into the caller's timeout and drops the replies that DID
    arrive: an 8-id scan chunk with the rack's sparse ids 1 / 14 / 15 finds nothing, and one lost
    reply in a reply-loss cycle reads as every board lost at once (the shared wire). Alone, a
    missing id costs only its own bound.
    """

    try:
        results = await _bounded(transport.cycle([controller.make_query()]), bound_s)
    except (asyncio.TimeoutError, TimeoutError):
        return None
    # the transport's response filter already admits only this board's replies
    replies = (result for result in results if getattr(result, "id", None) == controller.id)
    return next(replies, None)


def _register_values(reply: Any, moteus: Any) -> tuple[Any, Any, Any, Any]:
    values = reply.values
    return (
        values.get(moteus.Register.MODE),
        values.get(moteus.Register.FAULT),
        values.get(moteus.Register.VOLTAGE),
        values.get(moteus.Register.TEMPERATURE),
    )


def _take_motion(board: BoardReading, reply: Any, moteus: Any) -> None:
    """Keep the latest position / velocity / torque a query reply carried (moteus's default query asks for them, so this
    reads no frame the check did not already send)."""

    values = reply.values
    for name, register in (("position_rev", "POSITION"), ("velocity_rev_s", "VELOCITY"), ("torque_nm", "TORQUE")):
        found = _float_or_none(values.get(getattr(moteus.Register, register)))
        if found is not None:
            setattr(board, name, found)


async def _scan(
    findings: BusFindings, transport: Any, moteus: Any, scan_range: tuple[int, int]
) -> None:
    """The addressed scan: one query per id over ``scan_range``, the way ``can_bus_triage.scan_bus``
    asks (a plain query frame, no broadcast burst), with the same fields kept per board.

    WHY not ``scan_bus`` itself (moteus 1.0.0): it opens a second Fdcanusb by path, which is never
    read in this loop (see ``_active_checks``), and it asks 8 ids per cycle (see ``_ask``)."""

    low, high = scan_range
    for can_id in range(low, high + 1):
        reply = await _ask(
            transport, moteus.Controller(id=can_id, transport=transport), SCAN_REPLY_BOUND_S
        )
        if reply is None:
            continue
        mode, fault, voltage, temperature = _register_values(reply, moteus)
        board = findings.board(can_id)
        board.answered_scan = True
        board.mode, board.fault = _int_or_none(mode), _int_or_none(fault)
        board.voltage, board.temperature = _float_or_none(voltage), _float_or_none(temperature)
        _take_motion(board, reply, moteus)
    findings.scanned = (low, high)


async def _query_cycles(
    transport: Any,
    moteus: Any,
    tools: Any,
    can_ids: list[int],
    cycles: int,
    on_cycle: Callable[[Mapping[int, Any], Any], None],
    on_reply: Callable[[int, Any], None] | None = None,
) -> None:
    """``cycles`` query cycles over ``can_ids``, counted by can_bus_triage's own NodeStats /
    BusStats and handed to ``on_cycle`` after every cycle (so a check stopped mid-way still shows
    what it measured). A cycle asks every board once, each in its own bounded transaction (see
    ``_ask``), so "several boards missing in one cycle" still means within a few milliseconds of
    each other. Gives up after a few cycles in which nobody answered (a dead bus would otherwise
    cost every cycle's bounds)."""

    controllers = {can_id: moteus.Controller(id=can_id, transport=transport) for can_id in can_ids}
    nodes = {can_id: tools.triage.NodeStats(can_id=can_id) for can_id in can_ids}
    bus = tools.triage.BusStats(can_ids=list(can_ids))
    silent = 0
    for _ in range(cycles):
        started = time.monotonic()
        missing = set()
        for can_id, controller in controllers.items():
            reply = await _ask(transport, controller, QUERY_REPLY_BOUND_S)
            if reply is None:
                nodes[can_id].observe_miss()
                missing.add(can_id)
            else:
                nodes[can_id].observe_reply(*_register_values(reply, moteus))
                if on_reply is not None:
                    on_reply(can_id, reply)
        bus.observe_cycle(missing, 1000.0 * (time.monotonic() - started))
        on_cycle(nodes, bus)
        silent = silent + 1 if len(missing) == len(controllers) else 0
        if silent >= SILENT_CYCLES_BEFORE_GIVING_UP:
            break
        await asyncio.sleep(0)


def _take_node_stats(findings: BusFindings, nodes: Mapping[int, Any]) -> None:
    for can_id, node in nodes.items():
        board = findings.board(can_id)
        board.queries, board.replies, board.longest_miss_run = (
            node.cycles,
            node.replies,
            node.longest_miss_run,
        )
        if node.replies:  # the latest reply beats the scan's
            board.mode, board.fault = _int_or_none(node.mode), _int_or_none(node.fault)
            if board.voltage is None:
                board.voltage = _float_or_none(node.voltage_min)
            if node.temperature_max is not None:
                board.temperature = _float_or_none(node.temperature_max)


async def _measure_reply_loss(
    findings: BusFindings,
    transport: Any,
    moteus: Any,
    tools: Any,
    silent_ids: list[int],
    queries: int,
) -> None:
    """Reply loss over ``queries`` cycles of the boards the scan found, then a few re-asks of each
    expected board it did not find.

    WHY apart: a board that is not there must not cost the others their replies or their cycles'
    verdict (a cycle missing an absent board would read as a multi-board loss)."""

    answering = findings.answering

    def take_cycle(nodes: Mapping[int, Any], bus: Any) -> None:
        findings.cycles, findings.clean_cycles = bus.cycles, bus.clean_cycles
        findings.single_miss_cycles = bus.single_miss_cycles
        findings.multi_miss_cycles = bus.partial_miss_cycles
        # WHY: with one board on the bus, "every board missing" is that one board missing once; it
        # says nothing about the shared wire.
        if len(answering) > 1:
            findings.multi_miss_cycles += bus.total_blackout_cycles
        else:
            findings.single_miss_cycles += bus.total_blackout_cycles
        findings.cycle_ms = list(bus.cycle_ms)
        _take_node_stats(findings, nodes)

    def take_reply(can_id: int, reply: Any) -> None:
        _take_motion(findings.board(can_id), reply, moteus)

    if answering:
        await _query_cycles(transport, moteus, tools, answering, queries, take_cycle, take_reply)
    for can_id in silent_ids:
        await _query_cycles(
            transport,
            moteus,
            tools,
            [can_id],
            SILENT_BOARD_QUERIES,
            lambda nodes, _bus: _take_node_stats(findings, nodes),
            take_reply,
        )


# ----- the id check: is it one board? -----------------------------------------------------------


def _uuid_query(controller: Any, moteus: Any) -> Any:
    """A query of the UUID registers (0x150-0x153 + UUID_MASK_CAPABLE), the registers moteus's own
    discovery reads (``moteus.transport._make_uuid_query``), as a Controller command."""

    multiplex = getattr(moteus, "multiplex", None) or importlib.import_module("moteus.multiplex")
    register = moteus.Register
    return controller.make_custom_query(
        {
            register.UUID1: multiplex.INT32,
            register.UUID2: multiplex.INT32,
            register.UUID3: multiplex.INT32,
            register.UUID4: multiplex.INT32,
            register.UUID_MASK_CAPABLE: multiplex.INT8,
        }
    )


def _uuid_of(reply: Any) -> str:
    """The UUID a reply carried, via moteus's own decoder; "" when the board has no readable UUID
    registers (older firmware, or UUID_MASK_CAPABLE 0)."""

    from moteus.transport import _extract_uuid_from_result

    raw = _extract_uuid_from_result(reply)
    return str(uuid_module.UUID(bytes=raw)) if raw and len(raw) == 16 else ""


async def _ask_uuid(transport: Any, controller: Any, moteus: Any, bound_s: float) -> str | None:
    """One UUID read of one id, in its own bounded transaction (see ``_ask``): the UUID, "" for a
    reply without one, None for no reply."""

    try:
        results = await _bounded(transport.cycle([_uuid_query(controller, moteus)]), bound_s)
    except (asyncio.TimeoutError, TimeoutError):
        return None
    reply = next((r for r in results if getattr(r, "id", None) == controller.id), None)
    return None if reply is None else _uuid_of(reply)


async def probe_id(transport: Any, moteus: Any, can_id: int, queries: int) -> list[str | None]:
    """``queries`` UUID reads of ``can_id`` in a row. WHY repeated: two boards sharing an id both
    answer every read; whichever wins the wire changes from read to read (two UUIDs), or their
    differing replies collide and are lost."""

    controller = moteus.Controller(id=can_id, transport=transport)
    answers = []
    for _ in range(queries):
        answers.append(await _ask_uuid(transport, controller, moteus, QUERY_REPLY_BOUND_S))
        await asyncio.sleep(0)
    return answers


async def _check_ids(findings: BusFindings, transport: Any, moteus: Any) -> None:
    for can_id in findings.answering:
        findings.board(can_id).uuid_answers = await probe_id(
            transport, moteus, can_id, ID_PROBE_QUERIES
        )


# ----- config: read-only conf get, bracketed by id.id -------------------------------------------


@dataclass(frozen=True)
class ConfigKey:
    name: str  # shown name (bam_rack_twin configcheck's record names, so the two views agree)
    moteus: str  # the board's config key
    unit: str  # UCUM
    # any / positive / non_negative / sign / mode: a value outside it cannot be this key's answer
    domain: str
    # True: a firmware generation may not have it, so the board refusing it (`ERR error reading`) is a fact about
    # that firmware, not an unread value
    optional: bool = False


# WHY both temperature keys, optional: firmware 1.1.2 (the rack, 2026-10-22) has no servo.derate_temperature and
# answers ERR; it derates from servo.fault_temperature - servo.temperature_margin instead. Older firmware has only
# servo.derate_temperature. Marking it required made every 1.1.2 board read "unknown".
CONFIG_KEYS = (
    ConfigKey("rotor_to_output_ratio", "motor_position.rotor_to_output_ratio", "1", "positive"),
    ConfigKey("kp", "servo.pid_position.kp", "N.m/{rev}", "non_negative"),
    ConfigKey("ki", "servo.pid_position.ki", "N.m/({rev}.s)", "non_negative"),
    ConfigKey("kd", "servo.pid_position.kd", "N.m.s/{rev}", "non_negative"),
    ConfigKey("max_current_A", "servo.max_current_A", "A", "non_negative"),
    ConfigKey("output_sign", "motor_position.output.sign", "1", "sign"),
    ConfigKey("default_timeout_s", "servo.default_timeout_s", "s", "any"),
    ConfigKey("timeout_mode", "servo.timeout_mode", "1", "mode"),
    ConfigKey("max_voltage", "servo.max_voltage", "V", "positive"),
    ConfigKey("derate_temperature", "servo.derate_temperature", "Cel", "any", optional=True),
    ConfigKey("temperature_margin", "servo.temperature_margin", "K", "any", optional=True),
    ConfigKey("fault_temperature", "servo.fault_temperature", "Cel", "any"),
    # WHY these two (io-diagnostics lane fivebar-wire, 2026-12-10): with max_current_A, default_timeout_s and the ratio they make
    # the board's robot_msgs ServoSettings (servo_settings_of), which RobotDx's Settings form shows as values, not only types.
    # WHY optional: only the Settings form uses them, so a board that does not answer them loses those two settings, never its
    # config verdict.
    ConfigKey("max_velocity", "servo.max_velocity", "{rev}/s", "any", optional=True),
    ConfigKey("Kv", "motor.Kv", "{rpm}/V", "non_negative", optional=True),
)
NOT_ON_FIRMWARE = "not on this firmware"
ID_KEY = "id.id"


class Misaligned(Exception):
    """An answer that cannot belong to the line just sent: the console is out of step."""


def _in_domain(value: float, domain: str) -> bool:
    if domain in ("sign", "mode"):
        if not math.isfinite(value) or value != int(value):
            return False
        return value in (-1.0, 1.0) if domain == "sign" else 0 <= value <= 15
    if math.isnan(value) or domain == "any":
        return True  # nan = unset (no limit), which moteus allows for these keys
    return value > 0 if domain == "positive" else value >= 0


def _parse_answer(raw: Any) -> float | str:
    """A ``conf get`` answer: a float, or ``"ERR ..."`` for an answer the board itself refused.
    Anything else (a telemetry line, an OK, a shifted multi-line answer) is ``Misaligned``."""

    text = (raw.decode("latin1") if isinstance(raw, (bytes, bytearray)) else str(raw)).strip()
    if text.startswith("ERR"):
        return text
    if "\n" in text or not text:
        raise Misaligned(f"answer {text!r} is not one value")
    try:
        return float(text)
    except ValueError:
        raise Misaligned(f"answer {text!r} is not a number") from None


async def _resync(stream: Any) -> None:
    # WHY after a failed read: a late answer would otherwise be taken as the NEXT key's value. Best
    # effort: the id.id bracket decides whether anything read afterwards is trusted.
    try:
        await _bounded(stream.flush_read(), FLUSH_CEILING_S)
    except Exception:  # noqa: BLE001
        pass


async def _conf_get(stream: Any, key: str) -> float | str:
    # WHY allow_any_response: `conf get` answers a bare value with no trailing OK; the default waits
    # forever.
    raw = await _bounded(
        stream.command(f"conf get {key}".encode("ascii"), allow_any_response=True),
        CONF_GET_TIMEOUT_S,
    )
    return _parse_answer(raw)


async def _id_matches(stream: Any, can_id: int) -> bool:
    try:
        return await _conf_get(stream, ID_KEY) == float(can_id)
    except Exception:  # noqa: BLE001
        return False


async def read_config(stream: Any, can_id: int) -> tuple[dict[str, Any], str, str]:
    """Every ``CONFIG_KEYS`` value of one board, read-only: ``(values, state, note)``.

    The misalignment guard. A shifted answer shown as a ratio is the trap a rack inventory fell into
    (ratio "75" on a board set to 0.1), so nothing is shown unless it is bracketed:

    - ``tel stop`` + ``flush_read`` first, then ``conf get id.id`` must answer this board's id
      before the first key and again after the last;
    - an answer that cannot be its key's (not one number, or outside what the key can hold, like a
      sign of 20) means the console was already out of step, so every value read so far is suspect:
      all are discarded;
    - an ``ERR`` answer is the board refusing that key (it is still in step): the key is shown as
      unread;
    - a timeout is followed by a resync and a fresh ``id.id`` check before the next key.

    State ``misaligned`` returns no values at all.
    """

    # WHY: tview leaves telemetry streaming into the console
    await stream.write_message(b"tel stop")
    await _resync(stream)
    if not await _id_matches(stream, can_id):
        await _resync(stream)
        if not await _id_matches(stream, can_id):
            return {}, "misaligned", f"conf get {ID_KEY} did not answer {can_id} before the reads"
    values: dict[str, Any] = {}
    for key in CONFIG_KEYS:
        try:
            value = await _conf_get(stream, key.moteus)
            if isinstance(value, float) and not _in_domain(value, key.domain):
                raise Misaligned(f"{key.moteus} answered {value:g}, which that key cannot hold")
            if isinstance(value, str) and key.optional:
                value = f"{NOT_ON_FIRMWARE} ({value})"  # the board answered, in step: it has no such key
            values[key.moteus] = value
        except Misaligned as error:
            await _resync(stream)
            return {}, "misaligned", f"{error}: the console was out of step"
        except Exception as error:  # noqa: BLE001 - a slow key never stops the others
            values[key.moteus] = f"ERR {type(error).__name__}"
            await _resync(stream)
            if not await _id_matches(stream, can_id):
                return (
                    {},
                    "misaligned",
                    f"after {key.moteus} ({type(error).__name__}), conf get {ID_KEY} no longer "
                    f"answers {can_id}",
                )
    if not await _id_matches(stream, can_id):
        return (
            {},
            "misaligned",
            f"conf get {ID_KEY} did not answer {can_id} after the reads: an answer was shifted",
        )
    unread = [key for key, value in values.items() if isinstance(value, str) and not value.startswith(NOT_ON_FIRMWARE)]
    if unread:
        return values, "partial", f"{len(unread)} of {len(values)} keys unread: {', '.join(unread)}"
    return values, "read", f"{len(values)} keys, {ID_KEY} bracket verified"


# ----- identity: what moteus_tool --info reads ---------------------------------------------------


async def read_telemetry(stream: Any, name: str, moteus: Any) -> Any:
    """One telemetry channel, as ``moteus.Stream.read_data`` reads it, with a ``flush_read`` after
    each write whose answer is not an OK.

    WHY not ``read_data`` itself: on a paced stream (frame_budget, H3 wave 6 round 3) its ``tel
    fmt`` command is refused while the ``tel schema`` line before it is still owed an answer;
    ``flush_read`` releases that debt the way moteus's own resync does. ``tel fmt <name> 0`` only
    switches that channel's console format to binary (RAM, as ``moteus_tool --info`` does every
    run).
    """

    reader = getattr(moteus, "reader", None) or importlib.import_module("moteus.reader")
    await stream.write_message(f"tel schema {name}".encode("latin1"))
    announce = await stream.readline()
    if announce != f"schema {name}".encode("latin1"):
        raise Misaligned(f"tel schema {name} announced {announce!r}")
    schema = reader.Type.from_binary(io.BytesIO(await stream.read_binary_blob()))
    await _resync(stream)
    await stream.command(f"tel fmt {name} 0".encode("latin1"))
    await stream.write_message(f"tel get {name}".encode("latin1"))
    announce = await stream.readline()
    if announce != f"emit {name}".encode("latin1"):
        raise Misaligned(f"tel get {name} announced {announce!r}")
    data = await stream.read_binary_blob()
    await _resync(stream)
    return schema.read(reader.Stream(io.BytesIO(data)))


def _base64_serial(words: Any) -> str:
    try:
        from moteus.moteus_tool import _base64_serial_number  # moteus_tool --info's own rendering
    except ImportError:
        return ""
    return _base64_serial_number(*list(words)[:3])


async def read_identity(stream: Any, board: BoardReading, moteus: Any) -> None:
    """uuid (``conf enumerate uuid``), serial and model (``firmware``), git hash (``git``)."""

    notes = []
    try:
        text = await _bounded(stream.command(b"conf enumerate uuid"), COMMAND_TIMEOUT_S)
        text = text.decode("latin1") if isinstance(text, (bytes, bytearray)) else str(text)
        octets = bytes(int(line.split()[1]) for line in text.splitlines() if line.strip())
        if len(octets) == 16:
            board.uuid = str(uuid_module.UUID(bytes=octets))
    except Exception as error:  # noqa: BLE001 - old firmware has no uuid group
        notes.append(f"uuid: {type(error).__name__}")
        await _resync(stream)
    try:
        firmware = await _bounded(read_telemetry(stream, "firmware", moteus), TELEMETRY_TIMEOUT_S)
        board.serial_number = _base64_serial(firmware.serial_number)
        board.model = f"{firmware.model:x}"
        # WHY getattr: moteus_tool reads them the same way (older firmware has neither field)
        board.family = _int_or_none(getattr(firmware, "family", None))
        board.hw_rev = _int_or_none(getattr(firmware, "hwrev", None))
    except Exception as error:  # noqa: BLE001
        notes.append(f"firmware: {type(error).__name__} {error}".strip())
        await _resync(stream)
    try:
        git = await _bounded(read_telemetry(stream, "git", moteus), TELEMETRY_TIMEOUT_S)
        board.git_hash = "".join(f"{byte:02x}" for byte in git.hash)
        board.git_dirty = bool(getattr(git, "dirty", 0))
    except Exception as error:  # noqa: BLE001
        notes.append(f"git: {type(error).__name__} {error}".strip())
        await _resync(stream)
    board.identity_note = "; ".join(notes)


async def _read_boards(
    findings: BusFindings, transport: Any, moteus: Any, options: DiagnoseOptions
) -> None:
    """Config and identity of every answering board, over the check's guarded transport and a paced
    stream per board."""

    for can_id in findings.answering:
        board = findings.board(can_id)
        controller = moteus.Controller(id=can_id, transport=transport)
        stream = paced_stream(controller, stream_class=moteus.Stream)
        if options.read_config:
            try:
                board.config, board.config_state, board.config_note = await read_config(
                    stream, can_id
                )
            except Exception as error:  # noqa: BLE001
                board.config, board.config_state, board.config_note = (
                    {},
                    "failed",
                    f"{type(error).__name__}: {error}",
                )
                await _resync(stream)
        if options.read_identity:
            await read_identity(stream, board, moteus)


# ----- the adapter's own CAN state ---------------------------------------------------------------


_CAN_STATUS_PAIR = re.compile(r"\b([a-z_]+)=(-?\d+)\b")


def parse_can_status(line: str) -> dict[str, int] | None:
    """``lec=2 dlec=7 err=1 warn=1 busoff=0 pexc=0 tdc=0`` (fdcanusb firmware, read 2026-10-21) ->
    dict. err / warn / busoff are the FDCAN protocol-status flags (error-passive, error-warning,
    bus-off), not counts."""

    pairs = {key: int(value) for key, value in _CAN_STATUS_PAIR.findall(line)}
    return pairs if {"err", "warn"} <= set(pairs) else None


def _open_pyserial(port: str) -> Any:
    import serial  # pyserial: moteus's own dependency

    # WHY exclusive: refuses a second opener that does take the lock; tview does not, hence the
    # holder check.
    return serial.Serial(port, baudrate=921600, timeout=0.05, exclusive=True)


def read_can_status(
    port: str, open_serial: Callable[[str], Any]
) -> tuple[dict[str, int] | None, str]:
    """One ``can status`` on a raw line: ``(status, note)``. Late ``rcv`` frames are skipped.

    WHY raw: moteus's Fdcanusb transport treats any line that is not rcv / OK / ERR as an error and
    its reader stops, so the adapter's own status line cannot go through it."""

    try:
        link = open_serial(port)
    except Exception as error:  # noqa: BLE001
        return None, f"open failed: {type(error).__name__}: {error}"
    try:
        link.reset_input_buffer()
        link.write(b"can status\n")
        deadline = time.monotonic() + CAN_STATUS_DEADLINE_S
        while time.monotonic() < deadline:
            line = link.readline().decode("latin1", "replace").strip()
            if not line or line.startswith("rcv") or line == "OK":
                continue
            if line.startswith("ERR"):
                return None, f"adapter answered {line}"
            parsed = parse_can_status(line)
            if parsed is not None:
                return parsed, line
        return None, "no answer to can status within 1 s"
    finally:
        link.close()


async def _active_checks(
    findings: BusFindings,
    adapter: Adapter,
    moteus: Any,
    tools: Any,
    options: DiagnoseOptions,
    expected: list[int],
) -> None:
    """Scan, reply loss, then config and identity, all over ONE guarded transport built here, inside
    the check's running event loop, and closed when the check ends.

    WHY one (moteus 1.0.0, the moteus-live-config-access rule "one Fdcanusb per process, built
    inside the running loop"): ``posix_aioserial.AioSerial.close()`` closes the port without
    ``loop.remove_reader(fd)``. The next Fdcanusb in the same loop gets the same fd number, asyncio
    only swaps the callback on the stale selector key (no ``epoll_ctl``), and the kernel already
    dropped the closed fd from epoll, so the new port is never read. Three transports in one loop
    read every healthy board as BoardNotAnswering (verified on a pty, 2026-10-22).
    """

    findings.stage = "adapter open"
    transport = guard_transport(moteus.Fdcanusb(path=adapter.by_id))
    try:
        findings.stage = "scan"
        await _scan(findings, transport, moteus, options.scan_range)
        findings.stages_done.append(findings.stage)
        findings.stage = "reply loss"
        silent = sorted(set(expected) - set(findings.answering))
        if (findings.answering or silent) and options.queries > 0:
            await _measure_reply_loss(findings, transport, moteus, tools, silent, options.queries)
        findings.stages_done.append(findings.stage)
        findings.stage = "id check"
        if findings.answering and options.read_identity:
            await _check_ids(findings, transport, moteus)
        findings.stages_done.append(findings.stage)
        findings.stage = "config and identity"
        if findings.answering and (options.read_config or options.read_identity):
            await _read_boards(findings, transport, moteus, options)
        findings.stages_done.append(findings.stage)
        findings.stage = ""
    finally:
        transport.close()  # WHY: closed before the raw `can status` read opens the same tty


def _note_interruption(findings: BusFindings) -> None:
    """After an error or a timeout, say why each answering board's config and firmware are missing
    (otherwise they would read "no answer", which blames the board)."""

    why = findings.interruption()
    for board in findings.boards.values():
        if not board.answered:
            continue
        if board.config_state == "not read" and not board.config_note:
            board.config_note = f"{why}, before this board's config was read"
        if not board.git_hash and not board.identity_note:
            board.identity_note = f"{why}, before this board's firmware was read"


def check_bus(
    adapter: Adapter, options: DiagnoseOptions, seams: Seams, expected: list[int]
) -> BusFindings:
    """The gated bus check. Never raises: a block, a timeout or an error is part of the findings."""

    findings = BusFindings(stamp=seams.clock())
    tools = _driver_tools()
    port_holders = seams.port_holders or tools.config_probe.find_port_holders
    if options.passive:
        # the holder check reads /proc/*/fd: passive, and worth showing
        findings.port_holders = port_holders(adapter.by_id)
        return findings
    with bus_gate(adapter.by_id, options.bus_lock, port_holders) as gate:
        findings.gate = gate
        findings.port_holders = list(gate.holders) if gate.code == "PortBusy" else []
        if not gate.free:
            return findings
        try:
            moteus = seams.moteus if seams.moteus is not None else _load_moteus()
        except ImportError as error:
            findings.error = str(error)
            return findings
        try:
            asyncio.run(
                _bounded(
                    _active_checks(findings, adapter, moteus, tools, options, expected),
                    options.timeout_s,
                )
            )
        except (asyncio.TimeoutError, TimeoutError):
            findings.timed_out = True
        except Exception as error:  # noqa: BLE001 - a driver failure is a finding, not a crash
            findings.error = f"{type(error).__name__}: {error}"
        if findings.interrupted:
            _note_interruption(findings)
        # WHY last: the flags then describe the frames this check just sent (nobody ACKs =
        # error-passive).
        findings.can_status, findings.can_status_note = read_can_status(
            adapter.by_id, seams.open_serial or _open_pyserial
        )
        findings.stamp = seams.clock()
    return findings


# =========================================================================== findings -> records


def _int_or_none(value: Any) -> int | None:
    try:
        return None if value is None else int(value)
    except (TypeError, ValueError):
        return None


def _float_or_none(value: Any) -> float | None:
    try:
        number = None if value is None else float(value)
    except (TypeError, ValueError):
        return None
    return number if number is not None and math.isfinite(number) else None


def _mode_name(mode: int | None, tools: Any | None) -> str:
    # moteus_find_ids' MODE_NAMES: the names the rig's own id tool prints
    names = getattr(getattr(tools, "find_ids", None), "MODE_NAMES", {}) if tools else {}
    return "?" if mode is None else names.get(mode, f"mode {mode}")


def _mode_text(mode: int | None, tools: Any | None) -> str:
    return "?" if mode is None else f"{_mode_name(mode, tools)} ({mode})"


def _fault_text(fault: int | None) -> str:
    if fault is None:
        return "?"
    if fault == 0:
        return "0 (none)"
    return f"{fault} {FAULT_NAMES.get(fault, 'unknown code')}"


def _ids_text(ids: Iterable[int]) -> str:
    ids = sorted(ids)
    return ", ".join(str(can_id) for can_id in ids) if ids else "none"


def _can_state(can_status: Mapping[str, int]) -> str:
    if can_status.get("busoff"):
        return "bus-off"
    if can_status.get("err"):
        return "error-passive"
    if can_status.get("warn"):
        return "error-warning"
    return "error-active"


# ----- plain-words reasons: what to check, in Zach's terms, in the order to check it --------------

# STM32G4 FDCAN LEC codes that are errors on the wire itself (stuff, form, bit1, bit0, CRC).
SIGNAL_ERROR_CODES = {1, 2, 4, 5, 6}

NO_ACK_CHECKS = (
    "Motor supply on: the boards are powered from it, and the fdcanusb alone gets no ACK (are the "
    "boards' LEDs lit?)",
    "XT30 power splitter: every board's XT30 lead seated",
    "CAN cable from the fdcanusb into the JST splitter, seated at both ends",
    "CAN ground: the cable's ground connected between the fdcanusb and the boards",
)
# WHY this order: quickest first. The cable test and a USB replug take seconds; a swap needs a second adapter at
# hand; the meter needs the power off. The swap settled 28B3A25D: once 0607623A replaced it, boards answered (Zach,
# 2026-10-23: "I think the problem was the CAN adapter").
NOT_SENT_CHECKS = (
    "Unplug the CAN cable at the board end and run Check communication: if the adapter then reports "
    "error-passive (no ACK), the board or its cable holds the bus (CAN_H and CAN_L shorted together or to "
    "GND / V+, a miswired JST, a damaged transceiver)",
    "If it still sends nothing with the cable unplugged, it is the adapter: unplug and replug its USB",
    "Swap in another fdcanusb on this bus: if it sees boards, this adapter is dead (its transmitter never "
    "puts a frame on the wire)",
    "Power off, meter across CAN_H and CAN_L: about 60 ohm with both ends terminated, 120 ohm with one; "
    "near 0 ohm is a short",
)
WIRING_CHECKS = (
    "Termination: 120 ohm at each end of the bus (power off: about 60 ohm between CAN_H and CAN_L)",
    "JST splitter and every CAN lead seated, no loose or bent pin",
    "CAN_H and CAN_L not swapped on any lead",
    "CAN ground shared between the fdcanusb and every board",
)


def _outside_scan_checks(scanned: tuple[int, int] | None) -> list[str]:
    low, high = scanned or SCAN_RANGE
    return [
        f"A board may have an id outside {low}-{high}: run Check communication (it asks every id "
        "1-126)",
        "The boards' CAN bitrate or FD settings may differ from the adapter's (a board whose can "
        "config was changed)",
        "The boards' can_prefix may not be 0",
    ]


def _board_missing_checks(can_id: int, unexpected: Iterable[int]) -> list[str]:
    unexpected = sorted(unexpected)
    changed = (
        f"Its id may have changed: {_ids_text(unexpected)} answered and "
        f"{'is' if len(unexpected) == 1 else 'are'} not expected"
        if unexpected
        else "Its id may have changed: run Check communication (it asks every id 1-126)"
    )
    return [
        f"CAN {can_id}'s power: its XT30 lead on the power splitter (is its LED lit?)",
        f"CAN {can_id}'s CAN lead into the JST splitter",
        changed,
    ]


def _holder_checks(holders: Iterable[str]) -> list[str]:
    checks = []
    for holder in holders:
        pid, _, command = holder.partition(" ")
        if command == "tview":
            checks.append(f"tview (pid {pid}) has the port: close tview")
        else:
            checks.append(
                f"{command or '?'} (pid {pid}) has the port: let it finish, or stop it if it hangs "
                "(it may be mid-command)"
            )
    return checks


def _permission_checks(adapter: Adapter) -> list[str]:
    return [
        "The udev rule gives every user read-write on the fdcanusb: install it with "
        f"`{UDEV_RULE_FIX}`",
        "Replug the fdcanusb so the rule applies",
    ]


ID_COLLISION_CHECKS = (
    "A new moteus ships as CAN 1: unplug the new board's CAN lead (or its power) so one board "
    "answers that id",
    "Give the new board its own id with Change CAN id… while it is alone on the bus (or on another "
    "adapter)",
    "Join it to the bus again and run Check communication",
)
NO_TTY_CHECKS = (
    "The cdc_acm driver: `lsmod | grep cdc_acm`; load it with `sudo modprobe cdc_acm`",
    "Replug the fdcanusb (another USB port or cable if it stays like this)",
    "The kernel's view: `sudo dmesg | tail -n 30` right after plugging it in",
)


def _permission_denied(text: str) -> bool:
    return "PermissionError" in text or "Permission denied" in text or "Errno 13" in text


def _signal_errors(can_status: Mapping[str, int] | None) -> list[str]:
    """The adapter's last-error codes that are errors on the wire, by name."""

    if not can_status:
        return []
    return [
        f"{LAST_ERROR_CODES[can_status[key]]} ({key} {can_status[key]})"
        for key in ("lec", "dlec")
        if can_status.get(key) in SIGNAL_ERROR_CODES
    ]


def _bus_verdict(
    findings: BusFindings, expected: list[int], adapter: Adapter | None = None
) -> tuple[str, str, str, list[str]]:
    """``(level, code, message, what_to_check)`` for the bus, judged by the bus's own evidence
    (black-box rule)."""

    if findings.gate is None:
        return "unknown", "PassiveOnly", "passive run: the bus was not queried", []
    if not findings.gate.free:
        what = (
            _holder_checks(findings.gate.holders)
            if findings.gate.code == "PortBusy"
            else [
                f"An experiment holds the rack bus lock ({', '.join(findings.gate.holders) or '?'})"
                ": let it finish; this check runs again next period"
            ]
        )
        return "unknown", findings.gate.code, findings.gate.reason, what
    # WHY an error or a timeout at ANY stage makes the bus unknown: a stage that did not finish
    # measured nothing, and "ok" there would be green by accident (the contract's rule). What the
    # finished stages measured is still shown in the status's values.
    where = f" during the {findings.stage}" if findings.stage else ""
    if findings.error:
        if _permission_denied(findings.error):
            tty = adapter.tty if adapter else "the port"
            return (
                "error",
                "PortPermissionDenied",
                f"this user may not open {tty}: {findings.error}",
                _permission_checks(adapter) if adapter else [],
            )
        if findings.scanned is None:
            return (
                "unknown",
                "CheckFailed",
                f"the bus check failed{where} before it measured anything: {findings.error}",
                [],
            )
        return (
            "unknown",
            "CheckFailed",
            f"the bus check failed{where}: {findings.error}; what it measured before is shown",
            [],
        )
    if findings.timed_out:
        return (
            "unknown",
            "CheckTimedOut",
            f"the bus check ran out of time{where}; what it measured is shown",
            [],
        )
    status_line = findings.can_status
    answering = findings.answering
    if status_line and status_line.get("busoff"):
        return (
            "error",
            "CanBusOff",
            "the adapter's CAN controller is bus-off: it stopped transmitting after too many "
            "errors",
            [*WIRING_CHECKS, "Then unplug and replug the fdcanusb: it stays bus-off until reset"],
        )
    if not answering:
        if status_line and status_line.get("err"):
            return (
                "error",
                "CanErrorPassiveNoAck",
                "error-passive and no board answered: nobody ACKs this adapter's frames, so no "
                "powered board is electrically on this bus (motor supply off, or CAN_H/CAN_L not "
                "connected)",
                list(NO_ACK_CHECKS),
            )
        low, high = findings.scanned
        if status_line and status_line.get("dlec") == 7:
            # WHY: after the scan's frames the controller recorded neither a transfer (dlec 0) nor an ACK error
            # (dlec 3, then error-passive): its frames never reached the wire. Seen on 28B3A25D 2026-10-22: 8,192
            # broadcast queries left lec=7 dlec=7 err=0, while 272813EF reads dlec=0 after a good exchange.
            return (
                "error",
                "FramesNotSent",
                f"no board answered ids {low}-{high}, and this adapter's frames never reached the bus: its CAN "
                f"controller recorded no transfer and no error after the scan (lec {status_line.get('lec')}, "
                "dlec 7, error-active)",
                list(NOT_SENT_CHECKS),
            )
        if status_line:
            # WHY this means a node is there: each unACKed frame adds 8 to the transmit error
            # count, so a scan of 32 frames that nobody ACKs leaves the adapter error-passive.
            return (
                "error" if expected else "warn",
                "NoReplyButAcked",
                f"no board answered ids {low}-{high}"
                + (f" or the expected {_ids_text(expected)}" if expected else "")
                + ", yet the adapter is error-active: its frames are ACKed, so a powered CAN node "
                "is on this bus and does not answer these ids",
                _outside_scan_checks(findings.scanned),
            )
        if expected:
            return (
                "error",
                "NoBoardAnswered",
                f"none of the expected boards ({_ids_text(expected)}) answered",
                list(NO_ACK_CHECKS),
            )
        return (
            "warn",
            "NoBoardAnswered",
            f"no board answered ids {low}-{high}",
            list(NO_ACK_CHECKS),
        )
    signal = _signal_errors(status_line)
    trouble = bool(status_line and (status_line.get("err") or status_line.get("warn"))) or bool(
        findings.multi_miss_cycles
    )
    if trouble and signal:
        # WHY only with other trouble: a lone form error is in the healthy rack's own status line
        # (2026-10-21, lec=2 with every board answering), so a last-error code alone proves nothing
        return (
            "warn",
            "CanSignalErrors",
            f"{', '.join(signal)} on the wire while boards answer: the signal itself is being "
            "corrupted (termination or wiring), not one board",
            list(WIRING_CHECKS),
        )
    if status_line and status_line.get("err"):
        return (
            "warn",
            "CanErrorPassive",
            "error-passive while boards answer: the adapter's frames are being lost or retried",
            list(WIRING_CHECKS),
        )
    if status_line and status_line.get("warn"):
        return (
            "warn",
            "CanErrorWarning",
            "error-warning: the adapter's error counter passed 96",
            list(WIRING_CHECKS),
        )
    if findings.multi_miss_cycles:
        return (
            "warn",
            "ReplyLoss",
            f"{findings.multi_miss_cycles} of {findings.cycles} query cycles lost replies from "
            "several boards at once: the shared wire (termination, a stub, ground), not one board",
            list(WIRING_CHECKS),
        )
    state = _can_state(status_line) if status_line else "can status unread"
    clean = (
        f"{findings.clean_cycles}/{findings.cycles} query cycles clean"
        if findings.cycles
        else "no query cycles"
    )
    return (
        "ok",
        "",
        f"{len(answering)} board(s) answer ({_ids_text(answering)}); {clean}; {state}",
        [],
    )


def _hard_fault_verdict(fault: int) -> tuple[str, str, str]:
    meaning = FAULT_MEANING.get(fault, "a hard fault")
    return (
        "error",
        f"MoteusFault.{fault}",
        f"fault {fault} {FAULT_NAMES.get(fault, '')}: {meaning}; the board latched it and stays "
        "unpowered",
    )


def _node_what_to_check(
    code: str, board: BoardReading, findings: BusFindings, expected: Iterable[int]
) -> list[str]:
    if code != "BoardNotAnswering":
        return []
    if not findings.answering:
        return ["No board answers on this bus: fix the CAN bus first (see its row)"]
    unexpected = set(findings.answering) - set(expected)
    return _board_missing_checks(board.can_id, unexpected)


def _uuid_reads_text(answers: Iterable[str | None]) -> str:
    """``22fb62f0 x4, no reply x1`` in the order first seen."""

    counts: dict[str, int] = {}
    for answer in answers:
        shown = "no reply" if answer is None else (answer[:8] if answer else "no uuid registers")
        counts[shown] = counts.get(shown, 0) + 1
    return ", ".join(f"{shown} x{count}" for shown, count in counts.items()) or "none"


def _no_uuid_registers(board: BoardReading) -> bool:
    """The board answered its UUID-register reads, but with no UUID in any: older or unofficial firmware."""

    replies = [answer for answer in board.uuid_answers if answer is not None]
    return bool(replies) and not any(replies)


def _unofficial_build(board: BoardReading, releases: Mapping[str, str]) -> bool:
    """A firmware build the release cache does not know, while the cache does know releases."""

    return bool(board.git_hash and releases) and not any(
        board.git_hash.startswith(prefix) for prefix in releases
    )


def _id_verdict(
    board: BoardReading, findings: BusFindings, releases: Mapping[str, str] | None = None
) -> tuple[str, str, str, list[str]]:
    """``(level, code, message, what_to_check)`` of the id check: does one board answer this id?"""

    label = f"CAN {board.can_id}"
    answers = board.uuid_answers
    if not answers:
        if findings.interrupted:
            return "unknown", "IdCheckUnavailable", f"{findings.interruption()}: not checked", []
        return "unknown", "IdCheckUnavailable", f"{label}'s UUID was not read", []
    uuids = sorted({answer for answer in answers if answer})
    replies = [answer for answer in answers if answer is not None]
    if len(uuids) > 1:
        return (
            "error",
            "IdCollision",
            f"two boards answer {label}: {len(replies)} reads of its UUID registers carried "
            f"{len(uuids)} different UUIDs ({', '.join(uuid[:8] for uuid in uuids)})",
            list(ID_COLLISION_CHECKS),
        )
    if uuids and board.uuid and board.uuid not in uuids:
        return (
            "error",
            "IdCollision",
            f"two boards answer {label}: its UUID registers answered {uuids[0][:8]} but its "
            f"console answered {board.uuid[:8]}",
            list(ID_COLLISION_CHECKS),
        )
    lost = len(answers) - len(replies)
    others_lost = any(
        None in other.uuid_answers
        for can_id, other in findings.boards.items()
        if can_id != board.can_id
    )
    signal = _signal_errors(findings.can_status)
    if lost and signal and not others_lost:
        return (
            "warn",
            "PossibleIdCollision",
            f"{label} lost {lost} of {len(answers)} UUID reads while every other board answered "
            f"each one, and the adapter saw {', '.join(signal)} on the wire: two boards may share "
            "this id",
            list(ID_COLLISION_CHECKS),
        )
    if not replies:
        return (
            "unknown",
            "IdCheckUnavailable",
            f"{label} answered none of {len(answers)} UUID reads",
            [],
        )
    if not uuids:
        if _unofficial_build(board, releases or {}):
            # WHY a note, not unknown: its firmware check already says the one thing to do (Update
            # firmware…), and installing it is what makes this check possible; only this case changes
            return (
                "ok",
                "IdCheckUnavailable",
                f"not checked: build g{board.git_hash[:7]} has no UUID registers, so the id check cannot "
                "tell two boards apart until Update firmware… installs an official release",
                [],
            )
        return (
            "unknown",
            "IdCheckUnavailable",
            f"{label} answers without readable UUID registers (older firmware): the id check "
            "cannot tell two boards apart",
            [],
        )
    return (
        "ok",
        "",
        f"one board answers {label} (UUID {uuids[0][:8]}, {len(replies)}/{len(answers)} reads)",
        [],
    )


def _node_verdict(
    board: BoardReading, findings: BusFindings, last_seen: str, tools: Any | None
) -> tuple[str, str, str]:
    label = f"CAN {board.can_id}"
    if findings.gate is None:
        return "unknown", "PassiveOnly", "passive run: the board was not queried"
    if not findings.gate.free:
        return "unknown", findings.gate.code, findings.gate.reason
    if findings.scanned is None:
        if findings.timed_out:
            return (
                "unknown",
                "CheckTimedOut",
                "the bus check ran out of time before it reached this board",
            )
        return (
            "unknown",
            "CheckFailed",
            f"the bus check did not reach this board: {findings.error or 'no scan'}",
        )
    fault = board.fault or 0
    if findings.interrupted and "reply loss" not in findings.stages_done:
        # WHY: the scan's one answer is not this board's verdict; its re-asks or reply-loss queries
        # never ran. A latched hard fault it reported is still its own evidence.
        if board.answered and fault in HARD_FAULT_CODES:
            return _hard_fault_verdict(fault)
        if board.answered_scan:
            seen = (
                f"answered the id scan ({_mode_name(board.mode, tools)}, fault "
                f"{_fault_text(board.fault)})"
            )
        elif board.replies:
            seen = f"answered {board.replies} of {board.queries} queries by id"
        else:
            seen = "did not answer the id scan"
        return (
            "unknown",
            "CheckTimedOut" if findings.timed_out else "CheckFailed",
            f"{label} {seen}; {findings.interruption()}, before its reply-loss queries finished",
        )
    if not board.answered:
        seen = f"; last seen in rack inventory {last_seen}" if last_seen else ""
        asked = f" or any of {board.queries} queries" if board.queries else ""
        return "error", "BoardNotAnswering", f"{label} did not answer the id scan{asked}{seen}"
    if board.queries and not board.replies:
        return (
            "error",
            "BoardNotAnswering",
            f"{label} answered the id scan, then none of {board.queries} queries",
        )
    if fault in HARD_FAULT_CODES:
        return _hard_fault_verdict(fault)
    if board.mode == FAULT_MODE and fault == 0:
        return "error", "MoteusFault.Unknown", "mode fault (1) with no fault code"
    if fault and fault not in LIMITER_CODES:
        return (
            "warn",
            f"MoteusFault.{fault}",
            f"fault register reads {fault}, a code this driver does not know",
        )
    if board.queries and board.replies < board.queries:
        return (
            "warn",
            "ReplyLoss",
            f"answered {board.replies} of {board.queries} queries (longest gap "
            f"{board.longest_miss_run})",
        )
    replies = f"{board.replies}/{board.queries} replies" if board.queries else "answered the scan"
    return "ok", "", f"{_mode_name(board.mode, tools)}, no fault, {replies}"


def _config_limits(board: BoardReading) -> dict[str, float]:
    if board.config_state not in ("read", "partial"):
        return {}
    return {
        key: value
        for key, value in board.config.items()
        if isinstance(value, float) and math.isfinite(value)
    }


def _node_measurements(board: BoardReading, config: Mapping[str, float]) -> list[dict]:
    measured = []
    voltage_limits = (
        {"error_high": config["servo.max_voltage"]} if "servo.max_voltage" in config else {}
    )
    derate, fault = config.get("servo.derate_temperature"), config.get("servo.fault_temperature")
    margin = config.get("servo.temperature_margin")
    if derate is None and fault is not None and margin is not None:
        derate = fault - margin  # firmware 1.1.x: derating starts `temperature_margin` below the fault temperature
    temperature_limits = (
        {"warn_high": derate, "error_high": fault}
        if derate is not None and fault is not None and derate <= fault
        else {}
    )
    if board.voltage is not None:
        measured.append(measurement("voltage", board.voltage, "V", **voltage_limits))
    if board.temperature is not None:
        measured.append(measurement("temperature", board.temperature, "Cel", **temperature_limits))
    if board.queries:
        loss = 100.0 * (board.queries - board.replies) / board.queries
        measured.append(measurement("reply_loss", round(loss, 3), "%", warn_high=0.0))
        measured.append(measurement("replies", board.replies, "1"))
        measured.append(measurement("queries", board.queries, "1"))
    return measured


def _config_status_parts(board: BoardReading) -> tuple[list[tuple[str, str]], list[dict]]:
    values, measured = [("read", "conf get, read-only; id.id bracket")], []
    by_key = {key.moteus: key for key in CONFIG_KEYS}
    for moteus_key, value in board.config.items():
        key = by_key.get(moteus_key)
        name = key.name if key else moteus_key
        if isinstance(value, float) and math.isfinite(value):
            if key and key.domain in ("sign", "mode"):
                value = int(value)
            measured.append(measurement(name, value, key.unit if key else ""))
        elif isinstance(value, float):
            values.append((name, "nan (unset)"))
        elif value.startswith(NOT_ON_FIRMWARE):
            values.append((name, value))
        else:
            values.append((name, f"unread ({value})"))
    return values, measured


def _firmware_verdict(
    board: BoardReading, releases: Mapping[str, str]
) -> tuple[str, str, str, list[tuple[str, str]]]:
    if not board.git_hash:
        return (
            "unknown",
            "FirmwareUnread",
            f"firmware not read: {board.identity_note or 'no answer'}",
            [],
        )
    installed = next(
        (version for prefix, version in releases.items() if board.git_hash.startswith(prefix)), None
    )
    latest = max(releases.values(), key=_version_tuple) if releases else None
    values = [
        ("git_hash", board.git_hash),
        ("installed_version", installed or f"g{board.git_hash[:10]} (not a cached release)"),
    ]
    if latest:
        values.append(("latest_version", latest))
    if board.git_dirty:
        values.append(("git_dirty", "true"))
    if installed is None and latest is not None:
        # WHY one actionable warning, not "no update check" (unknown): a build the release cache does not know
        # is not an official release, and installing the latest official one is the fix; on the rack
        # (2026-10-23, 0607623A CAN 1, g2af62ba720) it also had no UUID registers, so the id check could not
        # run either, and two UNKNOWNs at the top of the page said less than this one line
        uuidless = _no_uuid_registers(board)
        message = (
            f"installed build g{board.git_hash[:7]} is not an official release; {latest} is the latest "
            "official: Update firmware… "
            + ("also enables the duplicate-id check" if uuidless else "installs it")
        )
        values.append(
            (
                "what_to_check",
                _numbered(
                    [
                        f"Update firmware… installs {latest}, the latest official release"
                        + (
                            " (this build has no UUID registers, so the duplicate-id check "
                            "cannot run until then)"
                            if uuidless
                            else ""
                        ),
                        "If this build should be official, run Check firmware: it refreshes the "
                        "release cache, then this check reads again",
                    ]
                ),
            )
        )
        return "warn", "UpdateAvailable", message, values
    if installed is None or latest is None:
        why = (
            "the firmware cache has no releases"
            if latest is None
            else "this build is not in the release cache"
        )
        return (
            "unknown",
            "UpdateCheckUnavailable",
            f"installed g{board.git_hash[:10]}; no update check: {why}",
            values,
        )
    if _version_tuple(installed) < _version_tuple(latest):
        return (
            "warn",
            "UpdateAvailable",
            f"firmware {installed} installed, {latest} available",
            values,
        )
    return "ok", "", f"firmware {installed} (latest)", values


# robotparts part ids (frozen by the RobotParts agent, 2026-10-22), by the family and hardware
# revision the board's own firmware reports. WHY these numbers: moteus fw/moteus_hw.h "moteus-c1 -
# family 2" (one hardware version so far), and moteus_hw.cc's family-0 silk table "r4.11 - 8".
# Anything else is not guessed: no model_id.
MODEL_IDS = {(2, None): "mjbots-moteus-c1", (0, 8): "mjbots-moteus-r4-11"}
# WHY a name from the same table: the firmware's `model` field is 0 on a c1, so "moteus (model 0)" was the row label
# Zach saw live (2026-10-22); he names them "Moteus c1".
MODEL_NAMES = {(2, None): "moteus-c1", (0, 8): "moteus-r4.11"}
FDCANUSB_MODEL_ID = "mjbots-fdcanusb"
# A wired motor's row name: robotparts id -> (brand, model) as robotparts states them (tests/test_diagnostics_rows_settings.py
# checks each against robotparts' catalog). WHY a table and not a robotparts lookup at run time: robotparts is not a dependency
# of the driver (it loads the driver, never the reverse), and its two catalogs spell one motor under two ids (bam_fb_v2's
# steadywin-gim4305-10 is the datasheet id of catalog part aifitlab-8541438771336). WHY (2026-12-10): the five-bar's motor rows
# read "motor aifitlab-8541438771336". Anything else keeps its id as its name.
MOTOR_NAMES: dict[str, tuple[str, str | None]] = {
    "aifitlab-8541438771336": ("SteadyWin", "GIM4305-10"),
    "steadywin-gim4305-10": ("SteadyWin", "GIM4305-10"),
    "jmc-60asm400-5-1024c": ("JMC", "60ASM400-5-1024C"),
    "jmc-60asm200-5-1024c": ("JMC", "60ASM200-5-1024C"),
    # WHY model None (2026-12-11, one-DOF rack CAN 15): robotparts states brand SteadyWin, model None ("nothing on the motor says
    # which GIM it is"; seller asked 2026-11-16). Its row says that in words (UNIDENTIFIED_MOTOR_NAMES) and its identity carries
    # no model: a made-up one would read as fact. Reading its label settles it: then robotparts renames the part and this line goes.
    "steadywin-gim-unidentified": ("SteadyWin", None),
}
# A motor robotparts knows only by family: its row name, said honestly.
UNIDENTIFIED_MOTOR_NAMES = {"steadywin-gim-unidentified": "SteadyWin GIM motor (model unidentified)"}


def motor_name(part_id: str) -> str:
    """``"<brand> <model>"`` of a motor robotparts names (MOTOR_NAMES); "" for any other id."""

    known = MOTOR_NAMES.get(part_id)
    return " ".join(item for item in known if item) if known else ""


def board_model_id(family: int | None, hw_rev: int | None) -> str:
    """The robotparts id of a moteus board from its reported family / hwrev; "" if unknown."""

    if family is None:
        return ""
    return MODEL_IDS.get((family, None)) or MODEL_IDS.get((family, hw_rev), "")


def _node_identity(board: BoardReading, releases: Mapping[str, str]) -> tuple[str, dict[str, str]]:
    identity = {"manufacturer": "mjbots"}
    known = MODEL_NAMES.get((board.family, None)) or MODEL_NAMES.get((board.family, board.hw_rev))
    if known:
        identity["model"] = known
    elif board.model:
        identity["model"] = f"moteus (model {board.model})"
    if board.family is not None:
        identity["hw_version"] = f"family {board.family} hwrev {board.hw_rev}"
    model_id = board_model_id(board.family, board.hw_rev)
    if model_id:
        identity["model_id"] = model_id
    if board.serial_number:
        identity["serial_number"] = board.serial_number
    if board.git_hash:
        identity["sw_version"] = next(
            (version for prefix, version in releases.items() if board.git_hash.startswith(prefix)),
            f"g{board.git_hash[:10]}",
        )
    # WHY the uuid first: it is what moteus itself addresses a board by, and no two boards share it.
    hardware_id = (
        f"moteus:{board.uuid}"
        if board.uuid
        else (f"moteus:sn:{board.serial_number}" if board.serial_number else "")
    )
    return hardware_id, identity if len(identity) > 1 else {}


def build_records(
    adapter: Adapter,
    findings: BusFindings,
    options: DiagnoseOptions,
    *,
    expected: list[int],
    last_known: Mapping[int, Mapping[str, Any]],
    last_known_stamp: str,
    releases: Mapping[str, str],
    tools: Any | None,
    seams: Seams | None = None,
    expected_by: str = "",
    wired: Mapping[int, tuple[str, str]] | None = None,
) -> list[dict]:
    seams = seams or Seams()
    wired = wired or {}
    root = options.path_root or f"fdcanusb-{adapter.serial}"
    bus_path = f"{root}/can"
    common = {"stamp": findings.stamp, "expected_period_s": options.expected_period_s}
    records = [
        entity(
            path=root,
            name=adapter.name,
            kind="device",
            hardware_id=adapter.hardware_id,
            identity=_adapter_identity(adapter),
            actions=[ACTIONS[name] for name in DEVICE_ACTIONS],
            icon="adapter",
        )
    ]
    if adapter.by_id is None:
        usb_port = usb_adapter_without_tty(adapter.serial, seams.sysfs_root)
        if usb_port:
            records.append(
                status(
                    level="error",
                    name=f"{adapter.name}: usb",
                    path=root,
                    code="AdapterNoTty",
                    hardware_id=adapter.hardware_id,
                    message=(
                        f"the fdcanusb {adapter.serial} is on USB {usb_port} but has no serial "
                        "port: the kernel's cdc_acm driver did not take it"
                    ),
                    values=[
                        ("usb_port", usb_port),
                        ("what_to_check", _numbered(NO_TTY_CHECKS)),
                    ],
                    **common,
                )
            )
            records.append(setup_status(adapter, root, seams, common))
            return records
        records.append(
            status(
                level="unknown",
                name=f"{adapter.name}: usb",
                path=root,
                code="AdapterNotFound",
                hardware_id=adapter.hardware_id,
                message=(
                    f"no {BY_ID_GLOB} with serial {adapter.serial}: unplugged, or not this adapter"
                ),
                **common,
            )
        )
        return records
    records.append(entity(path=bus_path, name="CAN bus", kind="bus", part_of=root, icon="bus"))
    board_ids = sorted(set(findings.answering) | set(expected))
    nodes = {}
    for can_id in board_ids:
        board = findings.boards.get(can_id) or BoardReading(can_id)
        hardware_id, identity = _node_identity(board, releases)
        nodes[can_id] = (board, hardware_id)
        records.append(
            entity(
                path=f"{bus_path}/{can_id}",
                name=f"CAN {can_id}",
                kind="node",
                via=bus_path,
                hardware_id=hardware_id,
                identity=identity,
                actions=[ACTIONS[name] for name in NODE_ACTIONS],
                icon="servo",
            )
        )

    # ----- the adapter: USB presence (passive) and whether it answered its own status line -----
    level, code, message = "ok", "", f"on USB {adapter.usb_port or '?'} as {adapter.tty}"
    speed = adapter.usb.get("speed")
    if speed:
        message += f" at {speed} Mbit/s"
    adapter_checks: list[str] = []
    if findings.can_status is not None:
        message += "; answers can status"
    elif findings.can_status_note.startswith("open failed") and _permission_denied(
        findings.can_status_note
    ):
        level, code, message = (
            "error",
            "PortPermissionDenied",
            f"{message}; this user may not open it ({findings.can_status_note})",
        )
        adapter_checks = _permission_checks(adapter)
    elif findings.can_status_note.startswith("open failed"):
        level, code, message = (
            "unknown",
            "AdapterOpenFailed",
            f"{message}; {findings.can_status_note}",
        )
    elif findings.can_status_note:  # asked, and no status line came back
        level, code, message = (
            "warn",
            "AdapterNoStatusReply",
            f"{message}; {findings.can_status_note}",
        )
    values = [
        ("by_id", adapter.by_id),
        ("tty", adapter.tty or "?"),
        ("usb_port", adapter.usb_port or "?"),
    ]
    if findings.port_holders is not None:
        values.append(("port_holders", ", ".join(findings.port_holders) or "none"))
    if speed:
        values.append(("usb_speed", f"{speed} Mbit/s"))
    if adapter.usb.get("bcdDevice"):
        values.append(("usb_bcd_device", adapter.usb["bcdDevice"]))
    if adapter_checks:
        values.append(("what_to_check", _numbered(adapter_checks)))
    records.append(
        status(
            level=level,
            name=f"{adapter.name}: usb",
            path=root,
            code=code,
            message=message,
            hardware_id=adapter.hardware_id,
            values=values,
            mode="operational",
            **common,
        )
    )
    records.append(setup_status(adapter, root, seams, common))

    # ----- the bus -----
    level, code, message, bus_checks = _bus_verdict(findings, expected, adapter)
    values = [("expected_ids", _ids_text(expected))]
    if expected_by:
        values.append(("expected_by", expected_by))
    if bus_checks:
        values.append(("what_to_check", _numbered(bus_checks)))
    measured = []
    if findings.scanned:
        values += [
            (
                "scanned_ids",
                f"{findings.scanned[0]}-{findings.scanned[1]} (addressed queries, no broadcast)",
            ),
            ("answering_ids", _ids_text(findings.answering)),
        ]
        measured.append(measurement("boards_answering", len(findings.answering), "1"))
    if findings.cycles:
        measured += [
            measurement("query_cycles", findings.cycles, "1"),
            measurement("clean_cycles", findings.clean_cycles, "1"),
            measurement("multi_miss_cycles", findings.multi_miss_cycles, "1", warn_high=0),
            measurement(
                "cycle_time_avg", round(sum(findings.cycle_ms) / len(findings.cycle_ms), 3), "ms"
            ),
            measurement("cycle_time_max", round(max(findings.cycle_ms), 3), "ms"),
        ]
    if findings.can_status is not None:
        flags = findings.can_status
        values += [("can_state", _can_state(flags)), ("can_status", findings.can_status_note)]
        measured += [
            measurement("error_passive", bool(flags.get("err")), "1"),
            measurement("error_warning", bool(flags.get("warn")), "1"),
            measurement("bus_off", bool(flags.get("busoff")), "1"),
        ]
        for key, name in (("lec", "last_error"), ("dlec", "data_phase_last_error")):
            if key in flags:
                values.append(
                    (name, f"{LAST_ERROR_CODES.get(flags[key], '?')} ({key} {flags[key]})")
                )
        if "tdc" in flags:
            measured.append(measurement("tdc", flags["tdc"], "1"))
    elif findings.gate is not None and findings.gate.free:
        values.append(("can_status", f"unread: {findings.can_status_note}"))
    if findings.error:
        values.append(("error", findings.error))
    if findings.interrupted:
        values.append(("stages_done", ", ".join(findings.stages_done) or "none"))
        if findings.stage:
            values.append(("interrupted_in", findings.stage))
    records.append(
        status(
            level=level,
            name=f"{adapter.name}: CAN bus",
            path=bus_path,
            code=code,
            message=message,
            hardware_id=adapter.hardware_id,
            values=values,
            measurements=measured,
            **common,
        )
    )

    # ----- each board -----
    for can_id, (board, hardware_id) in nodes.items():
        path = f"{bus_path}/{can_id}"
        prefix = f"{adapter.name} CAN {can_id}"
        level, code, message = _node_verdict(
            board, findings, last_known_stamp if can_id in last_known else "", tools
        )
        values = []
        if code == "BoardNotAnswering" and options.expected_nodes is not None and can_id in options.expected_nodes:
            # WHY said in its own words: the person listed it in the expected setup, so a silent board is
            # theirs to look for, not a guess from an old inventory snapshot
            host = options.expected_by or "io-diagnostics expected setup"
            message += f"; expected by {host}"
            values.append(("expected_by", host))
        elif code == "BoardNotAnswering" and can_id in wired:
            # WHY the folder and its citation: the deployment wrote this board down as wired here, and says from what record
            folder_name, citation = wired[can_id]
            by = f"hardware folder {folder_name}" + (f" ({citation})" if citation else "")
            message += f"; expected by {by}"
            values.append(("expected_by", by))
        if board.answered:
            values += [("mode", _mode_text(board.mode, tools)), ("fault", _fault_text(board.fault))]
            if board.fault in LIMITER_CODES:
                # WHY not a fault: 96-105 say a control mode is being limited (register 15 = 102 is
                # the torque cap)
                values.append(("limiter", _fault_text(board.fault)))
        node_checks = _node_what_to_check(code, board, findings, expected)
        if node_checks:
            values.append(("what_to_check", _numbered(node_checks)))
        config = _config_limits(board)
        measured = _node_measurements(board, config)
        known = last_known.get(can_id)
        if known and not board.answered:
            values.append(("last_known", f"rack inventory {last_known_stamp}"))
            for key in ("mode", "fault"):
                if key in known:
                    values.append((f"last_known_{key}", str(known[key])))
            voltage = _float_or_none(known.get("voltage"))
            if voltage is not None:
                measured.append(
                    measurement(
                        "last_known_voltage", voltage, "V", stamp=_stamp_of(last_known_stamp)
                    )
                )
        mode = None
        if board.answered:
            mode = "initialization" if board.mode in INITIALIZING_MODES else "operational"
        records.append(
            status(
                level=level,
                name=f"{prefix}: servo",
                path=path,
                code=code,
                message=message,
                hardware_id=hardware_id,
                values=values,
                measurements=measured,
                mode=mode,
                **common,
            )
        )
        if (
            board.answered
            and options.read_identity
            and findings.gate is not None
            and findings.gate.free
        ):
            level, code, message, id_checks = _id_verdict(board, findings, releases)
            values = [("uuid_reads", _uuid_reads_text(board.uuid_answers))]
            if id_checks:
                values.append(("what_to_check", _numbered(id_checks)))
            records.append(
                status(
                    level=level,
                    name=f"{prefix}: id",
                    path=path,
                    code=code,
                    message=message,
                    hardware_id=hardware_id,
                    values=values,
                    **common,
                )
            )
        if (
            board.answered
            and options.read_config
            and findings.gate is not None
            and findings.gate.free
        ):
            records.append(_config_status(board, path, prefix, hardware_id, common))
        if (
            board.answered
            and options.read_identity
            and findings.gate is not None
            and findings.gate.free
        ):
            level, code, message, values = _firmware_verdict(board, releases)
            if board.uuid:
                values.append(("uuid", board.uuid))
            if board.serial_number:
                values.append(("serial_number", board.serial_number))
            records.append(
                status(
                    level=level,
                    name=f"{prefix}: firmware",
                    path=path,
                    code=code,
                    message=message,
                    hardware_id=hardware_id,
                    values=values,
                    **common,
                )
            )
    folders = hardware_folders_of(options.hardware_folder)
    joints: dict[int, Any] = {}
    for folder in folders:
        found, folder_problem = hardware_joints(folder, adapter.serial)
        if folder_problem:
            records.append(
                status(
                    level="warn",
                    # WHY the folder's name only when there are several: one folder keeps the name its warning always had
                    name=f"{adapter.name}: hardware folder" + (f" {folder.name}" if len(folders) > 1 else ""),
                    path=root,
                    code="HardwareFolderUnreadable",
                    hardware_id=adapter.hardware_id,
                    message=folder_problem,
                    **common,
                )
            )
        found = {can_id: spec for can_id, spec in found.items() if can_id not in joints}  # the first folder to name a board wins
        checks, found = folder_uuid_checks(found, {can_id: nodes[can_id][0] for can_id in board_ids}, adapter.name, bus_path)
        records += [status(**check, **common) for check in checks]
        if not found:
            continue
        joints.update(found)
        declared_by = str(folder)
        # WHY only when this adapter has a joint of the folder it belongs to: another adapter's run never imports the description
        described, description_problem = (
            description_parts(options.description_parts, options.description_path)
            if options.description_parts and options.description_for in ("", folder.name) else ((), "")
        )
        records += motor_entities(bus_path, board_ids, found, declared_by)
        joint_records = joint_entities(bus_path, board_ids, found, declared_by, described, adapter_path=root)
        records += joint_records
        for joint in joint_records if description_problem else ():
            records.append(
                status(
                    level="warn",
                    name=f"{joint['name']}: robot description",
                    path=joint["path"],
                    code="DescriptionPartsUnreadable",
                    message=description_problem,
                    **common,
                )
            )
    records += servo_readings(bus_path, [nodes[can_id][0] for can_id in board_ids], joints, common)
    records += can_bus_reading(root, adapter, findings, common)
    return records


# ================================================================ the servo contract page (RobotDx)
# io-diagnostics docs/contract-pages.md: describe declares robot_models' SERVO page as JSON; diagnose adds one `reading` per
# board, a robot_msgs ServoState. RobotDx's one renderer draws it; nothing there knows moteus.

PAGE_SCHEMA = "contract-page/0"
SERVO_PAGE_KEY = "servo"  # robot_models SERVO.key: the page a board's reading names
CAN_BUS_PAGE_KEY = "can_bus"  # robot_models CAN_BUS.key: the page the adapter's reading names


def _snake(name: str) -> str:
    return re.sub(r"(?<!^)(?=[A-Z])", "_", name).lower()


def _message_fields(kind: Any) -> list[dict]:
    """Every field of a message type as a form row (``header`` left out: a stamp is not something a person sets)."""

    import typing  # noqa: PLC0415

    if kind is None or not dataclasses.is_dataclass(kind):
        return []
    hints = typing.get_type_hints(kind)

    def type_name(annotation: Any) -> str:
        args = [arg for arg in typing.get_args(annotation) if arg is not type(None)]
        if typing.get_origin(annotation) is tuple:
            return f"tuple[{type_name(args[0])}]" if args else "tuple"
        if args and len(args) == 1 and typing.get_origin(annotation) is not None:
            return type_name(args[0])
        if getattr(annotation, "__module__", "") == "numpy" and getattr(annotation, "__name__", "") == "ndarray":
            return "array"
        return getattr(annotation, "__name__", str(annotation))

    return [
        {"path": spec.name, "unit": "", "label": spec.name.replace("_", " "), "type": type_name(hints[spec.name])}
        for spec in dataclasses.fields(kind)
        if spec.name != "header"
    ]


def page_json(page: Any, contract: Any) -> dict:
    """A robot_models page as ``contract-page/0`` JSON; a form that names no fields lists its contract type's fields
    (``"generated": true``).

    WHY a local copy (2026-12-10): the one encoding lives in driver_computer (``driver_computer.pages.page_json``), which this
    driver must not depend on, and robot_models 0.7.0 has no serializer yet. driver_computer's pages.py already proposes the
    move: put ``page_json`` and ``plain`` beside ``page_problems`` in ``robot_models.interfaces.page``, then delete this and
    import that. Same output shape, field for field."""

    sources = {"state": contract.read_type, "command": contract.command_type, "settings": contract.settings_type}

    def panel_json(panel: Any) -> dict:
        kind = _snake(type(panel).__name__)
        out: dict[str, Any] = {"kind": kind, "title": panel.title, "source": panel.source, "side_effect": panel.side_effect}
        if hasattr(panel, "fields"):
            out["fields"] = [{"path": item.path, "unit": item.unit, "label": item.label} for item in panel.fields]
            if kind in ("settings_form", "command_form") and not panel.fields:
                out["fields"] = _message_fields(sources.get(panel.source))
                out["generated"] = True
        if kind == "stream":
            out.update(field=panel.field, show=panel.show)
        if kind == "link":
            out.update(field=panel.field, to=panel.to)
        if kind == "custom":
            out["plugin"] = panel.plugin
        return out

    return {
        "schema": PAGE_SCHEMA,
        "title": page.title,
        "sections": [
            {"title": section.title, "panels": [panel_json(panel) for panel in section.panels]}
            for section in page.sections
        ],
    }


def servo_pages() -> dict[str, dict]:
    """``{"servo": <SERVO's page>, "can_bus": <CAN_BUS's page>}`` as JSON: what describe declares as ``pages`` (each board is a
    servo, the adapter a can_bus)."""

    from robot_models.interfaces import CAN_BUS, SERVO  # noqa: PLC0415 - robot_models is heavy; describe alone pays for it

    return {SERVO.key: page_json(SERVO.page, SERVO), CAN_BUS.key: page_json(CAN_BUS.page, CAN_BUS)}


# ================================================================ the conveyor contract page (RobotDx)
# A board that drives a belt is two parts in RobotDx (io-diagnostics record 0.2 addendum, docs/peps/0006: "a sub-part is
# a Part with its own contract, its own entity and its own reading"): the board (servo page, unchanged: mode, fault,
# temperature, voltage in board units) and, reached via it, the conveyor (robot_models' CONVEYOR: travel m, speed m/s,
# drive force N), the same JointState driver_moteus.conveyor.ConveyorPart reads.

CONVEYOR_PAGE_KEY = "conveyor"  # robot_models CONVEYOR.key
# WHY 0.15708 m: the cell's belt (driver_moteus.conveyor.CELL_BELT, hyper_rgb belt_config.workstation.json: a 50 mm roller
# on the output shaft, pi x 50 mm per revolution). Kept as a number so describe/diagnose never import the conveyor part.
CONVEYOR_M_PER_REV = math.pi * 0.050


def conveyor_page() -> Any:
    """robot_models' page vocabulary for the CONVEYOR contract (State / Command / Settings).

    WHY declared here: robot_models' CONVEYOR has no page yet (0.9.x: ``CONVEYOR.page is None``) and robot_models/interfaces
    is another lane's tonight. Upstream it as ``CONVEYOR_PAGE`` in robot_models ``interfaces/pages.py``, then import that."""

    from robot_models.interfaces.page import CommandForm, Field, Page, Plot, Section, SettingsForm, Values  # noqa: PLC0415

    travel, speed, force = Field("position", "m", "travel"), Field("velocity", "m/s", "speed"), Field("effort", "N", "drive force")
    return Page("Conveyor", (
        Section("State", (
            Plot(title="Belt", fields=(travel, speed)),
            Plot(title="Drive", fields=(force,)),
            Values(title="Now", fields=(travel, speed, force, Field("header.stamp", "s", "stamp"))),
        )),
        Section("Command", (CommandForm(title="Send a speed"),)),
        Section("Settings", (SettingsForm(title="Settings"),)),
    ))


def conveyor_pages() -> dict[str, dict]:
    """``{"conveyor": <the conveyor page>}`` as JSON, beside ``servo_pages()`` in describe's ``pages``."""

    from robot_models.interfaces import CONVEYOR  # noqa: PLC0415

    return {CONVEYOR.key: page_json(conveyor_page(), CONVEYOR)}


def conveyor_specs(specs: Iterable[str]) -> list[tuple[str, int, float]]:
    """``[(adapter serial or "", CAN id, belt metres per output revolution)]`` from ``--conveyor [ADAPTER:]ID[=M_PER_REV]``.

    WHY an adapter (Milestone 1, 2026-12-10): the belt's board is CAN 51, outside the periodic scan (CAN 1-32), so diagnose
    must ask 51 by name, and only on the adapter the belt hangs on: on any other bus an expected 51 would read as a missing
    board. ``12038DC8:51`` = CAN 51 on the fdcanusb with serial 12038DC8."""

    out: list[tuple[str, int, float]] = []
    for spec in specs or ():
        head, _, scale = str(spec).partition("=")
        adapter, _, can_id = head.rpartition(":")
        if not can_id.strip().isdigit():
            raise ValueError(f"--conveyor {spec!r}: expected [ADAPTER:]ID[=M_PER_REV], ID a CAN id")
        value = float(scale) if scale else CONVEYOR_M_PER_REV
        if not math.isfinite(value) or value == 0.0:
            raise ValueError(f"--conveyor {spec!r}: metres per revolution must be finite and not 0")
        out.append((adapter.strip(), int(can_id), value))
    return out


def conveyor_ids(specs: Iterable[str], adapter_serial: str | None = None) -> dict[int, float]:
    """``{CAN id: belt metres per output revolution}`` from ``--conveyor`` values: every one, or with ``adapter_serial``
    the ones on that adapter (named by its serial, or bare)."""

    return {can_id: scale for adapter, can_id, scale in conveyor_specs(specs)
            if adapter_serial is None or not adapter or adapter.lower() == adapter_serial.lower()}


def conveyor_probe_ids(specs: Iterable[str], adapter_serial: str, adapters_present: int) -> set[int]:
    """The conveyor boards diagnose asks by name on this adapter (beside the scan): each ``ADAPTER:ID`` naming it, and a
    bare ``ID`` only when this is the machine's only adapter (with several, a bare id is ambiguous: no probe, as before)."""

    return {can_id for adapter, can_id, _ in conveyor_specs(specs)
            if (adapter and adapter.lower() == adapter_serial.lower()) or (not adapter and adapters_present == 1)}


def conveyor_readings(records: list[dict], options: DiagnoseOptions, adapter_serial: str | None = None) -> list[dict]:
    """For each board ``options.conveyors`` names that has a servo reading this run: the conveyor entity reached via the
    board (``<board>/conveyor``) and its reading, a robot_msgs JointState in belt units derived from the servo reading's
    values (no extra frame, no write). Output rev -> m: x m_per_rev; N.m -> N: / (m_per_rev / 2 pi)."""

    belts = conveyor_ids(options.conveyors, adapter_serial)
    out: list[dict] = []
    for record in records:
        if record.get("record") != "reading" or record.get("page") != SERVO_PAGE_KEY:
            continue
        board_path = record["path"]
        can_id = int(board_path.rsplit("/", 1)[-1])
        if can_id not in belts:
            continue
        per_rad = belts[can_id] / (2.0 * math.pi)
        value = record["value"]

        def scaled(values: Any, factor: float) -> list[Any] | None:
            if values is None:
                return None
            return [None if item is None else item * factor for item in values]

        fault = (value.get("fault") or [None])[0]
        state = {
            "name": [f"can{can_id}_conveyor"],
            "position": scaled(value.get("position"), per_rad) or [None],
            "velocity": scaled(value.get("velocity"), per_rad),
            "effort": scaled(value.get("effort"), 1.0 / per_rad),  # the belt force carries the belt's sign
            "header": {**value.get("header", {}), "meta": {"fault": str(fault), "m_per_rev": f"{belts[can_id]:.9g}"}},
        }
        path = f"{board_path}/conveyor"
        out.append(entity(path=path, name=f"conveyor (CAN {can_id})", kind="part", via=board_path))
        reading = dict(record, path=path, page=CONVEYOR_PAGE_KEY, value=state)
        out.append(reading)
    return out


def _json_number(value: Any) -> Any:
    """A message's value as plain JSON: arrays to lists, NaN to None (as driver_computer.pages.plain)."""

    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        return {spec.name: _json_number(getattr(value, spec.name)) for spec in dataclasses.fields(value)}
    if hasattr(value, "tolist"):
        return _json_number(value.tolist())
    if isinstance(value, (list, tuple)):
        return [_json_number(item) for item in value]
    if isinstance(value, Mapping):
        return {str(key): _json_number(item) for key, item in value.items()}
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    return value


def servo_state_of(board: BoardReading, joint: str, stamp: float) -> Any:
    """The board's latest query reply as a robot_msgs ServoState of one servo named ``joint``, in SI: moteus's output
    revolutions -> rad, rev/s -> rad/s, N.m as is; °C and V as the contract types them. An unmeasured field is None (the
    position, which ServoState requires, is NaN: unknown, never 0)."""

    from robot_msgs.control import ServoState  # noqa: PLC0415
    from robot_msgs.std import Header  # noqa: PLC0415

    def one(value: float | None, scale: float = 1.0) -> list[float] | None:
        return None if value is None else [value * scale]

    turn = 2.0 * math.pi
    return ServoState(
        name=(joint,),
        position=one(board.position_rev, turn) or [math.nan],
        velocity=one(board.velocity_rev_s, turn),
        effort=one(board.torque_nm),
        temperature=one(board.temperature),
        voltage=one(board.voltage),
        fault=None if board.fault is None else [board.fault],
        header=Header(stamp=stamp),
    )


def servo_readings(
    bus_path: str, boards: Iterable[BoardReading], joints: Mapping[int, Any], common: Mapping[str, Any]
) -> list[dict]:
    """One ``reading`` per board that answered this run: its ServoState, drawn with the servo page. A board that did not
    answer has nothing to show (its row and its statuses say why). WHY no level here: a reading makes no health claim; the
    board's ``servo`` status stays the verdict."""

    out = []
    for board in boards:
        if not board.answered:
            continue
        spec = joints.get(board.can_id)
        joint = spec.name if spec is not None else f"can{board.can_id}"
        value = _json_number(servo_state_of(board, joint, common["stamp"]))
        record = {"schema": SCHEMA, "record": "reading", "path": f"{bus_path}/{board.can_id}", "page": SERVO_PAGE_KEY,
                  "stamp": common["stamp"], "expected_period_s": common.get("expected_period_s"), "source": SOURCE,
                  "value": value}
        # WHY sources (io-diagnostics record 0.2 addendum, Reading.sources): the page's Settings form reads its "settings"
        # source; without it the form listed the ServoSettings fields with their types and no value
        sources = {}
        if board.config_state in ("read", "partial"):
            sources["settings"] = servo_settings_of(board.config)
        if spec is not None:
            # WHY a page source and not a ServoState field: robot_msgs ServoState has no sign; the board page reads which way its
            # joint turns (and how that is known) from the folder, beside the state (io-diagnostics record 0.2, Reading.sources)
            sign = joint_sign(spec)
            sources["joint"] = {"name": spec.name, "sign": sign["value"], "sign_provenance": sign["provenance"],
                                "sign_source": sign["source"]}
        if sources:
            record["sources"] = sources
        out.append({key: item for key, item in record.items() if item is not None})
    return out


def servo_settings_of(config: Mapping[str, Any]) -> dict[str, float | None]:
    """The board's robot_msgs ``ServoSettings`` (without its header) from the config values this run read, as plain JSON:
    ``max_effort`` N.m = ``servo.max_current_A`` x Kt / ``rotor_to_output_ratio`` (Kt = the firmware's TORQUE_FACTOR / Kv, its
    default at Kv 0), ``max_velocity`` rad/s = ``servo.max_velocity`` (output rev/s) x 2 pi, ``watchdog_timeout`` s =
    ``servo.default_timeout_s``: the rules of ``messages.servo_settings`` and ``part.Servo.board_settings``. A setting whose key
    the board did not answer (or answered nan, unset) is None: shown unread, never made up."""

    def number(key: str) -> float | None:
        value = config.get(key)
        return float(value) if isinstance(value, (int, float)) and math.isfinite(value) else None

    current, kv, ratio = number("servo.max_current_A"), number("motor.Kv"), number("motor_position.rotor_to_output_ratio")
    effort = None
    if current is not None and kv is not None and ratio:
        kt = fw.TORQUE_FACTOR / kv if kv != 0.0 else fw.DEFAULT_TORQUE_CONSTANT
        effort = current * kt / ratio
    velocity = number("servo.max_velocity")
    return {"max_effort": effort, "max_velocity": None if velocity is None else velocity * 2.0 * math.pi,
            "watchdog_timeout": number("servo.default_timeout_s")}


# ================================================================ the deployment's hardware folder (wired parts)


def hardware_folders_of(value: Path | Iterable[Path] | None) -> tuple[Path, ...]:
    """The ``--hardware-folder`` option as a tuple: none, one (a Path, as it always was) or several (the flag repeated: one
    folder per deployment whose boards may be plugged in here, e.g. the pendulum and the five-bar arm)."""

    if value is None:
        return ()
    if isinstance(value, (str, Path)):
        return (Path(value),)
    return tuple(Path(item) for item in value)


def hardware_joints(folder: Path | None, adapter_serial: str) -> tuple[dict[int, Any], str]:
    """``({CAN id: ComponentSpec}, problem)`` for the joints a robot_msgs hardware folder puts on THIS adapter's bus
    (``bus = "fdcanusb:<serial>"``); ``({}, "")`` without a folder or for another adapter's. A folder that does not load
    (missing, stale lock) is ``({}, "<why>")``: a warning on the adapter, never a crash.

    WHY a new source beside discovery (io-diagnostics PEP 0007): a motor has no driver of its own to report it; the
    deployment's folder is where it is written down which motor is wired to which board."""

    if folder is None:
        return {}, ""
    try:
        from robot_msgs.control.hardware_folder import load_hardware_folder  # noqa: PLC0415

        hardware = load_hardware_folder(folder).flat()
    except Exception as error:  # noqa: BLE001 - any failure to load is this one warning, never the run's crash
        return {}, f"the hardware folder {folder} did not load: {type(error).__name__}: {error}"
    if hardware.bus.lower() != f"fdcanusb:{adapter_serial}".lower():
        return {}, ""
    return {component.can_id: component for component in hardware.components}, ""


def folder_uuid_checks(
    found: Mapping[int, Any], boards: Mapping[int, BoardReading], adapter_name: str, bus_path: str
) -> tuple[list[dict], dict[int, Any]]:
    """``(status fields, the joints still attached)``: each answering board a folder matched by (adapter, CAN id) whose joint
    pins ``identity["uuid_prefix"]``, against the uuid the board itself gave (its console, else its UUID registers).

    WHY (2026-12-11, wrong-adapter aliases): three rigs reuse CAN 11-17 on different fdcanusbs, so (adapter, CAN id) alone can
    put a folder's motor and joint on another unit (a rack board moved to the arm's adapter). A mismatch warns on the board and
    drops that joint for it (it is not that unit); an unread uuid says so and keeps the joint (nothing contradicts it)."""

    checks: list[dict] = []
    kept = dict(found)
    for can_id, spec in found.items():
        board = boards.get(can_id)
        expected = str((getattr(spec, "identity", None) or {}).get("uuid_prefix") or "").lower()
        if not expected or board is None or not board.answered:
            continue
        read = board.uuid or next((answer for answer in board.uuid_answers if answer), "")
        joint = getattr(spec, "name", "") or f"CAN {can_id}"
        common = dict(name=f"{adapter_name} CAN {can_id}: uuid", path=f"{bus_path}/{can_id}",
                      values=[("uuid", read or "unread"), ("folder_uuid_prefix", expected), ("joint", joint)])
        if not read:
            checks.append(dict(level="unknown", code="BoardUuidUnread", message=f"uuid unread: cannot confirm it is {joint}",
                               **common))
        elif not read.lower().replace("-", "").startswith(expected.replace("-", "")):
            checks.append(dict(level="warn", code="BoardUuidMismatch",
                               message=f"uuid {read[:8]}… doesn't match the folder's {expected} for {joint}: wrong board or a "
                               "stale record", **common))
            del kept[can_id]
    return checks, kept


def motor_entities(
    bus_path: str, board_ids: Iterable[int], joints: Mapping[int, Any], declared_by: str = ""
) -> list[dict]:
    """The motor wired to each board the folder names: ``<board>/motor``, reached via the board (its phase leads go there),
    identified by its robotparts id; no reading, no page. WHY ``via`` and not ``part_of``: the motor is its own product with
    its own identity (a JMC servo motor), wired to the board, not a piece of the board, and the record contract keeps
    identity off a ``part_of`` part. WHY only the motor: a gearbox or a link plate is bolted, not wired; it belongs to the
    kinematic tree and is reached from the board page's Link to the joint, never nested here (io-diagnostics PEP 0007)."""

    out = []
    for can_id in board_ids:
        spec = joints.get(can_id)
        for part in getattr(spec, "parts", ()):
            if part.role != "motor":
                continue
            board_path = f"{bus_path}/{can_id}"
            known = MOTOR_NAMES.get(part.part_id)
            identity = {"model_id": part.part_id}
            if known:
                identity["manufacturer"] = known[0]
                if known[1]:
                    identity["model"] = known[1]
            if part.part_id in UNIDENTIFIED_MOTOR_NAMES:
                name = UNIDENTIFIED_MOTOR_NAMES[part.part_id]
            else:
                name = f"{motor_name(part.part_id)} motor" if known else f"motor {part.part_id}"
            out.append(entity(path=f"{board_path}/motor", name=name, kind="part", via=board_path,
                              identity=identity, declared_by=declared_by))
    return out


# WHY only these two words (2026-12-11, one-DOF rack, Pendulum M1 criterion 3): a sign is either measured on this unit (a dated
# calibration the folder cites) or the nominal of record; the folder says which in sources["sign_provenance"]. Anything else,
# or nothing, is "unstated": shown as such, never inferred from the citation's prose.
SIGN_PROVENANCES = ("measured", "nominal")


def joint_sign(spec: Any) -> dict[str, Any]:
    """``{"value": +1|-1, "provenance": measured|nominal|unstated, "source": <the folder's citation>}`` of a folder joint:
    ``ComponentSpec.sign`` (joint = sign x servo + offset), its ``sources["sign_provenance"]`` and ``sources["sign"]`` (else the
    combined ``"sign/offset_rad"`` citation some folders write). WHY (2026-12-11): CAN 12 / 14's -1, measured from camera
    evidence (bam_dev_pkgs 6b41bc35a), reached no record, so no RobotDx page could show which way the joint turns."""

    sources = getattr(spec, "sources", {}) or {}
    provenance = str(sources.get("sign_provenance") or "")
    return {"value": int(getattr(spec, "sign", 1)),
            "provenance": provenance if provenance in SIGN_PROVENANCES else "unstated",
            "source": str(sources.get("sign") or sources.get("sign/offset_rad") or "")}


# WHY these roles get a row path: a driver IS the board row, a motor is wired to it (its own row, PEP 0007). Every other role the
# folder names (gearbox, link plate) is bolted: a line on its joint, never a row.
ROW_OF_ROLE = {"driver": "", "motor": "/motor"}


def joint_entities(
    bus_path: str,
    board_ids: Iterable[int],
    joints: Mapping[int, Any],
    declared_by: str,
    described: tuple[tuple[str, str, str], ...] | Mapping[str, tuple[tuple[str, str, str], ...]] = (),
    adapter_path: str = "",
) -> list[dict]:
    """The joint each board the folder names drives: ``<board>/<joint name>``, reached via the board (the board is how the joint
    is read and commanded), listing the parts the folder's ``PartUse`` entries name, in the folder's order, each with its
    robotparts id and, for the driver and the motor, its row. No reading, no page, no status: nothing reports a joint but its
    board. The board page's Link ("→ joint can11_hinge", ServoState.name) opens it.

    WHY the folder's lines only name what the folder states (io-diagnostics docs/peps/0008): the arm plate is not one of
    pendulum_can11's PartUse entries, so the folder alone never lists it; the robot description does (below).

    ``described`` (io-diagnostics PEP 0009): the robot description's ``(part_id, role, source)`` lines. Each one the folder has not
    already listed (by robotparts id) follows the folder's, in the description's order, with its own ``declared_by`` (the
    description it was read from). It links to a row only when a row of this run carries its robotparts id (the adapter's
    ``mjbots-fdcanusb``, the board, the motor); every other one is bolted to the joint: a line, no row. WHY match by id and not by
    role: the description's roles are prose ("CAN-FD adapter", "weight shaft (fastener)"), its ids are robotparts' own."""

    out = []
    for can_id in board_ids:
        spec = joints.get(can_id)
        if spec is None:
            continue
        board_path = f"{bus_path}/{can_id}"
        assembly = []
        row_of_part = {FDCANUSB_MODEL_ID: adapter_path} if adapter_path else {}
        for part in getattr(spec, "parts", ()):
            item = {"role": part.role, "model_id": part.part_id}
            if part.role in ROW_OF_ROLE:
                item["path"] = board_path + ROW_OF_ROLE[part.role]
                row_of_part[part.part_id] = item["path"]
            assembly.append(item)
        listed = {item["model_id"] for item in assembly}
        # a mapping names each joint's own lines (description_parts): a joint it does not name gets none
        lines = described.get(spec.name, ()) if isinstance(described, Mapping) else described
        for part_id, role, source in lines:
            if part_id in listed:
                continue
            listed.add(part_id)
            item = {"role": role, "model_id": part_id}
            if row_of_part.get(part_id):
                item["path"] = row_of_part[part_id]
            item["declared_by"] = source
            assembly.append(item)
        # WHY no sign here: the record contract's Entity has no field for it (identity keys are fixed) and the host round-trips
        # every entity through it, so an extra key would be dropped; the sign rides the board's reading (servo_readings, "joint")
        out.append(entity(path=f"{board_path}/{spec.name}", name=spec.name, kind="joint", via=board_path,
                          assembly=assembly, declared_by=declared_by))
    return out


def description_parts(
    spec: str, path: Path | None = None
) -> tuple[tuple[tuple[str, str, str], ...] | dict[str, tuple[tuple[str, str, str], ...]], str]:
    """``(((part_id, role, source), ...), problem)``: the robot description's parts list named ``MODULE:ATTRIBUTE``, imported
    lazily from ``path`` (first on sys.path) when given. Each entry needs only ``.part_id`` and ``.role`` (robot_msgs
    ``PartRef``); ``source`` is ``"MODULE:ATTRIBUTE (<file>)"``, the line's ``declared_by``. Anything that cannot be read (the
    module does not import, the attribute is missing, not a list, an entry without a robotparts id or a role) is ``((), "<what>")``:
    one warning on the joint, never a crash, and the folder's lines stand alone.

    WHY a generic MODULE:ATTRIBUTE and not an import of bam_robot_descriptions (io-diagnostics PEP 0009): the driver names no
    deployment; the live config says which description's parts are this joint's. WHY read nothing else of it: the description's
    build() needs a heavy extra (robot_models + robotparts), its PARTS import only robot_msgs + numpy."""

    module_name, _, attribute = spec.partition(":")
    if not module_name or not attribute:
        return (), f"the robot description parts {spec!r} are not MODULE:ATTRIBUTE (e.g. bam_robot_descriptions.pendulum:PARTS)"
    where = f" from {path}" if path is not None else ""
    try:
        import importlib  # noqa: PLC0415

        if path is not None and str(path) not in sys.path:
            sys.path.insert(0, str(path))
        module = importlib.import_module(module_name)
    except Exception as error:  # noqa: BLE001 - any failure to import is this one warning, never the run's crash
        return (), f"the robot description {module_name}{where} did not import: {type(error).__name__}: {error}"
    if not hasattr(module, attribute):
        return (), f"the robot description {module_name}{where} has no {attribute}"
    parts = getattr(module, attribute)
    source = f"{module_name}:{attribute} ({getattr(module, '__file__', '') or module_name})"
    if isinstance(parts, Mapping):
        # WHY a mapping {joint name: parts} (2026-12-11, one-DOF rack): one description module declares each station's bolted body
        # (a hub, a stop plate, a disc) on its own joint, and a joint it does not name gets nothing, so no --description-for is needed
        out: dict[str, tuple[tuple[str, str, str], ...]] = {}
        for joint, joint_parts in parts.items():
            lines, problem = _part_lines(joint_parts, f"{module_name}:{attribute}[{joint!r}]", source)
            if problem:
                return (), problem
            out[str(joint)] = lines
        return out, ""
    return _part_lines(parts, f"{module_name}:{attribute}", source)


def _part_lines(parts: Any, where: str, source: str) -> tuple[tuple[tuple[str, str, str], ...], str]:
    if isinstance(parts, (str, bytes, Mapping)) or not isinstance(parts, Iterable):
        return (), f"the robot description's {where} is a {type(parts).__name__}, not a list of parts"
    lines = []
    for index, part in enumerate(parts):
        part_id, role = getattr(part, "part_id", None), getattr(part, "role", None)
        if not (isinstance(part_id, str) and part_id and isinstance(role, str) and role):
            return (), (f"the robot description's {where}[{index}] is not a part with a robotparts id and a role "
                        f"(part_id={part_id!r}, role={role!r})")
        lines.append((part_id, role, source))
    return tuple(lines), ""


# ================================================================ the adapter's own page: robot_models CAN_BUS


def can_bus_reading(root: str, adapter: Adapter, findings: BusFindings, common: Mapping[str, Any]) -> list[dict]:
    """One ``can_bus`` reading on the adapter's row: robot_msgs ``CanBusStatus`` from the ``can status`` line diagnose already
    read (no new frame, no conf read, no write). The state comes from the busoff / err / warn flags through FdcanusbPart's own
    mapping (imported, never copied); the adapter prints no counters and diagnose reads no bitrate, so those stay None. No
    ``can status`` this run (passive, port held, no answer): no reading; the adapter's ``usb`` status says why.

    WHY on the adapter's row, not on ``<root>/can``: the fdcanusb IS the can_bus part (FdcanusbPart), and RobotDx draws the
    single bus under an adapter as a pass-through, so the adapter's row is where a person opens it."""

    if findings.can_status is None:
        return []
    from robot_msgs.control import CanBusSettings, Usb  # noqa: PLC0415
    from robot_msgs.std import Header  # noqa: PLC0415

    from .fdcanusb_part import status_from_flags  # noqa: PLC0415 - fdcanusb_part imports this module; lazy breaks the cycle

    def hex_id(key: str, default: str) -> int:
        return int(adapter.usb.get(key) or default, 16)

    address = Usb(hex_id("idVendor", FDCANUSB_USB_ID[0]), hex_id("idProduct", FDCANUSB_USB_ID[1]), serial=adapter.serial,
                  port_path=adapter.usb_port)
    unread = CanBusSettings(header=Header(stamp=common["stamp"]))  # WHY all None: diagnose sends no `conf get can.*`
    state = status_from_flags(findings.can_status, unread, adapter=address, name=adapter.name, stamp=common["stamp"])
    record = {"schema": SCHEMA, "record": "reading", "path": root, "page": CAN_BUS_PAGE_KEY, "stamp": common["stamp"],
              "expected_period_s": common.get("expected_period_s"), "source": SOURCE, "value": _json_number(state)}
    return [{key: item for key, item in record.items() if item is not None}]


def _config_status(
    board: BoardReading, path: str, prefix: str, hardware_id: str, common: Mapping[str, Any]
) -> dict:
    name = f"{prefix}: config"
    if board.config_state == "misaligned":
        return status(
            level="unknown",
            name=name,
            path=path,
            code="ConfigReadMisaligned",
            hardware_id=hardware_id,
            message=(
                f"config discarded: {board.config_note}. No value is shown rather than a shifted "
                "one."
            ),
            **common,
        )
    if board.config_state in ("failed", "not read"):
        return status(
            level="unknown",
            name=name,
            path=path,
            code="ConfigUnread",
            hardware_id=hardware_id,
            message=f"config not read: {board.config_note or 'no answer'}",
            **common,
        )
    values, measured = _config_status_parts(board)
    if board.config_state == "partial":
        return status(
            level="unknown",
            name=name,
            path=path,
            code="ConfigUnread",
            hardware_id=hardware_id,
            message=board.config_note,
            values=values,
            measurements=measured,
            **common,
        )
    shown = {m["key"]: m.get("value") for m in measured}
    summary = ", ".join(
        f"{key} {shown[key]:g}" if isinstance(shown[key], float) else f"{key} {shown[key]}"
        for key in ("rotor_to_output_ratio", "kp", "kd", "max_current_A", "output_sign")
        if key in shown
    )
    return status(
        level="ok",
        name=name,
        path=path,
        message=f"read-only: {summary}",
        hardware_id=hardware_id,
        values=values,
        measurements=measured,
        **common,
    )


def _adapter_identity(adapter: Adapter) -> dict[str, str]:
    identity = {
        "manufacturer": adapter.usb.get("manufacturer") or "mjbots",
        "model": adapter.usb.get("product") or "fdcanusb",
        "serial_number": adapter.serial,
    }
    # WHY only when seen: the by-id link (usb-mjbots_fdcanusb_<serial>) or the USB product string
    # is the adapter's own report of what it is.
    if adapter.by_id or adapter.usb.get("product") == "fdcanusb":
        identity["model_id"] = FDCANUSB_MODEL_ID
    # WHY no sw_version: the fdcanusb's text protocol has no firmware query; bcdDevice is shown as a
    # value.
    return identity


def _stamp_of(inventory_stamp: str) -> float | None:
    try:  # the inventory's stamp is UTC
        return float(calendar.timegm(time.strptime(inventory_stamp, "%Y-%m-%dT%H:%M:%SZ")))
    except (ValueError, OverflowError):
        return None


# =========================================================================== the three commands


def describe(inventory: Path | None = None) -> dict:
    from . import __version__

    return {
        "name": PLUGIN_NAME,
        "version": __version__,
        "schema": SCHEMA,
        "description": (
            "fdcanusb CAN-FD adapters and the moteus boards on their bus: ids, identity, firmware "
            "vs the latest release, read-only config, can status, reply loss"
        ),
        "matches": list(HOST_MATCHES),
        "commands": ["describe", "diagnose", "act"],
        "path_root": (
            "--path, else $IO_DIAGNOSTICS_DEVICE_PATH, else fdcanusb-<serial>; the bus is "
            "<root>/can (part_of the adapter), each board <root>/can/<id> (via the bus)"
        ),
        "global_options": [
            "--inventory DIR",
            "--firmware-cache DIR",
            "--bus-lock FILE",
            "--expect-ids LIST",
            "--expected-period S",
            "--timeout S",
            "--moteus-tool FILE",
            "--firmware-updater FILE",
            "--config-dir DIR",
            "--loaded-ids LIST",
            "--hardware-folder DIR",
            "--description-parts MODULE:ATTRIBUTE",
            "--description-path DIR",
            "--conveyor [ADAPTER:]ID[=M_PER_REV]",
        ],
        "act_options": [
            "--node ID",
            "--confirm TOKEN",
            "--dry-run",
            "--new-id ID",
            "--only-if-stopped",
        ],
        "actions": [action_record(action) for action in ACTIONS.values()],
        # WHY additive (host lane, 2026-10-22): every adapter the rack has seen, so the host shows
        # one that is not on USB now as a row with its plain-words reason and the kernel's evidence
        "expected": expected_adapters(inventory),
        # WHY (io-diagnostics docs/contract-pages.md, 2026-12-10): each board is a servo, drawn in RobotDx with robot_models'
        # SERVO page (State / Command / Settings); diagnose's `reading` lines name this key.
        "contract": SERVO_PAGE_KEY,
        "pages": {**servo_pages(), **conveyor_pages()},
    }


def diagnose(
    device: str, options: DiagnoseOptions | None = None, seams: Seams | None = None
) -> list[dict]:
    options = options or DiagnoseOptions()
    seams = seams or Seams()
    adapter = resolve(device, seams)
    last_known, last_known_stamp = last_known_boards(options.inventory, adapter.serial)
    wired = folder_boards(options, adapter.serial)
    expected, expected_by = expected_boards(options, last_known, wired)
    belts = conveyor_probe_ids(options.conveyors, adapter.serial, len(glob.glob(seams.by_id_glob))) - set(expected)
    if belts:
        expected = sorted(set(expected) | belts)
        expected_by = f"{expected_by} + --conveyor" if expected_by else "--conveyor"
    releases = firmware_releases(options.firmware_cache)
    if adapter.by_id is None:
        findings = BusFindings(stamp=seams.clock())
        return build_records(
            adapter,
            findings,
            options,
            expected=expected,
            last_known=last_known,
            last_known_stamp=last_known_stamp,
            releases=releases,
            tools=None,
            seams=seams,
            expected_by=expected_by,
            wired=wired,
        )
    findings = check_bus(adapter, options, seams, expected)
    records = build_records(
        adapter,
        findings,
        options,
        expected=expected,
        last_known=last_known,
        last_known_stamp=last_known_stamp,
        releases=releases,
        tools=_driver_tools(),
        seams=seams,
        expected_by=expected_by,
        wired=wired,
    )
    # WHY a pass after build_records: the conveyor's reading is derived from the board's servo reading, adds lines only,
    # and leaves every other record as it was
    return records + conveyor_readings(records, options, adapter.serial)


def confirm_token(
    action: str, adapter_serial: str, node: int | None, at: float, extra: str = ""
) -> str:
    """The token ``act`` needs: it names one action on one board of one adapter, in one 5-minute
    window (and, for ``set_id``, the new id in ``extra``).

    WHY a token at all: the host shows the confirm text and sends back exactly what the person
    confirmed; a click meant for CAN 14, a stale dialog or a replayed command line cannot act on
    anything else.
    """

    window = int(at // CONFIRM_WINDOW_S)
    text = f"{action}|{adapter_serial.upper()}|{node if node is not None else '-'}|{window}"
    if extra:
        text += f"|{extra}"
    return hashlib.sha256(text.encode()).hexdigest()[:12]


def _token_ok(
    token: str | None, action: str, serial: str, node: int | None, now: float, extra: str = ""
) -> bool:
    return bool(token) and token in (
        confirm_token(action, serial, node, now, extra),
        confirm_token(action, serial, node, now - CONFIRM_WINDOW_S, extra),
    )


# ----- what each action runs ---------------------------------------------------------------------


@dataclass(frozen=True)
class Step:
    """One step of an action: a command it runs, or what it sends on the bus in-process."""

    purpose: str
    argv: tuple[str, ...] = ()  # in-process: the plugin command line that does the same, or ()
    runs: str = "subprocess"  # subprocess / in-process / detached
    timeout_s: float | None = None
    stdout_to: str = ""  # the file its stdout is saved to (update_config's backup)
    sends: tuple[str, ...] = ()  # in-process: what goes on the CAN bus

    def as_dict(self) -> dict:
        out: dict[str, Any] = {"purpose": self.purpose, "runs": self.runs, "argv": list(self.argv)}
        if self.timeout_s is not None:
            out["timeout_s"] = self.timeout_s
        if self.stdout_to:
            out["stdout_to"] = self.stdout_to
        if self.sends:
            out["sends"] = list(self.sends)
        return out


@dataclass(frozen=True)
class ActRequest:
    """One ``act`` call beyond the action's name: the installation's options, its clock reading and
    the extra arguments."""

    options: DiagnoseOptions
    now: float
    new_id: int | None = None
    only_if_stopped: bool = False

    @property
    def log_dir(self) -> Path:
        return self.options.bus_lock.parent / "actions"

    @property
    def stamp(self) -> str:
        return time.strftime("%Y%m%dT%H%M%SZ", time.gmtime(self.now))


def recorded_config_path(options: DiagnoseOptions, node: int) -> Path:
    return options.config_dir / f"can-{node}.cfg"


def _plugin_argv(options: DiagnoseOptions, *verb: str) -> tuple[str, ...]:
    """This plugin's own command line: what a person runs to do an in-process step by hand."""

    argv = [sys.executable, "-m", "driver_moteus.diagnostics", "--bus-lock", str(options.bus_lock)]
    if options.firmware_cache is not None:
        argv += ["--firmware-cache", str(options.firmware_cache)]
    if options.inventory is not None:
        argv += ["--inventory", str(options.inventory)]
    if options.expect_ids:
        argv += ["--expect-ids", ",".join(str(can_id) for can_id in options.expect_ids)]
    return (*argv, *verb)


def _tview_of(options: DiagnoseOptions) -> str:
    # moteus-gui installs tview beside moteus_tool (pipx); else PATH
    sibling = Path(moteus_tool_of(options)).with_name("tview")
    return str(sibling) if sibling.is_file() else (shutil.which("tview") or "tview")


def plan_action(
    name: str,
    adapter: Adapter,
    node: int | None,
    request: ActRequest,
    *,
    target_ids: Iterable[int] = (),
) -> list[Step]:
    """Every step ``name`` takes, in order, with the exact argv of each command it runs. The dry
    run prints these and the action runs these: one source, so the two cannot drift.

    WHY every command names the adapter's by-id path: with several fdcanusbs attached, moteus's
    autodetect (and /dev/fdcanusb) may pick any of them."""

    options = request.options
    by_id = adapter.by_id or ""
    tool = moteus_tool_of(options)
    python = sys.executable
    cache = str(options.firmware_cache or DEFAULT_FIRMWARE_CACHE)
    updater = str(options.firmware_updater)
    target = str(node)
    if name == "check_comms":
        return [
            Step(
                "addressed scan of ids 1-126, reply loss, id check, read-only config and identity, "
                "can status",
                _plugin_argv(options, "diagnose", "--device", by_id, "--range", "1", "126"),
                runs="in-process",
                sends=(
                    "query frames, one id per transaction",
                    "UUID register reads",
                    "conf get / tel reads (read-only)",
                    "can status",
                ),
            )
        ]
    if name == "check_firmware":
        return [
            Step(
                "fetch the latest official release into the firmware cache (no CAN)",
                (python, updater, "--download-only", "--cache-dir", cache),
                timeout_s=DOWNLOAD_TIMEOUT_S,
            ),
            Step(
                "read each board's firmware and compare it with the cache",
                _plugin_argv(
                    options, "diagnose", "--device", by_id, "--queries", "0", "--no-config"
                ),
                runs="in-process",
                sends=("query frames", "UUID register reads", "tel reads (read-only)"),
            ),
        ]
    if name == "update_firmware":
        return [
            Step(
                f"stop every board, back up CAN {node}'s config, flash, verify, restore "
                "(update-moteus-firmware)",
                (python, updater, "--target", target, "--port", by_id, "--cache-dir", cache)
                + ("--tool", tool),
                timeout_s=FIRMWARE_TIMEOUT_S,
            )
        ]
    if name == "calibrate":
        return [
            Step(
                f"calibrate CAN {node}: the rotor spins",
                (tool, "--target", target, "--calibrate", "--fdcanusb", by_id),
                timeout_s=CALIBRATE_TIMEOUT_S,
            )
        ]
    if name == "update_config":
        backup = options.config_dir / "backups" / f"can-{node}-{request.stamp}.cfg"
        return [
            Step(
                f"back up CAN {node}'s config",
                (tool, "--target", target, "--dump-config", "--fdcanusb", by_id),
                timeout_s=TOOL_TIMEOUT_S,
                stdout_to=str(backup),
            ),
            Step(
                "check the recorded config names this board (its uuid lines against the backup)",
                runs="in-process",
            ),
            Step(
                f"write the recorded config to CAN {node}",
                (tool, "--target", target, "--restore-config")
                + (str(recorded_config_path(options, node)), "--fdcanusb", by_id),
                timeout_s=TOOL_TIMEOUT_S,
            ),
        ]
    if name in ("clear_faults", "reboot"):
        sent = "stop (mode 0)" if name == "clear_faults" else "d reset"
        return [
            Step(
                f"query CAN {node}, then send it {sent}",
                _plugin_argv(options, "act", "--device", by_id, "--action", name, "--node", target),
                runs="in-process",
                sends=(f"query CAN {node}", f"{sent} to CAN {node}"),
            )
        ]
    if name in ("stop_all", "open_console"):
        low, high = SCAN_RANGE
        find = Step(
            f"find the boards: addressed scan of ids {low}-{high} and the expected ids",
            runs="in-process",
            sends=("query frames, one id per transaction",),
        )
        # WHY the targets come from this scan: moteus_with_targets' own scan (scan_bus, 8 ids per
        # cycle) finds nothing on a real fdcanusb under moteus 1.0.0 (see _ask). Given -t, the
        # wrapper runs the tool untouched, exactly as d_stop / d_tview would.
        ids = ",".join(str(can_id) for can_id in sorted(target_ids))
        wrapper = str(UTILS_DIR / "moteus_with_targets.py")
        if name == "stop_all":
            return [
                find,
                Step(
                    "stop every board found (d_stop)",
                    (python, wrapper, tool, "-t", ids, "--stop", "--fdcanusb", by_id),
                    timeout_s=TOOL_TIMEOUT_S,
                ),
            ]
        return [
            find,
            Step(
                "open tview on the boards found (d_tview)",
                (python, wrapper, _tview_of(options), "-t", ids, "--fdcanusb", by_id),
                runs="detached",
            ),
        ]
    if name == "set_id":
        new = str(request.new_id)
        return [
            Step(
                f"check exactly one board answers CAN {node} ({ID_PROBE_QUERIES} UUID reads)",
                runs="in-process",
                sends=(f"UUID register reads of CAN {node}",),
            ),
            Step(
                f"check no board answers CAN {new}",
                runs="in-process",
                sends=(f"query CAN {new}",),
            ),
            Step(
                f"change CAN {node} to CAN {new} and save it (d_reassign)",
                (python, str(UTILS_DIR / "moteus_reassign_id.py"), "--target", target)
                + ("--new", new, "--fdcanusb", by_id),
                timeout_s=TOOL_TIMEOUT_S,
            ),
        ]
    return []


def _command_of(steps: Iterable[Step]) -> list[str]:
    """The argv of the step that does the action: the last step that has one."""

    argvs = [step for step in steps if step.argv]
    return list(argvs[-1].argv) if argvs else []


def _expected_ids(options: DiagnoseOptions, adapter: Adapter) -> list[int]:
    return expected_boards(
        options, last_known_boards(options.inventory, adapter.serial)[0], folder_boards(options, adapter.serial)
    )[0]


def _confirm_text(
    action: ActionSpec, adapter: Adapter, node: int | None, request: ActRequest
) -> str:
    text = action.confirm.format(
        name=adapter.name, id=node if node is not None else "", serial=adapter.serial, latest=""
    )
    loaded = request.options.loaded_ids
    if action.name == "calibrate" and node in loaded:
        text += (
            f" CAN {node}'s joint has a hard stop and a gravity load: take the load off and move "
            "the hard stop out of reach first."
        )
    if action.name in ("stop_all", "update_firmware") and loaded:
        text += f" Joints with a load here: CAN {_ids_text(loaded)}."
    if action.name == "set_id" and request.new_id is not None:
        text += f" New id: CAN {request.new_id}."
    return text


def _cannot_run(name: str, adapter: Adapter, node: int | None, request: ActRequest) -> tuple:
    """``(reason, message)`` when the action cannot run on this machine as installed, checked
    before the person is asked to confirm it; ``()`` when it can. Files only, never the bus."""

    options = request.options
    tool = moteus_tool_of(options)
    if name in ("calibrate", "update_config", "stop_all", "update_firmware", "open_console"):
        if not (Path(tool).is_file() and os.access(tool, os.X_OK)):
            return (
                "ToolMissing",
                f"moteus_tool is not at {tool}: install it with `pipx install moteus`, or pass "
                "--moteus-tool",
            )
    if (
        name in ("update_firmware", "check_firmware")
        and not Path(options.firmware_updater).is_file()
    ):
        return (
            "ToolMissing",
            f"the firmware updater is not at {options.firmware_updater}: pass --firmware-updater",
        )
    if name == "update_config":
        recorded = recorded_config_path(options, node)
        if not recorded.is_file():
            return (
                "NoRecordedConfig",
                f"no recorded config for CAN {node}: {recorded} is missing. Once the board is set "
                f"up as it should be, save one with `{tool} --target {node} --dump-config "
                f"--fdcanusb {adapter.by_id} > {recorded}`",
            )
        recorded_id = _config_values(_read_text(recorded)).get("id.id")
        if recorded_id is not None and recorded_id != str(node):
            return (
                "RecordedConfigIdMismatch",
                f"{recorded} sets id.id {recorded_id}, not {node}: writing it would change the "
                "board's id (use Change CAN id… for that)",
            )
    return ()


def _precondition_states(
    action: ActionSpec, adapter: Adapter, node: int | None, request: ActRequest, seams: Seams
) -> list[dict]:
    """The preconditions with what can be read passively now (``state``); the rest are checked on
    the bus when the action runs, or confirmed by the person."""

    options = request.options
    checks = list(action.preconditions)
    if action.name == "stop_all" and request.only_if_stopped:
        checks.append(
            (
                "all_boards_stopped",
                "Every answering board reports mode 0 (stopped) before Stop all sends anything "
                "(--only-if-stopped, for a live test)",
            )
        )
    port_holders = seams.port_holders or _driver_tools().config_probe.find_port_holders
    out = []
    for check, text in checks:
        state = "checked on the bus when it runs"
        if check == "port_free":
            holders = port_holders(adapter.by_id)
            state = f"held by {', '.join(holders)}" if holders else "free now"
        elif check == "bus_lock_free":
            names = lock_holders(options.bus_lock) if options.bus_lock.exists() else []
            state = f"held by {', '.join(names)}" if names else "free now"
        elif check == "config_recorded":
            recorded = recorded_config_path(options, node)
            state = f"present: {recorded}" if recorded.is_file() else f"missing: {recorded}"
        elif check == "joint_free":
            state = "the person confirms it"
            if node in options.loaded_ids:
                state += f" (CAN {node} is listed as loaded: hard stop and gravity load)"
        out.append(
            {
                "check": check,
                "text": text.format(id=node if node is not None else ""),
                "state": state,
            }
        )
    return out


def action_result(
    action: ActionSpec,
    adapter: Adapter,
    path: str,
    node: int | None,
    request: ActRequest,
    seams: Seams,
    *,
    token: str,
    token_state: str,
    target_ids: Iterable[int],
) -> dict:
    """The dry run's one line: what the button would run, and what it would check first."""

    steps = plan_action(action.name, adapter, node, request, target_ids=target_ids)
    out = {
        "schema": SCHEMA,
        "record": "action-result",
        "action": action.name,
        "title": action.title,
        "dry_run": True,
        "stamp": request.now,
        "path": path,
        "hardware_id": adapter.hardware_id,
        "node": node,
        "danger": action.danger,
        "scope": action.scope,
        "command": _command_of(steps),
        "steps": [step.as_dict() for step in steps],
        "preconditions": _precondition_states(action, adapter, node, request, seams),
        "confirm": _confirm_text(action, adapter, node, request),
        "token": token,
        "token_state": token_state,
    }
    if request.new_id is not None:
        out["new_id"] = request.new_id
    if action.name in ("stop_all", "open_console"):
        out["note"] = "-t lists the expected ids; when it runs, -t is the ids that answer its scan"
    return out


def act(
    device: str,
    action_name: str,
    *,
    node: int | None = None,
    confirm: str | None = None,
    options: DiagnoseOptions | None = None,
    seams: Seams | None = None,
    dry_run: bool = False,
    new_id: int | None = None,
    only_if_stopped: bool = False,
) -> list[dict]:
    options = options or DiagnoseOptions()
    seams = seams or Seams()
    now = seams.clock()
    adapter = resolve(device, seams)
    root = options.path_root or f"fdcanusb-{adapter.serial}"
    path = f"{root}/can/{node}" if node is not None else root
    action = ACTIONS.get(action_name)
    args: dict[str, Any] = {"action": action_name, "node": node}
    if new_id is not None:
        args["new_id"] = new_id
    request = ActRequest(options, now, new_id, only_if_stopped)

    def refused(code: str, message: str, severity: str = "warn", **extra: Any) -> list[dict]:
        return [
            event(
                code=code,
                stamp=now,
                severity=severity,
                message=message,
                path=path,
                hardware_id=adapter.hardware_id,
                args={**args, **extra},
            )
        ]

    if action is None:
        return refused("ActionRefused", f"unknown action {action_name!r}", known=sorted(ACTIONS))
    if action.scope == "node" and node is None:
        return refused("ActionRefused", f"{action_name} acts on one board: pass --node <CAN id>")
    if action_name == "set_id":
        if new_id is None:
            return refused("ActionRefused", "set_id needs the new id: pass --new-id <CAN id>")
        if not 1 <= new_id <= 126 or new_id == node:
            return refused("ActionRefused", f"CAN {new_id} is not a new id for CAN {node} (1-126)")
    if adapter.by_id is None:
        return refused("ActionRefused", f"adapter {adapter.serial} is not attached")
    extra = str(new_id) if action_name == "set_id" else ""
    token = confirm_token(action_name, adapter.serial, node, now, extra)
    if dry_run:
        valid = _token_ok(confirm, action_name, adapter.serial, node, now, extra)
        return [
            action_result(
                action,
                adapter,
                path,
                node,
                request,
                seams,
                token=token,
                token_state="valid" if valid else ("wrong" if confirm else "missing"),
                target_ids=_expected_ids(options, adapter),
            )
        ]
    problem = _cannot_run(action_name, adapter, node, request)
    if problem:
        return refused("ActionRefused", problem[1], reason=problem[0])
    if not _token_ok(confirm, action_name, adapter.serial, node, now, extra):
        text = _confirm_text(action, adapter, node, request)
        return refused(
            "ConfirmationRequired",
            text,
            severity="info",
            token=token,
            confirm=text,
            wrong_token=bool(confirm),
        )
    if action_name == "check_comms":  # query-only: diagnose's own gated check, over every id
        records = diagnose(
            device, dataclasses.replace(options, scan_range=FULL_SCAN_RANGE, passive=False), seams
        )
        return records + [
            event(
                code="ActionCompleted",
                stamp=seams.clock(),
                message="comms check ran",
                path=path,
                hardware_id=adapter.hardware_id,
                args=args,
            )
        ]
    if action_name == "check_firmware":
        # WHY the download is outside the gate: it never opens CAN; a failed fetch (offline) still
        # leaves the comparison against the cache, and says so
        download = plan_action(action_name, adapter, node, request)[0]
        fetched = _run_step(download, request, seams, "check_firmware-download")
        records = diagnose(
            device,
            dataclasses.replace(options, queries=0, read_config=False, passive=False),
            seams,
        )
        message = (
            "fetched the latest official release; firmware read"
            if fetched["returncode"] == 0
            else f"could not fetch the latest release (exit {fetched['returncode']}); firmware "
            "compared with the cache"
        )
        return records + [
            event(
                code="ActionCompleted",
                stamp=seams.clock(),
                severity="info" if fetched["returncode"] == 0 else "warn",
                message=message,
                path=path,
                hardware_id=adapter.hardware_id,
                args={**args, "download": fetched},
            )
        ]
    tools = _driver_tools()
    port_holders = seams.port_holders or tools.config_probe.find_port_holders
    with bus_gate(adapter.by_id, options.bus_lock, port_holders) as gate:
        if not gate.free:
            checks = _holder_checks(gate.holders) if gate.code == "PortBusy" else []
            extra_args = {"what_to_check": _numbered(checks)} if checks else {}
            return refused("ActionBlocked", gate.reason, reason=gate.code, **extra_args)
        execute = seams.execute_action or execute_action
        try:
            outcome = execute(action_name, adapter, node, seams, request)
        except Exception as error:  # noqa: BLE001
            return refused(
                "ActionFailed",
                f"{action_name} on {f'CAN {node}' if node is not None else adapter.name} failed: "
                f"{type(error).__name__}: {error}",
                severity="error",
            )
    if not outcome.get("done"):
        return refused(
            outcome.get("code", "ActionRefused"),
            outcome.get("message", "not done"),
            severity=outcome.get("severity", "warn"),
            **outcome.get("args", {}),
        )
    return [
        event(
            code="ActionCompleted",
            stamp=seams.clock(),
            message=outcome.get("message", ""),
            path=path,
            hardware_id=adapter.hardware_id,
            args={**args, **outcome.get("args", {})},
        )
    ]


# ----- running a step ----------------------------------------------------------------------------


def _run_command(
    argv: Iterable[str], timeout_s: float | None, stdout_path: Path | None, log_path: Path
) -> int:
    """Run one tool to completion: its stderr (and stdout, unless saved apart) into ``log_path``.

    WHY its own session and a log file instead of pipes: a host that kills this plugin mid-flash
    must not kill the flash, and a child writing into a dead pipe would be killed by SIGPIPE."""

    log_path.parent.mkdir(parents=True, exist_ok=True)
    if stdout_path is not None:
        stdout_path.parent.mkdir(parents=True, exist_ok=True)
    with contextlib.ExitStack() as files:
        log = files.enter_context(open(log_path, "ab"))
        out = files.enter_context(open(stdout_path, "wb")) if stdout_path is not None else log
        completed = subprocess.run(
            list(argv),
            stdin=subprocess.DEVNULL,
            stdout=out,
            stderr=log,
            timeout=timeout_s,
            start_new_session=True,
            check=False,
        )
    return completed.returncode


def _spawn_detached(argv: Iterable[str], log_path: Path) -> int:
    """Start a window that outlives this call (tview): its pid."""

    log_path.parent.mkdir(parents=True, exist_ok=True)
    with open(log_path, "ab") as log:
        process = subprocess.Popen(
            list(argv),
            stdin=subprocess.DEVNULL,
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
    return process.pid


def _tail(path: Path, start: int = 0, lines: int = OUTPUT_TAIL_LINES) -> str:
    """The last ``lines`` lines written to ``path`` after byte ``start`` (this run's own)."""

    try:
        with open(path, "rb") as log:
            log.seek(start)
            text = log.read().decode("utf-8", "replace")
    except OSError:
        return ""
    return "\n".join(text.strip().splitlines()[-lines:])


def _run_step(step: Step, request: ActRequest, seams: Seams, label: str) -> dict:
    """Run one subprocess step: ``{command, returncode, log, output_tail}`` (returncode None when it
    ran out of time)."""

    log = request.log_dir / f"{request.stamp}-{label}.log"
    run = seams.run_command or _run_command
    stdout_path = Path(step.stdout_to) if step.stdout_to else None
    start = log.stat().st_size if log.exists() else 0  # a log is appended to, never truncated
    try:
        returncode = run(step.argv, step.timeout_s, stdout_path, log)
    except subprocess.TimeoutExpired:
        returncode = None
    return {
        "command": list(step.argv),
        "returncode": returncode,
        "log": str(log),
        "log_offset": start,
        "output_tail": _tail(log, start),
    }


def _subprocess_outcome(step: Step, result: Mapping[str, Any], done_message: str) -> dict:
    if result["returncode"] == 0:
        return {"done": True, "message": done_message, "args": dict(result)}
    how = (
        f"ran out of time after {step.timeout_s:g} s"
        if result["returncode"] is None
        else f"exited {result['returncode']}"
    )
    return {
        "done": False,
        "code": "ActionFailed",
        "severity": "error",
        "message": f"{step.purpose}: {how}; see {result['log']}",
        "args": dict(result),
    }


def _refusal(reason: str, message: str, **args: Any) -> dict:
    return {
        "done": False,
        "code": "ActionRefused",
        "message": message,
        "args": {"reason": reason, **args},
    }


def _config_values(text: str) -> dict[str, str]:
    """``key value`` lines of a ``--dump-config`` file."""

    values = {}
    for line in text.splitlines():
        key, _, value = line.partition("#")[0].strip().partition(" ")
        if key:
            values[key] = value.strip()
    return values


def _config_uuid(values: Mapping[str, str]) -> str:
    """The board UUID a dump records (its ``uuid.uuid.0``-``15`` lines), or ""."""

    try:
        octets = bytes(int(values[f"uuid.uuid.{index}"]) for index in range(16))
    except (KeyError, ValueError):
        return ""
    return str(uuid_module.UUID(bytes=octets))


def _not_set_lines(log_text: str) -> list[str]:
    """The lines moteus_tool --restore-config lists under "Some config could not be set:"."""

    lines = log_text.splitlines()
    try:
        start = lines.index("Some config could not be set:") + 1
    except ValueError:
        return []
    out = []
    for line in lines[start:]:
        if not line.startswith(" "):
            break
        out.append(line.strip())
    return out


def _on_the_bus(adapter: Adapter, moteus: Any, work: Callable[[Any], Any], bound_s: float) -> Any:
    """``work(transport)`` over ONE guarded transport built inside its own event loop, closed after
    (see ``_active_checks``), within ``bound_s``."""

    async def run() -> Any:
        transport = guard_transport(moteus.Fdcanusb(path=adapter.by_id))
        try:
            return await work(transport)
        finally:
            transport.close()

    return asyncio.run(_bounded(run(), bound_s))


async def _find_boards(transport: Any, moteus: Any, ids: Iterable[int]) -> dict[int, int | None]:
    """``{CAN id: mode}`` of every id that answers one addressed query."""

    found = {}
    for can_id in ids:
        reply = await _ask(
            transport, moteus.Controller(id=can_id, transport=transport), SCAN_REPLY_BOUND_S
        )
        if reply is not None:
            found[can_id] = _int_or_none(_register_values(reply, moteus)[0])
    return found


def execute_action(
    action_name: str, adapter: Adapter, node: int | None, seams: Seams, request: ActRequest
) -> dict:
    """Run a state-changing action; only ``act`` calls it, inside the gate, after the confirm token
    matched. ``{"done", "message", "args"}``, plus ``code`` / ``severity`` when not done."""

    if action_name in ("clear_faults", "reboot"):
        return _board_command(action_name, adapter, node, seams)
    if action_name in ("calibrate", "update_firmware"):
        (step,) = plan_action(action_name, adapter, node, request)
        result = _run_step(step, request, seams, f"{action_name}-can{node}")
        done = (
            "calibrated" if action_name == "calibrate" else "firmware updated (or already current)"
        )
        return _subprocess_outcome(step, result, f"CAN {node} {done}")
    if action_name == "update_config":
        return _update_config(adapter, node, seams, request)
    if action_name in ("stop_all", "open_console"):
        return _on_found_boards(action_name, adapter, seams, request)
    if action_name == "set_id":
        return _set_id(adapter, node, seams, request)
    return {"done": False, "message": f"{action_name} has no executor"}


def _board_command(action_name: str, adapter: Adapter, node: int, seams: Seams) -> dict:
    """clear_faults / reboot: one query first (a board that does not answer is never sent anything
    else), then the command."""

    moteus = seams.moteus if seams.moteus is not None else _load_moteus()

    async def run(transport: Any) -> dict:
        controller = moteus.Controller(id=node, transport=transport)
        before = await _bounded(controller.query(), QUERY_TIMEOUT_S)
        if before is None:
            return {"done": False, "message": f"CAN {node} does not answer: nothing sent"}
        fault_before = _int_or_none(before.values.get(moteus.Register.FAULT))
        if action_name == "clear_faults":
            after = await _bounded(controller.set_stop(query=True), QUERY_TIMEOUT_S)
            values = after.values if after is not None else {}
            fault_after = _int_or_none(values.get(moteus.Register.FAULT))
            mode_after = _int_or_none(values.get(moteus.Register.MODE))
            return {
                "done": True,
                "message": f"stop sent to CAN {node}: fault {fault_before} -> {fault_after}",
                "args": {
                    "fault_before": fault_before,
                    "fault_after": fault_after,
                    "mode_after": mode_after,
                },
            }
        stream = paced_stream(controller, stream_class=moteus.Stream)
        # write only: the board restarts and never answers this line
        await _bounded(stream.write_message(b"d reset"), COMMAND_TIMEOUT_S)
        return {
            "done": True,
            "message": f"d reset sent to CAN {node}",
            "args": {"fault_before": fault_before},
        }

    try:
        return _on_the_bus(adapter, moteus, run, 5.0)
    except (asyncio.TimeoutError, TimeoutError):
        return {"done": False, "message": f"CAN {node} did not answer in time: nothing more sent"}


def _on_found_boards(action_name: str, adapter: Adapter, seams: Seams, request: ActRequest) -> dict:
    """stop_all / open_console: find the boards by an addressed scan, then run the tool."""

    moteus = seams.moteus if seams.moteus is not None else _load_moteus()
    low, high = SCAN_RANGE
    expected = _expected_ids(request.options, adapter)
    ids = sorted(set(range(low, high + 1)) | set(expected))
    try:
        found = _on_the_bus(
            adapter,
            moteus,
            lambda transport: _find_boards(transport, moteus, ids),
            request.options.timeout_s,
        )
    except (asyncio.TimeoutError, TimeoutError):
        return {
            "done": False,
            "code": "ActionFailed",
            "severity": "error",
            "message": "the scan for boards ran out of time: nothing sent",
        }
    args: dict[str, Any] = {
        "found_ids": sorted(found),
        "modes_before": {str(can_id): mode for can_id, mode in sorted(found.items())},
    }
    if not found:
        what = "nothing to stop" if action_name == "stop_all" else "tview not opened"
        return _refusal(
            "NoBoardAnswered",
            f"no board answered ids {low}-{high}"
            + (f" or {_ids_text(expected)}" if expected else "")
            + f": {what}",
            **args,
        )
    if action_name == "stop_all" and request.only_if_stopped:
        # WHY (orchestrator, 2026-10-22): Stop all is tested live only while it changes nothing
        args["precondition"] = "all_boards_stopped"
        moving = {can_id: mode for can_id, mode in found.items() if mode != 0}
        if moving:
            return _refusal(
                "BoardsNotStopped",
                "--only-if-stopped: "
                + ", ".join(f"CAN {can_id} reports mode {mode}" for can_id, mode in moving.items())
                + ", not 0 (stopped): nothing sent",
                **args,
            )
    step = plan_action(action_name, adapter, None, request, target_ids=found)[-1]
    if action_name == "open_console":
        log = request.log_dir / f"{request.stamp}-open_console.log"
        pid = (seams.spawn_detached or _spawn_detached)(step.argv, log)
        return {
            "done": True,
            "message": f"tview opened on CAN {_ids_text(found)} (pid {pid}); it holds the port "
            "until you close it",
            "args": {**args, "command": list(step.argv), "pid": pid, "log": str(log)},
        }
    result = _run_step(step, request, seams, "stop_all")
    outcome = _subprocess_outcome(step, result, f"stop sent to CAN {_ids_text(found)}")
    outcome["args"] = {**args, **outcome["args"]}
    return outcome


def _set_id(adapter: Adapter, node: int, seams: Seams, request: ActRequest) -> dict:
    """set_id: exactly one board answers ``node`` and none answers the new id, then reassign."""

    moteus = seams.moteus if seams.moteus is not None else _load_moteus()
    new_id = request.new_id

    async def check(transport: Any) -> tuple[list[str | None], bool]:
        answers = await probe_id(transport, moteus, node, ID_PROBE_QUERIES)
        taken = await _ask(
            transport, moteus.Controller(id=new_id, transport=transport), QUERY_REPLY_BOUND_S
        )
        return answers, taken is not None

    try:
        answers, taken = _on_the_bus(adapter, moteus, check, request.options.timeout_s)
    except (asyncio.TimeoutError, TimeoutError):
        return {
            "done": False,
            "code": "ActionFailed",
            "severity": "error",
            "message": "the id checks ran out of time: nothing sent",
        }
    uuids = sorted({answer for answer in answers if answer})
    args: dict[str, Any] = {"uuid_reads": _uuid_reads_text(answers)}
    if all(answer is None for answer in answers):
        return _refusal("SourceNotAnswering", f"CAN {node} does not answer: nothing sent", **args)
    if len(uuids) > 1:
        return _refusal(
            "SourceIdShared",
            f"two boards answer CAN {node} ({', '.join(uuid[:8] for uuid in uuids)}): connect the "
            "board to change alone (or on another adapter), then change its id",
            **args,
        )
    if taken:
        return _refusal(
            "NewIdTaken", f"CAN {new_id} already answers on this bus: pick a free id", **args
        )
    if not uuids:
        args["note"] = (
            f"CAN {node} has no readable UUID registers: one board answering it is not proven"
        )
    step = plan_action("set_id", adapter, node, request)[-1]
    result = _run_step(step, request, seams, f"set_id-can{node}-to-{new_id}")
    outcome = _subprocess_outcome(step, result, f"CAN {node} is now CAN {new_id} (saved)")
    outcome["args"] = {**args, **outcome["args"]}
    return outcome


def _update_config(adapter: Adapter, node: int, seams: Seams, request: ActRequest) -> dict:
    """Back up the board's config, check the recorded file names this board, write it."""

    backup_step, _check, restore_step = plan_action("update_config", adapter, node, request)
    recorded = recorded_config_path(request.options, node)
    backup = Path(backup_step.stdout_to)
    saved = _run_step(backup_step, request, seams, f"update_config-can{node}-backup")
    args: dict[str, Any] = {"recorded": str(recorded), "backup": str(backup), "backup_step": saved}
    if saved["returncode"] != 0 or not _read_text(backup):
        failed = _subprocess_outcome(backup_step, saved, "")
        failed["message"] = f"the backup of CAN {node}'s config failed: nothing written; " + (
            failed["message"] if saved["returncode"] != 0 else "the dump was empty"
        )
        failed.update(done=False, code="ActionFailed", severity="error", args=args)
        return failed
    live = _config_uuid(_config_values(_read_text(backup)))
    wanted = _config_uuid(_config_values(_read_text(recorded)))
    if wanted and live != wanted:
        # WHY: a CAN id can move between boards; the recorded file belongs to one physical board
        return _refusal(
            "RecordedConfigOtherBoard",
            f"{recorded} is the config of the board with UUID {wanted[:8]}; CAN {node} is "
            f"{live[:8] or 'a board whose UUID the dump does not show'}: nothing written (its "
            f"config is backed up at {backup})",
            **args,
        )
    written = _run_step(restore_step, request, seams, f"update_config-can{node}-restore")
    outcome = _subprocess_outcome(
        restore_step, written, f"recorded config written to CAN {node}; its old one is at {backup}"
    )
    not_set = _not_set_lines(_tail(Path(written["log"]), written["log_offset"], lines=10**6))
    if not_set:
        args["not_set"] = not_set
        if outcome["done"]:
            outcome["message"] += f"; {len(not_set)} line(s) could not be set"
    outcome["args"] = {**args, **outcome["args"]}
    return outcome


# =========================================================================== CLI


def _ids(text: str) -> tuple[int, ...]:
    ids = set()
    for token in text.replace(",", " ").split():
        low, _, high = token.partition("-")
        ids.update(range(int(low), int(high or low) + 1))
    if any(not 1 <= can_id <= 126 for can_id in ids):
        raise argparse.ArgumentTypeError("CAN ids are 1-126")
    return tuple(sorted(ids))


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="python -m driver_moteus.diagnostics",
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    # WHY these before the verb: a host runs `<command> diagnose --device <id>`, so what one
    # installation needs (where its inventory, firmware cache and bus lock live) is part of the
    # fixed command.
    parser.add_argument(
        "--bus-lock", type=Path, default=DEFAULT_BUS_LOCK, help="the rack bus lock (LOCK_NB)"
    )
    parser.add_argument(
        "--inventory", type=Path, help="a rack inventory directory: last-known ids per adapter"
    )
    parser.add_argument(
        "--expect-ids", type=_ids, default=(), help="boards that should answer, e.g. 1,14,15"
    )
    parser.add_argument("--firmware-cache", type=Path, default=DEFAULT_FIRMWARE_CACHE)
    parser.add_argument(
        "--timeout",
        dest="timeout_s",
        type=float,
        default=DEFAULT_TIMEOUT_S,
        help="seconds for the whole bus check; what it measured by then is reported",
    )
    parser.add_argument(
        "--expected-period",
        dest="expected_period_s",
        type=float,
        help="the host's schedule, stamped on every status so the host can tell it went stale",
    )
    parser.add_argument(
        "--conveyor",
        dest="conveyors",
        action="append",
        metavar="[ADAPTER:]ID[=M_PER_REV]",
        help="a board that drives a conveyor belt (belt metres per output revolution, default the cell belt's "
        "0.15708): adds a conveyor entity and reading beside its servo reading; repeat for several. ADAPTER (an "
        "fdcanusb serial, 12038DC8:51) asks that id on that adapter even outside the scan's CAN 1-32; a bare ID is "
        "asked by name only when this machine has one adapter",
    )
    parser.add_argument(
        "--moteus-tool",
        help="the official moteus_tool (default: on PATH, else ~/.local/bin/moteus_tool)",
    )
    parser.add_argument(
        "--firmware-updater",
        type=Path,
        default=DEFAULT_FIRMWARE_UPDATER,
        help="update-moteus-firmware's update_moteus_firmware.py",
    )
    parser.add_argument(
        "--config-dir",
        type=Path,
        default=DEFAULT_CONFIG_DIR,
        help="recorded configs, one can-<id>.cfg per board (a --dump-config file); backups go to "
        "<dir>/backups/",
    )
    parser.add_argument(
        "--loaded-ids",
        type=_ids,
        default=(),
        help="boards whose joint has a hard stop or a gravity load, e.g. 1 (confirms name them)",
    )
    parser.add_argument(
        "--hardware-folder",
        type=Path,
        action="append",
        help="a deployment's hardware folder (robot_msgs hwc/1): the motor wired to each board it names on this adapter; "
        "repeat it for several deployments (each applies only to the adapter its bus names)",
    )
    parser.add_argument(
        "--description-for",
        metavar="FOLDER_NAME",
        help="the hardware folder (directory name) --description-parts belongs to; without it, every folder's joints",
    )
    parser.add_argument(
        "--description-parts",
        metavar="MODULE:ATTRIBUTE",
        help="the robot description's parts list (entries with .part_id and .role), e.g. bam_robot_descriptions.pendulum:PARTS: "
        "every part the hardware folder does not name is listed on its joint too",
    )
    parser.add_argument(
        "--description-path",
        type=Path,
        help="the directory --description-parts' module is imported from (put first on sys.path, only when it is read)",
    )
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("describe", help="what this plugin matches and the actions it registers")
    for name in ("diagnose", "act"):
        sub = commands.add_parser(name)
        sub.add_argument(
            "--device",
            required=True,
            help=(
                "a serial, /dev/serial/by-id path, /dev/ttyACM path, usb:0483:5740:<serial> or "
                "USB port"
            ),
        )
        sub.add_argument(
            "--path",
            dest="path_root",
            help=(
                "the adapter's tree path (default: $IO_DIAGNOSTICS_DEVICE_PATH, else "
                "fdcanusb-<serial>)"
            ),
        )
    diagnose_parser = commands.choices["diagnose"]
    diagnose_parser.add_argument(
        "--range", dest="scan_range", type=int, nargs=2, default=SCAN_RANGE, metavar=("LOW", "HIGH")
    )
    diagnose_parser.add_argument(
        "--queries", type=int, default=DEFAULT_QUERIES, help="reply-loss queries per board"
    )
    diagnose_parser.add_argument("--no-config", dest="read_config", action="store_false")
    diagnose_parser.add_argument("--no-identity", dest="read_identity", action="store_false")
    diagnose_parser.add_argument(
        "--passive", action="store_true", help="never touch the bus: sysfs + files only"
    )
    act_parser = commands.choices["act"]
    # WHY no argparse choices: an unknown action must still come back as a record (ActionRefused),
    # not exit 2.
    act_parser.add_argument("--action", required=True, help=", ".join(sorted(ACTIONS)))
    act_parser.add_argument("--node", type=int, help="CAN id, for a node action")
    act_parser.add_argument("--confirm", help="the token from the ConfirmationRequired event")
    act_parser.add_argument(
        "--dry-run",
        action="store_true",
        help="run nothing: print one action-result line with the exact argv and the preconditions",
    )
    act_parser.add_argument("--new-id", type=int, help="set_id: the board's new CAN id")
    act_parser.add_argument(
        "--only-if-stopped",
        action="store_true",
        help="stop_all: refuse unless every answering board reports mode 0 (for a live test)",
    )
    return parser


def _options(args: argparse.Namespace, environment: Mapping[str, str]) -> DiagnoseOptions:
    names = {spec.name for spec in dataclasses.fields(DiagnoseOptions)}
    chosen = {
        name: value for name, value in vars(args).items() if name in names and value is not None
    }
    folders = chosen.get("hardware_folder")
    if isinstance(folders, list):  # one flag stays a Path, as before; several are a tuple
        chosen["hardware_folder"] = folders[0] if len(folders) == 1 else tuple(folders)
    if "scan_range" in chosen:
        chosen["scan_range"] = tuple(chosen["scan_range"])
    if not chosen.get("path_root") and environment.get("IO_DIAGNOSTICS_DEVICE_PATH"):
        # the host's own row for this device, so the adapter entity IS that row
        chosen["path_root"] = environment["IO_DIAGNOSTICS_DEVICE_PATH"]
    nodes, rig = expected_from_env(environment.get(EXPECTED_ENV))
    if nodes is not None:
        chosen["expected_nodes"] = nodes
        chosen["expected_by"] = (
            f"{rig} (io-diagnostics expected setup)" if rig else "io-diagnostics expected setup"
        )
    return DiagnoseOptions(**chosen)


def _skeleton_device(environment: Mapping[str, str]) -> dict:
    """The host's OS skeleton dict for the device (``IO_DIAGNOSTICS_DEVICE``), or {}."""

    try:
        device = json.loads(environment.get("IO_DIAGNOSTICS_DEVICE") or "{}")
    except ValueError:
        return {}
    return device if isinstance(device, dict) else {}


def _emit(records: Iterable[Mapping[str, Any]]) -> None:
    for record in records:
        # WHY allow_nan=False: NaN is not JSON; measurement() already turns non-finite numbers into
        # None.
        sys.stdout.write(json.dumps(record, separators=(",", ":"), allow_nan=False) + "\n")
    sys.stdout.flush()


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.command == "describe":
        _emit([describe(args.inventory)])
        return 0
    options = _options(args, os.environ)
    seams = Seams()
    seams.skeleton = _skeleton_device(os.environ)
    # WHY stdout is redirected while a check runs: the reused tools print progress, and stdout is
    # the protocol.
    with contextlib.redirect_stdout(sys.stderr):
        if args.command == "diagnose":
            records = diagnose(args.device, options, seams)
        else:
            records = act(
                args.device,
                args.action,
                node=args.node,
                confirm=args.confirm,
                options=options,
                seams=seams,
                dry_run=args.dry_run,
                new_id=args.new_id,
                only_if_stopped=args.only_if_stopped,
            )
    _emit(records)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
