"""The owner-free utilities RobotDx runs with NO owner attached (robot_drivers PEP 0007; robot-driver.toml's
``[[driver.utility]]`` entries with ``module = "driver_moteus.ownerless"``).

    python -I -m driver_moteus.ownerless --device usb:0483:5740:272813EF --utility update_firmware --node can/14 [--dry-run]

Prints exactly ONE JSON line, a ``UtilityResult``: ``{"name", "ok", "message", "dry_run", "values"}``. Exit 0 = ok,
2 = refused (port held, unknown utility, a missing argument, not attached), anything else = it ran and failed.

It delegates to ``diagnostics.act`` (the same ACTIONS, plan and gate the moteus_servo plugin uses), so the dry run's
command is the argv the real run executes.

WHY the port_free preflight on the dry run too: every utility here is ``exclusive`` (it opens the adapter itself with
moteus_tool or the firmware updater), so a held port (the owner, tview, a peer) is the answer the person needs before
confirming. Reading who holds it is /proc only and never opens the bus.

WHY the real run computes the driver's own confirm token: RobotDx already showed the confirm text and the person
confirmed it through RobotDx's own dry-run -> token flow; the token here only guards this driver's own ``act`` CLI.
"""

from __future__ import annotations

import argparse
import contextlib
import json
import re
import sys
from typing import Any, TextIO

from . import diagnostics

# WHY these five (seeded from diagnostics.ACTIONS by the RobotDx device-pages contract): each opens the adapter only
# behind port_free. check_comms is the contract's standard utility (the owner answers it); open_console (tview) is
# interactive and cannot print one JSON line; clear_faults / stop_all / update_config stay owner-side.
UTILITIES = ("update_firmware", "check_firmware", "set_id", "calibrate", "reboot")

OK, REFUSED, FAILED = 0, 2, 1
_REFUSALS = {"ActionRefused", "ActionBlocked", "ConfirmationRequired"}
_NODE = re.compile(r"(?:^|/)(?:can/)?(\d+)$")


def _node_of(text: str | None) -> int | None:
    """``can/14``, ``fdcanusb-272813EF/can/14`` or ``14`` -> 14."""

    if text is None:
        return None
    match = _NODE.search(text.strip())
    if not match:
        raise ValueError(f"--node {text!r} is not a board (can/<id>)")
    return int(match[1])


def _device_of(text: str) -> str:
    # PEP 0006's device names may carry the USB port after "@" (usb:0483:5740:272813EF@1-3); resolve by the serial
    return text.split("@", 1)[0]


def result(name: str, ok: bool, message: str, dry_run: bool, values: dict | None = None) -> dict:
    return {"name": name, "ok": ok, "message": message, "dry_run": dry_run, "values": dict(values or {})}


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="python -m driver_moteus.ownerless",
        description="Run one moteus utility with no owner attached; prints one UtilityResult JSON line.",
    )
    parser.add_argument("--device", required=True, help="the adapter: usb:VID:PID:SERIAL, a by-id path or a serial")
    # WHY no argparse choices: an unknown utility must still come back as one refused JSON line (exit 2)
    parser.add_argument("--utility", required=True, help=f"one of {', '.join(UTILITIES)}")
    parser.add_argument("--node", help="the board, can/<id> (node-scoped utilities)")
    parser.add_argument("--new-id", type=int, help="set_id: the board's new CAN id")
    parser.add_argument("--dry-run", action="store_true", help="plan only: what it would run and check; runs nothing")
    return parser


def run(
    device: str,
    utility: str,
    *,
    node: int | None = None,
    new_id: int | None = None,
    dry_run: bool = False,
    options: diagnostics.DiagnoseOptions | None = None,
    seams: diagnostics.Seams | None = None,
) -> tuple[int, dict]:
    """``(exit code, UtilityResult)``."""

    options = options or diagnostics.DiagnoseOptions()
    seams = seams or diagnostics.Seams()
    if utility not in UTILITIES:
        why = "is interactive" if utility == "open_console" else "is not an owner-free utility of driver_moteus"
        return REFUSED, result(utility, False, f"{utility!r} {why} (owner-free: {', '.join(UTILITIES)})", dry_run)
    action = diagnostics.ACTIONS[utility]
    if action.scope == "device":
        node = None
    elif node is None:
        return REFUSED, result(utility, False, f"{utility} acts on one board: pass --node can/<id>", dry_run)
    adapter = diagnostics.resolve(_device_of(device), seams)
    if adapter.by_id is None:
        return REFUSED, result(utility, False, f"adapter {adapter.serial} is not attached", dry_run)
    # the port_free preflight (see the module docstring): /proc only, never the bus
    port_holders = seams.port_holders or diagnostics._driver_tools().config_probe.find_port_holders
    holders = list(port_holders(adapter.by_id))
    if holders:
        return REFUSED, result(
            utility,
            False,
            f"blocked: port held by {', '.join(holders)}; stop its owner first (needs the device without its owner)",
            dry_run,
            {"reason": "PortBusy", "holders": holders},
        )
    confirm = None
    if not dry_run:
        extra = str(new_id) if utility == "set_id" and new_id is not None else ""
        confirm = diagnostics.confirm_token(utility, adapter.serial, node, seams.clock(), extra)
    records = diagnostics.act(
        device=_device_of(device),
        action_name=utility,
        node=node,
        confirm=confirm,
        options=options,
        seams=seams,
        dry_run=dry_run,
        new_id=new_id,
    )
    last = records[-1] if records else {}
    if dry_run and last.get("record") == "action-result":
        values = {key: last[key] for key in ("command", "steps", "preconditions", "confirm", "danger") if key in last}
        return OK, result(utility, True, f"would run: {' '.join(values.get('command') or []) or action.title}", True, values)
    code = last.get("code", "")
    values = {"code": code, "path": last.get("path"), "args": last.get("args") or {}}
    if dry_run:  # act refused before planning (an unknown node, set_id without --new-id)
        return REFUSED, result(utility, False, last.get("message", "refused"), True, values)
    if code == "ActionCompleted":
        values["records"] = len(records) - 1
        return OK, result(utility, True, last.get("message") or f"{utility} done", False, values)
    if code in _REFUSALS:
        return REFUSED, result(utility, False, last.get("message", "refused"), False, values)
    return FAILED, result(utility, False, last.get("message", f"{utility} failed"), False, values)


def main(
    argv: list[str] | None = None,
    *,
    options: diagnostics.DiagnoseOptions | None = None,
    seams: diagnostics.Seams | None = None,
    out: TextIO | None = None,
) -> int:
    out = out or sys.stdout
    args = build_parser().parse_args(argv)
    name = args.utility
    try:
        node = _node_of(args.node)
    except ValueError as error:
        code, line = REFUSED, result(name, False, str(error), args.dry_run)
    else:
        try:
            # WHY stdout redirected: the contract is ONE JSON line on stdout; anything a step prints goes to stderr
            with contextlib.redirect_stdout(sys.stderr):
                code, line = run(
                    args.device,
                    name,
                    node=node,
                    new_id=args.new_id,
                    dry_run=args.dry_run,
                    options=options,
                    seams=seams,
                )
        except Exception as error:  # noqa: BLE001 - still one line: the host reads it
            code, line = FAILED, result(name, False, f"{type(error).__name__}: {error}", args.dry_run)
    out.write(json.dumps(line, default=_plain) + "\n")
    out.flush()
    return code


def _plain(value: Any) -> Any:
    return str(value)


if __name__ == "__main__":
    raise SystemExit(main())
