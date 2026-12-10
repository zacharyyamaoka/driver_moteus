"""A guarded config write on ONE board: backup first, read each key back, restore on any mismatch, then (only then) flash.

Lifted from bam_ws ``bam_rack_twin.hardware.configwrite`` (docs/provenance.md), rewritten only where it reached into the
rack: it now runs over this driver's ``conf_get`` / ``conf_set`` / ``conf_write``, so it runs on the twin exactly as on
a board (and is tested there). Every write:

1. refuses a board that is not stopped (mode 0), or with ``allow_holding`` not holding (10) or braking (11/15);
2. saves the board's config before anything changes: the whole table (the twin's ``conf_enumerate``, or the vendor's
   ``moteus_tool --dump-config`` on a real adapter, restorable with ``--restore-config``), else the keys about to
   change, read one by one (a partial backup, said so in the receipt);
3. reads each key, sets it, reads it back; a value that does not read back restores every key already set and
   refuses, with nothing flashed;
4. only then ``conf write`` (flash), when ``persist`` and the board is stopped.

WHY (lifted, Zach 2026-10-23: "you have complete permission to update configs and firmware ... as you deem suitable"):
permission is not a reason to write blind. WHY flash only from mode 0 (lifted, 2026-11-13 22:36Z): a flash write on a
board that is controlling stalls its control interrupt; all four wrist boards faulted 37 (PWM cycle overrun) and went
limp.

Left in bam_ws on purpose: the rack's bus lock and port-holder check (``bam_rack_twin.hardware.board``). They are the
rack's ownership rules, not the driver's; the hardware interface that owns a bus takes its lock before calling this.
"""

from __future__ import annotations

import datetime
import json
import math
import subprocess
import sys
from collections.abc import Mapping
from pathlib import Path
from typing import Any

from .hardware import MoteusConfigError

DUMP_TIMEOUT_S = 60.0
RELATIVE_TOLERANCE = 1e-6
HOLDING_MODES = (10, 11, 15)


class Refused(RuntimeError):
    """The write did not happen (or was rolled back); the message says why."""


def parse_assignments(items: list[str]) -> dict[str, float]:
    values: dict[str, float] = {}
    for item in items:
        key, sep, raw = item.partition("=")
        if not sep or not key.strip():
            raise Refused(f"REFUSED: --set wants key=value, got {item!r}")
        value = float(raw)
        if not math.isfinite(value):
            raise Refused(f"REFUSED: {key} = {raw} is not a finite number")
        values[key.strip()] = value
    return values


def dump_config(can_id: int, port: str, path: Path) -> Path:
    """The board's full config as ``moteus_tool --dump-config`` prints it (the vendor tool's own backup format)."""

    result = subprocess.run(
        [sys.executable, "-m", "moteus.moteus_tool", "--target", str(can_id), "--fdcanusb", port, "--dump-config"],
        capture_output=True, text=True, timeout=DUMP_TIMEOUT_S, check=False,
    )
    lines = [line for line in result.stdout.splitlines() if line.strip()]
    if result.returncode != 0 or len(lines) < 50 or not any(line.startswith("id.id ") for line in lines):
        raise Refused(f"REFUSED: CAN {can_id} config backup failed (rc {result.returncode}, {len(lines)} lines): "
                      f"{result.stderr.strip()[-300:]}")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path


async def backup_config(servo: Any, stem: Path, changing: tuple[str, ...]) -> tuple[Path, str]:
    """(backup path, kind): the whole table when the backend can give it, else the keys about to change."""

    enumerate_ = getattr(servo, "conf_enumerate", None)
    if callable(enumerate_):
        path = stem.with_suffix(".cfg")
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("\n".join(await enumerate_()) + "\n", encoding="utf-8")
        return path, "full (conf enumerate)"
    port = getattr(getattr(servo, "config", None), "fdcanusb", None)
    if port:
        from .driver import adapter_path

        try:
            return dump_config(servo.can_id, adapter_path(port), stem.with_suffix(".cfg")), \
                "full (moteus_tool --dump-config)"
        except (Refused, subprocess.TimeoutExpired):
            pass
    values = {}
    for key in changing:
        try:
            values[key] = await servo.conf_get(key)
        except MoteusConfigError as error:
            raise Refused(f"REFUSED: CAN {servo.can_id} backup failed: {key} could not be read ({error.reply})") from None
    path = stem.with_suffix(".json")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps({"can_id": servo.can_id, "keys": values}, indent=1) + "\n", encoding="utf-8")
    return path, f"partial ({len(values)} keys read one by one)"


async def guarded_write(servo: Any, values: Mapping[str, float], backup_dir: Path, *, persist: bool = False,
                        allow_holding: bool = False, reason: str = "") -> dict[str, Any]:
    """Write ``values`` to the board behind ``servo`` the guarded way; returns the receipt (also written to disk)."""

    state = await servo.query()
    mode = int(state.mode if state.mode is not None else -1)
    if mode != 0 and not (allow_holding and mode in HOLDING_MODES):
        raise Refused(f"REFUSED: CAN {servo.can_id} is in mode {mode}, not stopped; a config is written only on an idle "
                      "board (or allow_holding)")
    if persist and mode != 0:
        raise Refused(f"REFUSED: CAN {servo.can_id} is in mode {mode}: flashing (conf write) while it controls faults it "
                      "37 (PWM overrun) and drops it limp; flash only a stopped board, or write RAM only")
    stamp = datetime.datetime.now(datetime.UTC).strftime("%Y%m%dT%H%M%SZ")
    backup, backup_kind = await backup_config(servo, Path(backup_dir) / f"can{servo.can_id}-{stamp}-before", tuple(values))
    changed: dict[str, dict[str, float]] = {}
    try:
        for key, value in values.items():
            try:
                before = await servo.conf_get(key)
            except MoteusConfigError as error:
                raise Refused(f"REFUSED: CAN {servo.can_id} {key} could not be read ({error.reply}); nothing written for it") from None
            await servo.conf_set(key, value)
            changed[key] = {"before": before, "requested": value}
            after = await servo.conf_get(key)
            if not math.isclose(after, value, rel_tol=RELATIVE_TOLERANCE, abs_tol=1e-9):
                raise Refused(f"REFUSED: CAN {servo.can_id} {key} reads back {after}, not {value}")
            changed[key]["after"] = after
    except BaseException:
        for key, entry in changed.items():  # WHY: hand the board back exactly as found; nothing was flashed yet
            await servo.conf_set(key, entry["before"])
        raise
    if persist:
        await servo.conf_write()
    receipt = {
        "schema": "driver-moteus/config-write-1", "can_id": servo.can_id, "environment": servo.environment,
        "utc": stamp, "changed": changed, "flashed": persist, "backup": str(backup), "backup_kind": backup_kind,
        "reason": reason,
    }
    receipt_path = Path(backup_dir) / f"can{servo.can_id}-{stamp}-write.json"
    receipt_path.write_text(json.dumps(receipt, indent=1) + "\n", encoding="utf-8")
    receipt["receipt"] = str(receipt_path)
    return receipt


__all__ = ["Refused", "backup_config", "dump_config", "guarded_write", "parse_assignments"]
