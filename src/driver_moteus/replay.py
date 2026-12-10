"""Success ladder D2: the firmware twin replays a recorded real ``conf`` session and must answer it identically.

A session is a real board's full config dump taken first (``moteus_tool --dump-config`` / ``conf enumerate``), then
``conf`` lines and the board's replies, in order. ``replay`` boots the firmware twin from that dump and sends the same
lines through the pure core (``firmware_twin.conf_set`` / ``conf_get``); every accept / reject (``OK`` / ``ERR ...``)
and every value read back (a clamp shows up here) must match. Physics is not compared: this rung is the board's
config behaviour only.

Two recording formats load:

- ``driver-moteus/conf-session-1`` (JSONL, written by ``record``): a header line ``{"schema", "can_id", "image",
  ...}`` then one line per step ``{"op": "get"|"set", "key", "value", "reply"}``; ``reply`` is the board's line
  (``OK``, ``ERR ...``) for a set, and the printed value (or ``ERR ...``) for a get.
- bam_rack_twin's ``bam-rack-twin/config-write-1`` (the guarded writes of 2026-11-15/16, ``*-write.json`` beside their
  ``*-before.cfg``): for each changed key, ``get`` -> ``before``, ``set requested`` -> ``OK``, ``get`` -> ``after``.

The recorder (``record``) runs on a real board and is never run by the tests: it needs ``DRIVER_MOTEUS_REAL=1``, an
explicit adapter, and writes RAM only (each key restored to its value before the session; never ``conf write``).

    python -m driver_moteus.replay replay /archive/datasets/bam_rig/onedof_2026-11-15/config_backups/*-write.json
"""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import os
import struct
import sys
from collections.abc import Iterable, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from . import firmware_twin as core
from .conf_table import FLOAT, ConfError, ConfTable, parse_like_mjlib

SCHEMA = "driver-moteus/conf-session-1"
RACK_TWIN_SCHEMA = "bam-rack-twin/config-write-1"


@dataclass(frozen=True)
class Step:
    op: str  # "get" | "set"
    key: str
    value: str | None  # what was sent (a set); None for a get
    reply: str  # the board's line: "OK" / "ERR ..." for a set, the printed value / "ERR ..." for a get


@dataclass(frozen=True)
class Session:
    image: Path
    steps: tuple[Step, ...]
    source: str
    can_id: int | None = None


@dataclass(frozen=True)
class Mismatch:
    index: int
    step: Step
    twin_reply: str

    def __str__(self) -> str:
        sent = f" {self.step.value}" if self.step.value is not None else ""
        return (f"step {self.index}: conf {self.step.op} {self.step.key}{sent}: board {self.step.reply!r}, "
                f"twin {self.twin_reply!r}")


def _render(value: Any) -> str:
    return format(value, "g") if isinstance(value, float) else str(value)


def load(path: str | Path) -> Session:
    path = Path(path)
    if path.suffix == ".jsonl":
        lines = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]
        header, rows = lines[0], lines[1:]
        if header.get("schema") != SCHEMA:
            raise ValueError(f"{path}: not a {SCHEMA} recording")
        image = Path(header["image"])
        image = image if image.is_absolute() else path.parent / image
        steps = tuple(Step(row["op"], row["key"], row.get("value"), row["reply"]) for row in rows)
        return Session(image, steps, str(path), header.get("can_id"))
    record = json.loads(path.read_text(encoding="utf-8"))
    if record.get("schema") != RACK_TWIN_SCHEMA:
        raise ValueError(f"{path}: schema {record.get('schema')!r} is neither {SCHEMA} nor {RACK_TWIN_SCHEMA}")
    steps: list[Step] = []
    for key, change in record["changed"].items():
        steps += [Step("get", key, None, _render(change["before"])),
                  Step("set", key, _render(change["requested"]), "OK"),
                  Step("get", key, None, _render(change["after"]))]
    image = Path(record["backup"])
    if not image.exists():  # moved with its folder: the dump sits beside the write record
        image = path.with_name(Path(record["backup"]).name)
    return Session(image, tuple(steps), str(path), record.get("can_id"))


def _same_value(table: ConfTable, key: str, recorded: str, twin: float | int) -> bool:
    ctype = table.key(key).ctype
    board = parse_like_mjlib(ctype, recorded)
    if ctype != FLOAT:
        return int(board) == int(twin)
    if math.isnan(board) or math.isnan(twin):
        return math.isnan(board) and math.isnan(twin)
    # WHY float32: the board stores C floats and prints them with %g; the twin keeps float64.
    return struct.pack("<f", board) == struct.pack("<f", twin)


def replay(session: Session) -> list[Mismatch]:
    """Every step where the twin answers differently from the recorded board (empty: D2 holds for this session)."""

    state = core.initial_state(image=session.image)
    mismatches: list[Mismatch] = []
    for index, step in enumerate(session.steps):
        if step.op == "set":
            try:
                state = core.conf_set(state, step.key, step.value)
                twin_reply = "OK"
            except ConfError as error:
                twin_reply = str(error)
            if twin_reply != step.reply.strip():
                mismatches.append(Mismatch(index, step, twin_reply))
        elif step.op == "get":
            try:
                value = core.conf_get(state, step.key)
            except ConfError as error:
                if str(error) != step.reply.strip():
                    mismatches.append(Mismatch(index, step, str(error)))
                continue
            if step.reply.startswith("ERR") or not _same_value(state.board.conf, step.key, step.reply, value):
                mismatches.append(Mismatch(index, step, _render(value)))
        else:
            raise ValueError(f"{session.source}: step {index} has op {step.op!r} (get, set)")
    return mismatches


# ---------------------------------------------------------------------------------------------- the recorder


def dump_with_vendor_tool(can_id: int, adapter_path: str, image: Path, moteus_tool: str = "moteus_tool") -> Path:
    """The session's starting image, from the vendor's own tool (never this driver): ``moteus_tool --dump-config``."""

    import subprocess

    completed = subprocess.run([moteus_tool, "--target", str(can_id), "--fdcanusb", adapter_path, "--dump-config"],
                               capture_output=True, text=True, timeout=120, check=True)
    image.write_text(completed.stdout, encoding="utf-8")
    return image


async def record_session(servo: Any, can_id: int, image: Path, out: Path, sets: Sequence[tuple[str, str]]) -> Path:
    """On a REAL board whose dump is already at ``image``: for each (key, value) get / set / get, then restore every
    key's value from before (RAM only; never ``conf write``). Writes the JSONL ``out`` and returns it."""

    from .hardware import MoteusConfigError

    async def get(key: str) -> str:
        try:
            return _render(await servo.conf_get(key))
        except MoteusConfigError as error:
            return error.reply

    rows: list[dict[str, Any]] = []
    restore: list[tuple[str, str]] = []
    try:
        for key, value in sets:
            before = await get(key)
            rows.append({"op": "get", "key": key, "reply": before})
            try:
                await servo.conf_set(key, value)
                reply = "OK"
                if not before.startswith("ERR"):
                    restore.append((key, before))
            except MoteusConfigError as error:
                reply = error.reply
            rows.append({"op": "set", "key": key, "value": value, "reply": reply})
            rows.append({"op": "get", "key": key, "reply": await get(key)})
    finally:
        for key, value in reversed(restore):
            await servo.conf_set(key, value)
    header = {"schema": SCHEMA, "can_id": can_id, "image": image.name}
    out.write_text("\n".join(json.dumps(row) for row in [header, *rows]) + "\n", encoding="utf-8")
    return out


def _sets(items: Iterable[str]) -> list[tuple[str, str]]:
    pairs = []
    for item in items:
        key, sep, value = item.partition("=")
        if not sep:
            raise SystemExit(f"--set wants key=value, got {item!r}")
        pairs.append((key, value))
    return pairs


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m driver_moteus.replay", description=__doc__.split("\n\n")[0])
    verbs = parser.add_subparsers(dest="verb", required=True)
    play = verbs.add_parser("replay", help="replay recordings on the firmware twin; exit 1 on any mismatch")
    play.add_argument("recordings", nargs="+", type=Path)
    rec = verbs.add_parser("record", help="record a session on a REAL board (needs DRIVER_MOTEUS_REAL=1)")
    rec.add_argument("--can-id", type=int, required=True)
    rec.add_argument("--fdcanusb", required=True, help="the adapter's serial or /dev path (never autodetect)")
    rec.add_argument("--out", type=Path, required=True, help="the .jsonl to write; the dump goes beside it")
    rec.add_argument("--moteus-tool", default="moteus_tool", help="the vendor tool (pipx: ~/.local/bin/moteus_tool)")
    rec.add_argument("--set", action="append", default=[], metavar="KEY=VALUE",
                     help="a conf set to send (repeat). Include refusals and clamps: a bad key, pwm_rate_hz 70000, ...")
    args = parser.parse_args(argv)
    if args.verb == "replay":
        failed = 0
        for path in args.recordings:
            session = load(path)
            mismatches = replay(session)
            failed += bool(mismatches)
            print(f"{'PASS' if not mismatches else 'FAIL'} {path} ({len(session.steps)} steps)")
            for mismatch in mismatches:
                print(f"  {mismatch}")
        return 1 if failed else 0
    if os.environ.get("DRIVER_MOTEUS_REAL") != "1":
        print("record talks to a real board: set DRIVER_MOTEUS_REAL=1 (and make sure no one else holds the adapter)",
              file=sys.stderr)
        return 2
    from .config import MoteusConfig
    from .driver import MoteusServo, adapter_path

    image = dump_with_vendor_tool(args.can_id, adapter_path(args.fdcanusb), args.out.with_suffix(".cfg"),
                                  args.moteus_tool)
    # WHY after the dump, never at once: the vendor tool and this driver must not hold the adapter together.
    servo = MoteusServo(MoteusConfig(fdcanusb=args.fdcanusb), args.can_id)
    try:
        out = asyncio.run(record_session(servo, args.can_id, image, args.out, _sets(args.set)))
    finally:
        servo.close()
    print(out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
