"""The rack's installed boards as GENUINE release images on one simulated CAN-FD bus (``backend="release"`` of
``rack_acceptance.RackTwinAcceptance``; S1 only).

Each installed slot's board runs its release ELF, unmodified, in Renode (``emulator/can_bridge.py``) on the platform of
its MEASURED board model; all boards of one adapter share one ``SharedEmulatedBus``. Per board, three inputs, kept
apart from the deployment record (which stays the grading oracle):

- **image**: the release ELF of the firmware the board was MEASURED running (2026-12-11 readback: sw_version 1.1.2),
  from the offline firmware cache, sha256-checked; the S1.image fault runs the genuine 1.0.0 release instead.
- **OTP** (SIMULATION INPUT): the 16-byte UUID the board REPORTED over CAN in the 2026-12-11 identity readback
  (``READBACK``, entity ``fdcanusb-<adapter>/can/<id>``), placed at 0x1FFF7000 where fw/uuid.cc reads it, the rest of
  the 1 KB OTP erased. This is a register readback re-expressed as OTP, not a raw OTP dump: the real chip's other OTP
  bytes are unknown (the image reads only those 16).
- **config page**: written by the IMAGE ITSELF: an erased page boots as id 1; the host sends ``conf set id.id <the id
  the board was measured answering on>`` and ``conf write`` over the tunnel; the page the firmware programmed is saved
  and the board cold-boots from it. Cached on disk by (ELF sha, platform, id, OTP sha) with its provisioning receipt.

A board with no readback row gets an erased OTP (no measured identity): its uuid row must then fail, never pass.

S2 adds a fourth input, the board's MEASURED CONFIG (``measured_config``), also kept apart from the record:

- **base**: the newest whole config dump on the archive (``moteus_tool --dump-config`` backups, the commissioning
  ``*-before-whole.cfg``, the bring-up ``board_configs``) whose ``uuid.uuid.*`` bytes are the board's measured UUID,
  taken at or before the readback (so a dump of another board that once sat on that id is never used);
- **logged writes** between that dump and the readback on the same adapter (``bam-rack-twin/config-write-1``), each
  write's "after" values in time order;
- **readback overlay**: the config rows the 2026-12-11 readback measured on the board itself (newest; wins).

The S2 keys of that config are set by the IMAGE (``conf set`` + ``conf write`` over the tunnel) on a fresh page and the
board cold-boots from what it programmed. The other ~2100 keys stay at the image's defaults: S2 reads only its 16.

Needs Renode, the ELFs and pyelftools: run the CLI with
``uv run --project /home/bam/driver_moteus --with pyelftools python -m driver_moteus.rack_acceptance gate <id>
--backend release``. Simulation only: no adapter, no hardware.
"""

from __future__ import annotations

import asyncio
import datetime
import hashlib
import json
import re
import sys
import uuid as uuid_module
from contextlib import asynccontextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import Any

EMULATOR = Path(__file__).resolve().parents[2] / "emulator"
SIM_ROOT = Path("/archive/datasets/bam_rig/pendulum_m1_sim")
READBACK = Path("/archive/datasets/bam_rig/rack_2026-12-11/m2w4_bringup/acceptance_restored/2026-12-11/"
                "20261211T022652Z-diagnose-identity.jsonl")
PAGES = SIM_ROOT / "release-rack" / "config-pages"
RUNS = SIM_ROOT / "release-rack" / "runs"
RELEASES = Path.home() / ".cache" / "moteus-firmware" / "releases"
ARCHIVE = Path("/archive/datasets/bam_rig")
# Where the rig's measured whole-config dumps and logged config writes live ({id}: the CAN id). Globbed, not listed:
# a new dump on the archive is picked up by the selection rule, never by editing this file.
DUMP_GLOBS = ("rack_*/config_backups/can{id}-*Z-before.cfg", "rack_*/*/config_writes/can{id}-*Z-before-whole.cfg",
              "onedof_*/bringup/*/board_configs/can{id}.cfg")
WRITE_GLOBS = ("rack_*/config_backups/can{id}-*Z-write.json", "rack_*/*/config_writes/can{id}-*Z-write.json")
_STAMP = re.compile(r"(\d{8}T\d{6}Z)")
# measured model -> (platform .repl in emulator/, FDCAN instance). r4.x (family 0) talks on FDCAN1, the c1 on FDCAN2
# (fw/moteus_hw.cc pin tables). r4.11: stage 16 -- DRV8353S on the schematic nets (hw/controller/r4.11, TI SLVSDY6A),
# the PA10 hw-rev strap (the image then detects family 0 hwrev 8, = the measured CAN 11), FDCAN/ADC/LPTIM as the c1.
# A model with no platform raises ReleaseUnavailable (never a stand-in).
PLATFORMS: dict[str, tuple[str, str]] = {
    "moteus-c1": ("stm32g474_stage9_c1_fdcan_bridge.repl", "fdcan2"),
    "moteus-r4.11": ("stm32g474_r4_11_fdcan1_bridge.repl", "fdcan1"),
}


class ReleaseUnavailable(RuntimeError):
    """An input of the release backend is missing (no Renode, no ELF, no platform for the board's model)."""


def _emulator() -> Any:
    if str(EMULATOR) not in sys.path:
        sys.path.insert(0, str(EMULATOR))
    try:
        import can_bridge  # noqa: PLC0415
    except ImportError as error:  # pyelftools absent: run under `uv run ... --with pyelftools`
        raise ReleaseUnavailable(f"emulator unavailable: {error}") from None
    if can_bridge.emu.renode_binary() is None:
        raise ReleaseUnavailable(f"Renode not found under {can_bridge.emu.RENODE_DIR}")
    return can_bridge


def _sha(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def release_elf(version: str) -> Path:
    hits = sorted((RELEASES / f"firmware_v{version}").glob("*.elf"))
    if not hits:
        raise ReleaseUnavailable(f"no release ELF for {version} under {RELEASES}")
    return hits[0]


@dataclass(frozen=True)
class MeasuredBoard:
    """One board as the 2026-12-11 readback saw it (``None`` fields: not measured)."""

    can_id: int
    uuid: str | None
    model: str | None
    hw_version: str | None
    sw_version: str | None
    serial: str | None
    source: str
    source_sha256: str


def measured_board(adapter_serial: str, can_id: int, readback: Path = READBACK) -> MeasuredBoard:
    raw = Path(readback).read_bytes() if Path(readback).exists() else b""
    path = f"fdcanusb-{adapter_serial}/can/{can_id}"
    for line in raw.decode().splitlines():
        row = json.loads(line)
        if row.get("record") == "entity" and row.get("path") == path:
            identity = row.get("identity") or {}
            hardware = str(row.get("hardware_id") or "")
            return MeasuredBoard(can_id, hardware.split(":", 1)[1] if hardware.startswith("moteus:") else None,
                                 identity.get("model"), identity.get("hw_version"), identity.get("sw_version"),
                                 identity.get("serial_number"), str(readback), _sha(raw))
    return MeasuredBoard(can_id, None, None, None, None, None, str(readback), _sha(raw) if raw else "")


@asynccontextmanager
async def _release_console(bus: Any, address: int):
    """Bracket one emulated console read with two independent queries for its assigned address."""
    from .hardware import MoteusCommunicationError, _load_moteus, _parse_config_float

    moteus = _load_moteus()
    stream = moteus.Stream(moteus.Controller(id=address, transport=bus))

    async def check_id():
        raw = await stream.command(b"conf get id.id", allow_any_response=True)
        actual = _parse_config_float(raw, "id.id")
        if actual != address:
            raise MoteusCommunicationError(f"conf get id.id answered {actual}, expected {address}")
        return int(actual)

    await stream.write_message(b"tel stop")
    await stream.flush_read()
    bracket = [await check_id()]
    yield stream, bracket
    bracket.append(await check_id())


async def read_release_config(bus: Any, address: int, keys) -> dict[str, float]:
    """Read the image-written configuration values over the emulator's CAN console."""
    from .hardware import _parse_config_float

    values = {}
    async with _release_console(bus, address) as (stream, _):
        for key in keys:
            raw = await stream.command(f"conf get {key}".encode("ascii"), allow_any_response=True)
            values[key] = _parse_config_float(raw, key)
    return values


async def read_release_identity(bus: Any, address: int) -> dict:
    """Read the running git build and hardware straps from the release image."""
    from .diagnostics import board_model_id
    from .part import firmware_release

    async with _release_console(bus, address) as (stream, bracket):
        git = await stream.read_data("git")
        firmware = await stream.read_data("firmware")
    git_hash = bytes(git.hash).hex()
    return {"git_hash": git_hash, "firmware": firmware_release(git_hash, RELEASES.parent),
            "id_bracket": bracket, "model_id": board_model_id(firmware.family, firmware.hwrev),
            "hw_version": f"family {firmware.family} hwrev {firmware.hwrev}",
            "firmware_version": f"0x{int(firmware.version):06x}"}


def _stamp(path: Path) -> str:
    """UTC stamp of a measurement file: from its name, else its mtime (the bring-up board_configs carry none)."""
    found = _STAMP.search(path.name)
    if found:
        return found.group(1)
    return datetime.datetime.fromtimestamp(path.stat().st_mtime, datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")


def _read_dump(path: Path) -> dict[str, str]:
    return {parts[0]: parts[1] for parts in (line.split() for line in path.read_text().splitlines()) if len(parts) == 2}


def _dump_uuid(values: dict[str, str]) -> str | None:
    try:
        return str(uuid_module.UUID(bytes=bytes(int(values[f"uuid.uuid.{i}"]) for i in range(16))))
    except (KeyError, ValueError):
        return None


def _conf_text(value: Any) -> str:
    if isinstance(value, float) and value.is_integer():
        return str(int(value))
    return str(value)


@dataclass(frozen=True)
class MeasuredConfig:
    """One board's config as measured (base dump -> logged writes -> readback overlay), each key with its source.

    ``values`` / ``stale``: board key -> the text ``conf set`` gets; ``stale`` is the base dump alone (no later writes,
    no readback), the S2.stale control. ``sources``: board key -> where its value came from."""

    can_id: int
    uuid: str
    base: str
    base_sha256: str
    base_stamp: str
    writes: tuple[dict, ...]
    overlay: tuple[str, ...]
    values: dict[str, str]
    stale: dict[str, str]
    sources: dict[str, str]
    readback: str


def measured_config(adapter_serial: str, can_id: int, board_uuid: str, keys: dict[str, str],
                    readback: Path = READBACK, archive: Path = ARCHIVE) -> MeasuredConfig:
    """The board's measured config for ``keys`` (record name -> board key, rack_acceptance.CONFIG_ROWS' keys).

    Raises ReleaseUnavailable when no whole dump of THIS board (by UUID) exists at or before the readback, or a key is
    in none of the sources (never a default or a record value in its place)."""
    readback = Path(readback)
    until = _stamp(readback)
    dumps = []
    for pattern in DUMP_GLOBS:
        for path in archive.glob(pattern.format(id=can_id)):
            if _stamp(path) <= until:
                dumps.append((_stamp(path), str(path)))
    base = None
    for stamp, name in sorted(dumps, reverse=True):
        values = _read_dump(Path(name))
        if _dump_uuid(values) == board_uuid:
            base = (stamp, Path(name), values)
            break
    if base is None:
        raise ReleaseUnavailable(f"CAN {can_id}: no whole config dump of board {board_uuid} at or before {until} "
                                 f"under {archive}")
    stamp, path, dump = base
    board_keys = list(keys.values())
    missing = [key for key in board_keys if key not in dump]
    if missing:
        raise ReleaseUnavailable(f"CAN {can_id}: {path} lacks {missing}")
    values = {key: dump[key] for key in board_keys}
    stale = dict(values)
    sources = {key: f"dump {path.name}" for key in board_keys}
    writes = []
    for pattern in WRITE_GLOBS:
        for log in archive.glob(pattern.format(id=can_id)):
            entry = json.loads(log.read_text())
            if (entry.get("schema") == "bam-rack-twin/config-write-1" and entry.get("can_id") == can_id
                    and adapter_serial in str(entry.get("port", "")) and stamp < str(entry.get("utc")) <= until):
                writes.append((str(entry["utc"]), log, entry))
    applied = []
    for utc, log, entry in sorted(writes, key=lambda w: w[0]):
        changed = {}
        for key, change in (entry.get("changed") or {}).items():
            if key in values:
                values[key] = _conf_text(change["after"])
                sources[key] = f"write {log.name}"
            changed[key] = change.get("after")
        applied.append({"log": str(log), "utc": utc, "flashed": entry.get("flashed"), "after": changed})
    overlay = []
    for line in readback.read_text().splitlines():
        row = json.loads(line)
        if (row.get("path") == f"fdcanusb-{adapter_serial}/can/{can_id}"
                and str(row.get("name", "")).endswith(": config")):
            for item in row.get("measurements") or ():
                if item.get("key") in keys and item.get("value") is not None:
                    key = keys[item["key"]]
                    values[key] = _conf_text(item["value"])
                    sources[key] = f"readback {readback.name}"
                    overlay.append(key)
    return MeasuredConfig(can_id, board_uuid, str(path), _sha(path.read_bytes()), stamp, tuple(applied),
                          tuple(overlay), values, stale, sources, str(readback))


async def console_line(transport: Any, address: int, line: str, polls: int = 6) -> None:
    """One console line to the image at ``address`` over the multiplex tunnel, then a FIXED number of polls."""
    import moteus  # noqa: PLC0415

    controller = moteus.Controller(id=address, transport=transport)
    await moteus.Stream(controller).write_message(line.encode())
    for _ in range(polls):  # deterministic: the console takes a line once polled; never a wall-clock wait
        await transport.cycle([controller.make_diagnostic_read()])


def _otp(board_uuid: str | None) -> bytes:
    return uuid_module.UUID(board_uuid).bytes if board_uuid else b"\xff" * 16


def provision_config_page(model: str, can_id: int, otp: bytes, elf: Path,
                          config: dict[str, str] | None = None) -> tuple[bytes, dict]:
    """The persistent-config page the IMAGE writes when told ``conf set id.id <can_id>``, then ``conf set <key>
    <value>`` for each of ``config``, then ``conf write`` (cached by every input)."""
    can_bridge = _emulator()
    repl, can = PLATFORMS[model]
    config = dict(config or {})
    inputs = [can_bridge.emu.sha256(elf), repl, can_id, _sha(otp)]
    if config:  # WHY only when present: the S1 (address-only) pages keep their existing cache keys
        inputs.append(sorted(config.items()))
    key = _sha(json.dumps(inputs).encode())[:16]
    page_path, receipt_path = PAGES / f"{key}.bin", PAGES / f"{key}.json"
    if page_path.exists() and receipt_path.exists():
        return page_path.read_bytes(), json.loads(receipt_path.read_text())
    PAGES.mkdir(parents=True, exist_ok=True)
    out = PAGES / f"{key}-run"
    with can_bridge.EmulatedC1Board(out, repl=EMULATOR / repl, can=can, otp=otp, config_page=b"\xff" * 4096,
                                    control_elf=None if elf == can_bridge.emu.ELF else elf) as board:
        transport = can_bridge.EmulatedImageTransport(board)
        asyncio.run(console_line(transport, 1, f"conf set id.id {can_id}"))
        for name, value in config.items():
            asyncio.run(console_line(transport, can_id, f"conf set {name} {value}"))
        asyncio.run(console_line(transport, can_id, "conf write"))
        board.run(0.125)
        page = board.save_config_page()
    if page == b"\xff" * 4096:
        raise ReleaseUnavailable(f"the image did not program its config page (see {out})")
    receipt = {"what": f"conf set id.id {can_id}; " + "".join(f"conf set {k} {v}; " for k, v in config.items())
               + "conf write -- by the image, from an erased page", "model": model,
               "platform": repl, "elf": str(elf), "elf_sha256": can_bridge.emu.sha256(elf), "otp_sha256": _sha(otp),
               "config": config, "page_sha256": _sha(page), "run": str(out)}
    page_path.write_bytes(page)
    receipt_path.write_text(json.dumps(receipt, indent=2) + "\n")
    return page, receipt


@dataclass
class ReleaseMember:
    slot: str
    can_id: int           # the id the image is provisioned to answer on (a fault may move it)
    measured: MeasuredBoard
    otp_uuid: str | None  # what goes into OTP (a fault may swap it)
    elf: Path
    config: dict[str, str] | None = None  # S2: the measured keys the image sets before ``conf write``
    erased_page: bool = False             # S2.erased: cold-boot from an erased page (the image then answers id 1)


def release_bus(members: list[ReleaseMember], run_dir: Path) -> tuple[Any, dict]:
    """Cold-boot every member from its provisioned page on one SharedEmulatedBus; (bus, evidence per slot)."""
    can_bridge = _emulator()
    boards, evidence = {}, {}
    try:
        for member in members:
            model = member.measured.model
            if model not in PLATFORMS:
                raise ReleaseUnavailable(f"{member.slot}: no emulated platform for measured model {model!r}")
            repl, can = PLATFORMS[model]
            otp = _otp(member.otp_uuid)
            if member.erased_page:
                page, provisioning = b"\xff" * 4096, {"what": "erased page: nothing provisioned (S2.erased control)"}
            else:
                page, provisioning = provision_config_page(model, member.can_id, otp, member.elf, member.config)
            boards[member.slot] = can_bridge.EmulatedC1Board(
                run_dir / member.slot, repl=EMULATOR / repl, can=can, otp=otp, config_page=page,
                control_elf=None if member.elf == can_bridge.emu.ELF else member.elf)
            evidence[member.slot] = {
                "elf": str(member.elf), "elf_sha256": boards[member.slot].elf_sha256, "platform": repl, "can": can,
                "measured": member.measured.__dict__, "otp_uuid": member.otp_uuid,
                "otp_label": ("SIMULATION INPUT: the UUID the board reported over CAN (register readback), placed at "
                              "0x1FFF7000; not a raw OTP dump" if member.otp_uuid else "erased: no measured identity"),
                "config_page": provisioning, "run": str(run_dir / member.slot)}
    except BaseException:
        for board in boards.values():
            board.close()
        raise
    return can_bridge.SharedEmulatedBus(boards), evidence
