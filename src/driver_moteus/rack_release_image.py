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

Needs Renode, the ELFs and pyelftools: run the CLI with
``uv run --project /home/bam/driver_moteus --with pyelftools python -m driver_moteus.rack_acceptance gate <id>
--backend release``. Simulation only: no adapter, no hardware.
"""

from __future__ import annotations

import asyncio
import hashlib
import json
import sys
import uuid as uuid_module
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


def _otp(board_uuid: str | None) -> bytes:
    return uuid_module.UUID(board_uuid).bytes if board_uuid else b"\xff" * 16


def provision_config_page(model: str, can_id: int, otp: bytes, elf: Path) -> tuple[bytes, dict]:
    """The persistent-config page the IMAGE writes when told ``conf set id.id <can_id>`` + ``conf write`` (cached)."""
    can_bridge = _emulator()
    repl, can = PLATFORMS[model]
    key = _sha(json.dumps([can_bridge.emu.sha256(elf), repl, can_id, _sha(otp)]).encode())[:16]
    page_path, receipt_path = PAGES / f"{key}.bin", PAGES / f"{key}.json"
    if page_path.exists() and receipt_path.exists():
        return page_path.read_bytes(), json.loads(receipt_path.read_text())
    import moteus  # noqa: PLC0415

    PAGES.mkdir(parents=True, exist_ok=True)
    out = PAGES / f"{key}-run"
    with can_bridge.EmulatedC1Board(out, repl=EMULATOR / repl, can=can, otp=otp, config_page=b"\xff" * 4096,
                                    control_elf=None if elf == can_bridge.emu.ELF else elf) as board:
        transport = can_bridge.EmulatedImageTransport(board)

        async def console(address: int, line: str) -> None:
            controller = moteus.Controller(id=address, transport=transport)
            await moteus.Stream(controller).write_message(line.encode())
            for _ in range(6):  # a fixed number of tunnel polls (deterministic; the console takes a line once polled)
                await transport.cycle([controller.make_diagnostic_read()])

        asyncio.run(console(1, f"conf set id.id {can_id}"))
        asyncio.run(console(can_id, "conf write"))
        board.run(0.125)
        page = board.save_config_page()
    if page == b"\xff" * 4096:
        raise ReleaseUnavailable(f"the image did not program its config page (see {out})")
    receipt = {"what": f"conf set id.id {can_id}; conf write -- by the image, from an erased page", "model": model,
               "platform": repl, "elf": str(elf), "elf_sha256": can_bridge.emu.sha256(elf), "otp_sha256": _sha(otp),
               "page_sha256": _sha(page), "run": str(out)}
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
            page, provisioning = provision_config_page(model, member.can_id, otp, member.elf)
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
