"""The genuine moteus 1.1.2 image (c1 board, stage 9) on a simulated CAN-FD bus: host frames in, the image's frames out.

    uv run --no-project --with pyelftools --with moteus==1.0.0 python /home/bam/driver_moteus/emulator/can_bridge.py

One Renode process runs the unmodified release ELF on the stage-9 platform (stage 8 + the FDCAN2 frame bridge,
models/stm32g4_fdcan2_bridge.py). The host drives it through Renode's own monitor on stdin: it appends a frame to the
bridge inbox while the emulation is paused, runs the emulation for a fixed slice of VIRTUAL time, and reads what the
firmware transmitted from the bridge outbox. Nothing here composes a reply: every outgoing byte is read out of the Tx
buffer the firmware wrote in its message RAM (the trace records the CPU PC of each of those writes).

``EmulatedImageTransport`` is the moteus transport protocol (``cycle``/``write``/``read``/``close``) over that bus, so
moteus's own ``Controller`` commands and ``command.parse`` -- and driver_moteus's ``MoteusServoPart(backend="real",
transport=...)`` -- talk to the image exactly as they talk to an fdcanusb.

Simulation only: no serial port, no CAN adapter, no hardware.
"""
from __future__ import annotations

import json
import os
import queue
import re
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import run_emulation as emu  # noqa: E402

STAGE9 = HERE / "stm32g474_stage9_c1_fdcan_bridge.repl"
OUT = emu.OUT_ROOT / "stage9-bridge"
BOOT_S = 0.05     # virtual seconds from reset to the main loop (stage 8 reaches PollMillisecond inside 0.05 s)
SLICE_S = 0.002   # virtual seconds the image runs after each host frame before its replies are collected


class EmulatedC1Board:
    """One Renode process running the genuine image from reset; the host owns its virtual time."""

    def __init__(self, out_dir: Path = OUT, *, boot_s: float = BOOT_S, trace_can: bool = True,
                 wall_timeout_s: float = 300.0, control_elf: Path | None = None, repl: Path = STAGE9,
                 can: str = "fdcan2", otp: bytes | None = None, config_page: bytes | None = None) -> None:
        """``repl``: the board's platform (STAGE9 = the c1). ``can``: its FDCAN instance (c1: fdcan2; r4.x: fdcan1).
        ``otp``: bytes for the 1 KB OTP area at 0x1FFF7000 (RM0440 3.3.1), the rest erased (0xFF); None leaves OTP
        unmapped. ``config_page``: the 4 KB persistent-config page at 0x0807F000 (fw/stm32g474.ld) -- an ERASED page is
        b"\xff" * 4096, a page the firmware itself wrote with `conf write` is what ``save_config_page`` returns."""
        self.out = Path(out_dir)
        self.out.mkdir(parents=True, exist_ok=True)
        self.inbox, self.outbox, self.events = (self.out / "inbox.jsonl", self.out / "outbox.jsonl",
                                                self.out / "events.jsonl")
        for path in (self.inbox, self.outbox, self.events, self.out / "renode.log"):
            path.unlink(missing_ok=True)
            if path.suffix == ".jsonl":
                path.touch()
        (self.out / "bridge.json").write_text(json.dumps(
            {"inbox": str(self.inbox), "outbox": str(self.outbox), "events": str(self.events)}))
        self.wall_timeout_s = wall_timeout_s
        self.virtual_s = 0.0
        self.frames_in: list[dict] = []
        self._outbox_seen = 0
        self._sync = 0
        self._lines: queue.Queue[str] = queue.Queue()

        renode = emu.renode_binary()
        if renode is None:
            raise RuntimeError(f"Renode not found under {emu.RENODE_DIR}")
        # WHY control_elf: identity_provenance.py's mutated-image CONTROL runs a scratch copy with one byte of the git
        # hash changed, to show the reply follows the image. It is never the release image and never scored.
        self.elf = Path(control_elf) if control_elf is not None else emu.ELF
        self.control_image = control_elf is not None
        if not self.control_image and (emu.sha256(emu.ELF) != emu.ELF_SHA256
                                       or emu.ELF_GIT_HASH not in emu.ELF.read_bytes()):
            raise RuntimeError("the ELF is not the genuine 1.1.2 release image")
        self.elf_sha256 = emu.sha256(self.elf)
        self.symbols = emu.Symbolizer(self.elf)
        self.can = can
        loads = []
        if otp is not None:
            if len(otp) > 0x400:
                raise ValueError("the STM32G474 OTP area is 1 KB")
            image = self.out / "otp.bin"
            image.write_bytes(bytes(otp) + b"\xff" * (0x400 - len(otp)))
            loads += ['machine LoadPlatformDescriptionFromString "otp: Memory.MappedMemory @ sysbus 0x1FFF7000 '
                      '{ size: 0x400 }"', f"sysbus LoadBinary @{image} 0x1FFF7000"]
        if config_page is not None:
            if len(config_page) != 0x1000:
                raise ValueError("the persistent-config page is 4 KB (0x0807F000-0x0807FFFF)")
            page = self.out / "config_page.bin"
            page.write_bytes(bytes(config_page))
            loads.append(f"sysbus LoadBinary @{page} 0x0807F000")
        repl = emu.render_repl(Path(repl), self.out)
        env = {**os.environ, "MOTEUS_EMU_BRIDGE": str(self.out / "bridge.json")}
        self.console = open(self.out / "console.txt", "w")
        self.proc = subprocess.Popen(
            [str(renode), "--disable-xwt", "--console", "--plain"], cwd=HERE, env=env, stdin=subprocess.PIPE,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1, start_new_session=True)
        (self.out / "renode.pid").write_text(str(self.proc.pid))
        threading.Thread(target=self._pump, daemon=True).start()
        self._send(
            "using sysbus",
            'mach create "moteus"',
            f"machine LoadPlatformDescription @{repl}",
            f"logFile @{self.out / 'renode.log'}",
            "logLevel 3 console",
            f"sysbus LoadELF @{self.elf}",
            *loads,
            "cpu VectorTableOffset 0x08000000",
            *([f"sysbus LogPeripheralAccess {name} true" for name in (can, "fdcan_ram")] if trace_can else []),
        )
        self.run(boot_s)

    # ------------------------------------------------------------------ monitor plumbing
    def _pump(self) -> None:
        for line in self.proc.stdout:  # type: ignore[union-attr]
            self.console.write(line)
            self._lines.put(line.rstrip("\n"))

    def _send(self, *commands: str) -> None:
        assert self.proc.stdin is not None
        for command in commands:
            self.proc.stdin.write(command + "\n")
        self.proc.stdin.flush()

    def _await(self, token: str) -> None:
        deadline = time.monotonic() + self.wall_timeout_s
        while True:
            try:
                line = self._lines.get(timeout=max(0.1, deadline - time.monotonic()))
            except queue.Empty:
                line = None
            if line is not None and line.strip() == token:
                return
            if time.monotonic() > deadline or self.proc.poll() is not None:
                raise RuntimeError(f"Renode did not reach {token} (exit {self.proc.poll()}); see {self.out}/console.txt")

    def monitor(self, command: str) -> str:
        """One monitor command's answer (e.g. ``cpu PC``)."""
        self._sync += 1
        begin, end = f"BEGIN_{self._sync}", f"END_{self._sync}"
        self._send(f'echo "{begin}"', command, f'echo "{end}"')
        self._await(begin)
        parts = []
        while True:
            line = self._lines.get(timeout=self.wall_timeout_s)
            if line.strip() == end:
                return "".join(p.strip() for p in parts if p.strip() and not p.strip().startswith("("))
            parts.append(line)

    # ------------------------------------------------------------------ the bus
    def run(self, virtual_s: float) -> None:
        """Let the image run ``virtual_s`` of virtual time (Renode ``emulation RunFor``), then pause."""
        self._sync += 1
        token = f"SYNC_{self._sync}"
        self._send(f'emulation RunFor "{virtual_s:.6f}"', f'echo "{token}"')
        self._await(token)
        self.virtual_s = round(self.virtual_s + virtual_s, 6)  # WHY round: replay() re-derives gaps from these stamps

    def send(self, arbitration_id: int, data: bytes, *, extended: bool | None = None, fd: bool = True,
             brs: bool = True, rtr: bool = False, origin: str | None = None) -> None:
        """Put one frame on the bus (the emulation is paused: it arrives at the image's next FDCAN access).
        ``origin``: which bus node sent it (None = the host adapter), kept in the inbox record."""
        frame = {"id": int(arbitration_id), "xtd": bool(arbitration_id > 0x7FF if extended is None else extended),
                 "fdf": bool(fd), "brs": bool(brs), "rtr": bool(rtr), "data": bytes(data).hex(),
                 "at_virtual_s": round(self.virtual_s, 6)}
        if origin is not None:
            frame["origin"] = origin
        self.frames_in.append(frame)
        with open(self.inbox, "a") as fh:
            fh.write(json.dumps(frame) + "\n")

    def save_config_page(self) -> bytes:
        """The 4 KB persistent-config page as the firmware left it (read through Renode's monitor python)."""
        target = self.out / "saved_config_page.bin"
        target.unlink(missing_ok=True)
        self.monitor(f'python "import System; System.IO.File.WriteAllBytes(\'{target}\', '
                     f'monitor.Machine.SystemBus.ReadBytes(0x0807F000, 4096))"')
        return target.read_bytes()

    def transmitted(self) -> list[dict]:
        """Frames the image transmitted since the last call (bytes read from its own Tx buffers)."""
        lines = self.outbox.read_text().splitlines()
        new, self._outbox_seen = lines[self._outbox_seen:], len(lines)
        frames = []
        for line in new:
            frame = json.loads(line)
            pc = int(frame["txbar_pc"], 16) if frame.get("txbar_pc") else None
            frame["txbar_function"] = self.symbols.function(pc) if pc else None
            frames.append(frame)
        return frames

    def exchange(self, arbitration_id: int, data: bytes, *, slice_s: float = SLICE_S, **flags: Any) -> list[dict]:
        self.send(arbitration_id, data, **flags)
        self.run(slice_s)
        return self.transmitted()

    def close(self) -> None:
        if self.proc.poll() is None:
            try:
                self._send("quit")
                self.proc.wait(timeout=30)
            except (subprocess.TimeoutExpired, BrokenPipeError, OSError):
                os.killpg(self.proc.pid, 15)
                self.proc.wait(timeout=30)
        (self.out / "renode.pid").unlink(missing_ok=True)
        self.console.close()

    def __enter__(self) -> "EmulatedC1Board":
        return self

    def __exit__(self, *exc: Any) -> None:
        self.close()


def canonical_log_sha256(log: Path) -> str:
    """sha256 of the Renode access log with each line's WALL-clock stamp removed and Renode's own "Machine paused." /
    "Machine resumed." lines dropped (they mark where the HOST paused, which replay() merges; measured 2026-12-10: with
    them gone the live and replayed traces are identical line for line)."""
    import hashlib

    stamp = re.compile(r"^\[\d{2}:\d{2}:\d{2}\.\d+\]\s*")
    digest = hashlib.sha256()
    with open(log, errors="replace") as fh:
        for line in fh:
            if "Machine paused." in line or "Machine resumed." in line:
                continue
            digest.update(stamp.sub("", line).encode())
    return digest.hexdigest()


def replay(inbox: Path, end_virtual_s: float, out_dir: Path, *, boot_s: float = BOOT_S) -> dict:
    """Boot a fresh image and put the recorded frames on the bus at their recorded virtual times; return its outbox.

    WHY: the live run's frame COUNT depends on the host's wall-clock timeouts (the driver's console flush polls until
    silence), so two live runs differ. The image is judged on the other half: the same bus input at the same virtual
    times must give byte-identical output frames (and the same timestamp-free access trace)."""
    frames = [json.loads(line) for line in Path(inbox).read_text().splitlines() if line.strip()]
    with EmulatedC1Board(out_dir, boot_s=boot_s) as board:
        for frame in frames:
            gap = round(frame["at_virtual_s"] - board.virtual_s, 6)
            if gap > 0:
                board.run(gap)
            board.send(frame["id"], bytes.fromhex(frame["data"]), extended=frame["xtd"], fd=frame["fdf"],
                       brs=frame["brs"], rtr=frame["rtr"])
        tail = round(end_virtual_s - board.virtual_s, 6)
        if tail > 0:
            board.run(tail)
        board.transmitted()
    return {"outbox": str(out_dir / "outbox.jsonl"), "outbox_sha256": emu.sha256(out_dir / "outbox.jsonl"),
            "canonical_log_sha256": canonical_log_sha256(out_dir / "renode.log"), "frames_in": len(frames)}


class EmulatedImageTransport:
    """moteus's transport protocol over ``EmulatedC1Board``: each command becomes the frame moteus's own
    ``Transport._command_to_frame`` makes (fdcanusb defaults: FD + BRS), the image runs one slice, and each command that
    wants a reply is handed the image's frames from its destination through moteus's own ``command.parse``."""

    def __init__(self, board: EmulatedC1Board, *, slice_s: float = SLICE_S, max_slices: int = 10) -> None:
        self.board = board
        self.slice_s = slice_s
        self.max_slices = max_slices
        self.frames: list[dict] = []

    @staticmethod
    def _arbitration_id(command: Any) -> int:
        if getattr(command, "raw", False):
            return int(command.arbitration_id)
        destination = command.destination
        can_id = destination if isinstance(destination, int) else (
            destination.can_id if destination.can_id is not None else 0x7F)
        return can_id | (0x8000 if command.reply_required else 0) | (command.source << 8) | (command.can_prefix << 16)

    async def cycle(self, commands: Any, *args: Any, **kwargs: Any) -> list[Any]:
        from moteus.transport_device import Frame

        results: list[Any] = []
        for command in list(commands):
            arbitration_id = self._arbitration_id(command)
            sent = bytes(command.data)
            self.board.send(arbitration_id, sent)
            replies: list[dict] = []
            for _ in range(self.max_slices if command.reply_required else 1):
                self.board.run(self.slice_s)
                replies += self.board.transmitted()
                if not command.reply_required or replies:
                    break
            self.frames.append({"sent": {"id": arbitration_id, "data": sent.hex()}, "replies": replies})
            if not command.reply_required:
                continue
            destination = arbitration_id & 0x7F
            for reply in replies:
                if (reply["id"] >> 8) & 0x7F != destination:
                    continue
                frame = Frame(arbitration_id=reply["id"], data=bytes.fromhex(reply["data"]),
                              dlc=len(reply["data"]) // 2, is_extended_id=reply["xtd"], is_fd=reply["fdf"],
                              bitrate_switch=reply["brs"])
                frame.bus = 1
                results.append(command.parse(frame))
        return results

    async def write(self, command: Any, *args: Any, **kwargs: Any) -> None:
        await self.cycle([command])

    async def read(self) -> None:
        import asyncio

        await asyncio.Event().wait()

    def close(self) -> None:
        pass


class _BusClock:
    def __init__(self, bus: "SharedEmulatedBus") -> None:
        self._bus = bus

    def monotonic(self) -> float:
        return self._bus.boards[0].virtual_s


class SharedEmulatedBus:
    """Several emulated images on ONE simulated CAN-FD bus, the moteus transport protocol (like rack_acceptance's
    SharedTwinBus). Every host frame reaches every board; every frame a board transmits reaches every OTHER board at
    the next slice (each board's own filters decide, as on a real bus); all boards advance in the same virtual-time
    slices. Replies for a command are the transmitted frames whose source is the command's destination, from ANY
    board -- so two boards on one id both answer, and an unaddressed board is simply silent.

    NOT modelled: arbitration between simultaneous transmitters (frames are delivered in board order), bit time."""

    def __init__(self, boards: dict[str, EmulatedC1Board], *, slice_s: float = SLICE_S, max_slices: int = 10) -> None:
        self.boards = list(boards.values())
        self.names = list(boards)
        self.slice_s, self.max_slices = slice_s, max_slices
        self.clock = _BusClock(self)
        self.frames: list[dict] = []

    def _step(self) -> list[tuple[str, dict]]:
        out: list[tuple[str, dict]] = []
        for name, board in zip(self.names, self.boards):
            board.run(self.slice_s)
            out += [(name, frame) for frame in board.transmitted()]
        for sender, frame in out:  # the bus: each node hears every other node's frames
            for name, board in zip(self.names, self.boards):
                if name != sender:
                    board.send(frame["id"], bytes.fromhex(frame["data"]), extended=frame["xtd"], fd=frame["fdf"],
                               brs=frame["brs"], rtr=frame["rtr"], origin=sender)
        return out

    def run(self, virtual_s: float) -> list[tuple[str, dict]]:
        out = []
        for _ in range(max(1, int(round(virtual_s / self.slice_s)))):
            out += self._step()
        return out

    async def cycle(self, commands: Any, *args: Any, **kwargs: Any) -> list[Any]:
        from moteus.transport_device import Frame

        results: list[Any] = []
        for command in list(commands):
            arbitration_id = EmulatedImageTransport._arbitration_id(command)
            sent = bytes(command.data)
            for board in self.boards:
                board.send(arbitration_id, sent)
            destination = arbitration_id & 0x7F
            replies: list[tuple[str, dict]] = []
            # WHY the full window for register queries (driver-moteus-29, 2026-12-10): stopping at the first matching
            # reply dropped a second board on the same id that answered one slice later, and its frame then leaked
            # into the next command's step. Every reply inside the window is collected, so S1's "replies on the shared
            # bus" counts every answering board. Console stream frames (0x40 write / 0x42 poll / 0x44 flow-controlled poll)
            # still stop at the first answer: they are read by one board's stream, never counted.
            console = bool(sent) and sent[0] in (0x40, 0x42, 0x44)
            for _ in range(self.max_slices if command.reply_required else 1):
                replies += self._step()
                if console and any((f["id"] >> 8) & 0x7F == destination for _, f in replies):
                    break
            self.frames.append({"sent": {"id": arbitration_id, "data": sent.hex()},
                                "replies": [{"board": name, **frame} for name, frame in replies]})
            if not command.reply_required:
                continue
            for _, reply in replies:
                if (reply["id"] >> 8) & 0x7F != destination:
                    continue
                frame = Frame(arbitration_id=reply["id"], data=bytes.fromhex(reply["data"]),
                              dlc=len(reply["data"]) // 2, is_extended_id=reply["xtd"], is_fd=reply["fdf"],
                              bitrate_switch=reply["brs"])
                frame.bus = 1
                results.append(command.parse(frame))
        return results

    async def write(self, command: Any, *args: Any, **kwargs: Any) -> None:
        await self.cycle([command])

    async def read(self) -> None:
        import asyncio

        await asyncio.Event().wait()

    def close(self) -> None:
        for board in self.boards:
            board.close()


def _demo() -> int:
    import asyncio

    import moteus

    with EmulatedC1Board() as board:
        print("booted to", board.monitor("cpu PC"), "at", board.virtual_s, "s virtual")
        transport = EmulatedImageTransport(board)
        results = asyncio.run(transport.cycle([moteus.Controller(id=1).make_query()]))
        print(json.dumps(transport.frames, indent=1))
        print(results)
    return 0


if __name__ == "__main__":
    raise SystemExit(_demo())
