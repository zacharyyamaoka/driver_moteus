"""Show that the identity bytes the image sent on the simulated bus were produced by the ELF, not by the bridge.

    uv run --project /home/bam/driver_moteus --with pyelftools python /home/bam/driver_moteus/emulator/identity_provenance.py

Reads the stage-9 identity run (identity_query.py's out dir) and adds one control run:
  1. Tx-buffer writers  -- every write into FDCAN2's Tx buffers (message RAM 0x4000A750 + 0x278 .. + 0x350) in the
                           Renode access log, by CPU PC, symbolised: each must be firmware HAL code. The bridge only
                           READS that region (models/stm32g4_fdcan2_bridge.py transmit()).
  2. hash in the ELF    -- where the reported git hash lives in the release image (symbol, section, address, file
                           offset) and in which transmitted frame its 20 bytes left the image.
  3. mutated-image CONTROL -- a scratch copy of the ELF with ONE character of moteus::kGitHash changed ('6' -> '7'),
                           same platform, same host code: the reported hash must change in exactly that byte, and
                           driver_moteus must resolve it to no release. Never scored, never stored as identity.
"""
from __future__ import annotations

import hashlib
import json
import re
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import can_bridge  # noqa: E402
import run_emulation as emu  # noqa: E402

RUN = emu.OUT_ROOT / "stage9-identity"
CONTROL = emu.OUT_ROOT / "stage9-control-mutated-elf"
FDCAN2_RAM = 0x350          # fdcan_ram offset of FDCAN2's block (SRAMCAN_SIZE)
TX_START, TX_END = FDCAN2_RAM + 0x278, FDCAN2_RAM + 0x350
RX0_START, RX0_END = FDCAN2_RAM + 0x0B0, FDCAN2_RAM + 0x188
WRITE = re.compile(r"fdcan_ram: \[cpu: 0x([0-9A-Fa-f]+)\] Write\w* to 0x([0-9A-Fa-f]+)")


def writers(log: Path, symbols, start: int, end: int) -> dict[str, int]:
    counts: dict[str, int] = {}
    with open(log, errors="replace") as fh:
        for line in fh:
            m = WRITE.search(line)
            if m and start <= int(m.group(2), 16) < end:
                name = symbols.function(int(m.group(1), 16)) or f"0x{m.group(1)}"
                counts[name] = counts.get(name, 0) + 1
    return dict(sorted(counts.items(), key=lambda kv: -kv[1]))


HAL_FRAME_WRITER = "HAL_FDCAN_AddMessageToTxFifoQ"


def verdict(tx_writers: dict[str, int], carrying: list[dict], reported_hash: str | None, elf_hash: str,
            control_pass: bool) -> dict:
    """The provenance verdict. It is true only with POSITIVE evidence of all of these:
      - the firmware's frame writer wrote the Tx buffers (HAL_FDCAN_AddMessageToTxFifoQ; memset alone is just
        HAL_FDCAN_Init clearing the RAM, not a frame);
      - every Tx-buffer writer resolves to an ELF function;
      - at least one transmitted frame carries the hash's 20 bytes, and each such frame was handed over by that HAL
        writer (its TXBAR PC);
      - the reported hash equals moteus::kGitHash;
      - the mutated-image control passed.
    WHY (driver-moteus-4d, 2026-12-10): the first verdict passed with zero hash-carrying frames, and with memset as
    the only writer."""
    reasons = []
    if not tx_writers:
        reasons.append("no Tx-buffer writes in the trace")
    if any(name.startswith("0x") for name in tx_writers):
        reasons.append("a Tx-buffer writer is not an ELF function")
    if tx_writers.get(HAL_FRAME_WRITER, 0) == 0:
        reasons.append(f"no {HAL_FRAME_WRITER} write: only initialisation touched the Tx buffers")
    if not carrying:
        reasons.append("no transmitted frame carries the hash bytes")
    if any(frame.get("txbar_function") != HAL_FRAME_WRITER for frame in carrying):
        reasons.append("a hash-carrying frame was not handed over by the HAL frame writer")
    if not reported_hash or reported_hash != elf_hash:
        reasons.append("the reported hash is not moteus::kGitHash")
    if not control_pass:
        reasons.append("the mutated-image control did not pass")
    return {"pass": not reasons, "reasons": reasons}


def git_symbol() -> dict:
    from elftools.elf.elffile import ELFFile

    with open(emu.ELF, "rb") as fh:
        elf = ELFFile(fh)
        symbol = next(s for s in elf.get_section_by_name(".symtab").iter_symbols() if s.name == "_ZN6moteus8kGitHashE")
        address = symbol["st_value"]
        section = next(s for s in elf.iter_sections() if s["sh_type"] != "SHT_NOBITS"
                       and s["sh_addr"] <= address < s["sh_addr"] + s["sh_size"])
        offset = section["sh_offset"] + address - section["sh_addr"]
        text = emu.ELF.read_bytes()[offset:offset + symbol["st_size"]]
    return {"symbol": "moteus::kGitHash", "section": section.name, "address": f"0x{address:08X}",
            "elf_file_offset": offset, "size": symbol["st_size"], "content": text.rstrip(b"\0").decode(),
            "parsed_by": "fw/git_info.cc:41 hash[i] = ParseHexByte(&kGitHash[i * 2])"}


def mutated_control(symbol: dict) -> dict:
    import moteus  # noqa: F401
    from driver_moteus.config import MoteusConfig
    from driver_moteus.part import MoteusServoPart

    CONTROL.mkdir(parents=True, exist_ok=True)
    image = bytearray(emu.ELF.read_bytes())
    at = symbol["elf_file_offset"]
    assert image[at:at + 1] == b"6", image[at:at + 4]
    image[at] = ord("7")
    scratch = CONTROL / "control-mutated-kGitHash0-not-a-release.elf"
    scratch.write_bytes(bytes(image))
    with can_bridge.EmulatedC1Board(CONTROL / "run", control_elf=scratch) as board:
        transport = can_bridge.EmulatedImageTransport(board)
        servo = MoteusServoPart("control_mutated_image", MoteusConfig(), backend="real", can_id=1,
                                transport=transport, clock=time.monotonic, period_s=0.01)
        identity = servo.identity()
        servo.close()
    genuine = emu.ELF_GIT_HASH.decode()
    reported = identity.get("git_hash") or ""
    differing = [i for i, (a, b) in enumerate(zip(genuine, reported)) if a != b]
    return {"label": "mutated-image control: kGitHash[0] '6' -> '7' in a scratch copy",
            "scratch_elf": str(scratch), "scratch_sha256": hashlib.sha256(bytes(image)).hexdigest(),
            "byte_changed_at_elf_offset": at, "reported_git_hash": reported, "reported_release": identity.get("firmware"),
            "hex_digits_differing_from_genuine": differing,
            "pass": reported == "7" + genuine[1:] and identity.get("firmware") == ""}


def main() -> int:
    receipt = json.loads((RUN / "receipt.json").read_text())
    symbols = emu.Symbolizer(emu.ELF)
    log = RUN / "renode.log"
    tx_writers = writers(log, symbols, TX_START, TX_END)
    rx_writers = writers(log, symbols, RX0_START, RX0_END)
    symbol = git_symbol()
    raw = bytes.fromhex(symbol["content"])
    frames = [json.loads(line) for line in (RUN / "outbox.jsonl").read_text().splitlines()]
    carrying = [i for i, frame in enumerate(frames) if raw in bytes.fromhex(frame["data"])]
    out = {
        "run": str(RUN), "run_receipt_sha256": hashlib.sha256((RUN / "receipt.json").read_bytes()).hexdigest(),
        "renode_log_sha256": emu.sha256(log),
        "tx_buffer_writers": tx_writers,
        # Every writer PC must resolve to a function of the ELF (an unresolved PC prints as "0x..."). Measured:
        # HAL_FDCAN_AddMessageToTxFifoQ (the frames) and memset (HAL_FDCAN_Init clearing the RAM at each init).
        "tx_buffer_writes_all_firmware": bool(tx_writers) and not any(name.startswith("0x") for name in tx_writers),
        "rx_fifo0_writes_by_pc_of_the_access_that_delivered_them": rx_writers,
        "git_hash_in_elf": symbol,
        "git_hash_bytes_left_in_outbox_frames": [{"index": i, "id": frames[i]["id"], "data": frames[i]["data"],
                                                  "txbar_pc": frames[i]["txbar_pc"],
                                                  "txbar_function": symbols.function(int(frames[i]["txbar_pc"], 16))}
                                                 for i in carrying],
        "reported_git_hash": receipt["identity"].get("git_hash"),
        "reported_matches_elf_symbol": receipt["identity"].get("git_hash") == symbol["content"],
    }
    out["control"] = mutated_control(symbol)
    out["verdict"] = verdict(tx_writers, out["git_hash_bytes_left_in_outbox_frames"], out["reported_git_hash"],
                             symbol["content"], out["control"]["pass"])
    (RUN / "provenance.json").write_text(json.dumps(out, indent=2) + "\n")
    print(json.dumps({k: out[k] for k in ("tx_buffer_writers", "tx_buffer_writes_all_firmware",
                                          "reported_matches_elf_symbol")}, indent=1))
    print("frames carrying the hash:", out["git_hash_bytes_left_in_outbox_frames"])
    print("control:", json.dumps(out["control"], indent=1))
    print("verdict:", out["verdict"])
    return 0 if out["verdict"]["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
