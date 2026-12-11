"""Ask the genuine moteus 1.1.2 image on the r4.11 board (stage 16) over the simulated CAN-FD bus (FDCAN1), with controls.

    uv run --project /home/bam/driver_moteus --with pyelftools python /home/bam/driver_moteus/emulator/r4_11_query.py

Same harness as identity_query.py (the c1): can_bridge.EmulatedC1Board + EmulatedImageTransport, moteus's own Controller
frames and parsers, driver_moteus's MoteusServoPart(backend="real"). The board is stm32g474_r4_11_fdcan1_bridge.repl:
the r4.11's DRV8353S on its schematic nets, its PA10 hardware-revision strap, and FDCAN1 (PA11/PA12). Config page
erased (b"\\xff" * 4096), so the image boots with its compiled-in defaults (CAN id 1).

Reads, all from the running image:
  - g_measured_hw_family / g_measured_hw_rev / g_measured_hw_pins (fw/moteus.cc:177-180) out of SRAM via the monitor;
  - every SPI frame the DRV8353S model saw (the Renode log's "DRV8353S frame" lines);
  - controls: 20 ms with no input, a query to id 2; then the query of id 1 and identity().

Simulation only.
"""
from __future__ import annotations

import asyncio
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

REPL = HERE / "stm32g474_r4_11_fdcan1_bridge.repl"
OUT = emu.OUT_ROOT / "stage16-r4_11-query"
ABSENT_S = 0.020
# fw/moteus.cc:133-135 globals; addresses from the release ELF's .symtab (each 1 byte).
HW_SYMBOLS = {"family": "_ZN6moteus20g_measured_hw_familyE", "hw_rev": "_ZN6moteus17g_measured_hw_revE",
              "hw_pins": "_ZN6moteus18g_measured_hw_pinsE"}
DRV_LINE = re.compile(r"DRV8353S frame (0x[0-9A-F]{4}) ([RW]) addr=(\d+) data=(0x[0-9A-F]+) sdo=(0x[0-9A-F]+) "
                      r"after=(0x[0-9A-F]+) bits=(\d+) valid=(\w+)")


def data_symbols(elf: Path, names: dict[str, str]) -> dict[str, int]:
    from elftools.elf.elffile import ELFFile

    with open(elf, "rb") as fh:
        table = {s.name: s["st_value"] for s in ELFFile(fh).get_section_by_name(".symtab").iter_symbols()}
    return {key: table[name] for key, name in names.items()}


def read_byte(board: can_bridge.EmulatedC1Board, address: int) -> int:
    answer = board.monitor(f"sysbus ReadByte 0x{address:08X}")
    return int(re.search(r"0x[0-9A-Fa-f]+", answer).group(0), 16)


def drv_frames(log: Path) -> list[dict]:
    frames = []
    for line in log.read_text(errors="replace").splitlines():
        m = DRV_LINE.search(line)
        if m:
            word, rw, addr, data, sdo, after, bits, valid = m.groups()
            frames.append({"word": word, "rw": rw, "addr": int(addr), "data": data, "sdo": sdo, "after": after,
                           "bits": int(bits), "valid": valid == "True"})
    return frames


def run(out: Path = OUT, *, identity: bool = True) -> dict:
    import moteus

    receipt: dict = {"date": time.strftime("%Y-%m-%d"), "repl": str(REPL),
                     "elf": {"path": str(emu.ELF), "sha256": emu.ELF_SHA256}}
    addresses = data_symbols(emu.ELF, HW_SYMBOLS)
    with can_bridge.EmulatedC1Board(out, repl=REPL, can="fdcan1", config_page=b"\xff" * 4096) as board:
        transport = can_bridge.EmulatedImageTransport(board)
        receipt["booted_virtual_s"] = board.virtual_s
        receipt["boot_pc"] = board.monitor("cpu PC")
        receipt["hw"] = {key: read_byte(board, addr) for key, addr in addresses.items()}
        receipt["hw_addresses"] = {key: f"0x{addr:08X}" for key, addr in addresses.items()}

        start = board.virtual_s
        board.run(ABSENT_S)
        silent = board.transmitted()
        controls = [{"label": "no frame on the bus for 20 ms after boot", "from_virtual_s": start,
                     "frames_out": silent, "pass": silent == []}]

        wrong = asyncio.run(transport.cycle([moteus.Controller(id=2).make_query()]))
        controls.append({"label": "query to CAN id 2 (the image is id 1)", "sent": transport.frames[-1]["sent"],
                         "frames_out": transport.frames[-1]["replies"], "parsed_replies": len(wrong),
                         "pass": transport.frames[-1]["replies"] == [] and not wrong})

        query = asyncio.run(transport.cycle([moteus.Controller(id=1).make_query()]))
        receipt["query_id_1"] = {"exchange": transport.frames[-1],
                                 "parsed_id": query[0].id if query else None,
                                 "parsed": {str(k): v for k, v in (query[0].values.items() if query else [])}}

        # The firmware's own telemetry, read the way driver_moteus reads it (moteus's Stream over the tunnel):
        # "firmware" (fw/firmware_info.cc: family / hwrev as the image measured them) and "drv8323"
        # (fw/drv8323.h Status: what the image last read from its gate driver and nFAULT line).
        from driver_moteus.diagnostics import read_telemetry

        async def telemetry(name: str) -> dict:
            stream = moteus.Stream(moteus.Controller(id=1, transport=transport))
            value = await read_telemetry(stream, name, moteus)
            fields = value._asdict() if hasattr(value, "_asdict") else {"value": value}
            return {k: (v if isinstance(v, (int, float, str, bool)) else repr(v)) for k, v in fields.items()}

        receipt["telemetry"] = {}
        for name in ("firmware", "drv8323"):
            try:
                receipt["telemetry"][name] = asyncio.run(telemetry(name))
            except Exception as error:  # noqa: BLE001
                receipt["telemetry"][name] = {"error": f"{type(error).__name__}: {error}"}

        if identity:
            from driver_moteus.config import MoteusConfig
            from driver_moteus.part import MoteusServoPart

            servo = MoteusServoPart("emulated_r4_11_can1", MoteusConfig(), backend="real", can_id=1,
                                    transport=transport, clock=time.monotonic, period_s=0.01)
            try:
                receipt["identity"] = servo.identity()
            except Exception as error:  # noqa: BLE001
                receipt["identity"] = {"error": f"{type(error).__name__}: {error}"}
            servo.close()

        start = board.virtual_s
        board.run(ABSENT_S)
        tail = board.transmitted()
        controls.append({"label": "no frame on the bus for 20 ms at the end", "from_virtual_s": start,
                         "frames_out": tail, "pass": tail == []})
        receipt["controls"] = controls
        receipt["tx_written_by"] = sorted({r.get("txbar_function") for x in transport.frames for r in x["replies"]})
        receipt["frames_out"] = sum(len(x["replies"]) for x in transport.frames)
        receipt["end_virtual_s"] = board.virtual_s
    receipt["drv8353s_frames"] = drv_frames(out / "renode.log")
    receipt["files"] = {name: {"path": str(out / name), "sha256": hashlib.sha256((out / name).read_bytes()).hexdigest()}
                        for name in ("inbox.jsonl", "outbox.jsonl", "events.jsonl", "renode.log")}
    receipt["canonical_log_sha256"] = can_bridge.canonical_log_sha256(out / "renode.log")
    receipt["platform"] = {"models": {p.name: emu.sha256(p) for p in sorted((HERE / "models").glob("*.py"))},
                           "repls": {p.name: emu.sha256(p) for p in sorted(HERE.glob("stm32g474_r4_11_*.repl"))}}
    (out / "receipt.json").write_text(json.dumps(receipt, indent=2, default=str) + "\n")
    return receipt


def main() -> int:
    began = time.monotonic()
    receipt = run()
    print(json.dumps({k: receipt.get(k) for k in ("hw", "telemetry", "query_id_1", "identity", "tx_written_by")}, indent=1,
                     default=str)[:5000])
    print("controls:", [(c["label"], c["pass"]) for c in receipt["controls"]])
    print("drv8353s frames:", [(f["rw"], f["addr"], f["sdo"], f["valid"]) for f in receipt["drv8353s_frames"]])
    print("receipt:", OUT / "receipt.json", "wall", round(time.monotonic() - began, 2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
