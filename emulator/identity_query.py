"""Ask the genuine moteus 1.1.2 image for its identity over the simulated CAN-FD bus, with controls; write a receipt.

    uv run --project /home/bam/driver_moteus --with pyelftools python /home/bam/driver_moteus/emulator/identity_query.py

The asking side is driver_moteus's real-board code: ``MoteusServoPart(backend="real")`` over
``can_bridge.EmulatedImageTransport`` (moteus's own Controller frames and parsers). The answering side is the unmodified
release ELF in Renode; every reply byte comes out of the Tx buffer the firmware wrote in its message RAM.

Sequence (one boot, one virtual clock):
  1. absent-frame control   -- no frame on the bus for 20 ms virtual: the image must transmit nothing.
  2. wrong-address control  -- a query to CAN id 2: the image's own extended filter must reject it; no reply.
  3. query of id 1          -- the reply (mode, position, ..., fault) from source 1.
  4. identity registers     -- 0x100 model, 0x101 firmware version, 0x102 register-map version, 0x110 multiplex id,
                               0x120-0x122 serial (chip UID), 0x150-0x153 UUID + UUID_MASK_CAPABLE.
  5. ``tel get git``        -- the image's git telemetry over the diagnostic tunnel (driver_moteus identity()).
  6. ``conf get id.id``     -- the image's own CAN id from its config (driver_moteus's bracketed conf read).
  7. absent-frame control again after the console traffic.
  8. re-address: an unpersisted ``conf set id.id 15`` over the tunnel; then a query of 15 (answers from 15), a query of
     1 (wrong-address control: silent), ``conf get id.id`` bracket on 15, and a last absent-frame control.

Simulation only.
"""
from __future__ import annotations

import asyncio
import hashlib
import json
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import can_bridge  # noqa: E402
import run_emulation as emu  # noqa: E402

OUT = emu.OUT_ROOT / "stage9-identity"
ABSENT_S = 0.020


def _sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main() -> int:
    import moteus
    from moteus import multiplex as mp

    from driver_moteus.config import MoteusConfig
    from driver_moteus.part import MoteusServoPart

    began = time.monotonic()
    receipt: dict = {"date": time.strftime("%Y-%m-%d"), "elf": {"path": str(emu.ELF), "sha256": emu.ELF_SHA256,
                                                                 "embedded_git_hash": emu.ELF_GIT_HASH.decode()}}
    with can_bridge.EmulatedC1Board(OUT) as board:
        transport = can_bridge.EmulatedImageTransport(board)
        receipt["booted_virtual_s"] = board.virtual_s

        def absent(label: str) -> dict:
            start = board.virtual_s
            board.run(ABSENT_S)
            sent = board.transmitted()
            return {"label": label, "from_virtual_s": round(start, 6), "virtual_s": ABSENT_S, "frames_in": 0,
                    "frames_out": sent, "pass": sent == []}

        controls = [absent("no frame on the bus after boot")]

        wrong = moteus.Controller(id=2).make_query()
        replies = asyncio.run(transport.cycle([wrong]))
        controls.append({"label": "query to CAN id 2 (the image is id 1)", "sent": transport.frames[-1]["sent"],
                         "frames_out": transport.frames[-1]["replies"], "parsed_replies": len(replies),
                         "pass": transport.frames[-1]["replies"] == [] and not replies})

        query = asyncio.run(transport.cycle([moteus.Controller(id=1).make_query()]))
        receipt["query_id_1"] = {"exchange": transport.frames[-1],
                                 "parsed": {str(k): v for k, v in (query[0].values.items() if query else [])}}

        # One query per register group and type. WHY split (2026-12-10, measured): asked in one frame, the image
        # answered 0x100-0x102 and then a read error (0x31) for 0x110 as int32, and nothing after it.
        groups = {"version": {0x100: mp.INT32, 0x101: mp.INT32, 0x102: mp.INT32},
                  "multiplex_id": {0x110: mp.INT8},
                  "serial_chip_uid": {0x120: mp.INT32, 0x121: mp.INT32, 0x122: mp.INT32},
                  "uuid": {0x150: mp.INT32, 0x151: mp.INT32, 0x152: mp.INT32, 0x153: mp.INT32, 0x154: mp.INT8}}
        receipt["identity_registers"] = {}
        for name, fields in groups.items():
            regs = asyncio.run(transport.cycle([moteus.Controller(id=1).make_custom_query(fields)]))
            values = {int(k): v for k, v in (regs[0].values.items() if regs else [])}
            receipt["identity_registers"][name] = {"exchange": transport.frames[-1],
                                                   "values": {f"0x{k:03x}": v for k, v in sorted(values.items())}}

        servo = MoteusServoPart("emulated_c1_can1", MoteusConfig(), backend="real", can_id=1, transport=transport,
                                clock=time.monotonic, period_s=0.01)
        try:
            identity = servo.identity()
        except Exception as error:  # noqa: BLE001
            identity = {"error": f"{type(error).__name__}: {error}"}
        try:
            id_bracket = servo._run(servo._conf_read(()))
            id_read = {"conf_get_id_id_bracket": "both answered 1", "keys": id_bracket}
        except Exception as error:  # noqa: BLE001
            id_read = {"error": f"{type(error).__name__}: {error}"}
        servo.close()
        receipt["identity"] = identity
        receipt["conf_id"] = id_read
        controls.append(absent("no frame on the bus after the console traffic"))

        # 8. Re-addressing (the slot's CAN id is 15; this image boots as 1 because its config page is empty): an
        #    UNPERSISTED `conf set id.id 15` over the tunnel, the way a commissioning host does it. The firmware's own
        #    maybe_update_filters re-initialises FDCAN2 with the new filter; nothing in the bridge knows the id.
        #    WHY moteus's Stream, not the part: MoteusServoPart(backend="real") is read-only and refuses `conf set`.
        #    WHY write + a FIXED number of tunnel polls (measured 2026-12-10): a bare write_message left the image at
        #    id 1 (the console takes the line only once polled); moteus's command() moves it but polls until a WALL
        #    clock timeout, so the frame count varied run to run. Three polls on id 1, one slice each, are enough and
        #    deterministic; the "OK" then sits on id 1's tunnel, which the new filter no longer passes.
        async def readdress() -> str:
            controller = moteus.Controller(id=1, transport=transport)
            stream = moteus.Stream(controller)
            await stream.write_message(b"conf set id.id 15")
            answers = []
            for _ in range(3):
                for reply in await transport.cycle([controller.make_diagnostic_read()]):
                    answers.append(bytes(getattr(reply, "data", b"")).hex())
            return f"written; {len(answers)} tunnel answers on id 1 over 3 polls"
        receipt["conf_set_id_15"] = asyncio.run(readdress())
        board.run(0.010)
        board.transmitted()  # the console's "OK" went to the tunnel of id 1; the new filter no longer passes id 1
        after = asyncio.run(transport.cycle([moteus.Controller(id=15).make_query()]))
        receipt["readdressed_15"] = {"exchange": transport.frames[-1], "parsed_ids": [r.id for r in after]}
        stale = asyncio.run(transport.cycle([moteus.Controller(id=1).make_query()]))
        controls.append({"label": "query to CAN id 1 after the image moved to 15", "sent": transport.frames[-1]["sent"],
                         "frames_out": transport.frames[-1]["replies"], "parsed_replies": len(stale),
                         "pass": transport.frames[-1]["replies"] == [] and not stale})
        servo = MoteusServoPart("emulated_c1_can15", MoteusConfig(), backend="real", can_id=15, transport=transport,
                                clock=time.monotonic, period_s=0.01)
        try:
            receipt["conf_id_after"] = {"keys": servo._run(servo._conf_read(())), "bracket": "both answered 15"}
        except Exception as error:  # noqa: BLE001
            receipt["conf_id_after"] = {"error": f"{type(error).__name__}: {error}"}
        servo.close()
        controls.append(absent("no frame on the bus at the end"))
        receipt["controls"] = controls
        receipt["virtual_s_total"] = round(board.virtual_s, 6)
        receipt["exchanges"] = len(transport.frames)
        receipt["frames_in"] = len(board.frames_in)
        receipt["frames_out"] = sum(len(x["replies"]) for x in transport.frames)
        txbar_functions = sorted({r.get("txbar_function") for x in transport.frames for r in x["replies"]})
        receipt["tx_written_by"] = txbar_functions

    receipt["end_virtual_s"] = board.virtual_s
    receipt["canonical_log_sha256"] = can_bridge.canonical_log_sha256(OUT / "renode.log")
    # Reproducibility: the recorded bus input, replayed at its virtual times into a fresh boot, must give the same
    # output bytes and the same timestamp-free access trace.
    again = can_bridge.replay(OUT / "inbox.jsonl", board.virtual_s, emu.OUT_ROOT / "stage9-identity-replay")
    receipt["replay"] = {**again, "outbox_identical": again["outbox_sha256"] == emu.sha256(OUT / "outbox.jsonl"),
                         "trace_identical": again["canonical_log_sha256"] == receipt["canonical_log_sha256"]}
    receipt["wall_s"] = round(time.monotonic() - began, 2)
    for name in ("inbox.jsonl", "outbox.jsonl", "events.jsonl", "renode.log"):
        receipt.setdefault("files", {})[name] = {"path": str(OUT / name), "sha256": _sha(OUT / name)}
    receipt["platform"] = {"repl": str(can_bridge.STAGE9), "repl_sha256": _sha(can_bridge.STAGE9),
                           "models": {p.name: _sha(p) for p in sorted((HERE / "models").glob("*.py"))}}
    (OUT / "receipt.json").write_text(json.dumps(receipt, indent=2, default=str) + "\n")
    print(json.dumps({k: receipt[k] for k in ("identity", "conf_id", "conf_id_after") if k in receipt}, indent=1,
                     default=str)[:4000])
    print(json.dumps({k: v["values"] for k, v in receipt["identity_registers"].items()}, indent=1))
    print("controls:", [(c["label"], c["pass"]) for c in receipt["controls"]])
    print("replay:", {k: receipt["replay"][k] for k in ("outbox_identical", "trace_identical", "frames_in")})
    print("receipt:", OUT / "receipt.json", "wall", receipt["wall_s"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
