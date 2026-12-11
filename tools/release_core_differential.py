"""Differential: the same command tapes through the firmware twin's two control cores, board by board.

    .venv/bin/python tools/release_core_differential.py [--out differential.json] [--library <build>]

For each installed rack board of record (CAN 11 r4.11, CAN 15 c1; config of record written, plant of record) two
identical twins are built (``RackTwinAcceptance.rack``), one keeps driver_moteus's Python port (firmware.py, a port of
e158ce7), the other runs moteus 1.1.2's compiled control core (``release_core.ReleaseCoreBoard``). Each tape is a list
of (time, command) frames sent at 100 Hz through ``FirmwareTwin.cycle`` (the frame path below the bus); every reply is
compared. Reported per board and tape: max |position| and |velocity| delta (deg, deg/s), max |torque| delta (N.m), the
replies whose mode or fault code differ, and the first one that does.

A sign tape also runs both cores on the same board with motor_position.output.sign = -1 (the hypothetical CAN 13 /
CAN 14 value), and reports, against the PLANT's own joint angle (ground truth, not the twin's sign handling), which
way each core moved the joint and which way its encoder reported it.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import sys
from pathlib import Path

from driver_moteus.rack_acceptance import RackTwinAcceptance
from driver_moteus.release_core import LIBRARY, manifest, use_release_core
from driver_moteus.types import MoteusCommand

DEG = math.pi / 180.0
PERIOD_S = 0.01


def _hold(t: float, target: float, **kw) -> MoteusCommand:
    return MoteusCommand(position_rad=target, velocity_rad_s=0.0, watchdog_timeout_s=0.25, **kw)


TAPES = {
    "step_5deg_hold": lambda t: _hold(t, 5 * DEG),
    "step_5deg_velocity_and_accel_limited": lambda t: _hold(t, 5 * DEG, velocity_limit_rad_s=0.5,
                                                             accel_limit_rad_s2=2.0),
    "sine_3deg_0p5hz": lambda t: MoteusCommand(position_rad=3 * DEG * math.sin(math.pi * t),
                                               velocity_rad_s=3 * DEG * math.pi * math.cos(math.pi * t),
                                               watchdog_timeout_s=0.25),
    "torque_capped_0p05nm": lambda t: _hold(t, 10 * DEG, maximum_torque_nm=0.05),
    "watchdog_lapse": lambda t: _hold(t, 4 * DEG) if t < 0.6 else None,  # frames stop: the board's timeout mode
}
TAPE_S = 1.5
SETTLED_S = 0.3


def _first_moved(rows: list[dict]) -> float | None:
    return next((r["t"] for r in rows if abs(r["position_deg"]) > 0.01), None)


def _rack(board, library: Path | None):
    rack = RackTwinAcceptance()
    _, twins, plants, _ = rack.rack(board)
    twin, plant = twins[board.slot], plants[board.slot]
    if library is not None:
        use_release_core(twin, family=board.image, library=library)
    return twin, plant


async def _run(twin, plant, tape) -> list[dict]:
    clock = twin.clock
    rows = []
    t = 0.0
    while t < TAPE_S - 1e-9:
        command = tape(t)
        reply = await (twin.cycle(command) if command is not None else twin.query())
        rows.append({"t": round(t, 4), "position_deg": reply.position_rad / DEG, "velocity_dps": reply.velocity_rad_s / DEG,
                     "torque_nm": reply.torque_nm, "mode": reply.mode, "fault": reply.fault,
                     "joint_deg": twin.state.joint.position_rad / DEG})
        await clock.sleep(PERIOD_S)
        t += PERIOD_S
    return rows


def _compare(port: list[dict], release: list[dict]) -> dict:
    mismatch = [(a, b) for a, b in zip(port, release) if (a["mode"], a["fault"]) != (b["mode"], b["fault"])]
    return {
        "replies": len(port),
        "max_position_delta_deg": max(abs(a["position_deg"] - b["position_deg"]) for a, b in zip(port, release)),
        "max_velocity_delta_dps": max(abs(a["velocity_dps"] - b["velocity_dps"]) for a, b in zip(port, release)),
        "max_torque_delta_nm": max(abs(a["torque_nm"] - b["torque_nm"]) for a, b in zip(port, release)),
        # WHY a settled window too: the release core spends its enabling tick and 256 ADC-calibration ISRs (8.5 ms at
        # 30 kHz, bldc_servo.cc ISR_DoCalibrating) before its first position tick, which the port leaves out; that
        # shift dominates the whole-tape deltas during a step's transient.
        "settled_from_s": SETTLED_S,
        "settled_max_position_delta_deg": max(abs(a["position_deg"] - b["position_deg"])
                                              for a, b in zip(port, release) if a["t"] >= SETTLED_S),
        "settled_max_torque_delta_nm": max(abs(a["torque_nm"] - b["torque_nm"])
                                           for a, b in zip(port, release) if a["t"] >= SETTLED_S),
        "first_position_reply_t": {"port": _first_moved(port), "release": _first_moved(release)},
        "mode_or_fault_mismatches": len(mismatch),
        "first_mismatch": (None if not mismatch else {"t": mismatch[0][0]["t"],
                                                       "port": [mismatch[0][0]["mode"], mismatch[0][0]["fault"]],
                                                       "release": [mismatch[0][1]["mode"], mismatch[0][1]["fault"]]}),
        "final_position_deg": {"port": port[-1]["position_deg"], "release": release[-1]["position_deg"]},
        "final_mode_fault": {"port": [port[-1]["mode"], port[-1]["fault"]],
                             "release": [release[-1]["mode"], release[-1]["fault"]]},
    }


def _sign_case(board, library: Path) -> dict:
    """output.sign -1 on the same board: which way the plant (ground truth) turned and what the encoder said."""
    out = {}
    for core, lib in (("python-port-e158ce7", None), ("release-657b5c5", library)):
        twin, plant = _rack(board, None)
        asyncio.run(twin.conf_set("motor_position.output.sign", -1))
        if lib is not None:
            use_release_core(twin, family=board.image, library=lib)
        rows = asyncio.run(_run(twin, plant, TAPES["step_5deg_hold"]))
        out[core] = {"encoder_end_deg": rows[-1]["position_deg"], "plant_joint_end_deg": rows[-1]["joint_deg"],
                     "release_conf_output_sign": (twin.board.release_conf("motor_position.output.sign")
                                                  if lib is not None else None)}
    return out


def differential(library: Path = LIBRARY) -> dict:
    rack = RackTwinAcceptance()
    result = {"schema": "driver_moteus/release-core-differential/1", "library": manifest(library)["library"],
              "period_s": PERIOD_S, "tape_s": TAPE_S, "boards": {}}
    for slot, board in rack.boards.items():
        per_tape = {}
        for name, tape in TAPES.items():
            port_twin, port_plant = _rack(board, None)
            rel_twin, rel_plant = _rack(board, library)
            port = asyncio.run(_run(port_twin, port_plant, tape))
            release = asyncio.run(_run(rel_twin, rel_plant, tape))
            per_tape[name] = _compare(port, release)
        result["boards"][slot] = {"can_id": board.can_id, "image": board.image, "tapes": per_tape,
                                  "output_sign_minus_1": _sign_case(board, library)}
    tapes = [t for b in result["boards"].values() for t in b["tapes"].values()]
    result["max"] = {k: max(t[k] for t in tapes) for k in (
        "max_position_delta_deg", "max_velocity_delta_dps", "max_torque_delta_nm", "settled_max_position_delta_deg",
        "settled_max_torque_delta_nm", "mode_or_fault_mismatches")}
    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--library", type=Path, default=LIBRARY)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args(argv)
    result = differential(args.library)
    text = json.dumps(result, indent=1, default=str)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(text + "\n")
    for slot, b in result["boards"].items():
        for name, t in b["tapes"].items():
            print(f"{slot:<18} {name:<38} dpos {t['max_position_delta_deg']:8.4f} deg  dvel {t['max_velocity_delta_dps']:8.3f}"
                  f" dps  dtorque {t['max_torque_delta_nm']:7.4f} Nm  mode/fault diffs {t['mode_or_fault_mismatches']}"
                  f"  settled dpos {t['settled_max_position_delta_deg']:.4f} dtorque {t['settled_max_torque_delta_nm']:.4f}"
                  f"  end {t['final_mode_fault']}")
        print(f"{slot:<18} output.sign -1: {json.dumps(b['output_sign_minus_1'])}")
    print("max", json.dumps(result["max"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
