"""The cell's sorting belt through ``ConveyorPart`` on the real board: read-only first, then a slow 10 mm/s jog.

PARKED for Milestone 1 (Connected), written 2026-12-10 with the hardware off; never run against the metal yet.

    # 0. tonight / any time, no hardware: the same sequence on the firmware twin
    cd ~/driver_moteus && env -u VIRTUAL_ENV uv run --group dev python tools/conveyor_first_run.py --twin --jog --i-am-watching-the-belt

    # 1. read-only (one query frame per read, console reads only): position, speed, faults, the board's settings
    cd ~/driver_moteus && env -u VIRTUAL_ENV uv run --group dev python tools/conveyor_first_run.py

    # 2. the slow jog: +10 mm/s for 2 s (about 20 mm; items move toward arm-base -y), ramp to 0, the board's stop
    cd ~/driver_moteus && env -u VIRTUAL_ENV uv run --group dev python tools/conveyor_first_run.py --jog --i-am-watching-the-belt

Before step 1 and 2: the belt's fdcanusb (12038DC8) must be free. hyper_rgb's belt_node (dora) holds it while it runs;
this script refuses if any process has the port open, and never stops anyone else's process. Belt moves happen only
between arm sessions (memory belt-sign-and-items-in-view): no ``~/.cache/rack-commissioning/arm_grasp_hold``, nothing in
``~/.local/state/rack/queue/running/``.

Caps for the jog (required by the part; WHY these): speed 20 mm/s (twice the jog, well under hyper_rgb's 50 mm/s
uncalibrated cap), accel 0.1 m/s^2 (a 0.1 s ramp to 10 mm/s; hyper_rgb allows 0.5), torque 1.0 N.m at the roller
(40 N of belt force; the twin needs ~0.28 N.m at 50 mm/s on its ASSUMED friction). Watchdog 0.25 s on every frame.
Exit codes: 0 ok, 2 refused (port held, a fault, the board busy, no flag), 3 the belt did not do what was asked.
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time
from pathlib import Path

import numpy as np
from robot_msgs.control import ServoCommand

from driver_moteus import MoteusConfig
from driver_moteus.conveyor import CELL_BELT_CAN_ID, CELL_BELT_FDCANUSB, STILL_M_S, ConveyorPart

BY_ID = Path(f"/dev/serial/by-id/usb-mjbots_fdcanusb_{CELL_BELT_FDCANUSB}-if00")
JOG_M_S, JOG_S = 0.010, 2.0
CAPS = {"max_speed_m_s": 0.020, "max_accel_m_s2": 0.1, "max_effort_nm": 1.0}
PERIOD_S = 0.01


def port_holders(device: Path) -> list[str]:
    """Every process (pid + command) that has ``device``'s tty open. Reads /proc only; opens nothing."""

    try:
        target = os.path.realpath(device)
    except OSError:
        return []
    holders = []
    for pid in filter(str.isdigit, os.listdir("/proc")):
        try:
            for fd in os.listdir(f"/proc/{pid}/fd"):
                if os.path.realpath(f"/proc/{pid}/fd/{fd}") == target:
                    command = Path(f"/proc/{pid}/cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace")
                    holders.append(f"{pid} {command.strip()}")
                    break
        except OSError:
            continue
    return holders


def show(state) -> str:
    meta = state.header.meta
    return (f"travel {float(state.position[0]) * 1e3:+9.2f} mm  speed {float(state.velocity[0]) * 1e3:+7.2f} mm/s  "
            f"force {float(state.effort[0]):+7.2f} N  mode {meta['mode']}  fault {meta['fault']}  "
            f"temp {meta.get('temperature_c', '?')} C  bus {meta.get('voltage_v', '?')} V")


def build(args: argparse.Namespace, *, read_only: bool) -> ConveyorPart:
    caps = {} if read_only else CAPS
    if args.twin:
        return ConveyorPart("belt", read_only=read_only, period_s=PERIOD_S, **caps)
    return ConveyorPart("belt", MoteusConfig(fdcanusb=CELL_BELT_FDCANUSB), backend="real", can_id=CELL_BELT_CAN_ID,
                        read_only=read_only, period_s=PERIOD_S, **caps)


def read_only_check(args: argparse.Namespace) -> int:
    belt = build(args, read_only=True)
    try:
        print(f"belt CAN {CELL_BELT_CAN_ID} on fdcanusb {CELL_BELT_FDCANUSB} ({'firmware twin' if args.twin else 'REAL'}), "
              f"{belt.m_per_rev * 1e3:.2f} mm/rev, read-only")
        result = belt.run("check_comms")
        print(f"check_comms: {result.ok} {dict(result.values) or result.message}")
        print(f"settings: {belt.settings()}")
        for _ in range(10):
            state = belt.read()
            print(show(state))
            if not args.twin:
                time.sleep(0.2)
        if state.header.meta["fault"] != "0" or belt.fault_latched:
            print(f"REFUSED: the board reports fault {state.header.meta['fault']}; look at the belt", file=sys.stderr)
            return 2
        return 0
    finally:
        belt.close()


def jog(args: argparse.Namespace) -> int:
    belt = build(args, read_only=False)
    run = ServoCommand(name=("belt",), position=np.array([math.nan]), velocity=np.array([JOG_M_S]))
    stop = ServoCommand(name=("belt",), position=np.array([math.nan]), mode=("stop",))
    try:
        before = belt.read()
        print("before: " + show(before))
        if before.header.meta["mode"] not in ("0", "None") or before.header.meta["fault"] != "0":
            print(f"REFUSED: the board is in mode {before.header.meta['mode']} fault {before.header.meta['fault']} "
                  "(someone else is commanding it, or it faulted)", file=sys.stderr)
            return 2
        belt.prepare()  # the board's ceilings, read before the loop: the caps must sit under them
        print(f"jog +{JOG_M_S * 1e3:.0f} mm/s for {JOG_S:g} s (items toward arm-base -y), caps {CAPS}")
        speeds = []
        for tick in range(int(round(JOG_S / PERIOD_S))):
            started = time.monotonic()
            belt.command(run)
            state = belt.read()
            speeds.append(float(state.velocity[0]))
            if tick % 20 == 0:
                print(show(state))
            if not args.twin:
                time.sleep(max(0.0, PERIOD_S - (time.monotonic() - started)))
        for _ in range(int(round(1.0 / PERIOD_S))):
            started = time.monotonic()
            belt.command(stop)
            state = belt.read()
            if not args.twin:
                time.sleep(max(0.0, PERIOD_S - (time.monotonic() - started)))
        after = belt.read()
        print("after:  " + show(after))
        travel = float(after.position[0]) - float(before.position[0])
        cruise = speeds[len(speeds) // 2:]
        error = max(abs(speed - JOG_M_S) for speed in cruise)
        print(f"travel {travel * 1e3:+.2f} mm (asked ~{JOG_M_S * JOG_S * 1e3:.0f}), speed error {error * 1e3:.2f} mm/s, "
              f"stops sent {belt.stop_sent}, clamps {belt.clamps}, lost replies {belt.lost_replies}")
        ok = error <= 0.002 and abs(float(after.velocity[0])) <= STILL_M_S and travel > 0.0
        return 0 if ok else 3
    finally:
        belt.close()  # the board's stop if it ever commanded (limp); never on a latched fault


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--twin", action="store_true", help="the firmware twin: no hardware is touched")
    parser.add_argument("--jog", action="store_true", help="after the read-only check, the slow 10 mm/s jog")
    parser.add_argument("--i-am-watching-the-belt", dest="watching", action="store_true",
                        help="required with --jog: someone is at the belt and the arm is not in a session")
    args = parser.parse_args(argv)
    if args.jog and not args.watching:
        print("REFUSED: --jog moves the belt; add --i-am-watching-the-belt", file=sys.stderr)
        return 2
    if not args.twin:
        if os.environ.get("BAM_LANE_NO_DEVICES") == "1":
            print("REFUSED: this is a no-device lane; use --twin", file=sys.stderr)
            return 2
        holders = port_holders(BY_ID)
        if holders:
            print(f"REFUSED: {BY_ID} is open in: {holders} (stop belt_node first; this script stops no one)",
                  file=sys.stderr)
            return 2
    code = read_only_check(args)
    if code or not args.jog:
        return code
    return jog(args)


if __name__ == "__main__":
    sys.exit(main())
