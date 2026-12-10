"""
D0 · The vendor SDK alone
=========================

Success ladder rung D0: talk to one moteus board with mjbots' ``moteus`` Python library and nothing of ours, so every
later rung has a known-good baseline. Read a board's state once, then two config keys through its console.

Not run by the docs build (only ``plot_*`` files are) and **never run by the tests**: it needs a real board. Status:
written, not run on hardware. Run it yourself, with nothing else holding the adapter (no tview, no RobotDx probe)::

    DRIVER_MOTEUS_REAL=1 python examples/00_vendor_only.py --can-id 11 --fdcanusb /dev/serial/by-id/usb-mjbots_fdcanusb_272813EF-if00

The vendor tool gives the same answers (the D1 oracle)::

    moteus_tool --target 11 --fdcanusb /dev/serial/by-id/usb-mjbots_fdcanusb_272813EF-if00 --info
"""

import argparse
import asyncio
import os
import sys

import moteus


async def main(can_id: int, fdcanusb: str) -> None:
    # WHY an explicit path, never moteus's autodetect: this machine has several fdcanusbs (skill moteus-fdcanusb).
    transport = moteus.Fdcanusb(path=fdcanusb)
    controller = moteus.Controller(id=can_id, transport=transport)

    result = await controller.query()
    print("mode", result.values[moteus.Register.MODE])
    print("position_rev", result.values[moteus.Register.POSITION])
    print("fault", result.values[moteus.Register.FAULT])

    stream = moteus.Stream(controller)
    for key in ("servo.pid_position.kp", "servo.max_current_A"):
        reply = await stream.command(f"conf get {key}".encode(), allow_any_response=True)
        print(key, reply.decode().strip())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="D0: one moteus board through the vendor SDK alone")
    parser.add_argument("--can-id", type=int, required=True)
    parser.add_argument("--fdcanusb", required=True, help="/dev/serial/by-id/usb-mjbots_fdcanusb_<serial>-if00")
    args = parser.parse_args()
    if os.environ.get("DRIVER_MOTEUS_REAL") != "1":
        sys.exit("talks to a real board: set DRIVER_MOTEUS_REAL=1")
    asyncio.run(main(args.can_id, args.fdcanusb))
