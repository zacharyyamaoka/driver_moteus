"""The driver's evidence for a free joint's EMPTY home on the rack's firmware twin: what robot_skills' free-joint rule for
S4 and R2 (``robot_skills.tasks.acceptance.empty_home``, branch ``claude/free-joint-empty-home``, proposed, awaiting Zach)
judges, measured on the bus.

    from driver_moteus.rack_empty_home import record_calls
    record_calls("wrist_free", can_id=14)                       # five empty-home calls: {"calls": [...], "evidence"}
    record_calls("wrist_free", can_id=14, fault="define")       # a must-fail: a define sneaks into the third call

    python -m driver_moteus.rack_empty_home calls wrist_free --can-id 14 [--fault command|define|reference|unreadable]

One empty-home call, as the driver sees it on the bus:

- ``reference_before``: the board offset (``conf get motor_position.output.offset``, revolutions -> rad) read over the
  board's console just before the call; NaN when the board does not answer (an unread reference is no proof it held);
- the call itself: ``empty_home(plan)`` with the deployment's plan, ``None`` for a declared-free joint: nothing is sent;
- ``commands_sent``: every frame addressed to the joint's board (its CAN id or broadcast) during the call, read off the
  shared twin bus, before any board sees it;
- ``defines``: those of them that set the board's reference: a write to REZERO / SET_OUTPUT_NEAREST / SET_OUTPUT_EXACT /
  REQUIRE_REINDEX / RECAPTURE (0x130-0x133), or a console ``d exact|nearest|rezero|index|cfg-set-output`` or
  ``motor_position.output.offset`` line;
- ``reference_after``: the board offset read again just after the call.

The four must-fail injections (``FAULTS``) each act on the THIRD call only (one bad call among good ones must still fail,
robot_skills' test of the rule) and each breaks only its own measurement.

WHY a separate module (2026-12-12): ``rack_acceptance`` is the M2 rack recorder's owner's; this only reuses its twin rack
(``RackTwinAcceptance.rack``/``servo``) and adds nothing to it. The declared-free stations are the deployment's
(config/hardware.py kind FREE, config/homing.py ``None``): the caller names the slot and the CAN id it declares, and the
twin board of record on that CAN id must agree, else it refuses. The free slots hold no installed unit
(robot_skills Linked Deployments), so their twin boards are ``read_empty_slots``' declared parts; ``evidence`` says so.

WHY never a scored root: the gate change is not approved, and ``robot_acceptance_twin/`` / ``robot_acceptance/`` are
scored by the roadmap; ``refuse_scored_root`` stops a write there.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import sys
from collections.abc import Iterable
from pathlib import Path
from typing import Any

from .rack_acceptance import RACK_RECORD, SLOT_UNITS, RackTwinAcceptance

REQUIRED_CALLS = 5  # = robot_skills' empty_home.REQUIRED_CALLS (S4's "5 homes")
FAULTED_CALL = 2  # the third call
OFFSET_KEY = "motor_position.output.offset"
TAU = 2.0 * math.pi
DEFINE_REGISTERS = range(0x130, 0x134)  # REZERO = SET_OUTPUT_NEAREST, SET_OUTPUT_EXACT, REQUIRE_REINDEX, RECAPTURE
DEFINE_LINES = (b"d exact", b"d nearest", b"d rezero", b"d index", b"d cfg-set-output", OFFSET_KEY.encode())
REFERENCE_SHIFT_REV = 1e-4  # the "reference" fault: 0.036 deg, far below anything a motion check would see
FAULTS = {
    "command": "the third call sends one stop frame to the joint's board",
    "define": "the third call sends one SET_OUTPUT_EXACT (position 0) to the joint's board",
    "reference": (f"the board's offset moves by {REFERENCE_SHIFT_REV:g} rev during the third call with no frame on the "
                  "bus (a board-side re-latch)"),
    "unreadable": "the board falls silent for the read after the third call (its reference cannot be read)",
}
SCORED_ROOTS = ("robot_acceptance_twin", "robot_acceptance")


def empty_home(plan: Any) -> None:
    """The driver's home for a declared-free joint: its plan is ``None`` and nothing is sent. Anything else is a plan
    (robot_msgs has no empty JointCommandSequence) and is not this call's to play."""
    if plan is not None:
        raise ValueError(f"the home plan is not empty: {getattr(plan, 'name', plan)!r}")


def refuse_scored_root(path: Path) -> None:
    if any(part in SCORED_ROOTS for part in Path(path).expanduser().resolve().parts):
        sys.exit(f"{path}: a scored acceptance root; the free-joint evidence is written outside it (gate not approved)")


class _LoggedBus:
    """The shared twin bus, every frame logged as (CAN id, data) before any board sees it; a silenced board hears
    nothing (the "unreadable" fault)."""

    def __init__(self, bus: Any) -> None:
        self.inner, self.clock = bus, bus.clock
        self.log: list[tuple[int, bytes]] = []
        self.silent: set[int] = set()

    async def cycle(self, commands: Any, *args: Any, **kwargs: Any) -> list[Any]:
        from .frame_budget import _address_of

        commands = list(commands)
        for command in commands:
            self.log.append((_address_of(command)[1], bytes(command.data)))
        replies: list[Any] = []
        for wire in self.inner.wires:
            if wire.twin.can_id not in self.silent:
                replies += await wire.cycle(commands)
        return replies

    async def write(self, command: Any, *args: Any, **kwargs: Any) -> None:
        await self.cycle([command])

    async def read(self) -> None:
        await asyncio.Event().wait()

    def close(self) -> None:
        pass


def _is_define(data: bytes) -> bool:
    from .frame_budget import _parse_request

    for sub in _parse_request(data):
        if sub.kind == "write" and any(sub.register + i in DEFINE_REGISTERS for i in range(sub.count)):
            return True
        if sub.kind == "diagnostic write" and any(line in sub.data for line in DEFINE_LINES):
            return True
    return False


def _to_board(frames: Iterable[tuple[int, bytes]], can_id: int) -> list[bytes]:
    from .frame_budget import _BROADCAST_CAN_ID

    return [data for target, data in frames if target in (can_id, _BROADCAST_CAN_ID)]


def record_calls(slot: str, *, can_id: int, fault: str | None = None, calls: int = REQUIRED_CALLS,
                 record_path: Path = RACK_RECORD) -> dict:
    """``calls`` empty-home calls on ``slot``'s twin board (module docstring): {"slot", "can_id", "fault", "calls",
    "evidence"}; each call {"commands_sent", "defines", "reference_before", "reference_after"} (rad)."""
    if fault is not None and fault not in FAULTS:
        raise ValueError(f"no fault {fault!r}: one of {sorted(FAULTS)}")
    acceptance = RackTwinAcceptance(record_path=record_path, hypothetical=slot not in SLOT_UNITS)
    board = acceptance.boards[slot] if slot in SLOT_UNITS else acceptance.empty_slot(slot)
    if board.can_id != int(can_id):
        raise ValueError(f"{slot}: the deployment declares CAN {can_id}, the twin board of record is CAN {board.can_id}")
    shared, twins, _, _ = acceptance.rack(board)
    bus = _LoggedBus(shared)
    servo = acceptance.servo(bus, board)  # read-only: the reads around each call are conf get lines only
    twin = twins[slot]

    def reference() -> float:
        try:
            return float(servo._run(servo._conf_read((OFFSET_KEY,)))[OFFSET_KEY]) * TAU
        except Exception:  # noqa: BLE001 - an unanswered read is NaN, never a held reference
            return math.nan

    out, refused = [], []
    try:
        for index in range(int(calls)):
            before = reference()
            mark = len(bus.log)
            empty_home(None)  # the deployment's plan for a declared-free joint
            if index == FAULTED_CALL and fault == "command":
                from .hardware import _load_moteus

                asyncio.run(bus.cycle([_load_moteus().Controller(id=board.can_id).make_stop()]))
            elif index == FAULTED_CALL and fault == "define":
                from .hardware import _load_moteus

                try:
                    asyncio.run(bus.cycle([_load_moteus().Controller(id=board.can_id).make_set_output_exact(position=0.0)]))
                except ValueError as error:  # the twin does not model 0x131; the frame was still sent
                    refused.append(f"call {index + 1}: {error}")
            elif index == FAULTED_CALL and fault == "reference":
                old = asyncio.run(twin.conf_get(OFFSET_KEY))
                asyncio.run(twin.conf_set(OFFSET_KEY, old + REFERENCE_SHIFT_REV))
            sent = _to_board(bus.log[mark:], board.can_id)
            if index == FAULTED_CALL and fault == "unreadable":
                bus.silent.add(board.can_id)
            after = reference()
            bus.silent.discard(board.can_id)
            out.append({"call": index + 1, "commands_sent": len(sent), "defines": sum(_is_define(d) for d in sent),
                        "reference_before": before, "reference_after": after})
    finally:
        servo.close()
    in_calls = sum(c["commands_sent"] for c in out)
    evidence = acceptance._evidence(board, reference=f"conf get {OFFSET_KEY} (rev) x 2 pi, rad, over the board's console",
                                    commands_sent="every frame addressed to the board (its CAN id or broadcast) "
                                                  "during the call, logged on the bus before any board sees it",
                                    defines="writes to 0x130-0x133, or console d exact/nearest/rezero/index/"
                                            f"cfg-set-output or {OFFSET_KEY} lines",
                                    frames_to_board_outside_calls=len(_to_board(bus.log, board.can_id)) - in_calls,
                                    installed=slot in SLOT_UNITS)
    if fault:
        evidence["injected"] = [FAULTS[fault]]
        evidence["faulted_call"] = FAULTED_CALL + 1
    if refused:
        evidence["twin_refused"] = refused
    return {"slot": slot, "can_id": board.can_id, "fault": fault, "calls": out, "evidence": evidence}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m driver_moteus.rack_empty_home")
    sub = parser.add_subparsers(dest="cmd", required=True)
    calls = sub.add_parser("calls", help="five empty-home calls on one declared-free station's twin board")
    calls.add_argument("slot")
    calls.add_argument("--can-id", type=int, required=True, help="the CAN id the deployment declares for the slot")
    calls.add_argument("--fault", choices=sorted(FAULTS))
    args = parser.parse_args(argv)
    print(json.dumps(record_calls(args.slot, can_id=args.can_id, fault=args.fault), default=str))
    return 0


if __name__ == "__main__":
    sys.exit(main())
