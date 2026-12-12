"""Pilot cell M1's per-servo gates (arm.servo.S1/S2/S3/S5, arm.A1, fivebar.* the same) for bam_fb_pilot_nov_28_2026 on
the firmware twin: each pilot slot measured on its own boards of record, every must-fail control run inside the gate.

    python tools/pilot_servo_acceptance.py gate fivebar.servo.S3       # nominal + every control, one JSON line
    python tools/pilot_servo_acceptance.py warmup preflight --time-factor 0.1

``tools/record_pilot_servo_acceptance.py`` hands this to robot_skills' pick_cell tree, as record_fivebar_acceptance.py
does for the five-bar deployments: driver_moteus measures, robot_skills records.

What "arm" and "fivebar" are (WHY from Deployment DB, not invented here): the pilot is a Linked Deployment whose two
slots hold child deployments (deployment-db ``links.py`` SLOTS + ``data/installs.jsonl``):

- **arm** = unit ``untagged:bam-fb-arm`` (deployment ``bam-fb-arm``): "the full arm's wrist: w1-w3 on CAN 14-16";
- **fivebar** = unit ``untagged:fivebar-bench`` (deployment ``fivebar-bench``): "j1 / j2 / c1 on CAN 11-13".

The slot's CAN ids are read from that slot note; its boards are ``fivebar_acceptance.read_arm(<child>)`` (the bam_fb_v2
folder + the child's own board record at bam_dev_pkgs origin/main) restricted to those ids. The claw (CAN 17) sits in
no slot, so no per-servo gate here measures it (the pilot C1 still lists it). Only the slot's boards are on the twin
bus.

Every gate runs its controls (``fivebar_acceptance.fault_ids``: each slot joint's own fault: wrong CAN id, another
board's uuid, another firmware image for S1; kp x1.5 for S2; a reversed motor for S3; the supply above max_voltage for
S5; J2 <-> C1 for A1). A control that stays green turns the gate red (the pilot C1's rule). servo.S1 boots the recorded
release images (genuine firmware, ``fivebar_release.identity_gate``); a release that cannot boot leaves it not_run.
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import os
import re
import sys
import time
from pathlib import Path
from typing import Any

DRIVER = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DRIVER / "src"))

from driver_moteus.fivebar_acceptance import (  # noqa: E402 - the driver's sources go on the path first
    FAULTS, GATE_IDS, REV, SWAP, FiveBarTwinAcceptance, RecordMissing, _fault_split, fault_ids,
)

PILOT = "bam_fb_pilot_nov_28_2026"
RECEIPT_SCHEMA = "driver_moteus/pilot-servo-m1-twin/1"
SLOTS = ("arm", "fivebar")
LINKS = Path(os.environ.get("DEPLOYMENT_DB_LINKS", "/home/bam/bam_ws/src/dev/deployment-db/src/deployment_db/links.py"))
# WHY a scratch home for the release boots (as tools/north_shore_acceptance.py): rack_release_image.RUNS is under
# /archive, read-only in the device-free sandbox; nothing reads the boots' run folders back.
RELEASE_RUNS = Path(os.environ.get("PILOT_SERVO_RELEASE_RUNS",
                                   Path.home() / ".cache/driver_moteus/pilot_servo_release_runs"))


def _links():
    spec = importlib.util.spec_from_file_location("deployment_db_links", LINKS)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module  # dataclasses look their module up while the class is built
    spec.loader.exec_module(module)
    return module


def slot_of_record(slot: str) -> dict:
    """The pilot slot's child deployment, CAN ids and adapter, as Deployment DB records them. Raises RecordMissing."""
    if not LINKS.is_file():
        raise RecordMissing(f"Deployment DB links not found at {LINKS}")
    links = _links()
    found, install = links.slot(PILOT, slot), links.unit_in(PILOT, slot)
    if found is None or install is None or not install.deployment:
        raise RecordMissing(f"{PILOT}:{slot}: no slot or no installed unit with a deployment in Deployment DB")
    ids = re.search(r"CAN (\d+)\s*-\s*(\d+)", found.note)
    adapter = re.search(r"fdcanusb (\w+)", found.note)
    if not ids or not adapter:
        raise RecordMissing(f"{PILOT}:{slot}: slot note {found.note!r} names no CAN id range / fdcanusb")
    return {"slot": slot, "deployment": install.deployment, "unit": install.unit, "installed_at": install.installed_at,
            "can_ids": tuple(range(int(ids.group(1)), int(ids.group(2)) + 1)), "adapter": adapter.group(1),
            "source": f"deployment-db links.py SLOTS[{PILOT}] {slot!r} ({found.note}); installs.jsonl: {install.source}"}


class SlotAcceptance(FiveBarTwinAcceptance):
    """fivebar_acceptance's driver on one pilot slot: the child deployment's boards of record on the slot's CAN ids."""

    def __init__(self, slot: str, faults=(), *, rev: str = REV, backend: str = "twin") -> None:
        record = slot_of_record(slot)
        super().__init__(record["deployment"], rev=rev, backend=backend)
        boards = {j: b for j, b in self.boards.items() if b.can_id in record["can_ids"]}
        if tuple(sorted(b.can_id for b in boards.values())) != record["can_ids"]:
            raise RecordMissing(f"{slot}: {record['deployment']}'s record has boards on CAN "
                                f"{sorted(b.can_id for b in boards.values())}, the slot names {list(record['can_ids'])}")
        wrong = {j: b.adapter_serial for j, b in boards.items() if b.adapter_serial != record["adapter"]}
        if wrong:
            raise RecordMissing(f"{slot}: boards on another adapter than the slot's {record['adapter']}: {wrong}")
        self.boards, self.slot = boards, record
        faults = frozenset(faults)
        for fault in faults:
            joint, kind = _fault_split(fault)
            if kind not in FAULTS or (joint and joint not in boards):
                raise ValueError(f"no fault {fault!r} on pilot slot {slot}: joints {sorted(boards)}, kinds {sorted(FAULTS)}")
        if "A1" in faults and not set(SWAP) <= set(boards):
            raise ValueError(f"A1's fault swaps {SWAP}, not both in pilot slot {slot}")
        self.faults = faults

    def _evidence(self, **extra: Any) -> dict:
        return {**super()._evidence(**extra), "pilot_slot": self.slot,
                "bus": f"only slot {self.slot['slot']}'s boards (CAN {list(self.slot['can_ids'])}) on the twin bus"}


def with_controls(status: str, evidence: dict, controls: dict) -> dict:
    blind = [f for f, c in controls.items() if not c["caught"]]
    # WHY: a check its own fault cannot turn red proves nothing; but an unmeasured gate stays not_run, never a verdict
    if blind and status != "not_run":
        status = "fail"
        evidence["error"] = f"controls stayed green: {blind}"
    return {"status": status, "evidence": evidence}


def _release_home() -> None:
    from driver_moteus import rack_release_image

    RELEASE_RUNS.mkdir(parents=True, exist_ok=True)
    rack_release_image.RUNS = RELEASE_RUNS


def run_gate(gate_id: str, rev: str = REV, release_identity: bool = True) -> dict:
    began = time.perf_counter()
    slot, _, inner = gate_id.partition(".")
    if slot not in SLOTS or inner not in GATE_IDS:
        return {"status": "not_run", "evidence": {"reason": f"{gate_id} is not a pilot per-servo gate"}}
    backend = "release" if release_identity and inner == "servo.S1" else "twin"
    if backend == "release":
        _release_home()
    try:
        driver = SlotAcceptance(slot, rev=rev, backend=backend)
    except RecordMissing as missing:
        return {"status": "not_run", "evidence": {"receipt_schema": RECEIPT_SCHEMA, "reason": str(missing)}}
    nominal = driver.run_gate(inner)
    controls = {}
    if nominal["status"] != "not_run":
        for fault in fault_ids(inner, driver.boards):
            faulted = SlotAcceptance(slot, faults=(fault,), rev=rev, backend=backend).run_gate(inner)
            red = [m["name"] for m in faulted.get("measurements", []) if m.get("outcome") == "fail"]
            controls[fault] = {"injected": FAULTS[_fault_split(fault)[1]], "fault_id": fault, "expected": "fail",
                               "got": faulted["status"], "caught": faulted["status"] == "fail",
                               "red_measurements": red}
    evidence = {**(nominal.get("evidence") or {}), "receipt_schema": RECEIPT_SCHEMA, "deployment": PILOT,
                "gate": gate_id, "measured_as": f"{driver.deployment} {inner} on slot {slot}'s boards "
                f"{sorted(driver.boards)} ({backend} backend)", "controls": controls}
    answer = with_controls(nominal["status"], evidence, controls)
    if nominal.get("measurements"):
        answer["measurements"] = nominal["measurements"]
    answer["duration_s"] = round(time.perf_counter() - began, 4)
    return answer


def warmup(name: str, time_factor: float) -> dict:
    """PreflightCheck's warm-up on both slots' twin boards; ok only when every slot's is."""
    slots = {slot: SlotAcceptance(slot).execute_joint_trajectory(name, time_factor) for slot in SLOTS}
    peaks = [s.get("peak_bus_voltage_v") for s in slots.values()]
    ok = all(s.get("ok") for s in slots.values())
    return {"ok": ok, "slots": slots,
            "joints": {f"{slot}.{j}": row for slot, s in slots.items() for j, row in (s.get("joints") or {}).items()},
            "peak_bus_voltage_v": None if None in peaks else max(peaks),
            "max_bus_voltage_v": next(iter(slots.values())).get("max_bus_voltage_v"),
            "reason": "" if ok else "a slot's warm-up was not clean"}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="tools/pilot_servo_acceptance.py", description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="verb", required=True)
    one = sub.add_parser("gate", help="one gate (nominal + its controls), one JSON line")
    one.add_argument("gate")
    one.add_argument("--rev", default=REV)
    one.add_argument("--twin-identity", action="store_true", help="servo.S1 on the ported twin image, not the releases")
    warm = sub.add_parser("warmup", help="the PreflightCheck warm-up on both slots, one JSON line")
    warm.add_argument("name")
    warm.add_argument("--time-factor", type=float, default=0.1)
    args = parser.parse_args(argv)
    if args.verb == "gate":
        print(json.dumps(run_gate(args.gate, args.rev, release_identity=not args.twin_identity), default=str))
    else:
        print(json.dumps(warmup(args.name, args.time_factor), default=str))
    return 0


if __name__ == "__main__":
    sys.exit(main())
