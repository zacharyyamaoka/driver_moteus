"""North Shore M2 ("Calibrated") of north_shore_transfer_station in SIMULATION: every machine calibrated and homed, the
facility up from cold to READY in one tree. What has a twin recipe is measured by the recipe that already exists; every
other gate says why it is not_run, never pass.

    python tools/north_shore_m2_acceptance.py gate sorting_line.L2       # nominal + its must-fail controls, one JSON line

(run from robot_components' environment, as tools/north_shore_acceptance.py: ``tools/record_north_shore_m2_acceptance.py``
does that and hands each answer to robot_skills' stock transfer_station tree.)

Nothing here forks a recipe (WHY: the lane brief, 2026-12-11 "read and reuse, don't fork"):

- **the station's arm** is North Shore M1's: "a BAM five-bar", bam_fb_v2's seven boards (bam-fb-arm, ``ARM_DRIVES``).
  - **A2** (cold bring-up, scene verified), **servo.S4** (5 homes), **ST2** (station from cold incl. scene), **ST3**
    (hand-eye, flown with the homed arm), **sorting_row C2** (row from cold) and **sorting_row C4** (belt plane probed with
    the homed tool point) all need the five-bar's deck-safe cold home, which the Milestone 2 owner is rebuilding: A2 is
    read from that owner (``pilot_m2_acceptance.m2_owner_a2``), never run or fixed here; red there -> not_run here.
  - **A3 / A4**: ``pilot_m2_acceptance.seven_drive_gate`` (the five-bar recipe ``FiveBarTwinAcceptance._gate_A3/_gate_A4``
    at its pinned commit, controls: the recipe's J2 fault and Pilot M2's W2 joint-zero fault). It measures the
    seven-drive five-bar, which IS this arm, so it is credited to the arm's own drives only (the slot-credit rule,
    robot_skills 88439f5: credited to the drives it measured, with a caught control on one of them). While the pinned
    commit is on no remote the row is PROVISIONAL: partial, never pass.
  - **servo.S6** (unit twin T1 T2 T5 T6): no unit-twin recipe exists for the arm's boards -> not_run.
- **staircase_up / baler**: CANDIDATE MODELS, ASSUMED, NOT BOUGHT (robot_skills ``models.NORTH_SHORE_ASSUMED``; twins in
  ``north_shore_candidates``). Homing / limits are modelled from the cited maker page only:
  - PFlow M Series (robotparts pflow-m-series): the page prints no homing, home or limit switch, position sensor or
    control interface (only push-button call/send stations) -> lift C2 and C4 not_run.
  - Harmony HM-2R185 (robotparts harmony-hm-2r185): "laser distancing, no limit switches" -> the ram's position is
    absolute, so cold -> READY needs no homing move: READY once the laser answers the ram position (baler C2, measured on
    the twin; control: no laser reading). Nothing to calibrate is printed (no plane, no ram speed) -> baler C4 not_run.
- **L2** (whole line up from cold, downstream first): the per-machine bring-ups above, composed downstream first through
  robot_components' ``ReadySignal`` (fc1ba43) in one like_keras Deployment: a cell's local ready is its bring-up's pass.
  Machines still not_run make L2 partial, never pass. Controls: the line started upstream first (the chain wired the
  wrong way round: an upstream cell's ready rises before its downstream's) and a baler with no laser reading.
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

DRIVER = Path(__file__).resolve().parents[1]
TOOLS = DRIVER / "tools"
DEPLOYMENT = "north_shore_transfer_station"
RECEIPT_SCHEMA = "driver_moteus/north-shore-m2-twin/1"
ROW, STATION = "sorting_line.sorting_row", "sorting_line.sorting_row.station"
ARM = f"{STATION}.arm"
CANDIDATE = "candidate model, assumed, not bought"
CELLS = ("staircase_up", "sorting_row", "baler")  # flow order, upstream first (north_shore_acceptance.CELLS)
# The North Shore arm's own drives: bam_fb_v2's seven boards (CAN 11-17), North Shore M1's arm of record
ARM_DRIVES = ("j1", "j2", "c1", "w1", "w2", "w3", "claw")
GATES = (f"{ARM}.servo.S4", f"{ARM}.A2", f"{STATION}.ST2", "sorting_line.staircase_up.C2", f"{ROW}.C2",
         "sorting_line.baler.C2", "sorting_line.L2", "sorting_line.staircase_up.C4", f"{STATION}.ST3", f"{ROW}.C4",
         "sorting_line.baler.C4", f"{ARM}.A3", f"{ARM}.servo.S6", f"{ARM}.A4")


def _load(name: str):
    if name in sys.modules:
        return sys.modules[name]
    spec = importlib.util.spec_from_file_location(name, TOOLS / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


PILOT = _load("pilot_m2_acceptance")  # Pilot M2's A2 reader and A3/A4 pinned recipe (stdlib only at import)
WAITS_ON_A2 = PILOT.WAITS_ON_A2

LIFT_PAGE = ("robotparts pflow-m-series (PFlow M Series page, read 2026-12-11): controls 'NEMA 12 control panel; a "
             "push-button station at each level (momentary call/send, mushroom-head emergency stop)'; NOT_FOUND "
             "control_interface 'no PLC, fieldbus or remote interface is printed'")
BALER_PAGE = ("robotparts harmony-hm-2r185 (Harmony HM-2R185 page, read 2026-12-11): controls 'HMI with a commodity "
              "selection ...; laser distancing, no limit switches; UL listed control panel'")
NO_RECIPE = {
    "sorting_line.staircase_up.C2": (
        f"{CANDIDATE}: the PFlow M Series page prints no homing, home or limit switch, carriage position sensor or "
        "start-up sequence (the owner's manuals it links are PDFs, not read), so there is no stock homing to model; a "
        "twin that 'homes' would be invented", LIFT_PAGE),
    "sorting_line.staircase_up.C4": (
        f"{CANDIDATE}: nothing to calibrate is printed (no deck plane, a fixed-speed chain drive at 25 ft/min standard); "
        "the twin is an ideal axis built from the page's numbers, so its speed equals its set speed by construction and "
        "a speed check would grade the twin against itself", LIFT_PAGE),
    "sorting_line.baler.C4": (
        f"{CANDIDATE}: nothing to calibrate is printed (no belt or ram plane; ram speed and stroke NOT_FOUND, the twin's "
        "are labelled guesses); the twin's speed equals its set speed by construction, so a speed check would grade the "
        "twin against itself", BALER_PAGE),
}
S6_REASON = ("no unit-twin recipe for the arm's boards: sim2real's servo S6 (T1 T2 T5 T6) exists only for the CAN 16 "
             "bench rotor and the pendulum station (other plants), so nothing here records one")


# ------------------------------------------------------------------------------------------------- the arm


def owner_a2() -> dict | None:
    return PILOT.m2_owner_a2()


def waits(why: str) -> dict:
    owner = owner_a2()
    return {"status": "not_run", "evidence": {"reason": f"{WAITS_ON_A2}: {why}",
                                              "m2_owner_result": owner and owner["path"],
                                              "m2_owner_status": owner and owner["status"]}}


def a2_gate() -> dict:
    """The M2 owner's newest A2 (bam-fb-arm, this arm's design): adopted only when green WITH a caught must-fail control
    in its own receipt; red or missing -> not_run. Never run or fixed here."""
    owner = owner_a2()
    if owner is None:
        return {"status": "not_run", "evidence": {"reason": f"{WAITS_ON_A2}: no A2 result of the M2 owner found",
                                                  "looked_in": PILOT.A2_RESULTS.split(os.pathsep)}}
    seen = {"m2_owner_result": owner["path"], "m2_owner_stamp": owner["stamp"], "m2_owner_mode": owner["mode"],
            "m2_owner_status": owner["status"], "m2_owner_reason": owner["evidence"].get("reason"),
            "scope": "bam-fb-arm's seven-drive cold home (North Shore's arm of record); this lane never runs homing"}
    if owner["status"] == "pass":
        caught = [f for f, c in (owner["evidence"].get("controls") or {}).items() if c.get("caught")]
        if caught:
            return {"status": "pass", "evidence": {**seen, "adopted": "the M2 owner's green A2", "controls_caught": caught}}
        return {"status": "not_run", "evidence": {**seen, "reason": f"{WAITS_ON_A2}: its A2 is green but its receipt "
                                                                    "carries no caught must-fail control"}}
    return {"status": "not_run", "evidence": {**seen, "reason": f"{WAITS_ON_A2}: its newest A2 is {owner['status']} "
                                                                f"({owner['evidence'].get('reason')})"}}


def with_controls(status: str, evidence: dict, controls: dict) -> dict:
    """M1's rule: a control that stays green turns the gate red; not_run stays not_run."""
    blind = [f for f, c in controls.items() if not c["caught"]]
    if blind and status != "not_run":
        status = "fail"
        evidence["error"] = f"controls stayed green: {blind}"
    return {"status": status, "evidence": evidence}


def published(sha: str) -> bool:
    """True when ``sha`` is on any driver_moteus remote branch (fetched refs)."""
    out = subprocess.run(["git", "-C", str(DRIVER), "branch", "-r", "--contains", sha], capture_output=True, text=True)
    return out.returncode == 0 and bool(out.stdout.strip())


def arm_measured(inner: str) -> dict:
    """A3 or A4 by Pilot M2's seven-drive measurement (the pinned five-bar recipe on bam-fb-arm, one control per joint
    family: J2 the recipe's own, W2 pilot_m2_controls), credited to the arm's own drives only: the North Shore arm IS
    those seven drives, so it is credited when a caught control moved one of them (robot_skills slot_credit's rule);
    provisional (partial) while the pinned commit is on no remote."""
    answer = PILOT.seven_drive_gate(inner)
    evidence = answer["evidence"]
    measured = list(evidence.get("measured_drives") or ())
    evidence.update(receipt_schema=RECEIPT_SCHEMA, deployment=DEPLOYMENT, gate=f"{ARM}.{inner}",
                    north_shore_arm="'a BAM five-bar' (models.NORTH_SHORE): bam_fb_v2's seven boards, North Shore M1's "
                                    "arm of record", arm_drives=list(ARM_DRIVES))
    controls = evidence.get("controls") or {}
    moved = sorted({d for c in controls.values() if c.get("caught") for d in c.get("drives") or ()} & set(ARM_DRIVES))
    evidence["credited_drives"] = sorted(set(measured) & set(ARM_DRIVES)) if moved else []
    evidence["blind_controls"] = sorted(f for f, c in controls.items() if not c.get("caught")) or None
    if answer["status"] == "pass" and not (moved and set(measured) <= set(ARM_DRIVES)):
        answer["status"] = "not_run"
        evidence["reason"] = ("not credited: no caught must-fail control moved one of the arm's own drives, or it "
                              "measured drives outside the arm (slot-credit rule)")
    pin = PILOT.A3A4_PIN
    if answer["status"] in ("pass", "partial") and not published(pin):
        answer["status"] = "partial"
        evidence["provisional"] = (f"rests on unpublished df6189a: the recipe ran from driver_moteus {pin[:9]}, on no "
                                   "remote (Codex's local main); credited partial, never pass, until it is published")
    return answer


# ------------------------------------------------------------------------------------------------- candidates + line


def _assumed() -> tuple[dict, str]:
    ns = _load("north_shore_acceptance")
    return ns.read_assumed()


def baler_bringup(faults=()) -> dict:
    """The candidate baler from cold on its twin: a fresh twin is a power-up; the page's 'laser distancing, no limit
    switches' makes the ram's position absolute, so READY = the laser answers a ram position inside its stroke, with no
    homing move. Fault ``baler.no_laser_reading``: the distance sensor answers nothing."""
    sys.path.insert(0, str(DRIVER / "src"))
    from north_shore_candidates import HarmonyHm2r185Baler

    began = time.perf_counter()
    blind = "baler.no_laser_reading" in faults
    baler = HarmonyHm2r185Baler("baler", unplugged=blind)
    try:
        state = baler.read()
        position = float(state.position[0])
        error = None
    except ConnectionError as missing:
        position, error = None, str(missing)
    known = position is not None and math.isfinite(position)
    identity = None if blind else baler.identity()
    return {"status": "pass" if known else "fail", "ready": known,
            "ram_position_m": position, "homing_move": None if known else "impossible: position unknown",
            "error": error, "identity": identity, "duration_s": round(time.perf_counter() - began, 4)}


def baler_c2() -> dict:
    nominal = baler_bringup()
    faulted = baler_bringup(("baler.no_laser_reading",))
    controls = {"baler.no_laser_reading": {
        "injected": "the baler's laser distance answers nothing at power-up (the gate's 'leave one station unhomed': "
                    "its position is never known)", "expected": "fail", "got": faulted["status"],
        "caught": faulted["status"] == "fail", "error": faulted["error"]}}
    assumed, source = _assumed()
    evidence = {"receipt_schema": RECEIPT_SCHEMA, "deployment": DEPLOYMENT, "gate": "sorting_line.baler.C2",
                "candidate": f"{CANDIDATE}: {assumed['sorting_line/baler']['assumption']}", "assumed_source": source,
                "datasheet": BALER_PAGE,
                "model": "cold -> READY modelled from the page only: absolute ram position by laser distancing, no limit "
                         "switches, so no homing move; READY once the position answers. The page prints no start-up "
                         "sequence; a real baler's PLC start-up is unknown until one is bought",
                "twin": "north_shore_candidates.HarmonyHm2r185Baler (robot_drivers GenericConveyorDriver, a fresh twin "
                        "= a power-up)", "nominal": nominal, "controls": controls}
    return with_controls(nominal["status"], evidence, controls)


def handshake(local: dict[str, bool], *, upstream_first: bool = False) -> dict:
    """One like_keras Deployment of each cell's controller bit + robot_components ReadySignal, wired downstream first
    (each cell hears the one it feeds), or the wrong way round under ``upstream_first``; each cell's ready per tick."""
    import like_keras as lk
    import robot_components as rc
    from like_keras.data_recorder import DataRecorder
    from robot_components.ready import asserted

    ns = _load("north_shore_acceptance")
    rows = ns._Rows()
    controller = ns._cell_controller()
    chain = CELLS if upstream_first else tuple(reversed(CELLS))  # the first in `chain` is wired as the end of line
    components = {}
    with lk.System("north_shore_line") as line:
        downstream = None
        for cell in chain:
            bit = line.add(controller(asserted=bool(local.get(cell))), f"{cell}_controller")
            wires = {"local_ready": bit.o.ready}
            if downstream is not None:
                wires["downstream_ready"] = downstream.o.ready
            signal = line.add(rc.ReadySignal(end_of_line=downstream is None), f"{cell}_ready", **wires)
            components[f"{cell}_controller"], components[f"{cell}_ready"] = bit, signal
            downstream = signal
    deployment = lk.Deployment(line, realtime=False, recorder=DataRecorder(rows))
    for component in components.values():
        deployment.place(component, hz=ns.HZ)
    deployment.start(until=ns.NS_RUN_S)
    deployment.stop()
    trace: dict[str, list] = {}
    for topic, value, _ in rows.rows:
        parts = topic.split(".", 2)
        if len(parts) == 3 and parts[2] == "ready" and parts[1].endswith("_ready"):
            trace.setdefault(parts[1][: -len("_ready")], []).append(asserted(value))
    rose = {cell: next((i for i, on in enumerate(trace.get(cell, [])) if on), None) for cell in CELLS}
    return {"wired": "upstream first (wrong way round)" if upstream_first else "downstream first",
            "ready": {cell: bool(trace.get(cell)) and trace[cell][-1] for cell in CELLS}, "rose_at_tick": rose,
            "trace": trace, "hz": ns.HZ, "run_s": ns.NS_RUN_S}


def order_check(run: dict) -> dict:
    """Downstream first: every cell's ready rises no earlier than the cell it feeds (and every cell rises)."""
    rose = run["rose_at_tick"]
    wrong = [f"{up} before {down}" for up, down in zip(CELLS, CELLS[1:])
             if rose[up] is None or rose[down] is None or rose[up] < rose[down]]
    return {"status": "fail" if wrong else "pass", "wrong": wrong, "rose_at_tick": rose, "wired": run["wired"]}


def compose_line(bringups: dict[str, str], *, upstream_first: bool = False) -> dict:
    """L2 from each cell's bring-up status: the line chain (local ready = bring-up pass) plus the handshake's order with
    every local ready forced on (the mechanism alone; twinned controller bits, no machine)."""
    chain = handshake({c: bringups[c] == "pass" for c in CELLS}, upstream_first=upstream_first)
    order = order_check(handshake({c: True for c in CELLS}, upstream_first=upstream_first))
    cells = {c: {"bringup": bringups[c], "ready": chain["ready"][c]} for c in CELLS}
    verdicts = [bringups[c] for c in CELLS] + [order["status"]]
    if "fail" in verdicts:
        status = "fail"
    elif all(v == "pass" for v in verdicts):
        status = "pass"
    else:
        status = "partial" if any(v in ("pass", "partial") for v in verdicts) else "not_run"
    return {"status": status, "cells": cells, "line_chain": chain, "handshake_order": order}


def _bringups(faults=()) -> dict[str, str]:
    lift = NO_RECIPE["sorting_line.staircase_up.C2"]
    return {"staircase_up": "not_run", "sorting_row": "not_run", "baler": baler_bringup(faults)["status"],
            "_why": {"staircase_up": lift[0], "sorting_row": f"{WAITS_ON_A2}: the row's station arm"}}


def l2_gate() -> dict:
    bringups = _bringups()
    why = bringups.pop("_why")
    nominal = compose_line(bringups)
    controls = {}
    upstream = compose_line(bringups, upstream_first=True)
    controls["line.start_upstream_first"] = {
        "injected": "the line started upstream first: the ReadySignal chain wired the wrong way round (the staircase "
                    "as end of line), so an upstream cell's ready rises before the cell it feeds (the gate's own fault)",
        "expected": "fail", "got": upstream["status"], "caught": upstream["status"] == "fail",
        "handshake_order": upstream["handshake_order"]}
    blind = _bringups(("baler.no_laser_reading",))
    blind.pop("_why")
    dark = compose_line(blind)
    controls["baler.no_laser_reading"] = {
        "injected": "the baler's laser answers nothing at power-up: the end of the line never comes up",
        "expected": "fail", "got": dark["status"], "caught": dark["status"] == "fail", "cells": dark["cells"]}
    evidence = {"receipt_schema": RECEIPT_SCHEMA, "deployment": DEPLOYMENT, "gate": "sorting_line.L2",
                "backend": "each machine's cold bring-up that exists, composed downstream first through robot_components "
                           "ReadySignal (fc1ba43) in ONE like_keras Deployment 'north_shore_line' (realtime False)",
                "candidate": f"{CANDIDATE}: the staircase lift and the baler are twins of machines nobody has bought",
                "cells": {c: {**nominal["cells"][c], **({"why": why[c]} if c in why else {})} for c in CELLS},
                "handshake_order": nominal["handshake_order"], "line_chain": nominal["line_chain"],
                "partial_because": {c: why[c] for c in why},
                "never_pass_while": "any machine's bring-up is not_run", "controls": controls}
    return with_controls(nominal["status"], evidence, controls)


# ------------------------------------------------------------------------------------------------- robot_skills' driver


def run_gate(gate_id: str) -> dict:
    began = time.perf_counter()
    try:
        if gate_id == f"{ARM}.A2":
            answer = a2_gate()
        elif gate_id == f"{ARM}.servo.S4":
            answer = waits("S4 is the spread of 5 homes of the five-bar's homing recipe, which the M2 owner is rebuilding")
        elif gate_id == f"{STATION}.ST2":
            answer = waits("the station's PreflightCheck from cold (ScanScene, VerifyCollisionScene) homes the arm first")
        elif gate_id == f"{STATION}.ST3":
            answer = waits("identify_hand_eye flies markers with the homed, calibrated arm")
        elif gate_id == f"{ROW}.C2":
            answer = waits("the row to READY from cold needs its station's arm cold-homed first")
        elif gate_id == f"{ROW}.C4":
            answer = waits("identify_belt_plane probes the belt with the homed, calibrated tool point; no row belt "
                           "speed twin either (no row belt drive is chosen)")
        elif gate_id in NO_RECIPE:
            reason, page = NO_RECIPE[gate_id]
            answer = {"status": "not_run", "evidence": {"reason": reason, "candidate": CANDIDATE, "datasheet": page}}
        elif gate_id == "sorting_line.baler.C2":
            answer = baler_c2()
        elif gate_id == "sorting_line.L2":
            answer = l2_gate()
        elif gate_id in (f"{ARM}.A3", f"{ARM}.A4"):
            answer = arm_measured(gate_id.rsplit(".", 1)[1])
        elif gate_id == f"{ARM}.servo.S6":
            answer = {"status": "not_run", "evidence": {"reason": S6_REASON}}
        else:
            answer = {"status": "not_run", "evidence": {"reason": f"{gate_id} is not a North Shore M2 gate"}}
    except Exception as error:  # noqa: BLE001 - a driver error is a failed gate, with its reason
        answer = {"status": "fail", "evidence": {"error": f"{type(error).__name__}: {error}"}}
    answer.setdefault("evidence", {}).setdefault("receipt_schema", RECEIPT_SCHEMA)
    answer["duration_s"] = round(time.perf_counter() - began, 4)
    return answer


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="tools/north_shore_m2_acceptance.py", description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="verb", required=True)
    sub.add_parser("gate").add_argument("gate")
    args = parser.parse_args(argv)
    print(json.dumps(run_gate(args.gate), default=str))
    return 0


if __name__ == "__main__":
    sys.exit(main())
