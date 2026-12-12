"""North Shore M2 ("Calibrated") of north_shore_transfer_station in SIMULATION: every machine calibrated and homed, the
facility up from cold to READY in one tree. What has a twin recipe is measured by the recipe that already exists; every
other gate says why it is not_run, never pass.

    python tools/north_shore_m2_acceptance.py gate sorting_line.L2       # nominal + its must-fail controls, one JSON line

(run from robot_components' environment, as tools/north_shore_acceptance.py: ``tools/record_north_shore_m2_acceptance.py``
does that and hands each answer to robot_skills' stock transfer_station tree.)

Nothing here forks a recipe (WHY: the lane brief, 2026-12-11 "read and reuse, don't fork"):

- **the station's arm** is North Shore M1's: "a BAM five-bar", bam_fb_v2's seven boards (bam-fb-arm, ``ARM_DRIVES``).
  - **servo.S4** (5 cold homes from one start within the five-bar's own allocation): ``pilot_m2_acceptance.s4`` over the
    seven drives, from ``tools/pilot_m2_s4.py``'s receipt (the M2 owner's cold home run unchanged, both controls).
  - **A2** (cold bring-up, scene verified), **ST2** (station from cold incl. scene), **ST3**
    (hand-eye, flown with the homed arm), **sorting_row C2** (row from cold) and **sorting_row C4** (belt plane probed with
    the homed tool point) all need the five-bar's deck-safe cold home, which the Milestone 2 owner is rebuilding: A2 is
    read from that owner (``pilot_m2_acceptance.m2_owner_a2``), never run or fixed here; red there -> not_run here.
  - **A3 / A4**: ``pilot_m2_acceptance.seven_drive_gate`` (the five-bar recipe ``FiveBarTwinAcceptance._gate_A3/_gate_A4``
    at its pinned commit, controls: the recipe's J2 fault and Pilot M2's W2 joint-zero fault). It measures the
    seven-drive five-bar, which IS this arm, so it is credited to the arm's own drives only (the slot-credit rule,
    robot_skills 88439f5: credited to the drives it measured, with a caught control on one of them). While the pinned
    commit is on no remote the row is PROVISIONAL: partial, never pass.
  - **servo.S6** (unit twin T1 T2 T5 T6): ``sim2real.hardware.fivebar_unit_s6``'s newest receipt over the arm's seven
    boards (Pilot M2's ``unit_s6``: each board on its own record, a caught twin-friction-x4 control per drive); a control
    that stays green fails it (M1's rule).
- **staircase_up / baler**: CANDIDATE MODELS, ASSUMED, NOT BOUGHT (robot_skills ``models.NORTH_SHORE_ASSUMED``; twins in
  ``north_shore_candidates``). Homing / limits are modelled from the cited maker page only:
  - PFlow M Series (robotparts pflow-m-series): the page prints no homing, home or limit switch, position sensor or
    control interface (only push-button call/send stations) -> lift C2 and C4 not_run.
  - Harmony HM-2R185 (robotparts harmony-hm-2r185): "laser distancing, no limit switches" -> the ram's position is
    absolute, so cold -> READY needs no homing move: READY once the laser answers the ram position (baler C2, measured on
    the twin; control: no laser reading). Nothing to calibrate is printed (no plane, no ram speed) -> baler C4 not_run.
- **L2** (whole line up from cold, downstream first): each cell's newest STORED C2 (robot_skills PEP 0001: a line's L2
  ticks no preflight of its own; ``stored_c2``), composed downstream first through robot_components' ``ReadySignal``
  (fc1ba43) in one like_keras Deployment. A cell still not_run makes L2 partial, never pass. Controls: the line started
  upstream first (the chain wired the wrong way round) and a red stored C2 at the baler.
- **cell preflight** (robot_skills CellPreflightCheck, PEP 0001; ``cell-preflight <cell>``): an arm-less cell's own
  controller on its candidate twin: supply of record within +/-10 % (NEMA MG 1), identity against NORTH_SHORE_ASSUMED,
  the e-stop when the page prints one (the lift's push-button stations; the baler's page prints none).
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


def s6_gate() -> dict:
    """servo.S6 over the arm's seven drives (bam_fb_v2's boards) from the unit-twin receipt; M1's control rule applies."""
    answer = PILOT.unit_s6(ARM_DRIVES)
    evidence = dict(answer.get("evidence") or {})
    evidence.update(gate=f"{ARM}.servo.S6", deployment=DEPLOYMENT,
                    north_shore_arm="bam_fb_v2's seven boards (North Shore M1's arm of record), each its own unit twin")
    return with_controls(answer["status"], evidence, evidence.get("controls") or {})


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
    if published(pin):
        evidence.pop("provisional", None)  # Pilot M2 stamps it while the pin is unpublished; once published it is not
    elif answer["status"] in ("pass", "partial"):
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


TWIN_ROOT = PILOT.TWIN_ROOT
UNRAN = ("not selected in this partial run", "an earlier stage was not green")


def stored_c2() -> dict[str, dict]:
    """Each cell's newest recorded C2 in robot_skills' twin results of this deployment (the stored results L2 composes,
    robot_skills PEP 0001): the newest run that ran it; a run that skipped it ('not selected', 'an earlier stage...') is
    not a reading. None found -> not_run."""
    import glob

    found: dict[str, dict] = {}
    for path in sorted(glob.glob(str(TWIN_ROOT / DEPLOYMENT / "20*.json"))):
        try:
            run = json.loads(Path(path).read_text())
        except (OSError, ValueError):
            continue
        if run.get("mode") != "twin":
            continue
        for gate in run.get("gates", []):
            cell = gate["id"].removeprefix("sorting_line.").removesuffix(".C2")
            if cell not in CELLS or not gate["id"].endswith(".C2"):
                continue
            reason = str((gate.get("evidence") or {}).get("reason") or "")
            if gate.get("status") == "not_run" and reason.startswith(UNRAN):
                continue
            found[cell] = {"status": gate.get("status"), "source": path, "stamp": run.get("stamp"),
                           "reason": reason or None}
    return {cell: found.get(cell, {"status": "not_run", "source": None, "reason": "no recorded C2"}) for cell in CELLS}


CELL_TWINS = {"sorting_line.staircase_up": "lift", "sorting_line.baler": "baler"}
PREFLIGHT_FAULTS = {"lift.controller_absent", "baler.controller_absent", "lift.wrong_model", "baler.wrong_model",
                    "lift.estop_pressed", "baler.estop_pressed"}


def cell_preflight(cell: str, faults=()) -> dict:
    """An arm-less cell's own controller bring-up (robot_skills CellPreflightCheck, PEP 0001) on its CANDIDATE twin:
    supply voltage and range, controller identity against NORTH_SHORE_ASSUMED, its e-stop when its page prints one.
    Raises ConnectionError when the controller answers nothing."""
    sys.path.insert(0, str(DRIVER / "src"))
    from north_shore_candidates import MACHINES

    device = CELL_TWINS[cell]
    faults = set(faults)
    wrong = {"lift": ("PFlow", "F Series"), "baler": ("Harmony", "HM-60")}[device]
    twin = MACHINES[device](device, unplugged=f"{device}.controller_absent" in faults,
                            answers_as=wrong if f"{device}.wrong_model" in faults else None)
    supply = twin.supply()
    found = twin.identity()
    assumed, source = _assumed()
    pick = assumed[f"sorting_line/{cell.rsplit('.', 1)[1]}"]
    identity_ok = (found["manufacturer"], found["model"]) == (pick["manufacturer"], pick["model"])
    return {**{k: supply[k] for k in ("supply_v", "supply_min_v", "supply_max_v")}, "supply_note": supply["note"],
            "identity_ok": identity_ok, "identity": {"want": [pick["manufacturer"], pick["model"]],
                                                     "got": [found["manufacturer"], found["model"]]},
            "interlock": twin.interlock(pressed=f"{device}.estop_pressed" in faults), "estop_of_record": twin.estop,
            "candidate": f"{CANDIDATE}: {pick['assumption']}", "assumed_source": source}


def l2_gate() -> dict:
    """L2 composed from each cell's STORED C2 (robot_skills PEP 0001: a line's L2 ticks no preflight of its own), through
    the ReadySignal chain downstream first; partial while any cell is not_run, never pass."""
    stored = stored_c2()
    bringups = {c: stored[c]["status"] for c in CELLS}
    nominal = compose_line(bringups)
    if all(v == "not_run" for v in bringups.values()):
        nominal["status"] = "not_run"
    controls = {}
    upstream = compose_line(bringups, upstream_first=True)
    controls["line.start_upstream_first"] = {
        "injected": "the line started upstream first: the ReadySignal chain wired the wrong way round (the staircase "
                    "as end of line), so an upstream cell's ready rises before the cell it feeds (the gate's own fault)",
        "expected": "fail", "got": upstream["status"], "caught": upstream["status"] == "fail",
        "handshake_order": upstream["handshake_order"]}
    red = compose_line({**bringups, "baler": "fail"})
    controls["baler.stored_c2_red"] = {
        "injected": "the baler's stored C2 is red (it never came up): the end of the line is down",
        "expected": "fail", "got": red["status"], "caught": red["status"] == "fail", "cells": red["cells"]}
    evidence = {"receipt_schema": RECEIPT_SCHEMA, "deployment": DEPLOYMENT, "gate": "sorting_line.L2",
                "backend": "each cell's newest stored C2 (robot_skills twin results), composed downstream first through "
                           "robot_components ReadySignal (fc1ba43) in ONE like_keras Deployment 'north_shore_line'",
                "candidate": f"{CANDIDATE}: the staircase lift and the baler are twins of machines nobody has bought",
                "cells": {c: {**nominal["cells"][c], "stored": stored[c].get("source"),
                              "stored_reason": stored[c].get("reason")}
                          for c in CELLS},
                "handshake_order": nominal["handshake_order"], "line_chain": nominal["line_chain"],
                "partial_because": {c: stored[c].get("reason") or stored[c]["status"] for c in CELLS
                                    if bringups[c] != "pass"},
                "never_pass_while": "any cell's stored C2 is not pass", "controls": controls}
    return with_controls(nominal["status"], evidence, controls)


# ------------------------------------------------------------------------------------------------- robot_skills' driver


def run_gate(gate_id: str) -> dict:
    began = time.perf_counter()
    try:
        if gate_id == f"{ARM}.A2":
            answer = a2_gate()
        elif gate_id == f"{ARM}.servo.S4":
            answer = PILOT.s4(ARM_DRIVES)  # the five-bar S4 receipt over the arm's seven drives (tools/pilot_m2_s4.py)
            answer["evidence"].update(gate=f"{ARM}.servo.S4", deployment=DEPLOYMENT)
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
            answer = s6_gate()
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
    pre = sub.add_parser("cell-preflight", help="an arm-less cell's own controller preflight, one JSON line")
    pre.add_argument("cell")
    pre.add_argument("--fault", action="append", default=[], choices=sorted(PREFLIGHT_FAULTS))
    args = parser.parse_args(argv)
    if args.verb == "cell-preflight":
        try:
            print(json.dumps({"ok": True, "status": cell_preflight(args.cell, args.fault)}, default=str))
        except ConnectionError as missing:
            print(json.dumps({"ok": False, "error": f"ConnectionError: {missing}"}))
        return 0
    print(json.dumps(run_gate(args.gate), default=str))
    return 0


if __name__ == "__main__":
    sys.exit(main())
