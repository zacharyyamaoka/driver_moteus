"""Record North Shore M2 "Calibrated" of north_shore_transfer_station in SIMULATION through robot_skills' stock trees.

    ROBOT_ACCEPTANCE=~/.local/share/robot_acceptance_twin /home/bam/robot_skills/.venv/bin/python \
        /home/bam/driver_moteus/tools/record_north_shore_m2_acceptance.py [--controls-out DIR] [--stages units,bringup,performance]

Runs under robot_skills' python; every RunGate asks ``tools/north_shore_m2_acceptance.py gate <id>`` in robot_components'
environment (record_north_shore_acceptance.py's split: driver_moteus measures, robot_skills records) and records its
answer unchanged. ``MEASURE_PYTHONPATH`` pins committed snapshots for the measuring side, as M1's recorder.

Three stages:

1. **units**: arm.A3 and arm.servo.S6 are isolated gates, read by every run from the stored result of the node below
   (transfer_station <- sorting_line <- sorting_row <- station <- arm <- servo). Each node runs bottom-up, ``only`` its
   cheap M2 performance gates (its own A3 / S6 where its tree runs them; never A4), so the top run reads A3 / S6.
2. **bringup**: one top-level run per bringup gate (servo.S4, A2, ST2, the three C2, L2), so each carries its own
   reason. Since robot_skills PEP 0001 a bringup stage is grouped by what brings each owner up: the arm's gates (S4, A2,
   ST2, sorting_row C2) stay behind the arm's PreflightCheck, which this lane never runs or fakes (the five-bar's cold
   home is the M2 owner's, red in sim): the bridge refuses motion, so robot_skills records them not_run. The arm-less
   cells' C2 (staircase lift, baler: candidate twins) run behind their own CellPreflightCheck (``cell_preflight``:
   supply, identity, e-stop when the page prints one); L2 runs behind none and composes the cells' stored C2. Then the
   cell preflight's must-fail controls (controller absent, wrong model, e-stop pressed), never saved.
3. **performance**: the top tree, ``only`` C4 x3, ST3, arm.A4 (A3 / S6 read through stage 1).

The must-fail controls run inside each measured gate and are written into its evidence.
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import os
import subprocess
import sys
import time
from pathlib import Path

DRIVER = Path(__file__).resolve().parents[1]
DEPLOYMENT = "north_shore_transfer_station"
ROBOT_COMPONENTS = Path(os.environ.get("ROBOT_COMPONENTS_DIR", "/home/bam/robot_components"))
MEASURE = ["uv", "run", "--no-sync", "--frozen", "--directory", str(ROBOT_COMPONENTS), "--with", "moteus",
           "python", str(DRIVER / "tools" / "north_shore_m2_acceptance.py")]
ARM = "sorting_line.sorting_row.station.arm"
BRINGUP = (f"{ARM}.servo.S4", f"{ARM}.A2", "sorting_line.sorting_row.station.ST2", "sorting_line.staircase_up.C2",
           "sorting_line.sorting_row.C2", "sorting_line.baler.C2", "sorting_line.L2")
PERFORMANCE = ("sorting_line.staircase_up.C4", "sorting_line.sorting_row.station.ST3", "sorting_line.sorting_row.C4",
               "sorting_line.baler.C4", f"{ARM}.A4")
ISOLATED = (f"{ARM}.A3", f"{ARM}.servo.S6")
EXPENSIVE = (f"{ARM}.A4",)  # run once, at the top
WAITS_ON_A2 = "waits on A2 deck-safe cold home (M2 owner)"


def _call(gate_id: str, *, verb: str = "gate", extra: tuple[str, ...] = ()) -> dict:
    env = {k: v for k, v in os.environ.items() if k not in ("VIRTUAL_ENV", "PYTHONPATH")}
    env.setdefault("BAM_LANE_NO_DEVICES", "1")
    if os.environ.get("MEASURE_PYTHONPATH"):  # WHY: shared checkouts change under a run (M1's pin hook)
        env["PYTHONPATH"] = os.environ["MEASURE_PYTHONPATH"]
    out = subprocess.run([*MEASURE, verb, gate_id, *extra], cwd=DRIVER, env=env, check=True, capture_output=True, text=True,
                         timeout=7200)
    return json.loads(out.stdout.strip().splitlines()[-1])


def _refusal(gate_id: str, answer: dict) -> str:
    evidence = answer.get("evidence") or {}
    own = evidence.get("reason") or ""
    if answer["status"] in ("pass", "partial", "fail"):
        controls = {f: c.get("got") for f, c in (evidence.get("controls") or {}).items()}
        own = (f"measured in sim by driver_moteus tools/north_shore_m2_acceptance.py, outside this tree: {answer['status']}"
               f" ({evidence.get('reason') or ''}; controls {controls}; "
               f"{evidence.get('partial_because') or evidence.get('candidate') or ''}); the "
               "stock tree cannot record it until its PreflightCheck can run")
    return (f"{own}; this lane never runs the facility's PreflightCheck (its cold home is the arm's, red in sim): "
            f"{WAITS_ON_A2}")


class Bridge:
    """robot_skills' acceptance driver for one node of North Shore (``prefix``: that node's place in the facility)."""

    acceptance_mode = "twin"

    def __init__(self, prefix: str = "", motion_refused: str = "", preflight_faults: tuple[str, ...] = ()) -> None:
        self.prefix = prefix
        self.preflight_faults = preflight_faults
        self.preflights: dict[str, dict] = {}
        self.answers: dict[str, dict] = {}
        self._t0 = time.monotonic()
        # WHY refused, not a failed home: this lane never runs the five-bar's cold home (the M2 owner's), so nothing is
        # measured by PreflightCheck; robot_skills then records the bringup gate not_run with this reason
        self.motion_refused = motion_refused or (f"{WAITS_ON_A2}: this sim lane never runs or fakes homing; the "
                                                 "five-bar's cold home is the Milestone 2 owner's, red in sim")

    def run_gate(self, gate_id: str) -> dict:
        full = gate_id if gate_id.startswith("sorting_line.") or not self.prefix else self.prefix + gate_id
        answer = _call(full)
        self.answers[full] = answer
        return answer

    def cell_preflight(self, cell: str) -> dict:
        """An arm-less cell's own controller preflight (robot_skills CellPreflightCheck, PEP 0001), measured on its
        candidate twin by tools/north_shore_m2_acceptance.py; a controller that answers nothing raises."""
        full = ".".join(p for p in (self.prefix.rstrip("."), cell) if p)
        extra = tuple(a for f in self.preflight_faults for a in ("--fault", f))
        answer = _call(full, verb="cell-preflight", extra=extra)
        self.preflights[full] = answer
        if not answer.get("ok"):
            raise ConnectionError(answer.get("error"))
        return answer["status"]

    def home(self) -> bool:
        return False

    def calibrate(self) -> bool:
        return False

    def execute_joint_trajectory(self, name: str, time_factor: float) -> dict:
        return {"ok": False, "reason": "no warm-up without a cold home (M2 owner)"}

    def unit(self) -> dict:
        return {"firmware": None, "config_hash": None, "station": f"{DEPLOYMENT} (whole-facility twin, M2)",
                "serial": None}

    def clock_s(self) -> float:
        return time.monotonic() - self._t0


class S4Bridge(Bridge):
    """The arm's servo node for servo.S4 only: home() is the twin's cold home of record (tools/pilot_m2_s4.py's receipt,
    the pilot recorder's rule); the PreflightCheck's warm-up is A2's and refused, so S4 records not_run with the measured
    answer in its reason (``_refusal``)."""

    def __init__(self, prefix: str) -> None:
        super().__init__(prefix, motion_refused="")
        self.motion_refused = _refusal(f"{ARM}.servo.S4", _call(f"{ARM}.servo.S4"))

    def home(self) -> bool:
        spec = importlib.util.spec_from_file_location("pilot_m2_s4", DRIVER / "tools" / "pilot_m2_s4.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module.cold_home_reached(module.newest_receipt())

    def calibrate(self) -> bool:
        return True


def _summary(data: dict, only) -> dict:
    picked = [g for g in data["gates"] if any(g["id"] == o or g["id"].endswith("." + o) for o in only)
              or g["id"].endswith(tuple("." + i.split(".", 1)[1] for i in ISOLATED))]
    return {"deployment": data["deployment"], "stamp": data.get("stamp"), "mode": data["mode"],
            "gates": {g["id"]: g["status"] for g in picked},
            "controls": {g["id"]: {f: c.get("got") for f, c in (g["evidence"].get("controls") or {}).items()}
                         for g in picked if g["evidence"].get("controls")}}


def _node_prefix(node_id: str) -> str:
    rest = node_id.split("/")[1:]
    return ".".join(rest) + "." if rest else ""


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--controls-out", type=Path, help="also write the runs and the measured answers here")
    parser.add_argument("--stages", type=lambda text: set(text.split(",")), default={"units", "bringup", "performance"})
    args = parser.parse_args()
    if "robot_acceptance_twin" not in os.environ.get("ROBOT_ACCEPTANCE", ""):
        sys.exit("set ROBOT_ACCEPTANCE=~/.local/share/robot_acceptance_twin: a twin run never goes in the real root")
    from robot_skills.tasks.acceptance.models import ordered, plan, walk
    from robot_skills.tasks.acceptance.run import resolve, run_acceptance_test

    top = resolve((DEPLOYMENT, "transfer_station"))
    runs, measured = [], {}
    wanted = (*PERFORMANCE, *ISOLATED)
    if "units" in args.stages:
        servo = f"{DEPLOYMENT}/" + f"{ARM}.servo".replace(".", "/")
        chain = [n for n in walk(top) if n is not top and (servo + "/").startswith(n.id + "/")]
        for node in chain[::-1]:  # bottom-up: servo, arm, station, sorting_row, sorting_line
            prefix = _node_prefix(node.id)
            tails = [g[len(prefix):] for g in wanted if g.startswith(prefix) and g not in EXPENSIVE]
            tree = {p.id for p in ordered(plan(node)) if p.run == "tree"}
            only = tuple(t for t in tails if t in tree)
            if not only:
                print(json.dumps({"node": node.id, "skipped": "no cheap M2 gate in its tree"}), flush=True)
                continue
            bridge = Bridge(prefix)
            data = run_acceptance_test(node, robot=bridge, only=only).to_json()
            runs.append(data)
            measured.update(bridge.answers)
            print(json.dumps(_summary(data, only)), flush=True)
            if node.id == servo:  # the arm's servo: its S4 on the twin's cold homes (tools/pilot_m2_s4.py's receipt)
                s4 = S4Bridge(prefix)
                data = run_acceptance_test(node, robot=s4, only=("S4",)).to_json()
                runs.append(data)
                measured.update(s4.answers)
                print(json.dumps(_summary(data, ("S4",))), flush=True)
    if "bringup" in args.stages:
        # One run per gate, each with its own reason. The arm's gates stay behind the arm's PreflightCheck (refused);
        # the arm-less cells' C2 run behind their own CellPreflightCheck and L2 behind none (robot_skills PEP 0001),
        # staircase and baler first so L2 composes their freshly stored C2.
        for gate in BRINGUP:
            arm = gate.startswith(ARM) or gate in ("sorting_line.sorting_row.station.ST2", "sorting_line.sorting_row.C2")
            bridge = Bridge(motion_refused=_refusal(gate, _call(gate)) if arm else "")
            data = run_acceptance_test(top, robot=bridge, only=(gate,)).to_json()
            runs.append(data)
            measured.update(bridge.answers)
            measured.update({f"preflight {c}": a for c, a in bridge.preflights.items()})
            print(json.dumps(_summary(data, (gate,))), flush=True)
        # the cell preflight's must-fail controls, never saved: each must refuse its cell's C2
        for gate, fault in (("sorting_line.baler.C2", "baler.controller_absent"),
                            ("sorting_line.baler.C2", "baler.wrong_model"),
                            ("sorting_line.staircase_up.C2", "lift.controller_absent"),
                            ("sorting_line.staircase_up.C2", "lift.estop_pressed")):
            bridge = Bridge(motion_refused="", preflight_faults=(fault,))
            control = run_acceptance_test(top, robot=bridge, only=(gate,), save=False).to_json()
            row = next(g for g in control["gates"] if g["id"] == gate)
            measured[f"control {gate} {fault}"] = {"got": row["status"], "caught": row["status"] == "fail",
                                                   "reason": row["evidence"].get("reason"),
                                                   "last_error": row["evidence"].get("last_error"),
                                                   "asked_run_gate": gate in bridge.answers}
            print(json.dumps({"control": fault, "gate": gate, "got": row["status"],
                              "caught": row["status"] == "fail" and gate not in bridge.answers}), flush=True)
    if "performance" in args.stages:
        bridge = Bridge()
        data = run_acceptance_test(top, robot=bridge, only=PERFORMANCE).to_json()
        runs.append(data)
        measured.update(bridge.answers)
        print(json.dumps(_summary(data, PERFORMANCE)), flush=True)
    if args.controls_out:
        args.controls_out.mkdir(parents=True, exist_ok=True)
        (args.controls_out / "north-shore-m2-runs.json").write_text(json.dumps(runs, indent=1, default=str) + "\n")
        (args.controls_out / "north-shore-m2-measured.json").write_text(json.dumps(measured, indent=1, default=str) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
