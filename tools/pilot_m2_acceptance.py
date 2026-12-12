"""Pilot cell M2 "Calibrated" (bam_fb_pilot_nov_28_2026) in SIMULATION: the gates that have a twin recipe are measured by
the recipe that already exists, every other gate says why it is not_run.

    python tools/pilot_m2_acceptance.py gate arm.A4            # nominal + its must-fail control, one JSON line
    python tools/pilot_m2_acceptance.py unit-gate bam-fb-arm A3  # a slot unit's own (isolated) gate, same shape
    python tools/pilot_m2_acceptance.py unit-gate bam-fb-arm S6  # the unit's servo S6 (unit twin), from the newest receipt

``tools/record_pilot_m2_acceptance.py`` hands this to robot_skills' trees (driver_moteus measures, robot_skills records),
as tools/record_pilot_servo_acceptance.py does for M1.

Where each M2 gate comes from (nothing here forks a recipe; WHY: the lane brief, 2026-12-11 "reuse the existing pieces"):

- **A3 / A4** (kinematic residual, ISO 9283 AP/RP): ``fivebar_acceptance.FiveBarTwinAcceptance._gate_A3/_gate_A4`` at the
  committed driver_moteus snapshot ``A3A4_PIN`` (main, not yet on origin/main), run from a ``git archive`` of that commit
  so a peer's checkout never changes under a run. It measures the seven-drive pilot simulation, which spans BOTH slots
  (arm = w1-w3, fivebar = j1/j2/c1), so the result names the drives it measured and carries one control per slot:
  J2 (the recipe's own fault) for fivebar, W2 (``tools/pilot_m2_controls``) for arm. robot_skills credits it to a slot
  only with a caught control on that slot's own drives (``robot_skills.tasks.acceptance.slot_credit``).
- **A2** (cold bring-up, scene verified): owned and being rebuilt by the Milestone 2 owner; this reads that lane's newest
  A2 result and never runs or fixes homing. Red there -> fail here with the M2 owner's reason.
- **servo.S4** (5 homes within the stop allocation): ``tools/pilot_m2_s4.py`` runs the M2 owner's deck-safe cold home
  (bam_dev_pkgs 862bd4e32 ``deployment.home()`` on origin/main, unchanged) 5 times from the same start with a hidden draw per home, plus
  both must-fail controls, into a versioned receipt; each slot's S4 is read from the newest one over its own drives,
  against the five-bar's own allocation (sim2real ``FIVEBAR_STOP_ALLOCATION_MRAD``; never the rack's CAN-keyed table).
- **C2** (whole cell to READY from cold) and **C4** (belt plane by probing with the homed tool point,
  ``robot_skills.skills.calibrate.belt_plane``) still read not_run, "waits on A2 deck-safe cold home (M2 owner)".
- **servo.S6** (unit twin T1 T2 T5 T6) is read by robot_skills through each slot's servo results (``<unit>/servo``):
  ``sim2real.hardware.fivebar_unit_s6`` (the CAN 16 bench rotor's S6 recipe rebound to each board's own record: gains,
  current, ratio, Kv) measures every board over hidden draws into a versioned receipt; ``unit-gate <unit> S6`` answers
  from the newest one over that unit's own drives, each with a caught must-fail control (twin friction x4 -> T2 red).
"""

from __future__ import annotations

import argparse
import glob
import importlib.util
import json
import os
import subprocess
import sys
import tarfile
import io
import time
from pathlib import Path

DRIVER = Path(__file__).resolve().parents[1]
PILOT = "bam_fb_pilot_nov_28_2026"
RECEIPT_SCHEMA = "driver_moteus/pilot-m2-twin/1"
SLOTS = ("arm", "fivebar")
# WHY a pinned commit: the A3/A4 recipe lives on driver_moteus main (df6189a, Codex's five-bar A3/A4 lanes), 34 commits
# apart from origin/main; a git archive of that commit is what runs, never a moving checkout
A3A4_PIN = os.environ.get("PILOT_M2_A3A4_PIN", "df6189a8b3468178e0f721468e3169c3f61b7e59")
PINS = Path(os.environ.get("PILOT_M2_PINS", Path.home() / ".cache/driver_moteus/pins"))
PYTHON = os.environ.get("MEASURE_PYTHON") or next(
    (str(p) for p in (DRIVER / ".venv/bin/python", Path("/home/bam/driver_moteus/.venv/bin/python")) if p.exists()),
    sys.executable)
TWIN_ROOT = Path(os.environ.get("ROBOT_ACCEPTANCE_TWIN_READ", Path.home() / ".local/share/robot_acceptance_twin"))
# The M2 owner's A2 results: the twin root and the rerun lane's failed-acceptance folders (newest stamp wins)
A2_RESULTS = os.environ.get("PILOT_M2_A2_RESULTS", os.pathsep.join((
    str(TWIN_ROOT / "bam-fb-arm" / "20*.json"),
    "/archive/datasets/bam_rig/fivebar_m1_sim/*/failed-acceptance/bam-fb-arm/20*.json")))
WAITS_ON_A2 = "waits on A2 deck-safe cold home (M2 owner)"
# The seven drives of the pilot simulation the A3/A4 recipe measures (its encoders and true-drive traces)
SEVEN_DRIVES = ("j1", "j2", "c1", "w1", "w2", "w3", "claw")
# One must-fail control per slot, on that slot's own drives (WHY: the roadmap coordinator, 2026-12-11: "a slot's pass
# must carry a must-fail control on THAT slot's own drives"). fivebar: the recipe's own J2 fault; arm: one degree on
# W2's zero (tools/pilot_m2_controls), the same size as the recipe's J2 fault.
# Every control is a REAL re-simulation of the twin with the fault (WHY: the roadmap coordinator, 2026-12-11: no edits
# of recorded traces, no perturbations applied after the fit). "type" says which. A4 J2 is the recipe's own (its
# simulate.py flies the pilot with pilot.offset[j2] += 1 deg); the other three are tools/pilot_m2_controls.
CONTROLS = {"A3": {"J2": {"drives": ["j2"], "slot": "fivebar", "type": "re-simulation",
                          "injected": "true J2 one degree off its encoder, five-bar loop re-closed: captures and held-out "
                                      "tips re-rendered, re-fit from encoders + pixels (pilot_m2_controls/a3_resim.py)"},
                   "W2": {"drives": ["w2"], "slot": "arm", "type": "re-simulation",
                          "injected": "true W2 one degree off its encoder: captures and held-out tips re-rendered, "
                                      "re-fit from encoders + pixels (pilot_m2_controls/a3_resim.py)"}},
            "A4": {"J2": {"drives": ["j2"], "slot": "fivebar", "type": "re-simulation (the recipe's own fault)",
                          "injected": "the pilot twin re-flown over the thirty ISO cycles with the J2 encoder zero one "
                                      "degree off (recipe simulate.py --wrong-j2, its recorded tape)"},
                   # WHY 1.5 deg, not 1 (the roadmap coordinator, 2026-12-11): re-flown, W2 +1 deg reads AP 3.81 mm,
                   # under the unchanged 5 mm bar, so A4 cannot see it; 1.5 deg is the smallest offset of the committed
                   # sweep (pilot_m2_controls/a4_w2_sweep.json) that A4 catches. The receipt says so.
                   "W2": {"drives": ["w2"], "slot": "arm", "type": "re-simulation", "degrees": 1.5,
                          "control": "W2 +1.5 deg (smallest caught; +1 deg gives 3.81 mm, NOT caught)",
                          "injected": "the pilot twin re-flown over the thirty ISO cycles with the W2 encoder zero 1.5 "
                                      "degrees off (pilot_m2_controls/a4_resim.py: the recipe's simulate.simulate)"}}}
A4_W2_SWEEP = Path(__file__).resolve().parent / "pilot_m2_controls" / "a4_w2_sweep.json"
PROVISIONAL = ("provisional: measured by driver_moteus df6189a's A3/A4 recipe, not yet on origin/main; re-record "
               "from origin once it is published")
CONTROL_SCRIPTS = Path(__file__).resolve().parent / "pilot_m2_controls"
# WHY a cache: arm.A4 and fivebar.A4 (and the two slot units' A3) are ONE seven-drive measurement; the recorder sets
# PILOT_M2_RUN so each is measured once per recording, never mixed across recordings
CACHE = Path(os.environ.get("PILOT_M2_CACHE", Path.home() / ".cache/driver_moteus/pilot_m2"))

_RUNNER = r"""
import json, os, subprocess, sys
from pathlib import Path
deployment, gate, joint, controls, *faults = sys.argv[1:]
import driver_moteus.fivebar_acceptance as fivebar_acceptance
run = fivebar_acceptance.subprocess.run
controls = Path(controls)


def scene_env():
    # the A4 recipe's python + path (the pilot scene, MuJoCo): what the A3 re-render needs
    seen = {}

    class Done:
        returncode, stdout, stderr = 0, '{"status": "pass", "evidence": {}}', ""

    def capture(args, **kw):
        if len(args) > 1 and Path(args[1]).name == "measure.py":
            seen.update(python=args[0], env=kw["env"])
            return Done()
        return run(args, **kw)
    fivebar_acceptance.subprocess.run = capture
    fivebar_acceptance.FiveBarTwinAcceptance("bam-fb-arm").run_gate("A4")
    fivebar_acceptance.subprocess.run = run
    return seen


if joint:
    cache = Path(os.environ.get("PILOT_M2_A3RESIM", Path.home() / ".cache/driver_moteus/pilot_m2/a3resim")) / f"{joint}-1"

    def swapped(args, **kw):
        script = Path(args[1]) if len(args) > 1 else Path()
        if script.name == "evaluate.py":  # A3: re-render in the scene's python, then grade in the recipe's
            dataset, flight = args[2], args[3]
            if not (cache / "wristrender-8.json").is_file():
                scene = scene_env()
                rendered = run([scene["python"], str(controls / "a3_resim.py"), "render", dataset, str(cache), "--joint",
                                joint], env={**scene["env"], "MUJOCO_GL": "egl"}, capture_output=True, text=True)
                if rendered.returncode:
                    return rendered
            return run([args[0], str(controls / "a3_resim.py"), "grade", str(script.parent), dataset, str(cache), flight,
                        "--joint", joint], **kw)
        if script.name == "measure.py":  # A4: re-fly the route; a 30-cycle flight outlasts the 30 min scoring timeout
            kw.pop("timeout", None)
            return run([args[0], str(controls / "a4_resim.py"), str(script.parent), *args[2:], "--joint", joint,
                        f"--degrees={os.environ.get('PILOT_M2_DEGREES', '1')}"], **kw)
        return run(args, **kw)
    fivebar_acceptance.subprocess.run = swapped
try:
    driver = fivebar_acceptance.FiveBarTwinAcceptance(deployment, faults=faults)
except fivebar_acceptance.RecordMissing as missing:
    print(json.dumps({"status": "not_run", "evidence": {"reason": str(missing)}})); sys.exit(0)
print(json.dumps(driver.run_gate(gate), default=str))
"""


def _servo_tool():
    spec = importlib.util.spec_from_file_location("pilot_servo_acceptance", DRIVER / "tools" / "pilot_servo_acceptance.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def pinned_source(sha: str = A3A4_PIN) -> Path:
    """The pinned commit's tree (src/), extracted once from driver_moteus's object store."""
    home = PINS / sha
    if not (home / "src/driver_moteus/fivebar_acceptance.py").is_file():
        blob = subprocess.run(["git", "-C", str(DRIVER), "archive", sha, "src"], check=True, capture_output=True).stdout
        home.mkdir(parents=True, exist_ok=True)
        with tarfile.open(fileobj=io.BytesIO(blob)) as tar:
            tar.extractall(home)
    return home


def pinned_gate(deployment: str, gate: str, faults: tuple[str, ...] = (), joint: str = "", degrees: float = 1.0) -> dict:
    """The pinned FiveBarTwinAcceptance(deployment, faults).run_gate(gate) in driver_moteus's python; ``joint``: the
    same run with the recipe's measuring script swapped for that joint's zero-offset control."""
    try:
        home = pinned_source()
    except (subprocess.CalledProcessError, OSError) as error:
        return {"status": "not_run", "evidence": {"reason": f"driver_moteus {A3A4_PIN[:9]} (the A3/A4 recipe) cannot be "
                                                            f"read: {error}"}}
    env = {k: v for k, v in os.environ.items() if k not in ("VIRTUAL_ENV", "PYTHONPATH")}
    env.update(PYTHONPATH=str(home / "src"), BAM_LANE_NO_DEVICES="1", PILOT_M2_DEGREES=f"{degrees:g}")
    out = subprocess.run([PYTHON, "-c", _RUNNER, deployment, gate, joint, str(CONTROL_SCRIPTS), *faults], cwd=home,
                         env=env, capture_output=True, text=True, timeout=3600)
    if out.returncode:
        return {"status": "fail", "evidence": {"error": out.stderr.strip()[-1800:]}}
    return json.loads(out.stdout.strip().splitlines()[-1])


def _control(gate: str, name: str) -> dict:
    """One slot's control: the gate re-measured with that slot's fault; caught only on a measured red (a crash is not)."""
    spec = CONTROLS[gate][name]
    # A4 J2 is the recipe's own re-simulated fault; every other control re-simulates through pilot_m2_controls
    faulted = (pinned_gate("bam-fb-arm", gate, (gate,)) if (gate, name) == ("A4", "J2") else
               pinned_gate("bam-fb-arm", gate, joint=name, degrees=spec.get("degrees", 1.0)))
    error = (faulted.get("evidence") or {}).get("error")
    return {**spec, "fault_id": name, "expected": "fail", "got": faulted["status"], "error": error,
            "caught": faulted["status"] == "fail" and not error,
            "measurements": [m for m in faulted.get("measurements") or () if m.get("outcome") == "fail"]
            or faulted.get("measurements") or []}


def seven_drive_gate(gate: str) -> dict:
    """A3 or A4 measured ONCE on the seven-drive pilot simulation, with one control per slot. The result names every
    drive it measured and the drives each control moved, so robot_skills credits it to a slot only on that slot's own
    drives (``robot_skills.tasks.acceptance.slot_credit``). The recipe itself names its deployment ``bam-fb-arm``."""
    run_id = os.environ.get("PILOT_M2_RUN")
    cached = CACHE / A3A4_PIN / f"{run_id}-{gate}.json" if run_id else None
    if cached and cached.is_file():
        return json.loads(cached.read_text())
    began = time.perf_counter()
    nominal = pinned_gate("bam-fb-arm", gate)
    controls = {} if nominal["status"] == "not_run" else {name: _control(gate, name) for name in CONTROLS[gate]}
    status = nominal["status"]
    evidence = {**(nominal.get("evidence") or {}), "receipt_schema": RECEIPT_SCHEMA,
                "recipe": f"driver_moteus {A3A4_PIN} fivebar_acceptance.FiveBarTwinAcceptance('bam-fb-arm')._gate_{gate}",
                "measured_as": "the seven-drive pilot simulation (j1 j2 c1 w1 w2 w3 claw), once for both slots",
                "measured_drives": list(SEVEN_DRIVES), "controls": controls, "provisional": PROVISIONAL}
    if gate == "A4":  # the gate's measured blindness to wrist zero errors travels with every A4 result
        sweep = json.loads(A4_W2_SWEEP.read_text())
        evidence["a4_wrist_blindness"] = {k: sweep[k] for k in ("finding", "smallest_caught_deg", "sweep",
                                                                 "claw_error_for_1deg_w2_zero")}
    if controls and not any(c["caught"] for c in controls.values()) and status != "not_run":
        status, evidence["error"] = "fail", "no control turned the gate red"  # a check nothing can turn red proves nothing
    answer = {"status": status, "evidence": evidence, "duration_s": round(time.perf_counter() - began, 4)}
    if nominal.get("measurements"):
        answer["measurements"] = nominal["measurements"]
    if cached:
        cached.parent.mkdir(parents=True, exist_ok=True)
        cached.write_text(json.dumps(answer, default=str))
    return answer


def m2_owner_a2() -> dict | None:
    """The M2 owner's newest recorded A2 (any of A2_RESULTS), or None."""
    newest = None
    for pattern in A2_RESULTS.split(os.pathsep):
        for path in glob.glob(pattern):
            try:
                data = json.loads(Path(path).read_text())
            except (OSError, ValueError):
                continue
            gate = next((g for g in data.get("gates", []) if g.get("id") == "A2" and g.get("status") != "not_run"), None)
            if gate and (newest is None or data.get("stamp", "") > newest["stamp"]):
                newest = {"path": path, "stamp": data.get("stamp", ""), "mode": data.get("mode"),
                          "status": gate["status"], "evidence": gate.get("evidence") or {}}
    return newest


def a2_gate(slot: str) -> dict:
    owner = m2_owner_a2()
    if owner is None:
        return {"status": "not_run", "evidence": {"reason": f"{WAITS_ON_A2}: no A2 result of the M2 owner found",
                                                  "looked_in": A2_RESULTS.split(os.pathsep)}}
    seen = {"m2_owner_result": owner["path"], "m2_owner_stamp": owner["stamp"], "m2_owner_mode": owner["mode"],
            "m2_owner_status": owner["status"], "m2_owner_reason": owner["evidence"].get("reason"),
            "scope": f"the seven-drive pilot cold home (both slots, {slot} among them); this lane never runs homing"}
    if owner["status"] == "pass":
        # WHY not adopted as a pass: its controls ran under bam-fb-arm; re-record through this tree once it lands
        return {"status": "not_run", "evidence": {**seen, "reason": "the M2 owner's A2 is green: adopt it by re-running "
                                                                    "this recorder after it lands on main"}}
    return {"status": "fail", "evidence": {**seen, "reason": f"{WAITS_ON_A2}: its newest A2 is {owner['status']} "
                                                             f"({owner['evidence'].get('reason')})"}}


def _waits(why: str) -> dict:
    owner = m2_owner_a2()
    return {"status": "not_run", "evidence": {"reason": f"{WAITS_ON_A2}: {why}",
                                              "m2_owner_result": owner and owner["path"],
                                              "m2_owner_status": owner and owner["status"]}}


def run_gate(gate_id: str) -> dict:
    """One pilot M2 gate (the ids in the pilot's pick_cell tree)."""
    slot, _, inner = gate_id.partition(".")
    if gate_id == "C2":
        return _waits("READY from cold needs every station's cold home first")
    if gate_id == "C4":
        return _waits("identify_belt_plane probes the stationary belt with the homed, calibrated tool point; no pilot "
                      "belt-speed twin either")
    if slot not in SLOTS:
        return {"status": "not_run", "evidence": {"reason": f"{gate_id} is not a pilot M2 gate"}}
    deployment = _servo_tool().slot_of_record(slot)["deployment"]
    if inner == "servo.S4":
        answer = s4(UNIT_DRIVES[deployment])
        answer["evidence"]["pilot_slot"] = {"slot": slot, "deployment": deployment}
        return answer
    if inner == "A2":
        return a2_gate(slot)
    if inner in ("A3", "A4"):
        answer = seven_drive_gate(inner)
        answer["evidence"]["pilot_slot"] = {"slot": slot, "deployment": deployment}
        return answer
    return {"status": "not_run", "evidence": {"reason": f"{gate_id} is not a pilot M2 gate"}}


# The five-bar boards' unit-twin S6 (sim2real.hardware.fivebar_unit_s6 run): one versioned receipt measures every board;
# the gate answer is read from the newest (its ``answer`` verb, in an environment that has sim2real + numpy)
UNIT_S6_RECEIPTS = os.environ.get("PILOT_M2_S6_RECEIPTS", os.pathsep.join((
    str(Path.home() / ".local/share/sim2real/fivebar-unit-s6"), "/archive/datasets/bam_rig/servo_m2_sim/fivebar-unit-s6")))
UNIT_S6_PYTHON = os.environ.get("PILOT_M2_S6_PYTHON", "/home/bam/bam_ws/src/dev/bam_rack_twin/.venv/bin/python")
# Deployment DB Slot.drives of the pilot's two slots (checked by robot_skills' slot_credit on read)
UNIT_DRIVES = {"bam-fb-arm": ("w1", "w2", "w3"), "fivebar-bench": ("j1", "j2", "c1")}


def newest_s6_receipt() -> Path | None:
    found = [Path(p) for folder in UNIT_S6_RECEIPTS.split(os.pathsep) if folder for p in glob.glob(str(Path(folder) / "20*.json"))]
    return max(found, key=lambda p: p.name) if found else None


def _s6_answer(receipt: Path, drives) -> dict:
    env = {k: v for k, v in os.environ.items() if k not in ("VIRTUAL_ENV", "PYTHONPATH")}
    if os.environ.get("PILOT_M2_S6_PYTHONPATH"):
        env["PYTHONPATH"] = os.environ["PILOT_M2_S6_PYTHONPATH"]
    out = subprocess.run([UNIT_S6_PYTHON, "-m", "sim2real.hardware.fivebar_unit_s6", "answer", str(receipt), *drives],
                         env=env, check=True, capture_output=True, text=True, timeout=600)
    return json.loads(out.stdout.strip().splitlines()[-1])


def unit_s6(drives) -> dict:
    """S6 over ``drives`` from the newest unit-twin receipt; not_run when there is none (never a pass without one)."""
    receipt = newest_s6_receipt()
    if receipt is None:
        return {"status": "not_run", "evidence": {"reason": "no unit-twin S6 receipt (sim2real.hardware.fivebar_unit_s6 run) in "
                                                            + ", ".join(UNIT_S6_RECEIPTS.split(os.pathsep))}}
    return _s6_answer(receipt, tuple(drives))


def s4(drives) -> dict:
    """servo.S4 over ``drives`` from the newest five-bar S4 receipt (tools/pilot_m2_s4.py); not_run without one."""
    spec = importlib.util.spec_from_file_location("pilot_m2_s4", Path(__file__).resolve().parent / "pilot_m2_s4.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.answer(tuple(drives))


def unit_gate(deployment: str, gate: str) -> dict:
    """A slot unit's own A3: the pilot reads arm.A3 / fivebar.A3 through its slots (robot_skills' stored path), from the
    newest twin result of the unit installed there. S6: the unit's servo child's unit twin over the unit's own drives."""
    if gate == "S4" and deployment in UNIT_DRIVES:
        answer = s4(UNIT_DRIVES[deployment])
        answer["evidence"]["unit_deployment"] = deployment
        return answer
    if gate == "S6" and deployment in UNIT_DRIVES:
        answer = unit_s6(UNIT_DRIVES[deployment])
        answer.setdefault("evidence", {})["unit_deployment"] = deployment
        return answer
    if gate == "A3":
        answer = seven_drive_gate("A3")
        answer["evidence"]["unit_deployment"] = deployment
        return answer
    return {"status": "not_run", "evidence": {"reason": f"{gate} is not a pilot M2 unit gate"}}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="tools/pilot_m2_acceptance.py", description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="verb", required=True)
    sub.add_parser("gate").add_argument("gate")
    unit = sub.add_parser("unit-gate")
    unit.add_argument("deployment")
    unit.add_argument("gate")
    args = parser.parse_args(argv)
    answer = run_gate(args.gate) if args.verb == "gate" else unit_gate(args.deployment, args.gate)
    print(json.dumps(answer, default=str))
    return 0


if __name__ == "__main__":
    sys.exit(main())
