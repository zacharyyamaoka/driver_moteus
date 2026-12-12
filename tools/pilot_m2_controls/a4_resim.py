"""A4's must-fail control on ONE named drive as a REAL re-simulation: the stock articulated pilot twin with that drive's
encoder zero one degree off, re-flown over the full thirty-cycle ISO route, then scored by the recipe's own judge.

    python a4_resim.py <recipe_dir> <dataset> <flight> <workspace> --joint w2
    python a4_resim.py <recipe_dir> <dataset> <flight> <workspace> --joint none   # reproduce the nominal tape

It is the recipe's own ``simulate.simulate`` (bam_pilot_cell_acceptance/fivebar_pose_accuracy, driver_moteus df6189a),
which makes its J2 control by ``pilot.offset[j2] += 1 deg`` on ``sim.PilotSim``; this applies the same offset to the
named drive instead (a PilotSim subclass, nothing in the recipe edited). The tape is scored by ``measure.verify_cube`` +
``measure.score_trace`` unchanged (scene contact check, stock ISO 9283 judge, AP and RP <= 5 mm). ``--joint none``
re-flies the nominal tape and reports whether it is byte-identical to the recipe's recorded one (the check that this is
the same simulation). WHY (the roadmap coordinator, 2026-12-11): the first W2 control shifted the recorded nominal
trace; a control must be the twin re-flown with the fault, as the recipe's J2 control is.

Tapes are cached under ``$PILOT_M2_RESIM`` (default ~/.cache/driver_moteus/pilot_m2/resim/<joint>-<deg>) with their
sha256: a 30-cycle flight takes many minutes.
"""
import argparse
import hashlib
import json
import os
import shutil
import sys
from pathlib import Path

import numpy as np

DRIVES = ("j1", "j2", "c1", "w1", "w2", "w3")


def _sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def fly(recipe: Path, dataset: Path, joint: str, degrees: float, out: Path) -> Path:
    """Re-fly the route with the drive's zero offset (none: nominal); returns the folder holding <label>-continuous.*"""
    label = f"{joint}-zero" if joint != "none" else "nominal"
    done = out / f"{label}.done.json"
    if done.is_file():
        return out
    import sim  # noqa: PLC0415 - the pilot deployment's twin, on the recipe environment's path
    import simulate  # noqa: PLC0415 - the pinned recipe, by path

    base = sim.PilotSim

    class OffsetPilot(base):  # WHY a subclass: the recipe's own J2 fault is exactly this line on another drive
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            if joint != "none":
                self.offset[self.joint_names.index(joint)] += np.deg2rad(degrees)

    sim.PilotSim = OffsetPilot
    try:
        flight = out / "flight"
        shutil.rmtree(flight, ignore_errors=True)
        simulate.simulate(json.loads((dataset / "candidate.json").read_bytes()), flight, wrong_j2=False)
    finally:
        sim.PilotSim = base
    out.mkdir(parents=True, exist_ok=True)
    for suffix in ("json", "npz"):
        (flight / f"nominal-continuous.{suffix}").replace(out / f"{label}-continuous.{suffix}")
    shutil.rmtree(flight, ignore_errors=True)
    done.write_text(json.dumps({"joint": joint, "degrees": degrees,
                                "sha256": {s: _sha(out / f"{label}-continuous.{s}") for s in ("json", "npz")}}))
    return out


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recipe", type=Path, help="the pinned bam_pilot_cell_acceptance/fivebar_pose_accuracy folder")
    parser.add_argument("dataset", type=Path)
    parser.add_argument("flight", type=Path)
    parser.add_argument("workspace", type=Path)
    parser.add_argument("--joint", required=True, type=str.lower, choices=(*DRIVES, "none"))
    parser.add_argument("--degrees", type=float, default=1.0)
    args = parser.parse_args()
    sys.path.insert(0, str(args.recipe))
    import measure  # noqa: PLC0415 - the pinned recipe, by path

    out = Path(os.environ.get("PILOT_M2_RESIM", Path.home() / ".cache/driver_moteus/pilot_m2/resim")) / \
        f"{args.joint}-{args.degrees:g}"
    label = f"{args.joint}-zero" if args.joint != "none" else "nominal"
    fly(args.recipe, args.dataset, args.joint, args.degrees, out)
    tape = json.loads((out / f"{label}.done.json").read_text())
    flight = json.loads(args.flight.read_bytes())
    workspace = json.loads((args.workspace / json.loads((args.workspace / "latest.json").read_bytes())["path"]).read_bytes())
    metrology = measure.Metrology(flight)
    route = json.loads((args.dataset / "candidate.json").read_bytes())
    witnesses = json.loads((args.dataset / "coverage-witness.json").read_bytes())
    targets, _ = measure.verify_cube(route, witnesses, workspace, metrology)
    try:
        scored = measure.score_trace(out, label, targets, metrology)
    except ValueError as refused:  # the judge refusing the tape (e.g. a scene contact) is also a red gate
        scored = {"verdict": "fail", "refused": str(refused)}
    result = {"status": "fail" if scored["verdict"] != "pass" else "pass", "joint": args.joint,
              "degrees": args.degrees, "method": "re-simulation: sim.PilotSim with the drive's encoder zero offset, "
              "the recipe's simulate.simulate over all thirty cycles", "tape": str(out), "tape_sha256": tape["sha256"],
              "trajectory": scored,
              "measurements": [{"name": f"{args.joint} +{args.degrees:g} deg (re-sim): {title}", "value": scored.get(key),
                                "unit": "mm", "high": 5.0,
                                "outcome": "fail" if scored.get(key) is None or scored[key] > 5 else "pass"}
                               for key, title in (("ap_mm", "worst accuracy AP"), ("rp_mm", "worst repeatability RP"))]}
    if args.joint == "none":
        recorded = {s: _sha(args.dataset / f"nominal-continuous.{s}") for s in ("json", "npz")}
        result["reproduces_recorded_nominal"] = tape["sha256"] == recorded
        result["recorded_sha256"] = recorded
    print(json.dumps(result, allow_nan=False, default=float))
    return 0


if __name__ == "__main__":
    sys.exit(main())
