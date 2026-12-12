"""A4's must-fail control on ONE named drive: the recorded nominal true-drive trace with that drive's true angle held one
degree off (a 1 degree encoder-zero error through all thirty cycles), scored by the pinned recipe's own judge.

    python a4_joint_zero.py <recipe_dir> <dataset> <flight> <workspace> --joint w2

The pinned A4 recipe (bam_pilot_cell_acceptance/fivebar_pose_accuracy, driver_moteus df6189a) offers only J2, as a
separately SIMULATED trace. This is quasi-static: it shifts the drive's column of the nominal trace instead of
re-simulating, so it ignores how the controller and gravity would react to the offset (stated in the result). It uses
the recipe's ``verify_cube`` and ``score_trace`` unchanged (same scene contact check, same stock ISO 9283 judge,
AP and RP <= 5 mm).
"""
import argparse
import json
import shutil
import sys
import tempfile
from pathlib import Path

import numpy as np

COLUMNS = ("j1", "j2", "c1", "w1", "w2", "w3", "claw")  # the seven-drive trace (score_trace: shape (n, 7))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recipe", type=Path, help="the pinned bam_pilot_cell_acceptance/fivebar_pose_accuracy folder")
    parser.add_argument("dataset", type=Path)
    parser.add_argument("flight", type=Path)
    parser.add_argument("workspace", type=Path)
    parser.add_argument("--joint", required=True, type=str.lower, choices=COLUMNS[:6])  # "W2" or "w2"
    parser.add_argument("--degrees", type=float, default=1.0)
    args = parser.parse_args()
    sys.path.insert(0, str(args.recipe))
    import measure  # noqa: PLC0415 - the pinned recipe, by path

    flight = json.loads(args.flight.read_bytes())
    workspace = json.loads((args.workspace / json.loads((args.workspace / "latest.json").read_bytes())["path"]).read_bytes())
    metrology = measure.Metrology(flight)
    route = json.loads((args.dataset / "candidate.json").read_bytes())
    witnesses = json.loads((args.dataset / "coverage-witness.json").read_bytes())
    targets, _ = measure.verify_cube(route, witnesses, workspace, metrology)
    label = f"{args.joint}-zero"
    with tempfile.TemporaryDirectory() as scratch:
        folder = Path(scratch)
        shutil.copy(args.dataset / "nominal-continuous.json", folder / f"{label}-continuous.json")
        with np.load(args.dataset / "nominal-continuous.npz") as trace:
            arrays = {key: trace[key].copy() for key in trace.files}
        arrays["q"][:, COLUMNS.index(args.joint)] += np.deg2rad(args.degrees)
        np.savez(folder / f"{label}-continuous.npz", **arrays)
        try:
            scored = measure.score_trace(folder, label, targets, metrology)
        except ValueError as refused:  # the judge refusing the trace (e.g. a scene contact) is also a red gate
            scored = {"verdict": "fail", "refused": str(refused)}
    failed = scored["verdict"] != "pass"
    print(json.dumps({"status": "fail" if failed else "pass", "joint": args.joint, "degrees": args.degrees,
                      "method": "quasi-static: nominal true-drive trace with the drive's column shifted; not re-simulated",
                      "trajectory": scored,
                      "measurements": [{"name": f"{args.joint} +{args.degrees:g} deg: {title}", "value": scored.get(key),
                                        "unit": "mm", "high": 5.0,
                                        "outcome": "fail" if scored.get(key) is None or scored[key] > 5 else "pass"}
                                       for key, title in (("ap_mm", "worst accuracy AP"), ("rp_mm", "worst repeatability RP"))]},
                     allow_nan=False, default=float))
    return 0


if __name__ == "__main__":
    sys.exit(main())
