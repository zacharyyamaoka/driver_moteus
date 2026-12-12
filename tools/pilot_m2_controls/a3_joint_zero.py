"""A3's must-fail control on ONE named joint: add one degree to that joint's fitted zero at the held-out targets.

    python a3_joint_zero.py <recipe_dir> <dataset> <flight> [<box>] --joint W2

The pinned A3 recipe (bam_pilot_cell_acceptance/fivebar_calibration, driver_moteus df6189a) offers only J2; this runs
the same rendered fit (``rendered_fit.fit_corners`` with the stock identifier, the same 9 copies, the same 46 held-out
TCPs and the same 2 mm grade as ``evaluate.measure``) and moves the named joint's zero instead. WHY here and not in the
recipe: the recipe is Codex's unpublished code; the pilot's slot attribution needs a control on each slot's own drives.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

# The fit's zero parameter per pilot drive (kinematic_calibration_agent flight_fit.model: DRIVES + WRIST)
ZERO_PARAMETER = {"J2": "zero.J2", "C1": "zero.C1", "W1": "zero.revolute_11", "W2": "zero.revolute_14",
                  "W3": "zero.revolute_17"}
HIGH_MM = 2.0  # evaluate.measure's grade: the largest held-out TCP error <= 2 mm (A3 'residual <= 2 mm')


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recipe", type=Path, help="the pinned bam_pilot_cell_acceptance/fivebar_calibration folder")
    parser.add_argument("dataset", type=Path)
    parser.add_argument("flight", type=Path)
    parser.add_argument("box", type=Path, nargs="?", help="the recipe's kinematic_calibration_agent box (unused here)")
    parser.add_argument("--joint", required=True, choices=sorted(ZERO_PARAMETER))
    parser.add_argument("--degrees", type=float, default=1.0)
    args = parser.parse_args()
    sys.path.insert(0, str(args.recipe))
    import rendered_fit  # noqa: PLC0415 - the pinned recipe, by path
    from flight_fit.model import Flight  # noqa: PLC0415

    manifest = json.loads((args.recipe / "rendered_inputs.json").read_bytes())
    inputs = {name: json.loads((args.flight if name == "flight_dec01.json" else args.dataset / name).read_bytes())
              for name in manifest}
    arm = rendered_fit.SurveyedArm(Flight.load(args.flight), inputs["camera-record-1208.json"]["T_base_camera"])
    poses = inputs["recent_poses.json"]["poses"]
    encoders = {row["name"]: row["q"] for row in inputs["lowered-camera.json"]}
    parameter = ZERO_PARAMETER[args.joint]
    rows = []
    for copy in range(9):
        survey = inputs[f"wristrender-{copy}.json"]
        fit = rendered_fit.fit_corners(arm, survey["observations"], encoders)
        if not fit.ok:
            raise ValueError(f"copy {copy} could not fit the tool marker: {fit.detail}")
        offsets = arm.overlay(fit.parameters)
        offsets[arm.model.L.index[parameter]] += np.deg2rad(args.degrees)
        rows.append({"copy": copy, **rendered_fit.target_errors(arm, offsets, poses, np.asarray(survey["tips"]))})
    peak = max(row["peak_mm"] for row in rows)
    print(json.dumps({"status": "fail" if peak > HIGH_MM else "pass", "joint": args.joint, "parameter": parameter,
                      "degrees": args.degrees, "copies": rows,
                      "measurements": [{"name": f"{args.joint} +{args.degrees:g} deg: largest held-out TCP error",
                                        "value": peak, "unit": "mm", "low": 0, "high": HIGH_MM,
                                        "outcome": "fail" if peak > HIGH_MM else "pass"}]}, allow_nan=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
