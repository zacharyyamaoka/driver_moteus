"""A3's must-fail control on ONE drive (W1-W3, or the five-bar's J2 with its loop re-closed) as a REAL re-simulation:
re-render the calibration captures and the held-out tool points with that drive's TRUE angle one degree off its encoder
reading, re-fit with the stock identifier (which
sees only the encoder readings and the pixels), and grade with the recipe's 2 mm rule.

    render (the pilot scene's python):  python a3_resim.py render <dataset> <out> --joint W2
    grade  (the A3 recipe's python):    python a3_resim.py grade <recipe_dir> <dataset> <out> <flight> --joint W2

``render`` is the dataset's own ``wrist_render.py`` (stock-a3-pIoVwF: the same scene XML, tags, camera record, detector,
the same nine seeded wrist-link copies) with ``q_true = q_encoder + offset`` on the named wrist joint for every render
and every held-out tip; ``--joint none`` re-renders the recorded copies (the check that this is the same simulation).
``grade`` is ``rendered_fit.fit_corners`` + ``target_errors`` from the pinned recipe (driver_moteus df6189a): the 2 mm
held-out grade of ``evaluate.measure``. WHY (the roadmap coordinator, 2026-12-11): a control must be the twin with the
fault, not a perturbation applied after the fit.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

WRIST_JOINT = {"W1": "revolute_11", "W2": "revolute_14", "W3": "revolute_17"}
# J2 is a five-bar drive: its true angle moves the two passive hinges through the loop (the scene's `connect`
# equality); the loop is re-closed for every pose (Gauss-Newton on the constraint residual)
DRIVE_JOINT = {"J2": "revolute_6"}
PASSIVE = ("revolute_8", "revolute_34")
FLIGHT = Path("/archive/datasets/three_gates/kinematic_calibration_1202/cache/flight_dec01.json")
HIGH_MM = 2.0


def render(dataset: Path, out: Path, joint: str, degrees: float) -> None:
    sys.path.append("/home/bam/.local/lib/python3.12/site-packages")  # cv2, as wrist_render.py
    sys.path.insert(0, "/home/bam/bam_ws/src/dev/bam_rack_twin")
    from xml.etree import ElementTree as ET  # noqa: PLC0415

    import cv2  # noqa: PLC0415
    from bam_rack_twin.fiducials import Fiducial  # noqa: PLC0415
    from bam_rack_twin.render import CameraModel, SceneRenderer  # noqa: PLC0415

    flight = json.loads(FLIGHT.read_bytes())
    tags = []
    for key, marker in flight["markers"].items():
        transform = np.array(marker["T_link_marker"])
        corners = np.array(marker["corners_marker"]) @ transform[:3, :3].T + transform[:3, 3]
        tags.append(Fiducial("DICT_4X4_250", int(key), marker["size_m"], marker["link"], None, corners))
    cam = json.loads((dataset / "camera-record-1208.json").read_bytes())
    intr = cam["intrinsics"]
    camera = CameraModel(intr["width"], intr["height"],
                         np.array([[intr["fx"], 0, intr["ppx"]], [0, intr["fy"], intr["ppy"]], [0, 0, 1]]),
                         np.array(intr["coeffs"]), np.array(cam["T_base_camera"]), name="overhead")
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), params)
    joints = ("revolute_11", "revolute_14", "revolute_17")
    observations = json.loads((dataset / "lowered-camera.json").read_bytes())
    grades = json.loads((dataset / "recent_poses.json").read_bytes())["poses"]
    tcp = np.array(flight["chain"]["tcp_hs3_m"])
    rng = np.random.default_rng(20261211)
    shifted = WRIST_JOINT.get(joint) or DRIVE_JOINT.get(joint)
    import mujoco  # noqa: PLC0415
    closure_residuals = []

    def close_loop(renderer, q):
        """The passive hinges that close the loop for q's drives (the scene's connect constraint)."""
        model, data = renderer.model, renderer.data

        def residual(x):
            renderer.set_q({**q, **dict(zip(PASSIVE, x, strict=True))})
            mujoco.mj_forward(model, data)
            rows = data.efc_type == mujoco.mjtConstraint.mjCNSTR_EQUALITY
            return data.efc_pos[rows].copy()

        x = np.array([q[name] for name in PASSIVE], float)
        for _ in range(30):
            r = residual(x)
            if np.linalg.norm(r) < 1e-12:
                break
            jac = np.column_stack([(residual(x + step) - r) / 1e-7 for step in np.eye(2) * 1e-7])
            x = x - np.linalg.lstsq(jac, r, rcond=None)[0]
        closure_residuals.append(float(np.linalg.norm(residual(x))))
        return {**q, **dict(zip(PASSIVE, x, strict=True))}

    def true_q(q, renderer=None):
        q = dict(q)
        if shifted:
            q[shifted] = q[shifted] + np.deg2rad(degrees)
            if shifted in DRIVE_JOINT.values():
                q = close_loop(renderer, q)
        return q

    out.mkdir(parents=True, exist_ok=True)
    for copy in range(9):
        offsets = dict(zip(joints, np.zeros(3) if copy == 0 else rng.uniform(-.002, .002, size=3), strict=True))
        tree = ET.parse(dataset / "optics-deployment-floor.xml")
        for name, offset in offsets.items():
            body = tree.find(".//joint[@name='" + name + "']/..")
            pos = np.fromstring(body.get("pos"), sep=" ")
            body.set("pos", " ".join(map(str, pos * (1 + offset / np.linalg.norm(pos)))))
        xml = out / f"wrist-optic-{copy}.xml"
        tree.write(xml)
        rows, tips = [], []
        with SceneRenderer(xml, tags) as renderer:
            for obs in observations:
                rgb = renderer.render(true_q(obs["q"], renderer), camera)
                corners, ids, _ = detector.detectMarkers(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY))
                found = {} if ids is None else {str(k): c.reshape(4, 2).tolist()
                                                for k, c in zip(ids.flatten(), corners, strict=True)}
                rows.append({"name": obs["name"], "observed": found})
            for stop in grades:
                renderer.set_q(true_q(stop["q"], renderer))
                body = renderer.data.body("hard_stop_3")
                tips.append((body.xpos + body.xmat.reshape(3, 3) @ tcp).tolist())
        (out / f"wristrender-{copy}.json").write_text(json.dumps(
            {"copy": copy, "observations": rows, "truth": {k: float(v) for k, v in offsets.items()}, "tips": tips,
             "true_joint_offset": {"joint": joint, "degrees": degrees if shifted else 0.0},
             "worst_loop_closure_residual_m": max(closure_residuals, default=0.0)}))
    if joint == "none":  # the same simulation: re-rendered copies equal the recorded ones
        same = []
        for copy in range(9):
            mine = json.loads((out / f"wristrender-{copy}.json").read_bytes())
            theirs = json.loads((dataset / f"wristrender-{copy}.json").read_bytes())
            same.append(bool(np.allclose(mine["tips"], theirs["tips"], atol=1e-9)
                             and all(np.allclose(a["observed"].get("20", []), b["observed"].get("20", []), atol=1e-6)
                                     for a, b in zip(mine["observations"], theirs["observations"], strict=True))))
        (out / "reproduces.json").write_text(json.dumps({"copies_identical": same}))


def grade(recipe: Path, dataset: Path, out: Path, flight: Path, joint: str, degrees: float) -> dict:
    sys.path.insert(0, str(recipe))
    import rendered_fit  # noqa: PLC0415 - the pinned recipe, by path
    from flight_fit.model import Flight  # noqa: PLC0415

    camera = json.loads((dataset / "camera-record-1208.json").read_bytes())["T_base_camera"]
    arm = rendered_fit.SurveyedArm(Flight.load(flight), camera)
    poses = json.loads((dataset / "recent_poses.json").read_bytes())["poses"]
    encoders = {row["name"]: row["q"] for row in json.loads((dataset / "lowered-camera.json").read_bytes())}
    rows = []
    for copy in range(9):
        survey = json.loads((out / f"wristrender-{copy}.json").read_bytes())
        fit = rendered_fit.fit_corners(arm, survey["observations"], encoders)  # encoder readings, as on the robot
        if not fit.ok:
            rows.append({"copy": copy, "fit": f"refused: {fit.detail}"})
            continue
        rows.append({"copy": copy, **rendered_fit.target_errors(arm, arm.overlay(fit.parameters), poses,
                                                                np.asarray(survey["tips"]))})
    errors = [row["peak_mm"] for row in rows if "peak_mm" in row]
    peak = max(errors) if len(errors) == 9 else None
    failed = peak is None or peak > HIGH_MM  # a copy the identifier cannot fit is a red gate too
    result = {"status": "fail" if failed else "pass", "joint": joint, "degrees": degrees,
              "method": "re-simulation: re-rendered captures and held-out tips at the true (offset) wrist angle, "
                        "re-fit from encoder readings + pixels", "copies": rows,
              "measurements": [{"name": f"{joint} +{degrees:g} deg (re-sim): largest held-out TCP error", "value": peak,
                                "unit": "mm", "low": 0, "high": HIGH_MM, "outcome": "fail" if failed else "pass"}]}
    reproduces = out / "reproduces.json"
    if reproduces.is_file():
        result["reproduces_recorded"] = json.loads(reproduces.read_text())
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="verb", required=True)
    one = sub.add_parser("render")
    one.add_argument("dataset", type=Path)
    one.add_argument("out", type=Path)
    two = sub.add_parser("grade")
    two.add_argument("recipe", type=Path)
    two.add_argument("dataset", type=Path)
    two.add_argument("out", type=Path)
    two.add_argument("flight", type=Path)
    for p in (one, two):
        p.add_argument("--joint", required=True, type=str.upper, choices=(*WRIST_JOINT, *DRIVE_JOINT, "NONE"))
        p.add_argument("--degrees", type=float, default=1.0)
    args = parser.parse_args()
    joint = "none" if args.joint == "NONE" else args.joint
    if args.verb == "render":
        render(args.dataset, args.out, joint, args.degrees)
        return 0
    print(json.dumps(grade(args.recipe, args.dataset, args.out, args.flight, joint, args.degrees), allow_nan=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
