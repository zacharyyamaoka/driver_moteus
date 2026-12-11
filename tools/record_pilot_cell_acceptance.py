"""Record Pilot cell M1's gate C1 of bam_fb_pilot_nov_28_2026 on the whole-deployment twin through robot_skills' pick_cell
tree.

    ROBOT_ACCEPTANCE=~/.local/share/robot_acceptance_twin /home/bam/robot_skills/.venv/bin/python \
        /home/bam/driver_moteus/tools/record_pilot_cell_acceptance.py [--controls-out DIR]

Runs under robot_skills' python (robot_bt, the generated tree), with ``only=C1``. The tree's RunGate asks this bridge,
which runs ``python -m driver_moteus.pilot_cell_acceptance gate C1`` and hands its answer back unchanged: driver_moteus
measures, robot_skills records (record_fivebar_acceptance.py's split, same reason).

WHY robot_components' environment for the measurement, not driver_moteus's .venv: the cell needs every driver in one
process (their sources on sys.path), and driver_iot_relay needs robot_drivers on a robot_msgs with SwitchCommand, which
driver_moteus's pinned robot_msgs lacks. ``--no-sync --frozen`` so the run never rewrites that shared venv; ``--with
moteus`` adds the one package it lacks (robot_components' tests/test_conveyor_and_camera_parts.py runs the same way).

The negative controls (belt unplugged, belt on the wrong CAN id, the overhead D435 on the wrong serial, another OBSBOT
model in its socket, another FS-19S sensor serial: pilot_cell_acceptance.CONTROLS) run inside the
gate and are written into its evidence: C1's receipt shows each one red. ``--controls-out`` also writes the run there.
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

DRIVER = Path(__file__).resolve().parents[1]
DEPLOYMENT = "bam_fb_pilot_nov_28_2026"
ROBOT_COMPONENTS = Path(os.environ.get("ROBOT_COMPONENTS_DIR", "/home/bam/robot_components"))
MEASURE = ["uv", "run", "--no-sync", "--frozen", "--directory", str(ROBOT_COMPONENTS), "--with", "moteus",
           "python", "-m", "driver_moteus.pilot_cell_acceptance"]


class Bridge:
    acceptance_mode = "twin"
    motion_refused = ""

    def __init__(self) -> None:
        self.answers: dict[str, dict] = {}
        self._t0 = time.monotonic()

    def run_gate(self, gate_id: str) -> dict:
        env = {k: v for k, v in os.environ.items() if k not in ("VIRTUAL_ENV", "PYTHONPATH")}
        env["PYTHONPATH"] = str(DRIVER / "src")
        env.setdefault("BAM_LANE_NO_DEVICES", "1")
        out = subprocess.run([*MEASURE, "gate", gate_id], cwd=DRIVER, env=env, check=True, capture_output=True,
                             text=True, timeout=1800)
        answer = json.loads(out.stdout.strip().splitlines()[-1])
        self.answers[gate_id] = answer
        return answer

    # C1 is read-only (identity stage): nothing homes or moves
    def home(self) -> bool:
        return True

    def calibrate(self) -> bool:
        return True

    def execute_joint_trajectory(self, name: str, time_factor: float) -> dict:  # robot_bt's robot protocol needs it
        return {"ok": False, "reason": "C1 is read-only: the pilot cell twin flies no trajectory"}

    def unit(self) -> dict:
        return {"firmware": None, "config_hash": None, "station": f"{DEPLOYMENT} (whole-deployment twin)", "serial": None}

    def clock_s(self) -> float:
        return time.monotonic() - self._t0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--controls-out", type=Path, help="also write the run (with its controls) to this folder")
    args = parser.parse_args()
    if "robot_acceptance_twin" not in os.environ.get("ROBOT_ACCEPTANCE", ""):
        sys.exit("set ROBOT_ACCEPTANCE=~/.local/share/robot_acceptance_twin: a twin run never goes in the real root")
    from robot_skills.tasks.acceptance import gates, run_acceptance_test
    from robot_skills.tasks.acceptance.result import latest_path

    # Older catalogs skip C1 before calling the bridge and then write an empty latest.json.
    if not any(gate.id == "C1" and gate.check for gate in gates.CELL):
        sys.exit(f"{gates.__file__} has no C1 check. Run with the robot_skills catalog from 256ea8b or later.")

    bridge = Bridge()
    data = run_acceptance_test((DEPLOYMENT, "pick_cell"), robot=bridge, only=("C1",)).to_json()
    c1 = next(g for g in data["gates"] if g["id"] == "C1")
    evidence = c1.get("evidence") or {}
    print(json.dumps({"deployment": DEPLOYMENT, "stamp": data.get("stamp"), "mode": data["mode"],
                      "verdict": data.get("verdict"), "C1": c1["status"],
                      "devices": {n: r["verdict"] for n, r in (evidence.get("devices") or {}).items()},
                      "controls": {f: c["c1"] for f, c in (evidence.get("controls") or {}).items()},
                      "latest": str(latest_path(DEPLOYMENT))}), flush=True)
    if args.controls_out:
        args.controls_out.mkdir(parents=True, exist_ok=True)
        (args.controls_out / "pilot-cell-c1-run.json").write_text(json.dumps(data, indent=1, default=str) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
