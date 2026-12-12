"""Record Pilot cell M1's per-servo gates of bam_fb_pilot_nov_28_2026 on the firmware twin through robot_skills'
pick_cell tree.

    ROBOT_ACCEPTANCE=~/.local/share/robot_acceptance_twin /home/bam/robot_skills/.venv/bin/python \
        /home/bam/driver_moteus/tools/record_pilot_servo_acceptance.py [--controls-out DIR]

Runs under robot_skills' python (robot_behaviour_tree, the generated tree). Each RunGate asks this bridge, which runs
``tools/pilot_servo_acceptance.py gate <id>`` in driver_moteus's environment and hands its answer back unchanged:
driver_moteus measures, robot_skills records (record_fivebar_acceptance.py's split, same reason).

Three runs (robot_skills ``only``), as record_fivebar_acceptance.py: identity, bringup (servo.S3, after PreflightCheck's
warm-up on the twin boards), health (servo.S5). The tree stops at a stage that is not all pass, so each stage runs on
its own; the roadmap scores the newest run of each gate. arm.servo.S2, arm.A1 and C1 are not selected: the pilot C1
seam (tools/record_pilot_cell_acceptance.py) records them.

The must-fail controls run inside each gate and are written into its evidence; ``--controls-out`` also writes the runs.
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
# WHY a fallback python: a worktree of driver_moteus has no .venv of its own; the measurer puts its own src/ first.
PYTHON = Path(os.environ.get("MEASURE_PYTHON") or next(
    (p for p in (DRIVER / ".venv/bin/python", Path("/home/bam/driver_moteus/.venv/bin/python")) if p.exists()),
    DRIVER / ".venv/bin/python"))
MEASURE = [str(PYTHON), str(DRIVER / "tools" / "pilot_servo_acceptance.py")]
IDENTITY = ("arm.servo.S1", "fivebar.servo.S1", "fivebar.servo.S2", "fivebar.A1")
BRINGUP = ("arm.servo.S3", "fivebar.servo.S3")
HEALTH = ("arm.servo.S5", "fivebar.servo.S5")
STAGES = (IDENTITY, BRINGUP, HEALTH)


class Bridge:
    acceptance_mode = "twin"
    motion_refused = ""

    def __init__(self) -> None:
        self.answers: dict[str, dict] = {}
        self._t0 = time.monotonic()

    def _call(self, *args: str) -> dict:
        env = {k: v for k, v in os.environ.items() if k not in ("VIRTUAL_ENV", "PYTHONPATH")}
        env.setdefault("BAM_LANE_NO_DEVICES", "1")
        # WHY a pin hook (record_north_shore_acceptance.py's): shared checkouts change under a run; MEASURE_PYTHONPATH
        # puts committed snapshots first
        if os.environ.get("MEASURE_PYTHONPATH"):
            env["PYTHONPATH"] = os.environ["MEASURE_PYTHONPATH"]
        out = subprocess.run([*MEASURE, *args], cwd=DRIVER, env=env, check=True, capture_output=True, text=True,
                             timeout=3600)
        return json.loads(out.stdout.strip().splitlines()[-1])

    def run_gate(self, gate_id: str) -> dict:
        answer = self._call("gate", gate_id)
        self.answers[gate_id] = answer
        return answer

    # PreflightCheck before S3: M1 is nominal values; the twin joints start at rest at zero (homing is S4, M2)
    def home(self) -> bool:
        return True

    def calibrate(self) -> bool:
        return True

    def execute_joint_trajectory(self, name: str, time_factor: float) -> dict:
        return self._call("warmup", name, "--time-factor", f"{float(time_factor):g}")

    def unit(self) -> dict:
        return {"firmware": None, "config_hash": None, "station": f"{DEPLOYMENT} (per-servo slots twin)", "serial": None}

    def clock_s(self) -> float:
        return time.monotonic() - self._t0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--controls-out", type=Path, help="also write the runs (with their controls) to this folder")
    args = parser.parse_args()
    if "robot_acceptance_twin" not in os.environ.get("ROBOT_ACCEPTANCE", ""):
        sys.exit("set ROBOT_ACCEPTANCE=~/.local/share/robot_acceptance_twin: a twin run never goes in the real root")
    from robot_skills.tasks.acceptance import run_acceptance_test

    runs = []
    for only in STAGES:
        data = run_acceptance_test((DEPLOYMENT, "pick_cell"), robot=Bridge(), only=only).to_json()
        runs.append(data)
        print(json.dumps({"deployment": DEPLOYMENT, "stamp": data.get("stamp"), "mode": data["mode"],
                          "verdict": data.get("verdict"),
                          "gates": {g["id"]: g["status"] for g in data["gates"] if g["id"] in only},
                          "controls": {g["id"]: {f: c.get("got") for f, c in (g["evidence"].get("controls") or {}).items()}
                                       for g in data["gates"] if g["id"] in only}}), flush=True)
    if args.controls_out:
        args.controls_out.mkdir(parents=True, exist_ok=True)
        (args.controls_out / "pilot-servo-m1-runs.json").write_text(json.dumps(runs, indent=1, default=str) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
