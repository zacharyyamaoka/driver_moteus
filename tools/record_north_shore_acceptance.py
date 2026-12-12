"""Record North Shore M1's gates of north_shore_transfer_station on the whole-facility twin through robot_skills'
transfer_station tree.

    ROBOT_ACCEPTANCE=~/.local/share/robot_acceptance_twin /home/bam/robot_skills/.venv/bin/python \
        /home/bam/driver_moteus/tools/record_north_shore_acceptance.py [--controls-out DIR]

Runs under robot_skills' python (robot_bt, the generated tree; robot_skills at 256ea8b or later, with ST1 and L1 naming
their check, or the stock RunGate records them not_run without asking). Each RunGate asks this bridge, which runs
``tools/north_shore_acceptance.py gate <id>`` in robot_components' environment (record_pilot_cell_acceptance.py's split
and reason: every driver in one process) and hands its answer back unchanged: driver_moteus measures, robot_skills
records.

Three runs (robot_skills ``only``), as record_fivebar_acceptance.py: identity (the ten identity gates of the cell),
bringup (the arm's servo.S3, after PreflightCheck's warm-up on the twin arm), health (servo.S5). The tree stops at a stage
that is not all pass, and the identity stage cannot be (staircase_up SC1, "fits its envelope as built", stays not_run:
nothing is built), so bringup and health run on their own; the roadmap scores the newest run of each gate.

The staircase lift and the baler are CANDIDATE MODELS, ASSUMED, NOT BOUGHT (robot_skills models.NORTH_SHORE_ASSUMED, read
at ROBOT_SKILLS_REV): their C1 and L1 rows pass in sim only and say so in every row.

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
DEPLOYMENT = "north_shore_transfer_station"
ROBOT_COMPONENTS = Path(os.environ.get("ROBOT_COMPONENTS_DIR", "/home/bam/robot_components"))
MEASURE = ["uv", "run", "--no-sync", "--frozen", "--directory", str(ROBOT_COMPONENTS), "--with", "moteus",
           "python", str(DRIVER / "tools" / "north_shore_acceptance.py")]
ARM = "sorting_line.sorting_row.station.arm"
IDENTITY = (f"{ARM}.servo.S1", f"{ARM}.servo.S2", f"{ARM}.A1", "sorting_line.sorting_row.station.ST1",
            "sorting_line.staircase_up.C1", "sorting_line.sorting_row.C1", "sorting_line.baler.C1",
            "sorting_line.sorting_row.SR1", "sorting_line.L1", "sorting_line.staircase_up.SC1")
BRINGUP = (f"{ARM}.servo.S3",)
HEALTH = (f"{ARM}.servo.S5",)


class Bridge:
    acceptance_mode = "twin"
    motion_refused = ""

    def __init__(self) -> None:
        self.answers: dict[str, dict] = {}
        self._t0 = time.monotonic()

    def _call(self, *args: str) -> dict:
        env = {k: v for k, v in os.environ.items() if k not in ("VIRTUAL_ENV", "PYTHONPATH")}
        env.setdefault("BAM_LANE_NO_DEVICES", "1")
        # WHY a pin hook: robot_components' env reads robot_msgs etc. editable from the shared checkouts, which peers edit
        # mid-run (2026-12-11: robot_msgs' ServoSettings alias went away under a run); MEASURE_PYTHONPATH puts committed
        # snapshots first (with ``ROBOT_DRIVERS_SRC`` etc. for the driver sources bam_pilot_cell_acceptance puts on
        # sys.path), and the receipt's drivers block names what was imported.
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
        return {"firmware": None, "config_hash": None, "station": f"{DEPLOYMENT} (whole-facility twin)", "serial": None}

    def clock_s(self) -> float:
        return time.monotonic() - self._t0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--controls-out", type=Path, help="also write the runs (with their controls) to this folder")
    args = parser.parse_args()
    if "robot_acceptance_twin" not in os.environ.get("ROBOT_ACCEPTANCE", ""):
        sys.exit("set ROBOT_ACCEPTANCE=~/.local/share/robot_acceptance_twin: a twin run never goes in the real root")
    from robot_skills.tasks.acceptance import gates, run_acceptance_test

    named = {g.id for g in (*gates.STATION, *gates.LINE) if g.check}
    if not {"ST1", "L1"} <= named:
        sys.exit(f"{gates.__file__}: ST1 / L1 name no check, so the stock tree records them not_run unasked. "
                 "Run with a robot_skills that names them.")
    runs = []
    for only in (IDENTITY, BRINGUP, HEALTH):
        data = run_acceptance_test((DEPLOYMENT, "transfer_station"), robot=Bridge(), only=only).to_json()
        runs.append(data)
        print(json.dumps({"deployment": DEPLOYMENT, "stamp": data.get("stamp"), "mode": data["mode"],
                          "verdict": data.get("verdict"),
                          "gates": {g["id"]: g["status"] for g in data["gates"] if g["id"] in only},
                          "controls": {g["id"]: {f: c.get("got") for f, c in (g["evidence"].get("controls") or {}).items()}
                                       for g in data["gates"] if g["id"] in only}}), flush=True)
    if args.controls_out:
        args.controls_out.mkdir(parents=True, exist_ok=True)
        (args.controls_out / "north-shore-m1-runs.json").write_text(json.dumps(runs, indent=1, default=str) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
