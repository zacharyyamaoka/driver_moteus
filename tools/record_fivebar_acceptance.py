"""Record Five-bar M1's gates of bam-fb-arm and fivebar-bench on the firmware twin through robot_skills' arm tree.

    ROBOT_ACCEPTANCE=~/.local/share/robot_acceptance_twin /home/bam/robot_skills/.venv/bin/python \
        /home/bam/driver_moteus/tools/record_fivebar_acceptance.py [--deployment bam-fb-arm] [--stage performance] \
        [--python /path/to/driver_moteus/.venv/bin/python] [--controls-out DIR]

Runs under robot_skills' python (robot_bt, the generated tree). Each RunGate asks this bridge, which runs
``python -m driver_moteus.fivebar_acceptance gate <deployment> <id>`` in driver_moteus's own environment and hands its
answer back unchanged: driver_moteus measures, robot_skills records (tools/record_rack_acceptance.py's split, same reason).

One run per stage and deployment (robot_skills ``only``): identity (servo.S1, servo.S2, A1), bringup (servo.S3), health
(servo.S5), performance (A5, A6: M3, read from sim2real's simulation receipts, see fivebar_acceptance.receipt_gate);
``--stage`` picks some. The tree stops at a stage with an incomplete gate. Separate runs let bringup and health collect their
own evidence while the exact firmware image is still unverified. The roadmap scores the latest measurement per gate.

The negative controls are NOT saved under the acceptance root; they go to ``--controls-out`` (the committed evidence).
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
# WHY configurable (2026-12-12): the main checkout may sit on another agent's branch with a broken venv; a lane records
# from its own worktree's venv (--python or FIVEBAR_ACCEPTANCE_PYTHON)
PYTHON = Path(os.environ.get("FIVEBAR_ACCEPTANCE_PYTHON", DRIVER / ".venv" / "bin" / "python"))
DEPLOYMENTS = ("bam-fb-arm", "fivebar-bench")
IDENTITY = ("servo.S1", "servo.S2", "A1")
BRINGUP = ("servo.S3",)
HEALTH = ("servo.S5",)
PERFORMANCE = ("A5", "A6")
STAGES = {"identity": IDENTITY, "bringup": BRINGUP, "health": HEALTH, "performance": PERFORMANCE}


def python_of(path: str | Path | None) -> Path:
    """The driver_moteus interpreter a gate runs in: ``path`` when given, else PYTHON."""
    return Path(path) if path else PYTHON


class Bridge:
    acceptance_mode = "twin"
    motion_refused = ""

    def __init__(self, deployment: str, release_identity: bool = False, python: str | Path | None = None) -> None:
        self.python = python_of(python)
        self.release_identity = release_identity
        self.deployment = deployment
        self.answers: dict[str, dict] = {}
        self._t0 = time.monotonic()

    def _call(self, *args: str) -> dict:
        out = subprocess.run([str(self.python), "-m", "driver_moteus.fivebar_acceptance", *args], cwd=DRIVER, check=True,
                             capture_output=True, text=True, timeout=1800)
        return json.loads(out.stdout.strip().splitlines()[-1])

    def run_gate(self, gate_id: str) -> dict:
        backend = "release" if self.release_identity and gate_id == "servo.S1" else "twin"
        answer = self._call("gate", self.deployment, gate_id, "--backend", backend)
        self.answers[gate_id] = answer
        return answer

    # PreflightCheck before S3: M1 is nominal values; the twin joints start at rest at zero (homing is S4, M2)
    def home(self) -> bool:
        return True

    def calibrate(self) -> bool:
        return True

    def execute_joint_trajectory(self, name: str, time_factor: float) -> dict:
        return self._call("warmup", self.deployment, name, "--time-factor", f"{float(time_factor):g}")

    def unit(self) -> dict:
        return {"firmware": None, "config_hash": None, "station": f"{self.deployment} (twin)", "serial": None}

    def clock_s(self) -> float:
        return time.monotonic() - self._t0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--release-identity", action="store_true", help="cold-boot the recorded releases for servo.S1")
    parser.add_argument("--deployment", action="append", choices=DEPLOYMENTS)
    parser.add_argument("--stage", action="append", choices=tuple(STAGES), help="only these stages (default: all)")
    parser.add_argument("--python", help="driver_moteus's interpreter (default: $FIVEBAR_ACCEPTANCE_PYTHON or ./.venv)")
    parser.add_argument("--controls-out", type=Path, help="the runs + negative controls (the committed evidence folder)")
    args = parser.parse_args()
    if "robot_acceptance_twin" not in os.environ.get("ROBOT_ACCEPTANCE", ""):
        sys.exit("set ROBOT_ACCEPTANCE=~/.local/share/robot_acceptance_twin: a twin run never goes in the real root")
    from robot_skills.tasks.acceptance import run_acceptance_test

    runs = []
    for deployment in args.deployment or DEPLOYMENTS:
        for stage in args.stage or tuple(STAGES):
            only = STAGES[stage]
            robot = Bridge(deployment, args.release_identity, args.python)
            data = run_acceptance_test((deployment, "arm"), robot=robot, only=only).to_json()
            runs.append(data)
            print(json.dumps({"deployment": deployment, "stamp": data.get("stamp"), "mode": data["mode"],
                              "verdict": data.get("verdict"),
                              "gates": {g["id"]: g["status"] for g in data["gates"] if g["id"] in only}}), flush=True)
    if args.controls_out:
        args.controls_out.mkdir(parents=True, exist_ok=True)
        (args.controls_out / "acceptance-runs.json").write_text(json.dumps(runs, indent=1, default=str) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
