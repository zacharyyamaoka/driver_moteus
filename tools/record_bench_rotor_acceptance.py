"""Record Servo M1 (S1 S2 S3 S5) of can16-bench-rotor on the firmware twin through robot_skills' acceptance tree.

    ROBOT_ACCEPTANCE=~/.local/share/robot_acceptance_twin /home/bam/robot_skills/.venv/bin/python \
        /home/bam/driver_moteus/tools/record_bench_rotor_acceptance.py [--controls-out DIR]

Runs under robot_skills' python (robot_bt, the generated ServoAcceptance tree). Each RunGate asks this bridge, which
runs ``python -m driver_moteus.acceptance gate <id>`` under driver_moteus's own environment and hands back its answer
unchanged: the measurement happens in driver_moteus at tick time, robot_skills only records it.

WHY two processes: robot_skills' environment has no driver_moteus (moteus, robot_models) and driver_moteus's has no
robot_bt; neither package should depend on the other for this. WHY the negative controls are NOT saved under the
acceptance root: the roadmap reads the newest run of each gate and does not skip injected runs; they go to
``--controls-out`` (the committed evidence folder) instead.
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
PYTHON = DRIVER / ".venv" / "bin" / "python"


class Bridge:
    acceptance_mode = "twin"
    motion_refused = ""

    def __init__(self, trace_dir: Path | None = None) -> None:
        self.answers: dict[str, dict] = {}
        self.trace_dir, self.warmups = trace_dir, 0
        self._t0 = time.monotonic()

    def _call(self, *args: str) -> dict:
        out = subprocess.run([str(PYTHON), "-m", "driver_moteus.acceptance", *args], cwd=DRIVER, check=True,
                             capture_output=True, text=True, timeout=600)
        return json.loads(out.stdout.strip().splitlines()[-1])

    def run_gate(self, gate_id: str) -> dict:
        answer = self._call("gate", gate_id.split(".")[-1])
        self.answers[gate_id] = answer
        return answer

    # PreflightCheck before S3: Servo M1 is nominal values; a bare rotor has no homing reference (acceptance.py home())
    def home(self) -> bool:
        return True

    def calibrate(self) -> bool:
        return True

    def execute_joint_trajectory(self, name: str, time_factor: float) -> dict:
        # The warm-up PreflightCheck asks for, flown on the twin by driver_moteus (acceptance.py execute_joint_trajectory):
        # ok only when it completed with clean health and the rotor came back; its trace is kept beside the receipts.
        self.warmups += 1
        trace = (self.trace_dir or Path("/tmp")) / f"warmup-{self.warmups}-{name}.json"
        return self._call("warmup", name, "--time-factor", f"{float(time_factor):g}", "--trace", str(trace))

    def unit(self) -> dict:
        return {"firmware": None, "config_hash": None, "station": "bench:can16-bench-rotor (twin)", "serial": None}

    def clock_s(self) -> float:
        return time.monotonic() - self._t0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--controls-out", type=Path, help="receipts + negative controls (the committed evidence folder)")
    parser.add_argument("--traces", type=Path, default=Path("/archive/datasets/bam_rig/servo_m1_sim/can16-bench-rotor")
                        / time.strftime("%Y-%m-%dT%H-%M-%SZ", time.gmtime()),
                        help="the warm-up traces (raw evidence: kept out of git)")
    args = parser.parse_args()
    if "robot_acceptance_twin" not in os.environ.get("ROBOT_ACCEPTANCE", ""):
        sys.exit("set ROBOT_ACCEPTANCE=~/.local/share/robot_acceptance_twin: a twin run never goes in the real root")
    from robot_skills.tasks.acceptance import run_acceptance_test

    only = ("S1", "S2", "S3", "S5")
    args.traces.mkdir(parents=True, exist_ok=True)
    data = run_acceptance_test(("can16-bench-rotor", "servo"), robot=Bridge(args.traces), only=only).to_json()
    runs = [data]
    print(json.dumps({"stamp": data.get("stamp"), "mode": data["mode"], "verdict": data.get("verdict"),
                      "gates": {g["id"]: g["status"] for g in data["gates"] if g["id"] in only}}))
    if args.controls_out:
        args.controls_out.mkdir(parents=True, exist_ok=True)
        (args.controls_out / "acceptance-runs.json").write_text(json.dumps(runs, indent=1, default=str) + "\n")
        subprocess.run([str(PYTHON), "-m", "driver_moteus.acceptance", "controls", "--out",
                        str(args.controls_out / "negative-controls.json")], cwd=DRIVER, check=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
