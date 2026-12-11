"""Record Pendulum M1's rack gates of one-dof-test-rack on the firmware twin through robot_skills' PendulumRackAcceptance tree.

    ROBOT_ACCEPTANCE=~/.local/share/robot_acceptance_twin /home/bam/robot_skills/.venv/bin/python \
        /home/bam/driver_moteus/tools/record_rack_acceptance.py [--controls-out DIR]

Runs under robot_skills' python (robot_bt, the generated tree). Each RunGate asks this bridge, which runs
``python -m driver_moteus.rack_acceptance gate <id>`` under driver_moteus's own environment and hands back its answer
unchanged: the measurement happens in driver_moteus at tick time, robot_skills only records it (the same two-process
split as tools/record_bench_rotor_acceptance.py, for the same reason).

Three partial runs (robot_skills ``only``), saved one after the other:

1. identity: shoulder_pendulum.servo.S1/S2, wrist_pendulum.servo.S1/S2, R1;
2. bringup: shoulder_pendulum.servo.S3, wrist_pendulum.servo.S3;
3. health: shoulder_pendulum.servo.S5, wrist_pendulum.servo.S5.

WHY S5 alone (2026-12-10, 9c7ec1b): wrist S3 is partial (its sign has no independent observation), so a stage holding
S3 and S5 together stops before S5, exactly as S1 would stop S3.

WHY split at all (2026-12-10): S1 is ``partial`` on this twin by construction (the firmware of record, 1.1.2 / 657b5c5, is not the
twin's ported e158ce7: rack_acceptance's module docstring), and the tree stops at a stage that is not all pass, so a
single run would never tick S3 or S5. Splitting by ``only`` is robot_skills' own partial-run mechanism; each run is never
green by itself, and the roadmap reads the newest run that ran each gate. The empty slots' gates (shoulder_free,
shoulder_hardstop, wrist_free, wrist_hardstop) are not ticked by either run: robot_skills reads them through their slots,
``not_run`` ("isolated: the slot is empty"), and nothing here credits them.

The negative controls are NOT saved under the acceptance root (the roadmap does not skip injected runs); they go to
``--controls-out`` (the committed evidence folder).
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
DEPLOYMENT = "one-dof-test-rack"
SLOT_UNITS = {"shoulder_pendulum": "moteus:e68d08fb", "wrist_pendulum": "moteus:3d5b7053"}  # = rack_acceptance.SLOT_UNITS
IDENTITY = ("shoulder_pendulum.servo.S1", "wrist_pendulum.servo.S1", "shoulder_pendulum.servo.S2",
            "wrist_pendulum.servo.S2", "R1")
BRINGUP = ("shoulder_pendulum.servo.S3", "wrist_pendulum.servo.S3")
HEALTH = ("shoulder_pendulum.servo.S5", "wrist_pendulum.servo.S5")
MOTION = BRINGUP + HEALTH


S1_PAIR = ("shoulder_pendulum.servo.S1", "wrist_pendulum.servo.S1")
S2_PAIR = ("shoulder_pendulum.servo.S2", "wrist_pendulum.servo.S2")
# WHY uv for the release backend: it needs pyelftools (the emulator's symboliser), which driver_moteus's own .venv does
# not carry; `uv run --with` adds it for the run without changing the project's dependencies.
RELEASE_CMD = ["uv", "run", "--project", str(DRIVER), "--with", "pyelftools", "python"]


class Bridge:
    acceptance_mode = "twin"
    motion_refused = ""

    def __init__(self, trace_dir: Path | None = None, backend: str = "twin") -> None:
        self.backend = backend
        self.answers: dict[str, dict] = {}
        self.trace_dir, self.warmups = trace_dir, 0
        self._t0 = time.monotonic()

    def _call(self, *args: str) -> dict:
        python = RELEASE_CMD if self.backend == "release" else [str(PYTHON)]
        extra = ["--backend", self.backend] if self.backend == "release" and args[0] == "gate" else []
        out = subprocess.run([*python, "-m", "driver_moteus.rack_acceptance", *args, *extra], cwd=DRIVER, check=True,
                             capture_output=True, text=True, timeout=1800)
        return json.loads(out.stdout.strip().splitlines()[-1])

    def run_gate(self, gate_id: str) -> dict:
        answer = self._call("gate", gate_id)
        self.answers[gate_id] = answer
        return answer

    # PreflightCheck before S3: Pendulum M1 is nominal values; the twin joints start at rest at their gravity bottom
    def home(self) -> bool:
        return True

    def calibrate(self) -> bool:
        return True

    def execute_joint_trajectory(self, name: str, time_factor: float) -> dict:
        # The warm-up PreflightCheck asks for, flown on the twin rack by driver_moteus (each board out +5 deg and back)
        self.warmups += 1
        trace = (self.trace_dir or Path("/tmp")) / f"warmup-{self.warmups}-{name}.json"
        return self._call("warmup", name, "--time-factor", f"{float(time_factor):g}", "--trace", str(trace))

    def unit(self) -> dict:
        station = f"rack:{DEPLOYMENT} ({'release images in Renode' if self.backend == 'release' else 'twin'})"
        return {"firmware": None, "config_hash": None, "station": station, "serial": None}

    def clock_s(self) -> float:
        return time.monotonic() - self._t0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--controls-out", type=Path, help="receipts + negative controls (the committed evidence folder)")
    parser.add_argument("--backend", choices=("twin", "release"), default="twin",
                        help="release: the installed slots' S1 + S2 on their genuine release images in Renode (one run)")
    parser.add_argument("--traces", type=Path, default=Path("/archive/datasets/bam_rig/pendulum_m1_sim/one-dof-test-rack")
                        / time.strftime("%Y-%m-%dT%H-%M-%SZ", time.gmtime()),
                        help="the warm-up traces (raw evidence: kept out of git)")
    args = parser.parse_args()
    if "robot_acceptance_twin" not in os.environ.get("ROBOT_ACCEPTANCE", ""):
        sys.exit("set ROBOT_ACCEPTANCE=~/.local/share/robot_acceptance_twin: a twin run never goes in the real root")
    from robot_skills.tasks.acceptance import links, run_acceptance_test

    # WHY re-check the installs (fail closed): the driver models the units robot_skills says are in the slots; if
    # Linked Deployments moved a unit, the twin would be measuring the wrong board for that slot.
    for slot, unit in SLOT_UNITS.items():
        install = links.unit_in(DEPLOYMENT, slot)
        if install is None or install.unit != unit:
            sys.exit(f"{DEPLOYMENT}:{slot} holds {getattr(install, 'unit', None)}, the twin models {unit}: refusing")

    args.traces.mkdir(parents=True, exist_ok=True)
    runs = []
    for only in ((S1_PAIR + S2_PAIR,) if args.backend == "release" else (IDENTITY, BRINGUP, HEALTH)):
        data = run_acceptance_test(DEPLOYMENT, robot=Bridge(args.traces, args.backend), only=only).to_json()
        runs.append(data)
        print(json.dumps({"stamp": data.get("stamp"), "mode": data["mode"], "verdict": data.get("verdict"),
                          "gates": {g["id"]: g["status"] for g in data["gates"] if g["id"] in only}}))
    if args.controls_out:
        args.controls_out.mkdir(parents=True, exist_ok=True)
        suffix = "-release" if args.backend == "release" else ""
        (args.controls_out / f"acceptance-runs{suffix}.json").write_text(json.dumps(runs, indent=1, default=str) + "\n")
        python = RELEASE_CMD if args.backend == "release" else [str(PYTHON)]
        subprocess.run([*python, "-m", "driver_moteus.rack_acceptance", "controls", "--backend", args.backend, "--out",
                        str(args.controls_out / f"negative-controls{suffix}.json")], cwd=DRIVER, check=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
