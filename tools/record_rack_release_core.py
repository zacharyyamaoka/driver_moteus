"""Save the rack's twin acceptance runs with every board's control tick on moteus 1.1.2's compiled control core.

    ROBOT_ACCEPTANCE=~/.local/share/robot_acceptance_twin /home/bam/robot_skills/.venv/bin/python \
        /home/bam/driver_moteus/tools/record_rack_release_core.py [--evidence-out DIR]

The same robot_skills bridge as tools/record_rack_acceptance.py (same deployment, same slot check, the same partial runs:
identity S1/S2/R1, bringup S3, health S5), with ``python -m driver_moteus.rack_release_core`` answering each RunGate
and the warm-up. Each gate answer carries ``evidence.control_core`` (the build's sha256s). S1 stays partial.

Runs go to the twin root only (refused otherwise); the empty slots stay not run. ``--evidence-out`` also writes the runs,
the release-core negative controls, the mutation results and the differential against the Python port there.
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
MODULE = "driver_moteus.rack_release_core"
DEPLOYMENT = "one-dof-test-rack"
SLOT_UNITS = {"shoulder_pendulum": "moteus:e68d08fb", "wrist_pendulum": "moteus:3d5b7053"}  # = rack_acceptance.SLOT_UNITS
IDENTITY = ("shoulder_pendulum.servo.S1", "wrist_pendulum.servo.S1", "shoulder_pendulum.servo.S2",
            "wrist_pendulum.servo.S2", "R1")
BRINGUP = ("shoulder_pendulum.servo.S3", "wrist_pendulum.servo.S3")
HEALTH = ("shoulder_pendulum.servo.S5", "wrist_pendulum.servo.S5")
BUILD_ROOT = Path("/archive/datasets/bam_rig/pendulum_m1_sim/release-core-657b5c5")
# negative controls of the core itself: a one-line release change, built as its own library (native/build_release_core.py)
MUTATION_GATES = ("shoulder_pendulum.servo.S3", "wrist_pendulum.servo.S3", "shoulder_pendulum.servo.S5",
                  "wrist_pendulum.servo.S5", "shoulder_pendulum.servo.S2")


def _driver(*args: str) -> dict:
    out = subprocess.run([str(PYTHON), "-m", MODULE, *args], cwd=DRIVER, check=True, capture_output=True, text=True,
                         timeout=1200)
    return json.loads(out.stdout.strip().splitlines()[-1])


class Bridge:
    acceptance_mode = "twin"
    motion_refused = ""

    def __init__(self, trace_dir: Path) -> None:
        self.trace_dir, self.warmups = trace_dir, 0
        self._t0 = time.monotonic()

    def run_gate(self, gate_id: str) -> dict:
        return _driver("gate", gate_id)

    def home(self) -> bool:  # PreflightCheck: the twin joints start at rest at their gravity bottom
        return True

    def calibrate(self) -> bool:
        return True

    def execute_joint_trajectory(self, name: str, time_factor: float) -> dict:
        self.warmups += 1
        answer = _driver("warmup", name, "--time-factor", f"{float(time_factor):g}")
        (self.trace_dir / f"warmup-{self.warmups}-{name}.json").write_text(json.dumps(answer, default=str) + "\n")
        return answer

    def unit(self) -> dict:
        return {"firmware": None, "config_hash": None, "serial": None,
                "station": f"rack:{DEPLOYMENT} (twin; control tick: moteus 1.1.2 657b5c5 control core compiled on host)"}

    def clock_s(self) -> float:
        return time.monotonic() - self._t0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--evidence-out", type=Path, help="the committed evidence folder")
    parser.add_argument("--traces", type=Path, default=Path("/archive/datasets/bam_rig/pendulum_m1_sim/one-dof-test-rack")
                        / ("release-core-" + time.strftime("%Y-%m-%dT%H-%M-%SZ", time.gmtime())))
    args = parser.parse_args()
    if "robot_acceptance_twin" not in os.environ.get("ROBOT_ACCEPTANCE", ""):
        sys.exit("set ROBOT_ACCEPTANCE=~/.local/share/robot_acceptance_twin: a twin run never goes in the real root")
    from robot_skills.tasks.acceptance import links, run_acceptance_test

    for slot, unit in SLOT_UNITS.items():  # fail closed if Linked Deployments moved a unit
        install = links.unit_in(DEPLOYMENT, slot)
        if install is None or install.unit != unit:
            sys.exit(f"{DEPLOYMENT}:{slot} holds {getattr(install, 'unit', None)}, the twin models {unit}: refusing")

    args.traces.mkdir(parents=True, exist_ok=True)
    runs = []
    for only in (IDENTITY, BRINGUP, HEALTH):
        data = run_acceptance_test(DEPLOYMENT, robot=Bridge(args.traces), only=only).to_json()
        runs.append(data)
        print(json.dumps({"stamp": data.get("stamp"), "verdict": data.get("verdict"),
                          "gates": {g["id"]: g["status"] for g in data["gates"] if g["id"] in only}}))
    if args.evidence_out:
        out = args.evidence_out
        out.mkdir(parents=True, exist_ok=True)
        (out / "acceptance-runs.json").write_text(json.dumps(runs, indent=1, default=str) + "\n")
        subprocess.run([str(PYTHON), "-m", MODULE, "controls", "--out", str(out / "negative-controls.json")],
                       cwd=DRIVER, check=True)
        mutations = {}
        for variant in ("pid-error-sign", "oracle-synthetic-theta"):
            library = BUILD_ROOT / variant / "librelease_core.so"
            mutations[variant] = {"library": str(library),
                                  "manifest": json.loads((library.parent / "manifest.json").read_text()),
                                  "gates": {}}
            for gate in MUTATION_GATES:
                answer = _driver("--library", str(library), "gate", gate)
                mutations[variant]["gates"][gate] = {
                    "status": answer["status"],
                    "not_pass": [m for m in answer.get("measurements", []) if m.get("outcome") != "pass"]}
        (out / "mutations.json").write_text(json.dumps(mutations, indent=1, default=str) + "\n")
        subprocess.run([str(PYTHON), str(DRIVER / "tools" / "release_core_differential.py"), "--out",
                        str(out / "differential.json")], cwd=DRIVER, check=True)
        for variant in ("release", "pid-error-sign", "oracle-synthetic-theta"):
            (out / f"build-{variant}.json").write_text((BUILD_ROOT / variant / "manifest.json").read_text())
    return 0


if __name__ == "__main__":
    sys.exit(main())
