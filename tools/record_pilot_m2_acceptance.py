"""Record Pilot cell M2 "Calibrated" of bam_fb_pilot_nov_28_2026 in SIMULATION through robot_skills' stock trees.

    ROBOT_ACCEPTANCE=~/.local/share/robot_acceptance_twin /home/bam/robot_skills/.venv/bin/python \
        /home/bam/driver_moteus/tools/record_pilot_m2_acceptance.py [--controls-out DIR]

Runs under robot_skills' python; every RunGate asks ``tools/pilot_m2_acceptance.py`` in driver_moteus's environment and
records its answer unchanged (record_pilot_servo_acceptance.py's split: driver_moteus measures, robot_skills records).

Two steps, because robot_skills reads arm.A3 / fivebar.A3 (and *.servo.S6) through the pilot's slots, from the newest twin
result of the unit Deployment DB installs there (``links.latest_for_unit``), not from the pilot's own tree:

1. each slot unit's servo child (``<unit>/servo``, ``only`` S6, no serial: the unit twin over the unit's own boards, read
   by the unit's arm tree as servo.S6), then the unit's arm tree, ``only`` A3, with that unit's serial (the slot's
   Deployment DB install), so the pilot can read both;
2. the pilot's pick_cell tree, ``only`` its M2 tree gates (servo.S4, A2, C2 in bringup; C4, A4 in performance); every
   run also reads the stored A3 / servo.S6 through the slots. Bringup runs first in its own run: PreflightCheck's cold home is the M2 owner's
   (red in sim), which this lane never runs: the bridge refuses motion, so robot_skills records the bringup gates
   not_run with that reason; performance is its own run.

The must-fail controls run inside each measured gate and are written into its evidence.
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import os
import subprocess
import sys
import time
from pathlib import Path

DRIVER = Path(__file__).resolve().parents[1]
DEPLOYMENT = "bam_fb_pilot_nov_28_2026"
PYTHON = Path(os.environ.get("MEASURE_PYTHON") or next(
    (p for p in (DRIVER / ".venv/bin/python", Path("/home/bam/driver_moteus/.venv/bin/python")) if p.exists()),
    DRIVER / ".venv/bin/python"))
MEASURE = [str(PYTHON), str(DRIVER / "tools" / "pilot_m2_acceptance.py")]
UNITS = {"arm": "bam-fb-arm", "fivebar": "fivebar-bench"}  # checked against Deployment DB in main()
UNIT_GATES = ("A3",)
SERVO_GATES = ("S6",)  # the unit's servo child: tools/pilot_m2_acceptance.py unit-gate <unit> S6
BRINGUP = ("arm.servo.S4", "fivebar.servo.S4", "arm.A2", "fivebar.A2", "C2")
PERFORMANCE = ("C4", "arm.A4", "fivebar.A4")  # arm/fivebar A3 and servo.S6 are read through the slots in every run
STAGES = (BRINGUP, PERFORMANCE)
RUN_ID = time.strftime("%Y%m%dT%H%M%S", time.gmtime()) + f"-{os.getpid()}"


def _call(*args: str) -> dict:
    env = {k: v for k, v in os.environ.items() if k not in ("VIRTUAL_ENV", "PYTHONPATH")}
    env.setdefault("BAM_LANE_NO_DEVICES", "1")
    env["PILOT_M2_RUN"] = RUN_ID  # one seven-drive measurement per recording, shared by both slots
    # WHY the pin hook (record_north_shore_acceptance.py's): shared checkouts change under a run
    if os.environ.get("MEASURE_PYTHONPATH"):
        env["PYTHONPATH"] = os.environ["MEASURE_PYTHONPATH"]
    out = subprocess.run([*MEASURE, *args], cwd=DRIVER, env=env, check=True, capture_output=True, text=True,
                         timeout=7200)
    return json.loads(out.stdout.strip().splitlines()[-1])


class Bridge:
    """robot_skills' acceptance driver for the pilot (``unit=None``) or one slot unit (``unit=<deployment>``)."""

    acceptance_mode = "twin"
    # WHY refused, not a failed home (the first run, 04-43-57Z, read arm.servo.S4 "fail: PreflightCheck failed" though
    # nothing was measured): this lane never runs homing, so PreflightCheck's cold home is not tried here; robot_skills
    # then records the bringup gates not_run with this reason (RunGate's motion_refused rule)
    motion_refused = ("waits on A2 deck-safe cold home (M2 owner): this sim lane never runs or fakes homing; the pilot's "
                      "seven-drive cold home is the Milestone 2 owner's and its newest A2 in sim is red")

    def __init__(self, unit: str | None = None, serial: str | None = None) -> None:
        self.target, self.serial = unit, serial
        self.answers: dict[str, dict] = {}
        self._t0 = time.monotonic()

    def run_gate(self, gate_id: str) -> dict:
        answer = _call("gate", gate_id) if self.target is None else _call("unit-gate", self.target, gate_id)
        self.answers[gate_id] = answer
        return answer

    # WHY False (not M1's True): M2's cold home is the gate under test, and the M2 owner's seven-drive cold home is red
    # in sim (tools/pilot_m2_acceptance.py a2_gate); this lane never runs or fakes homing
    def home(self) -> bool:
        return False

    def calibrate(self) -> bool:
        return False

    def execute_joint_trajectory(self, name: str, time_factor: float) -> dict:
        return {"ok": False, "reason": "no warm-up without a cold home (M2 owner)"}

    def unit(self) -> dict:
        # WHY the slot's serial on a unit run: robot_skills reads a slot's isolated gates from the newest result whose
        # unit.serial is the installed unit's; a None serial (M1's) would hide this run from the pilot
        station = f"{self.target or DEPLOYMENT} (twin{', unit ' + self.serial if self.serial else ''})"
        return {"firmware": None, "config_hash": None, "station": station,
                **({"serial": self.serial} if self.serial else {})}

    def clock_s(self) -> float:
        return time.monotonic() - self._t0


class S4Bridge(Bridge):
    """A slot unit's servo child for servo.S4 only. home() is the twin's cold home of record (tools/pilot_m2_s4.py ran the
    M2 owner's deck-safe cold home five times from one start: True when all five ran to their end with every check against
    the truth passed); calibrate() is M1's servo bridge's. The servo tree's PreflightCheck then asks for the warm-up ramp,
    which is A2's (the M2 owner's, red in sim on its 100 % warm-up), so this bridge refuses it and robot_skills records S4
    not_run with ``motion_refused``: the measured S4, said in words (WHY: the S4 lane, 2026-12-12 - never fake the
    warm-up, never drop the measurement)."""

    def __init__(self, unit: str) -> None:
        super().__init__(unit)
        self._s4 = _s4_module()
        answer = self._s4.answer(self._s4.UNIT_DRIVES[unit])
        evidence = answer.get("evidence") or {}
        per_joint = {j: (e.get("status"), e.get("sigma_mrad") and round(e["sigma_mrad"], 3), e.get("allocation_mrad")
                         and round(e["allocation_mrad"], 3)) for j, e in (evidence.get("per_joint") or {}).items()}
        self.motion_refused = (f"servo.S4 measured in sim by driver_moteus tools/pilot_m2_s4.py, outside this tree: "
                               f"{answer['status']} ({evidence.get('reason') or 'every joint within its allocation'}; joint: status, sigma mrad, "
                               f"allocation mrad = {per_joint}; receipt "
                               f"{evidence.get('receipt')}); the tree cannot record it until its PreflightCheck's warm-up "
                               f"can run: {self.motion_refused_base}")

    motion_refused_base = ("waits on A2 deck-safe cold home (M2 owner): the warm-up ramp is A2's, red in sim; this lane "
                           "never fakes it")

    def home(self) -> bool:
        return self._s4.cold_home_reached(self._s4.newest_receipt())

    def calibrate(self) -> bool:
        return True


def _s4_module():
    spec = importlib.util.spec_from_file_location("pilot_m2_s4", DRIVER / "tools" / "pilot_m2_s4.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _summary(data: dict, only) -> dict:
    return {"deployment": data["deployment"], "stamp": data.get("stamp"), "mode": data["mode"],
            "verdict": data.get("verdict"),
            "gates": {g["id"]: g["status"] for g in data["gates"] if g["id"] in only},
            "controls": {g["id"]: {f: c.get("got") for f, c in (g["evidence"].get("controls") or {}).items()}
                         for g in data["gates"] if g["id"] in only}}


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--controls-out", type=Path, help="also write the runs (with their controls) to this folder")
    parser.add_argument("--stages", type=lambda text: set(text.split(",")), default={"units", "s4", "bringup", "performance"},
                        help="comma list of units, s4, bringup, performance (default all)")
    args = parser.parse_args()
    if "robot_acceptance_twin" not in os.environ.get("ROBOT_ACCEPTANCE", ""):
        sys.exit("set ROBOT_ACCEPTANCE=~/.local/share/robot_acceptance_twin: a twin run never goes in the real root")
    from robot_skills.tasks.acceptance import links
    from robot_skills.tasks.acceptance.run import run_acceptance_test

    runs = []
    for slot, deployment in UNITS.items() if "units" in args.stages else ():
        install = links.unit_in(DEPLOYMENT, slot)
        if install is None or install.deployment != deployment:
            sys.exit(f"Deployment DB installs {install} in {DEPLOYMENT}:{slot}, this recorder expects {deployment}")
        # WHY no serial on the servo child: the pilot reads a slot from the newest result carrying the unit's serial, and
        # that must stay the unit's arm tree (A3 and servo.S6), never this servo-only run
        servo = run_acceptance_test((f"{deployment}/servo", "servo"), robot=Bridge(deployment), only=SERVO_GATES).to_json()
        runs.append(servo)
        print(json.dumps(_summary(servo, SERVO_GATES)), flush=True)
        data = run_acceptance_test((deployment, "arm"), robot=Bridge(deployment, install.unit), only=UNIT_GATES).to_json()
        runs.append(data)
        print(json.dumps(_summary(data, UNIT_GATES)), flush=True)
    for slot, deployment in UNITS.items() if "s4" in args.stages else ():
        # each slot unit's servo child, only S4 (tools/pilot_m2_s4.py's receipt), homed by the twin's cold homes (S4Bridge)
        s4 = run_acceptance_test((f"{deployment}/servo", "servo"), robot=S4Bridge(deployment), only=("S4",)).to_json()
        runs.append(s4)
        print(json.dumps(_summary(s4, ("S4",))), flush=True)
    for name, only in zip(("bringup", "performance"), STAGES):
        if name not in args.stages:
            continue
        data = run_acceptance_test((DEPLOYMENT, "pick_cell"), robot=Bridge(), only=only).to_json()
        runs.append(data)
        print(json.dumps(_summary(data, only)), flush=True)
    if args.controls_out:
        args.controls_out.mkdir(parents=True, exist_ok=True)
        (args.controls_out / "pilot-m2-runs.json").write_text(json.dumps(runs, indent=1, default=str) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
