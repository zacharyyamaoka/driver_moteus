"""servo.S4 (homes repeatably) on the pilot five-bar's slot units, in SIMULATION: 5 cold homes per condition from the SAME
start, each with its own hidden draw, through the M2 owner's deck-safe cold home as it is (bam_dev_pkgs ``PILOT_PIN``,
``deployment.home()``). Never forks or changes the homing recipe; nothing here opens a device.

    python tools/pilot_m2_s4.py run                     # measure: nominal + both must-fail controls -> a versioned receipt
    python tools/pilot_m2_s4.py answer fivebar-bench    # S4 over that unit's own drives, from the newest receipt

The gate (robot_skills gates.py S4): sigma (ddof 1) of 5 homes' homing zeros within the joint's stop allocation. The homing
zero of one home is what the recipe's defines leave the board reading minus the truth (``sim.SimRun.frame_error_deg``).
The allocation is the five-bar's own (sim2real ``cards/servo_gates.FIVEBAR_STOP_ALLOCATION_MRAD``, keyed by slot unit + joint,
"agent default, Zach to confirm"); the rack's CAN-keyed table never applies. A joint with no allocation is not_run.

Each joint is judged alone; one failed joint fails its unit. The two must-fail controls (``s4_home.CONTROLS``) re-simulate the
homes with the fault inside the twin (never an edit of recorded zeros): noise on the homing zero, and a stop that moves between
homes at a level that breaks the allocation. A control is caught on a joint when that joint's S4 reads red under it; robot_skills
credits the unit only with a caught control on its own drives (``slot_credit``). WHY (the roadmap coordinator, 2026-12-12).
"""

from __future__ import annotations

import argparse
import concurrent.futures
import datetime as dt
import glob
import hashlib
import io
import json
import math
import os
import statistics
import subprocess
import sys
import tarfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
SCHEMA = "driver_moteus/pilot-fivebar-s4/1"
# WHY these pins: the M2 owner's cold home as landed on bam_dev_pkgs origin/main (862bd4e32: deployment.home() is
# cold_home.ColdHome; the pre-rebase branch tip ac64b975a differs only in scene.py's module caching) and the trees its evidence
# ran on (/archive/datasets/bam_rig/fivebar_m1_sim/fb-deck-safe-home-evidence/run.sh, every repo on its origin/main).
PILOT_PIN = os.environ.get("PILOT_M2_S4_PILOT_PIN", "862bd4e325de2d6a9abc94f23a22b948b8c573e3")
SIM2REAL_PIN = os.environ.get("PILOT_M2_S4_SIM2REAL_PIN", "")  # the allocation's commit; "" = read it from SIM2REAL_REPO HEAD
PINS = {
    "pilot": ("/home/bam/bam_ws/src/dev/bam_dev_pkgs", PILOT_PIN,
              ("src/deployments/bam_fb_pilot_nov_28_2026", "src/core/mdp/agent/actuators/moteus_servo", "src/dev/bam_fivebar",
               "src/dev/bam_fb_test_rig", "src/dev/bam_cad_descriptions", "src/dev/bam_rack_twin/records/fivebar-bench",
               "src/dev/bam_rack_twin/bam_rack_twin", "src/core/mdp/agent/sensors/generic_rgbd_camera",
               "src/core/mdp/agent/sensors/intel_rgbd",
               "src/core/mdp/agent/actor/trajectory_generation/five_bar_kin_dyn/src/five_bar")),
    "controllers": ("/home/bam/bam_ws/src/core/robot_controllers", "bff6c6fdc2a9c9def081bc98c2eac692d4d8e7dd", ("src",)),
    "skills": ("/home/bam/bam_ws/src/core/robot_skills", "3d99b73fd575a693730a602e512814e4d54d0df0", ("src",)),
    "trunk/like_keras": ("/home/bam/like_keras", "c7e0b2c", ("src",)),
    "trunk/robot_msgs": ("/home/bam/robot_msgs", "eea6c9c", ("src",)),
    "trunk/robot_bt": ("/home/bam/robot_bt", "faa07e1", ("src",)),
    "trunk/robot_models": ("/home/bam/robot_models", "964c735", ("src",)),
    "trunk/robot_diagnostics": ("/home/bam/robot_diagnostics", "a8d2149", ("src",)),
    "trunk/dataclass_values": ("/home/bam/dataclass_values", "40a1d8a", ("src",)),
    "trunk/robot_drivers": ("/home/bam/robot_drivers", "d6d6920", ("src",)),
    "trunk/robot_probe": ("/home/bam/robot_probe", "fb24661", ("src",)),
    "trunk/robot_collision": ("/home/bam/robot_collision", "d6e6f13", ("src",)),
    "collision_scene_agent": ("/home/bam/collision_scene_agent", "050100c", (".",)),
}
SIM2REAL_REPO = os.environ.get("PILOT_M2_S4_SIM2REAL_REPO", "/home/bam/bam_ws/src/core/sim2real")
HARNESS = Path(os.environ.get("PILOT_M2_S4_HARNESS", Path.home() / ".cache/driver_moteus/pins/s4"))
RECEIPTS = Path(os.environ.get("PILOT_M2_S4_RECEIPTS", Path.home() / ".local/share/driver_moteus/fivebar-s4"))
# The real pick runs whose commanded poses the allocation's worst-case lever arms are taken over (re-measured into every receipt)
PICK_RUNS = os.environ.get("PILOT_M2_S4_PICK_RUNS", os.pathsep.join(
    f"/home/bam/bam_rig_runs/pick_loop_full_arm_repick_real_{run}" for run in ("041017", "141126"))).split(os.pathsep)
REPEATS = 5
CONDITIONS = ("nominal", "zero_noise", "stop_breaks_allocation")
WORKERS = int(os.environ.get("PILOT_M2_S4_WORKERS", "1"))  # WHY 1: one cold home peaks at ~2.5 GB resident (measured)
UNIT_DRIVES = {"bam-fb-arm": ("w1", "w2", "w3"), "fivebar-bench": ("j1", "j2", "c1")}  # Deployment DB Slot.drives
# The allocation table's unit of each joint (the claw, CAN 17, is on the fivebar-bench record but in no slot's drives)
JOINT_UNIT = {"j1": "fivebar-bench", "j2": "fivebar-bench", "c1": "fivebar-bench", "claw": "fivebar-bench",
              "w1": "bam-fb-arm", "w2": "bam-fb-arm", "w3": "bam-fb-arm"}
SLOT_UNIT = {"arm": "bam-fb-arm", "fivebar": "fivebar-bench"}
DEVICE_FREE = ["/usr/bin/python3", "-I", "/home/bam/arm_motion_bench/scripts/no_device_run.py", "--"]
ENV_SH = r"""#!/bin/bash
# The S4 harness: every tree a git archive at its pin (PINS.json); the deployment's venv python (S4_PYTHON).
r=$(cd "$(dirname "$0")" && pwd); t=$r/trunk; p=$r/pilot/src
export BAM_LANE_NO_DEVICES=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MUJOCO_GL=egl
export PYTHONPATH="$t/like_keras/src:$t/robot_drivers/src:$r/controllers/src:$p/deployments/bam_fb_pilot_nov_28_2026:$r/skills/src:$p/core/mdp/agent/actuators/moteus_servo/src:$p/dev/bam_fivebar:$p/dev/bam_rack_twin:$p/core/mdp/agent/actor/trajectory_generation/five_bar_kin_dyn/src:$p/dev/bam_fb_test_rig:$p/dev/bam_cad_descriptions:$t/robot_msgs/src:$t/robot_bt/src:$t/robot_models/src:$t/robot_diagnostics/src:$t/dataclass_values/src:$t/robot_probe/src:$t/robot_collision/src:$r/collision_scene_agent:$p/core/mdp/agent/sensors/generic_rgbd_camera/src:$p/core/mdp/agent/sensors/intel_rgbd/src:$r/sim2real/src"
exec "${S4_PYTHON:-/home/bam/bam_ws-recommission-1203/src/deployments/bam_fb_pilot_nov_28_2026/.venv/bin/python}" "$@"
"""


def sim2real_pin() -> str:
    return SIM2REAL_PIN or subprocess.run(["git", "-C", SIM2REAL_REPO, "rev-parse", "HEAD"], check=True, capture_output=True,
                                          text=True).stdout.strip()


def harness() -> Path:
    """The pinned trees, extracted once per pin set (git archive: a peer's checkout never changes under a run)."""
    pins = {**PINS, "sim2real": (SIM2REAL_REPO, sim2real_pin(), ("src",))}
    home = HARNESS / f"{PILOT_PIN[:9]}-{pins['sim2real'][1][:9]}"
    if not (home / "PINS.json").is_file():
        for name, (repo, sha, paths) in pins.items():
            (home / name).mkdir(parents=True, exist_ok=True)
            blob = subprocess.run(["git", "-C", repo, "archive", sha, *paths], check=True, capture_output=True).stdout
            with tarfile.open(fileobj=io.BytesIO(blob)) as tar:
                tar.extractall(home / name)
        (home / "env.sh").write_text(ENV_SH)
        (home / "env.sh").chmod(0o755)
        (home / "PINS.json").write_text(json.dumps({k: {"repo": r, "sha": s, "paths": list(p)} for k, (r, s, p) in pins.items()},
                                                   indent=1))
    return home


def _in_harness(home: Path, *args: str, timeout: float = 1800) -> dict:
    out = subprocess.run([*DEVICE_FREE, str(home / "env.sh"), *args], capture_output=True, text=True, timeout=timeout, cwd="/tmp")
    if out.returncode:
        raise RuntimeError(f"exit {out.returncode}: {out.stderr.strip()[-2000:]}")
    return json.loads(out.stdout.strip().splitlines()[-1])


def allocation(home: Path) -> dict:
    """The five-bar's allocation table as committed at the sim2real pin: {"<unit>/<joint>": mrad}, its source, the claw's why."""
    code = ("import json; from sim2real.cards import servo_gates as g; print(json.dumps({'mrad': {f'{u}/{j}': v for (u, j), v in "
            "g.FIVEBAR_STOP_ALLOCATION_MRAD.items()}, 'lever_m_per_rad': {f'{u}/{j}': v for (u, j), v in "
            "g.FIVEBAR_LEVER_M_PER_RAD.items()}, 'share_mm': {f'{u}/{j}': v for (u, j), v in g.FIVEBAR_TOOL_SHARE_MM.items()}, "
            "'source': g.FIVEBAR_ALLOCATION_SOURCE, 'none': g.FIVEBAR_NO_ALLOCATION}))")
    return _in_harness(home, "-c", code, timeout=120)


def spread_mrad(zeros_deg) -> float | None:
    """sigma (ddof 1) of the homing zeros, mrad; None under 5 homes (sim2real pendulum_acceptance.judge_homing's rule)."""
    zeros = [z for z in zeros_deg if z is not None]
    return 1000.0 * math.radians(statistics.stdev(zeros)) if len(zeros) >= REPEATS else None


def score(rows: list, table: dict, sourced: dict) -> dict:
    """Per joint: each condition's spread against the joint's allocation; nominal's verdict and each control's catch.
    ``sourced``: joint -> the cited source of its repeat-to-repeat noise (None: none). WHY (the roadmap coordinator,
    2026-12-12): a sigma ~ 0 because no noise was modelled is not repeatability; such a joint is not_run, never a pass."""
    joints = {}
    for joint, unit in JOINT_UNIT.items():
        limit = table["mrad"].get(f"{unit}/{joint}")
        entry = {"unit": unit, "allocation_mrad": limit}
        for condition in CONDITIONS:
            homes = [r for r in rows if r["condition"] == condition]
            zeros = [(r.get("frame_error_deg") or {}).get(joint) for r in homes]
            refused = [r["repeat"] for r in homes if r.get("refused") or r.get("status") != "done"]
            sigma = spread_mrad(zeros) if not refused else None
            red = sigma is None or limit is None or sigma > limit
            entry[condition] = {"sigma_mrad": sigma, "zeros_deg": zeros, "homes": len(homes), "not_done": refused,
                                "within": None if sigma is None or limit is None else sigma <= limit, "red": red}
        crashed = [r["repeat"] for r in rows if r["condition"] == "nominal" and r.get("error")]
        noise = sourced.get(joint)
        noise = noise if isinstance(noise, dict) else {"source": noise, "not_run": None}
        entry["noise_source"] = noise.get("source")
        if limit is None or crashed or noise.get("not_run") or not noise.get("source"):
            entry["status"] = "not_run"
            entry["reason"] = ("no allocation of record" if limit is None else
                               f"nominal homes {crashed} crashed in the harness" if crashed else
                               noise.get("not_run") or f"repeatability unmodelled: no sourced noise for {joint}")
        else:
            entry["status"] = "pass" if entry["nominal"]["within"] else "fail"
        joints[joint] = entry
    return joints


def run(stamp: str | None = None) -> Path:
    home = harness()
    table = allocation(home)
    alloc = {key.split("/")[1]: v for key, v in table["mrad"].items()}  # joint -> mrad (the controls' size)
    script = str(HERE / "pilot_m2_controls" / "s4_home.py")
    lever = {"ready": _in_harness(home, script, "lever", timeout=600),
             "pick": _in_harness(home, script, "pick-levers", *PICK_RUNS, timeout=3600)}
    jobs = [(c, k) for c in CONDITIONS for k in range(REPEATS)]
    # WHY a per-home cache and one retry (2026-12-12: a home died with no stderr under memory pressure): each home is a
    # pure function of (pins, allocation, condition, repeat), so a rerun resumes instead of re-flying finished homes
    key = hashlib.sha256(json.dumps(alloc, sort_keys=True).encode() + Path(script).read_bytes()).hexdigest()[:10]
    work = RECEIPTS / "work" / f"{home.name}-{key}"  # the pins, the allocation and the measurer's own source
    work.mkdir(parents=True, exist_ok=True)

    def one(job):
        cached = work / f"{job[0]}-{job[1]}.json"
        if cached.is_file():
            return json.loads(cached.read_text())
        for attempt in (1, 2):
            try:
                row = _in_harness(home, script, "home", job[0], str(job[1]), json.dumps(alloc))
                break
            except RuntimeError as error:
                row = {"condition": job[0], "repeat": job[1], "error": str(error)[-500:], "attempts": attempt}
        if "error" not in row:
            cached.write_text(json.dumps(row))
        return row

    with concurrent.futures.ThreadPoolExecutor(WORKERS) as pool:
        rows = list(pool.map(one, jobs))
    from importlib import util

    spec = util.spec_from_file_location("s4_home", HERE / "pilot_m2_controls" / "s4_home.py")
    module = util.module_from_spec(spec)
    spec.loader.exec_module(module)
    stamp = stamp or dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    measurer = subprocess.run(["git", "-C", str(HERE), "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    dirty = subprocess.run(["git", "-C", str(HERE), "status", "--porcelain", "--", "pilot_m2_s4.py", "pilot_m2_controls/s4_home.py"],
                           capture_output=True, text=True).stdout.strip()
    receipt = {"schema": SCHEMA, "stamp": stamp, "pins": json.loads((home / "PINS.json").read_text()),
               "measured_by": {"driver_moteus": measurer, "dirty": bool(dirty)},
               "recipe": f"bam_dev_pkgs {PILOT_PIN} src/deployments/bam_fb_pilot_nov_28_2026 deployment.home() "
                         "(cold_home.ColdHome) through sim.run_recipe, unchanged",
               "start": module.START, "repeats": REPEATS, "draws": module.DRAWS, "left_out": module.LEFT_OUT,
               "controls": module.CONTROLS, "allocation": table, "lever": lever, "pick_runs": PICK_RUNS,
               "homes": rows, "sourced_noise": module.REPEATABILITY, "epochs": module.EPOCHS,
               "joints": score(rows, table, module.REPEATABILITY)}
    RECEIPTS.mkdir(parents=True, exist_ok=True)
    path = RECEIPTS / f"{stamp}.json"
    path.write_text(json.dumps(receipt, indent=1, default=str))
    return path


def newest_receipt() -> Path | None:
    found = sorted(glob.glob(str(RECEIPTS / "20*.json")))
    return Path(found[-1]) if found else None


def cold_home_reached(path) -> bool:
    """Did every nominal home of the receipt at ``path`` run to its end with every check against the truth passed (the
    recipe done, each define within 0.1 deg of its true stop, READY within 1 deg, no guard, loop closed, cell cleared)?"""
    if path is None:
        return False
    homes = [h for h in json.loads(Path(path).read_text())["homes"] if h["condition"] == "nominal"]
    return len(homes) >= REPEATS and all(h.get("status") == "done" and h.get("checks") and all(c["passed"] for c in h["checks"])
                                         for h in homes)


def answer_from(receipt: dict, drives) -> dict:
    """S4 over ``drives``: fail if any measured joint fails; pass only when every drive passes, none is not_run, and both
    controls are caught on every drive; not_run when a drive has no allocation of record."""
    drives = tuple(drives)
    joints = {j: receipt["joints"][j] for j in drives}
    unmodelled = [e["reason"] for e in joints.values() if e["status"] == "not_run" and e.get("reason")]
    controls = {}
    for condition in CONDITIONS[1:]:
        caught = [j for j in drives if joints[j][condition]["red"] and joints[j]["allocation_mrad"] is not None
                  and joints[j][condition]["sigma_mrad"] is not None]
        controls[condition] = {"drives": caught, "caught": bool(caught) and len(caught) == len(drives),
                               "missed_on": [j for j in drives if j not in caught], "injected": receipt["controls"][condition]}
    statuses = {j: e["status"] for j, e in joints.items()}
    if "fail" in statuses.values():
        status = "fail"
    elif "not_run" in statuses.values():
        status = "not_run"
    elif all(c["caught"] for c in controls.values()):
        status = "pass"
    else:
        status = "fail"  # a check nothing can turn red proves nothing
    worst = receipt["lever"]["pick"]["lever_worst_m_per_rad"]
    evidence = {
        "receipt_schema": receipt["schema"], "receipt_stamp": receipt["stamp"], "recipe": receipt["recipe"],
        "measured_drives": list(drives), "controls": controls,
        "per_joint": {j: {"status": e["status"], "reason": e.get("reason"), "noise_source": e.get("noise_source"),
                          "allocation_mrad": e["allocation_mrad"],
                          "sigma_mrad": e["nominal"]["sigma_mrad"],
                          "tool_sigma_mm_at_worst_pose": None if e["nominal"]["sigma_mrad"] is None or j not in worst
                          else e["nominal"]["sigma_mrad"] * worst[j],
                          "zero_noise_sigma_mrad": e["zero_noise"]["sigma_mrad"],
                          "stop_breaks_allocation_sigma_mrad": e["stop_breaks_allocation"]["sigma_mrad"]}
                      for j, e in joints.items()},
        "allocation_source": receipt["allocation"]["source"], "draws": receipt["draws"], "left_out": receipt["left_out"]}
    reasons = []
    if status == "fail":
        failed = [j for j, s in statuses.items() if s == "fail"]
        reasons.append(f"homing spread over the allocation on {failed}" if failed
                       else f"a control was not caught: {[c for c, v in controls.items() if not v['caught']]}")
    reasons += unmodelled
    if reasons:
        evidence["reason"] = "; ".join(reasons)
    return {"status": status, "evidence": evidence}


def answer(drives) -> dict:
    """S4 over ``drives`` (a slot unit's, or an arm's seven) from the newest receipt; not_run without one."""
    receipt = newest_receipt()
    if receipt is None:
        return {"status": "not_run", "evidence": {"reason": f"no five-bar S4 receipt (tools/pilot_m2_s4.py run) in {RECEIPTS}"}}
    answer_ = answer_from(json.loads(receipt.read_text()), drives)
    answer_["evidence"]["receipt"] = str(receipt)
    return answer_


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="tools/pilot_m2_s4.py", description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="verb", required=True)
    sub.add_parser("run")
    sub.add_parser("answer").add_argument("unit", choices=sorted(UNIT_DRIVES))  # that slot unit's own drives
    args = parser.parse_args(argv)
    if args.verb == "run":
        print(run())
    else:
        print(json.dumps(answer(UNIT_DRIVES[args.unit]), default=str))
    return 0


if __name__ == "__main__":
    sys.exit(main())
