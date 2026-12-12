"""Record the free-joint empty-home evidence of one-dof-test-rack on the firmware twin and judge it with robot_skills' rule.

    /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- \
        /home/bam/robot_skills/.venv/bin/python /home/bam/driver_moteus/tools/record_free_joint_empty_home.py \
        [--out /archive/datasets/bam_rig/rack_2026-12-12/free-joint-empty-home] [--deployment-sha <bam_dev_pkgs sha>]

Runs under robot_skills' python (the judge: ``robot_skills.tasks.acceptance.empty_home``, branch
``claude/free-joint-empty-home`` until it merges); each station's calls are measured by
``python -m driver_moteus.rack_empty_home`` under driver_moteus's own environment (the two-process split of
record_rack_acceptance.py, same reason).

Which stations: the deployment's own declaration, read from bam_dev_pkgs at a pinned sha (``git archive``, never a
worktree path): every joint config/hardware.py files as kind FREE, with the CAN id it declares, and config/homing.py's
``home(joint)``, which must be ``None`` (an empty plan). For each: five nominal calls (must pass S4 and count READY for
R2) and the four must-fail injections (each must fail both).

WHY outside every scored root (dispatcher, 2026-12-12): the gate change is proposed, not approved; a receipt in
``robot_acceptance_twin/`` would be scored by the roadmap. This writes ONE evidence file the M2 rack writer can file
after a merge.
"""

from __future__ import annotations

import argparse
import importlib
import json
import subprocess
import sys
import tempfile
import time
from pathlib import Path

DRIVER = Path(__file__).resolve().parents[1]
PYTHON = DRIVER / ".venv" / "bin" / "python"
BAM_DEV_PKGS = Path("/home/bam/bam_ws/src/dev/bam_dev_pkgs")
DEPLOYMENT_DIR = "src/deployments/one_dof_test_rack"
OUT = Path("/archive/datasets/bam_rig/rack_2026-12-12/free-joint-empty-home")
FAULTS = ("command", "define", "reference", "unreadable")  # = driver_moteus.rack_empty_home.FAULTS


def _git(repo: Path, *args: str) -> str:
    return subprocess.run(["git", "-C", str(repo), *args], check=True, capture_output=True, text=True).stdout.strip()


def declared_free(sha: str, into: Path) -> dict[str, dict]:
    """{joint: {"can_id", "plan_is_none"}} for every kind-FREE joint of the deployment at ``sha``."""
    archive = subprocess.run(["git", "-C", str(BAM_DEV_PKGS), "archive", sha, DEPLOYMENT_DIR], check=True,
                             capture_output=True).stdout
    subprocess.run(["tar", "-x", "-C", str(into)], input=archive, check=True)
    sys.path.insert(0, str(into / DEPLOYMENT_DIR))
    hardware = importlib.import_module("config.hardware")
    homing = importlib.import_module("config.homing")
    return {s.joint: {"can_id": s.can_id, "plan": homing.home(s.joint)} for s in hardware.STATIONS
            if s.kind == hardware.FREE}


def measure(slot: str, can_id: int, fault: str | None) -> dict:
    cmd = [str(PYTHON), "-m", "driver_moteus.rack_empty_home", "calls", slot, "--can-id", str(can_id)]
    if fault:
        cmd += ["--fault", fault]
    out = subprocess.run(cmd, cwd=DRIVER, check=True, capture_output=True, text=True, timeout=600)
    return json.loads(out.stdout.strip().splitlines()[-1])


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, default=OUT)
    parser.add_argument("--deployment-sha", default=None, help="bam_dev_pkgs commit to read the deployment from "
                        "(default: origin/main)")
    args = parser.parse_args()
    sys.path.insert(0, str(DRIVER / "src"))
    from driver_moteus.rack_empty_home import refuse_scored_root

    refuse_scored_root(args.out)
    import robot_skills.tasks.acceptance.empty_home as judge

    sha = args.deployment_sha or _git(BAM_DEV_PKGS, "rev-parse", "origin/main")
    with tempfile.TemporaryDirectory() as tmp:
        free = declared_free(sha, Path(tmp))
    if not free:
        sys.exit(f"bam_dev_pkgs@{sha}: the deployment declares no free joint")

    def judged(slot: str, plan, run: dict) -> dict:
        calls = [judge.EmptyHomeCall(**{k: c[k] for k in ("commands_sent", "defines", "reference_before",
                                                           "reference_after")}) for c in run["calls"]]
        verdict = judge.empty_home_verdict(declared_free=True, plan=plan, calls=calls)
        return {**run, "verdict": verdict,
                "r2_station_ready": judge.station_ready(declared_free=True, homed=False, empty_home=verdict)}

    stations, summary, ok = {}, {}, True
    for slot, declared in sorted(free.items()):
        nominal = judged(slot, declared["plan"], measure(slot, declared["can_id"], None))
        must_fail = {f: judged(slot, declared["plan"], measure(slot, declared["can_id"], f)) for f in FAULTS}
        stations[slot] = {"can_id": declared["can_id"], "declared_free": True,
                          "plan": None if declared["plan"] is None else repr(declared["plan"]),
                          "nominal": nominal, "must_fail": must_fail}
        summary[slot] = {"can_id": declared["can_id"], "S4": nominal["verdict"]["status"],
                         "R2_station_ready": nominal["r2_station_ready"],
                         "must_fail": {f: {"S4": r["verdict"]["status"], "R2_station_ready": r["r2_station_ready"]}
                                       for f, r in must_fail.items()}}
        ok &= nominal["verdict"]["status"] == "pass" and nominal["r2_station_ready"]
        ok &= all(r["verdict"]["status"] == "fail" and not r["r2_station_ready"] for r in must_fail.values())

    judge_file = Path(judge.__file__).resolve()
    record = {
        "schema": "free-joint-empty-home/1", "deployment": "one-dof-test-rack",
        "stamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "status": "proposed gate (robot_skills claude/free-joint-empty-home), NOT scored: not under any acceptance root",
        "judge": {"module": judge.__name__, "file": str(judge_file),
                  "git": _git(judge_file.parent, "rev-parse", "HEAD"),
                  "branch": _git(judge_file.parent, "rev-parse", "--abbrev-ref", "HEAD")},
        "driver": {"git": _git(DRIVER, "rev-parse", "HEAD"), "branch": _git(DRIVER, "rev-parse", "--abbrev-ref", "HEAD"),
                   "dirty": bool(_git(DRIVER, "status", "--porcelain", "--untracked-files=no"))},
        "declaration": {"repo": str(BAM_DEV_PKGS), "sha": sha,
                        "files": [f"{DEPLOYMENT_DIR}/config/hardware.py (kind FREE)",
                                  f"{DEPLOYMENT_DIR}/config/homing.py (home(joint) is None)"]},
        "all_nominal_pass_and_all_must_fail_red": ok, "summary": summary, "stations": stations,
    }
    args.out.mkdir(parents=True, exist_ok=True)
    path = args.out / "empty-home-evidence.json"
    path.write_text(json.dumps(record, indent=1, default=str) + "\n")
    print(json.dumps({"out": str(path), "ok": ok, "summary": summary}))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
