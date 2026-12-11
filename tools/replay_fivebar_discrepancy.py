"""Replay the five-bar record discrepancy (2026-12-10 16:52Z session) through BOTH M1 judges, device-free, with controls.

    ROBOT_ACCEPTANCE=<scratch>/robot_acceptance_twin \
    /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- \
        /home/bam/driver_moteus/.venv/bin/python tools/replay_fivebar_discrepancy.py \
        --session-log <archived pick_loop_full_arm_repick_real_20261210T165233Z.log> --joints <archived joints.json> \
        --board-facts <bam-cell-provisioning release/recorder/board_facts.py> [--rev SHA]

What the arm's own data showed (its session-open configcheck tables; bam-cell-provisioning claude/robot-boards-endpoint):
J2 (CAN 12) runs 657b5c5 and C1 (CAN 13) 6f063a9, the reverse of the records; W1-W3 run servo.max_current_A 4 where the
bam_dev_pkgs record says 2. This injects EXACTLY those changes, alone and together, on top of a record-consistent control:

- (a) the twin judge: driver_moteus.fivebar_acceptance.FiveBarTwinAcceptance, its boards carrying the injected firmware git
  (FirmwareTwinWire firmware_git_hash) and servo.max_current_A (conf set after the record's config-write);
- (b) the service judge: driver_moteus.fivebar_service_path.FiveBarServiceAcceptance fed a FROZEN /api/boards document that
  board_facts.boards_document builds from the archived log head + joints.json (no network: ``fetch`` is a lambda).

The control is the archived answer with those five values set to the record's; ``swapped`` must equal the archived answer on
every field (asserted), so the replay injects nothing the arm did not show. Receipts go under $ROBOT_ACCEPTANCE only, and the
script refuses the real roots. Never opens a bus. The default run never boots Renode.

``--release-identity``: servo.S1 only, on the release-image backend (driver_moteus.fivebar_release.identity_gate: each board
cold-boots its GENUINE release ELF in Renode on one emulated bus, the firmware of record judged against the git the image
reports). Control = every board on the record's image; swapped = J2 on 1.1.2 (657b5c5) and C1 on 1.0.0 (6f063a9), the arm's
16:52Z reading, injected through the backend's own ``S1.image`` fault (it swaps exactly 1.0.0 <-> 1.1.2 on that slot; the
boot evidence's ELF names are asserted). Renode's run dirs and config-page cache go under $ROBOT_ACCEPTANCE (the backend's
/archive defaults are only read, to seed the page cache).
"""

from __future__ import annotations

import argparse
import asyncio
import copy
import hashlib
import importlib.util
import json
import os
import re
import sys
import tempfile
import time
from pathlib import Path
from uuid import UUID

from driver_moteus import fivebar_acceptance as fa
from driver_moteus.fivebar_service_path import FiveBarServiceAcceptance

# The full gits of the two images seen on the arm (the twin wire needs 20 bytes; the arm's table prints the 7-char prefix).
GIT = {"657b5c5": "657b5c5d1fdca6ceddd066752c2ba26f3d0b3629", "6f063a9": fa.OTHER_IMAGE}
FIRMWARE_LIVE = {"j2": "657b5c5", "c1": "6f063a9"}  # what the arm read at its 16:52Z session open
CURRENT_LIVE = {"w1": 4.0, "w2": 4.0, "w3": 4.0}  # servo.max_current_A the arm read
VARIANTS = {"control": (), "firmware_swap": ("firmware",), "wrist_current": ("current",), "swapped": ("firmware", "current")}
# WHY a twin-only control on the twin's own image: the pure-Python twin's S1 checks its git against the port's profile (e158ce7)
# and leaves the firmware of record not_run, so ANY real git on a twin board reads red there; this run shows the rest is green.
TWIN_ONLY = {"control_twin_image": ("twin_image",)}
GATES = ("servo.S1", "servo.S2", "servo.S5", "A1")
REAL_ROOTS = ("/.local/share/robot_acceptance", "/.local/share/robot_acceptance_twin")
SESSION = "20261210T165233Z"
READ_AFTER_S = 600.0  # the frozen answer is read 10 min after the session opened (as the committed fixture)


def _load(path: Path, name: str):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


# --------------------------------------------------------------------------------------------- (b) the service document
def archived_document(board_facts_py: Path, session_log: Path, joints: Path, work: Path) -> dict:
    """The /api/boards answer board_facts builds from the archived log head and joints.json, frozen at session + 600 s."""
    facts = _load(board_facts_py, "board_facts")
    runs = work / "bam_rig_runs"
    runs.mkdir(parents=True, exist_ok=True)
    (runs / session_log.name).write_bytes(session_log.read_bytes()[: facts.HEAD_BYTES])
    session_t = facts.session_time(runs / session_log.name)
    now = session_t + READ_AFTER_S
    document = json.loads(joints.read_text())
    stamp = facts.utc(now - 0.05)  # the arm writes joints.json at ~20 Hz while it holds the bus: restamp, keep the values
    document["boards"] = {can: {**entry, "stamp_utc": stamp} for can, entry in document["boards"].items()}
    restamped = work / "joints.json"
    restamped.write_text(json.dumps(document))
    return facts.boards_document(restamped, runs, now=now)


def service_variant(archived: dict, boards: dict, firmware_of_record: dict, changes: tuple[str, ...]) -> dict:
    """The archived answer with the five discrepant values set to the record's (control), then ``changes`` re-injected."""
    document = copy.deepcopy(archived)
    for joint in FIRMWARE_LIVE:
        git = FIRMWARE_LIVE[joint] if "firmware" in changes else firmware_of_record[joint][:7]
        document["boards"][str(boards[joint].can_id)]["identity"]["firmware_git_prefix"] = git
    for joint in CURRENT_LIVE:
        live = CURRENT_LIVE[joint] if "current" in changes else boards[joint].config_of_record["max_current_A"]
        document["boards"][str(boards[joint].can_id)]["config"]["keys"]["max_current_A"]["live"] = live
    return document


# --------------------------------------------------------------------------------------------- (a) the twin
class InjectedTwin(fa.FiveBarTwinAcceptance):
    """FiveBarTwinAcceptance whose boards run the record's firmware git (control) or the arm's (``firmware``) and, with
    ``current``, servo.max_current_A 4 on W1-W3. Same bus, same gates, same judge; only ``arm()``'s boards differ."""

    def __init__(self, deployment: str, changes: tuple[str, ...], *, rev: str, record_git: dict[str, str]) -> None:
        super().__init__(deployment, rev=rev)
        self.changes, self.record_git = changes, record_git

    def board_git(self, joint: str) -> str:
        if "twin_image" in self.changes:
            from driver_moteus.twin_wire import PORTED_FIRMWARE_REVISION
            return PORTED_FIRMWARE_REVISION
        prefix = FIRMWARE_LIVE[joint] if "firmware" in self.changes and joint in FIRMWARE_LIVE else self.record_git[joint][:7]
        return GIT[prefix]

    def arm(self):
        from robot_models.joint_model import RigidJointModel

        from driver_moteus.config import MoteusConfig
        from driver_moteus.firmware_twin import MoteusServoTwin, VirtualClock
        from driver_moteus.twin_wire import FirmwareTwinWire

        clock, wires, twins = VirtualClock(), [], {}
        for joint, board in self.boards.items():
            twin = MoteusServoTwin(MoteusConfig(), board.can_id, clock=clock, image=board.image, bus_voltage_v=fa.BUS_V,
                                   model=RigidJointModel(**board.plant))
            for name, value in board.config_of_record.items():  # the record's config-write, as the base arm()
                key, tolerance = fa.CONFIG_ROWS[name]
                asyncio.run(twin.conf_set(key, int(value) if tolerance == "exact" else value))
            if "current" in self.changes and joint in CURRENT_LIVE:
                asyncio.run(twin.conf_set("servo.max_current_A", CURRENT_LIVE[joint]))
            wires.append(FirmwareTwinWire(twin, period_s=self.period_s, board_uuid=UUID(board.uuid),
                                          firmware_git_hash=self.board_git(joint)))
            twins[joint] = twin
        return fa.SharedTwinBus(wires, clock), twins


# --------------------------------------------------------------------------------------------- the table
JOINT = re.compile(r"^(?:\[\d+\] )?(j1|j2|c1|w1|w2|w3|claw): (.*)$")


def per_board(answer: dict) -> dict[str, dict]:
    """joint -> {"status": its rows' verdict, "failed": [check names]}; rows naming no joint go under "-"."""
    rows: dict[str, list[dict]] = {}
    for m in answer.get("measurements", []):
        hit = JOINT.match(m["name"])
        rows.setdefault(hit.group(1) if hit else "-", []).append({**m, "check": hit.group(2) if hit else m["name"]})
    out = {}
    for joint, ms in rows.items():
        out[joint] = {"status": fa._status(ms), "failed": sorted({m["check"] for m in ms if m["outcome"] == "fail"}),
                      "not_run": sorted({m["check"] for m in ms if m["outcome"] == "not_run"})}
    return out


SWAP_IMAGE = {"j2": "657b5c5", "c1": "6f063a9"}  # the arm's reading; the record says the reverse


def release_identity(rev: str, out: Path) -> int:
    """servo.S1 on the release-image backend, control vs swapped; receipts under ``out``."""
    import shutil

    from driver_moteus import rack_release_image as release

    seed, pages = release.PAGES, out / "config-pages"
    pages.mkdir(parents=True, exist_ok=True)
    for cached in list(seed.glob("*.bin")) + list(seed.glob("*.json")) if seed.is_dir() else ():
        shutil.copy2(cached, pages / cached.name)  # read-only seed: identical inputs -> identical page (keyed by sha)
    release.PAGES, release.RUNS = pages, out / "runs"
    result = {"schema": "driver_moteus/fivebar-discrepancy-replay-release/1", "rev": rev, "runs": {}}
    for variant, faults in (("control", ()), ("swapped", tuple(f"{j}.S1.image" for j in SWAP_IMAGE))):
        began = time.time()
        driver = fa.FiveBarTwinAcceptance("bam-fb-arm", faults=faults, rev=rev, backend="release")
        answer = driver.run_gate("servo.S1")
        (out / f"release_{variant}_servo.S1.json").write_text(json.dumps(answer, indent=1, default=str))
        boots = answer.get("evidence", {}).get("boots", {})
        images = {slot: Path(boot["elf"]).name for slot, boot in boots.items()}
        if variant == "swapped" and boots:
            for joint, git in SWAP_IMAGE.items():
                assert f"+g{git}" in images[joint], f"{joint} booted {images[joint]}, not {git}"
        result["bam_dev_pkgs"] = driver.commit
        result["runs"][variant] = {"status": answer["status"], "seconds": round(time.time() - began, 1), "images": images,
                                   "reason": answer.get("evidence", {}).get("reason"),
                                   "error": answer.get("evidence", {}).get("error"), "boards": per_board(answer),
                                   "rows": [{k: m.get(k) for k in ("name", "value", "outcome")}
                                            for m in answer.get("measurements", [])]}
        print(f"release  {variant:<8} servo.S1  {answer['status']}  ({result['runs'][variant]['seconds']} s)", flush=True)
    (out / "summary_release.json").write_text(json.dumps(result, indent=1, default=str))
    runs = result["runs"]
    print(json.dumps({v: {j: b["failed"] for j, b in r["boards"].items()} for v, r in runs.items()}, indent=1))
    print(f"receipts: {out}")
    ok = runs["control"]["status"] != "fail" and runs["swapped"]["status"] == "fail"
    print(f"release control no fail: {runs['control']['status'] != 'fail'}; swapped red: {runs['swapped']['status'] == 'fail'}")
    return 0 if ok else 1


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--session-log", type=Path)
    parser.add_argument("--joints", type=Path)
    parser.add_argument("--board-facts", type=Path)
    parser.add_argument("--rev", default=fa.REV, help="bam_dev_pkgs revision of the folder + records (pin a sha)")
    parser.add_argument("--gate", action="append", choices=GATES)
    parser.add_argument("--release-identity", action="store_true", help="servo.S1 on the Renode release images only")
    args = parser.parse_args()
    root = os.environ.get("ROBOT_ACCEPTANCE", "")
    if not root or any(root.rstrip("/").endswith(real) for real in REAL_ROOTS) or "/.local/share/" in root:
        sys.exit(f"ROBOT_ACCEPTANCE={root!r}: set it to a scratch dir; the real roots are refused")
    gates = tuple(args.gate or GATES)
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    out = Path(root) / "fivebar-discrepancy-replay" / stamp
    out.mkdir(parents=True, exist_ok=True)
    if args.release_identity:
        return release_identity(args.rev, out)
    if not (args.session_log and args.joints and args.board_facts):
        sys.exit("--session-log, --joints and --board-facts are needed (all but --release-identity)")

    probe = FiveBarServiceAcceptance("bam-fb-arm", fetch=lambda _u: {}, rev=args.rev)
    boards, record_git, commit = probe.boards, probe.firmware_of_record, probe.commit
    archived = archived_document(args.board_facts, args.session_log, args.joints, Path(tempfile.mkdtemp(dir=out)))
    (out / "api_boards_archived.json").write_text(json.dumps(archived, indent=1, default=str))

    # The replay injects nothing the arm did not show: swapped == archived on every field, control differs only in the five.
    swapped = service_variant(archived, boards, record_git, VARIANTS["swapped"])
    assert swapped == archived, "the injected values are not the archived ones"
    result = {"schema": "driver_moteus/fivebar-discrepancy-replay/1", "stamp_utc": stamp, "bam_dev_pkgs": commit, "rev": args.rev,
              "inputs": {"session_log": str(args.session_log), "session_log_sha256": _sha(args.session_log),
                         "session_stamp": SESSION, "joints": str(args.joints), "joints_sha256": _sha(args.joints),
                         "joints_stamp_utc": json.loads(args.joints.read_text()).get("stamp_utc"),
                         "board_facts": str(args.board_facts), "board_facts_sha256": _sha(args.board_facts),
                         "document_time_utc": archived["time_utc"]},
              "record": {j: {"can_id": b.can_id, "uuid": b.uuid, "firmware_git": record_git[j],
                             "folder_firmware": b.firmware, "max_current_A": b.config_of_record.get("max_current_A"),
                             **b.sources} for j, b in boards.items()},
              "uuid_in_archived_data": {j: archived["boards"][str(b.can_id)]["identity"]["uuid"] for j, b in boards.items()},
              "runs": {}}

    for variant, changes in {**VARIANTS, **TWIN_ONLY}.items():
        document = service_variant(archived, boards, record_git, tuple(c for c in changes if c != "twin_image"))
        (out / f"api_boards_{variant}.json").write_text(json.dumps(document, indent=1, default=str))
        service = FiveBarServiceAcceptance("bam-fb-arm", fetch=lambda _u, d=document: copy.deepcopy(d), rev=args.rev,
                                           now=lambda d=document: d["time"], sleep=lambda _s: None)
        twin = InjectedTwin("bam-fb-arm", changes, rev=args.rev, record_git=record_git)
        for path, judge in ((("service", service),) if variant not in TWIN_ONLY else ()) + (("twin", twin),):
            for gate in gates:
                answer = judge.run_gate(gate)
                (out / f"{path}_{variant}_{gate}.json").write_text(json.dumps(answer, indent=1, default=str))
                result["runs"].setdefault(path, {}).setdefault(variant, {})[gate] = {
                    "status": answer["status"], "boards": per_board(answer), "error": answer.get("evidence", {}).get("error")}
                print(f"{path:<8} {variant:<14} {gate:<9} {answer['status']}", flush=True)

    (out / "summary.json").write_text(json.dumps(result, indent=1, default=str))
    print(f"receipts: {out}")
    runs = result["runs"]
    # The controls: the record-consistent run has no failing gate (on the twin, its own image: see TWIN_ONLY's WHY) and the
    # swapped run fails on both paths. A change is caught only where its red is absent from the same path's control.
    control_ok = (all(runs["service"]["control"][g]["status"] != "fail" for g in gates)
                  and all(runs["twin"]["control_twin_image"][g]["status"] != "fail" for g in gates))
    swapped_red = all(any(runs[p]["swapped"][g]["status"] == "fail" for g in gates) for p in ("service", "twin"))
    caught = {}
    for path in ("service", "twin"):
        for variant in ("firmware_swap", "wrist_current"):
            for gate in gates:
                for joint, board in runs[path][variant][gate]["boards"].items():
                    base = set(runs[path]["control"][gate]["boards"].get(joint, {}).get("failed", []))
                    new = sorted(set(board["failed"]) - base)
                    if new:
                        caught.setdefault(path, {}).setdefault(variant, []).append(f"{gate} {joint}: {', '.join(new)}")
    result["caught_beyond_control"] = caught
    (out / "summary.json").write_text(json.dumps(result, indent=1, default=str))
    print(json.dumps(caught, indent=1))
    print(f"control (service; twin on its own image) no fail: {control_ok}; swapped red on both paths: {swapped_red}")
    return 0 if control_ok and swapped_red else 1


if __name__ == "__main__":
    sys.exit(main())
