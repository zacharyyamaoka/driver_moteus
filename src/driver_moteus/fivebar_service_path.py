"""Five-bar Milestone 1 gates on the REAL arm through the cell service's read-only board facts (``GET /api/boards``), never the bus.

    from driver_moteus.fivebar_service_path import FiveBarServiceAcceptance
    arm = FiveBarServiceAcceptance("bam-fb-arm")                                 # GET http://192.168.1.67/api/boards
    arm.run_gate("servo.S2")                                                     # {"status", "measurements", "evidence", ...}
    FiveBarServiceAcceptance("bam-fb-arm", response="recorded.json").run_gate("servo.S1")   # a recorded answer, no network

    python -m driver_moteus.fivebar_service_path gate bam-fb-arm servo.S1 [--url URL | --response FILE]

The read-only mode of :mod:`driver_moteus.fivebar_acceptance`: the SAME boards of record (``read_arm``: the bam_fb_v2 folder + the
board records at bam_dev_pkgs origin/main), the same config rows and tolerances (``rack_acceptance.CONFIG_ROWS``, ``_close_enough``)
and the same measurement and status rules (``acceptance.measurement``, ``_status``); only the readings come from the service instead
of the twin's bus. It never opens an adapter and never sends a frame: the cell's robot service owns fdcanusb 0607623A while it runs
(Zach, 2026-12-11: leave the running service alone, use only its documented read-only observations).

What the service reports (bam-cell-provisioning release/recorder/board_facts.py, schema bam-cell/boards/1): per CAN id the identity
(firmware git prefix, read at each session's open), the config the arm read with ``conf get`` at that open, and health from the arm's
own ~20 Hz replies (fault, mode, voltage, temperature), each with its sample time. What it cannot show, so never a pass here:

- **uuid** - the arm's path does not read it yet (``identity.uuid`` null): S1's uuid row and A1's uuid rows are not_run (partial).
- **a free CAN id stays silent** (S1) and **lost replies / refused commands** (S5): only a bus owner sees those: not_run.
- **S3** (sign under motion): read-only never moves: not_run.

The firmware of record here is the board record's current ``firmware_history`` git (the entry with no ``until_utc``), the unit the
service reports; the folder's ``identity.firmware`` is a version string and is shown beside it, not judged.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
import urllib.request
from collections.abc import Callable, Mapping
from pathlib import Path
from typing import Any

from .acceptance import HARD_FAULT_MODES, LIMIT_CODES, measurement
from .fivebar_acceptance import (
    DEPLOYMENTS, GATE_IDS, RECORDS, REV, ArmBoard, RecordMissing, _close_enough, _snapshot, _status, read_arm,
)
from .rack_acceptance import CONFIG_ROWS

DEFAULT_URL = "http://192.168.1.67/api/boards"  # the cell's status page (cell-3lf70284); :8077/boards.json is the same document
SCHEMA = "bam-cell/boards/1"
FETCH_TIMEOUT_S = 5.0
# WHY these ages: health is the arm's ~20 Hz tick replies (the service calls them stale after 5 s); identity and config are read once
# per session open, and the arm opens a session every few minutes while it picks, so a day-old read means nobody has looked since.
HEALTH_MAX_AGE_S = 5.0
OPEN_READ_MAX_AGE_S = 24 * 3600.0
NOT_OBSERVABLE = "not observable read-only: only the bus owner sees it"


def fetch_json(url: str, timeout_s: float = FETCH_TIMEOUT_S) -> dict:
    """One GET of the service's document (JSON). Read-only: no other verb is ever sent."""
    request = urllib.request.Request(url, method="GET", headers={"Accept": "application/json"})
    with urllib.request.urlopen(request, timeout=timeout_s) as answer:
        return json.load(answer)


def record_firmware_git(deployment: str, boards: Mapping[str, ArmBoard], rev: str = REV) -> dict[str, str | None]:
    """joint -> the board record's current firmware git (firmware_history's open entry), None when the record has none or several."""
    _, root = _snapshot(rev)
    components = [c for path in RECORDS for c in json.loads((Path(root) / path).read_text()).get("components", [])]
    out: dict[str, str | None] = {}
    for joint, board in boards.items():
        found = [c for c in components if c.get("can_id") == board.can_id and c.get("adapter_serial") == board.adapter_serial
                 and str(c.get("controller_uuid_full") or "") == board.uuid]
        current = [e["git"] for c in found for e in c.get("firmware_history", []) if e.get("git") and not e.get("until_utc")]
        out[joint] = current[0] if len(current) == 1 else None
    return out


def _number(value: Any) -> float | None:
    """A served config value: a finite number, or "nan" (the service's spelling of an unbounded limit) -> nan; else None (unread)."""
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)):
        return float(value)
    if isinstance(value, str) and value.strip().lower() == "nan":
        return math.nan
    return None


class FiveBarServiceAcceptance:
    """robot_skills acceptance driver for a five-bar deployment's REAL boards, read-only through the cell service."""

    acceptance_mode = "service"
    motion_refused = "read-only service path: it never commands a board (S3 and the warm-up need the bus owner)"

    def __init__(self, deployment: str, *, url: str = DEFAULT_URL, response: str | Path | None = None,
                 fetch: Callable[[str], dict] | None = None, rev: str = REV, samples: int = 3, interval_s: float = 1.0,
                 open_read_max_age_s: float = OPEN_READ_MAX_AGE_S, now: Callable[[], float] = time.time,
                 sleep: Callable[[float], None] = time.sleep) -> None:
        self.deployment, self.url, self.rev = deployment, url, rev
        self.boards, self.commit = read_arm(deployment, rev)
        self.firmware_of_record = record_firmware_git(deployment, self.boards, rev)
        if response is not None:
            path = Path(response)
            self.url = f"file://{path}"
            fetch = lambda _url: json.loads(path.read_text())  # noqa: E731 - a recorded answer: no network at all
        self._fetch = fetch or fetch_json
        self.samples, self.interval_s = max(1, int(samples)), float(interval_s)
        self.open_read_max_age_s = float(open_read_max_age_s)
        self._now, self._sleep = now, sleep
        self._clock_s = 0.0

    # ------------------------------------------------------------------ the service's document
    def read(self) -> dict:
        document = self._fetch(self.url)
        if not isinstance(document, dict):
            raise ValueError(f"{self.url} answered {type(document).__name__}, not a JSON object")
        if document.get("schema") != SCHEMA:
            raise ValueError(f"{self.url} answered schema {document.get('schema')!r}, not {SCHEMA!r}")
        return document

    def _fresh_rows(self, document: dict) -> list[dict]:
        """The whole answer is usable: the service says it is not stale (some board live, its copy refreshed)."""
        reason = document.get("stale_reason") or ("no board live" if document.get("stale") else "")
        return [measurement("service: boards live (not stale)", document.get("boards_live"), "",
                            outcome="fail" if document.get("stale") or not document.get("available", True) else "pass")
                | ({"reason": reason} if reason else {})]

    def _board(self, document: dict, board: ArmBoard) -> dict | None:
        entry = (document.get("boards") or {}).get(str(board.can_id))
        return entry if isinstance(entry, dict) else None

    def _age_ok(self, part: Mapping[str, Any] | None, max_age_s: float) -> tuple[float | None, bool]:
        if not part or part.get("sample_time") is None:
            return None, False
        age = round(self._now() - float(part["sample_time"]), 3)
        return age, age <= max_age_s

    def _evidence(self, document: dict | None, **extra: Any) -> dict:
        return {"backend": "read-only HTTP GET of the cell service's board facts (no adapter opened, no frame sent)",
                "url": self.url, "deployment": self.deployment,
                "facts": f"bam_dev_pkgs {self.commit} ({self.rev}): read_arm (folder + records)",
                "service_time_utc": (document or {}).get("time_utc"), "service_sources": (document or {}).get("sources"),
                "service_not_read": (document or {}).get("not_read"),
                "boards": {j: {"can_id": b.can_id, "uuid": b.uuid, "firmware_git_of_record": self.firmware_of_record.get(j),
                               "firmware_version_of_folder": b.firmware, **b.sources} for j, b in self.boards.items()},
                **extra}

    # ------------------------------------------------------------------ robot_skills' driver protocol
    def run_gate(self, gate_id: str) -> dict:
        began = time.perf_counter()
        gates = {"servo.S1": self._gate_S1, "servo.S2": self._gate_S2, "A1": self._gate_A1, "servo.S3": self._gate_S3,
                 "servo.S5": self._gate_S5}
        if gate_id not in gates:
            return {"status": "not_run", "evidence": {"reason": f"{gate_id} is not a Five-bar M1 gate ({GATE_IDS})"}}
        try:
            answer = gates[gate_id]()
        except RecordMissing as missing:
            answer = {"status": "not_run", "evidence": {"reason": str(missing)}}
        except Exception as error:  # noqa: BLE001 - an unreachable or malformed service is a failed gate, with its reason
            answer = {"status": "fail", "measurements": [measurement("service answered", None, "", outcome="fail")],
                      "evidence": self._evidence(None, error=f"{type(error).__name__}: {error}")}
        answer.setdefault("duration_s", round(time.perf_counter() - began, 4))
        return answer

    def unit(self) -> dict:
        return {"firmware": None, "config_hash": None, "station": f"{self.deployment} (service, read-only)", "serial": None}

    def clock_s(self) -> float:
        return self._clock_s

    def home(self) -> bool:
        return False  # read-only: never moves

    def calibrate(self) -> bool:
        return False

    def execute_joint_trajectory(self, name: str, time_factor: float) -> dict:
        return {"ok": False, "reason": self.motion_refused}

    # ------------------------------------------------------------------ the gates
    def _gate_S1(self) -> dict:
        """Every board of record is reported on its CAN id and answering; its uuid and firmware are those of record."""
        document = self.read()
        measurements, seen = self._fresh_rows(document), {}
        for joint, board in self.boards.items():
            entry = self._board(document, board)
            identity = (entry or {}).get("identity") or {}
            health = (entry or {}).get("health") or {}
            age, fresh = self._age_ok(identity, self.open_read_max_age_s)
            uuid = str(identity.get("uuid") or "").lower()
            git = str(identity.get("firmware_git_prefix") or "").lower()
            wanted = (self.firmware_of_record.get(joint) or "").lower()
            measurements += [
                measurement(f"{joint}: CAN {board.can_id} reported by the service", 1 if entry else 0, "", 1, 1),
                measurement(f"{joint}: CAN {board.can_id} answering (health age s)", health.get("age_s"), "s", None,
                            HEALTH_MAX_AGE_S, outcome=None if entry and not health.get("stale") else "fail"),
                measurement(f"{joint}: replies to a free CAN id", None, "", outcome="not_run"),
                measurement(f"{joint}: uuid vs record {board.uuid[:8]}", uuid or None, "",
                            outcome="not_run" if entry and identity.get("uuid") is None and "uuid" in identity.get("not_read", ())
                            else "pass" if uuid and (uuid == board.uuid.lower() or board.uuid.lower().startswith(uuid))
                            else "fail"),
                measurement(f"{joint}: firmware vs record {wanted or 'none on record'}", git or None, "",
                            outcome="pass" if git and wanted and (git.startswith(wanted) or wanted.startswith(git)) else "fail"),
                measurement(f"{joint}: identity read age", age, "s", None, self.open_read_max_age_s, outcome=None if fresh else "fail"),
            ]
            seen[joint] = {"reported": bool(entry), "uuid": uuid or None, "firmware_git_prefix": git or None, "identity_age_s": age,
                           "identity_source": identity.get("source")}
        status = _status(measurements)
        evidence = self._evidence(document, seen=seen)
        if status == "partial":
            evidence["reason"] = ("every board reported on its CAN id with its firmware of record; the uuid is not read on the "
                                  "service path yet and a free CAN id's silence is " + NOT_OBSERVABLE)
        return {"status": status, "measurements": measurements, "evidence": evidence}

    def _config_rows(self, document: dict, joint: str, board: ArmBoard) -> tuple[list[dict], dict]:
        entry = self._board(document, board)
        config = (entry or {}).get("config")
        age, fresh = self._age_ok(config, self.open_read_max_age_s)
        rows = [measurement(f"{joint}: config read age (session open)", age, "s", None, self.open_read_max_age_s,
                            outcome=None if config and fresh else "fail")]
        diff: dict = {}
        keys = (config or {}).get("keys") or {}
        for name, (key, tolerance) in CONFIG_ROWS.items():
            served = keys.get(name)
            live = _number((served or {}).get("live"))
            reading = None if served is None else served.get("live")
            if name not in board.config_of_record:
                rows.append(measurement(f"{joint}: {key}", reading, "", outcome="not_run"))
                continue
            want = board.config_of_record[name]
            unbounded = name in ("position_min", "position_max") and math.isnan(want)
            ok = live is not None and (math.isnan(live) if unbounded else _close_enough(want, live, tolerance))
            limit = want if math.isfinite(want) else None
            rows.append(measurement(f"{joint}: {key}", reading, "", limit, limit, outcome="pass" if ok else "fail"))
            if not ok:
                diff[key] = {"record": "unbounded" if unbounded else want, "live": reading, "tolerance": tolerance}
        return rows, diff

    def _gate_S2(self) -> dict:
        """Every board's config (the arm's conf get at its last session open) equals the record's: config-check's 16 keys."""
        document = self.read()
        measurements, diffs = self._fresh_rows(document), {}
        for joint, board in self.boards.items():
            rows, diff = self._config_rows(document, joint, board)
            measurements += rows
            if diff:
                diffs[joint] = diff
        undeclared = {j: sorted(set(CONFIG_ROWS) - set(b.config_of_record)) for j, b in self.boards.items()
                      if set(CONFIG_ROWS) - set(b.config_of_record)}
        status = _status(measurements)
        evidence = self._evidence(document, diff=diffs, keys_not_declared=undeclared,
                                  scope="config-check's 16 keys per board as the arm read them at its last session open")
        if status == "partial":
            evidence["reason"] = f"the records do not declare: {undeclared}"
        return {"status": status, "measurements": measurements, "evidence": evidence}

    def _gate_A1(self) -> dict:
        """Every board on its bus id with the config of record: its uuid on its CAN id (not read yet: not_run) and no config diff."""
        document = self.read()
        measurements, diffs = self._fresh_rows(document), {}
        for joint, board in self.boards.items():
            identity = ((self._board(document, board) or {}).get("identity")) or {}
            uuid = str(identity.get("uuid") or "").lower()
            measurements.append(measurement(
                f"{joint}: CAN {board.can_id} answers uuid {board.uuid[:8]}", uuid or None, "",
                outcome="not_run" if identity and identity.get("uuid") is None else
                "pass" if uuid and board.uuid.lower().startswith(uuid) else "fail"))
        for joint, board in self.boards.items():
            rows, diff = self._config_rows(document, joint, board)
            failed = [r for r in rows if r["outcome"] == "fail"]
            undeclared = [r for r in rows if r["outcome"] == "not_run"]
            measurements.append(measurement(f"{joint}: config diff empty", len(failed), "", 0, 0,
                                            outcome="fail" if failed else "not_run" if undeclared else "pass"))
            if diff:
                diffs[joint] = diff
        status = _status(measurements)
        evidence = self._evidence(document, diff=diffs)
        if status == "partial":
            evidence["reason"] = "no config diff on any board; the uuid on each CAN id is not read on the service path yet"
        return {"status": status, "measurements": measurements, "evidence": evidence}

    def _gate_S3(self) -> dict:
        return {"status": "not_run", "measurements": [], "evidence": {"reason": f"S3 moves each board: {self.motion_refused}"}}

    def _gate_S5(self) -> dict:
        """Diagnostics stay clean over ``samples`` reads ``interval_s`` apart: every board fresh, no fault outside the limiter flags
        (96-105), no fault mode (1 / 11), bus voltage within its board's servo.max_voltage."""
        measurements, seen, document = [], {}, {}
        for index in range(self.samples):
            if index:
                self._sleep(self.interval_s)
            document = self.read()
            measurements += [row | {"name": f"[{index}] {row['name']}"} for row in self._fresh_rows(document)]
            for joint, board in self.boards.items():
                health = (self._board(document, board) or {}).get("health") or {}
                fault, mode, volts = health.get("fault"), health.get("mode"), health.get("voltage")
                fresh = bool(health) and not health.get("stale")
                hard = fault is None or (int(fault) != 0 and int(fault) not in LIMIT_CODES)
                measurements += [
                    measurement(f"[{index}] {joint}: health age", health.get("age_s"), "s", None, HEALTH_MAX_AGE_S,
                                outcome=None if fresh else "fail"),
                    measurement(f"[{index}] {joint}: board fault", fault, "", outcome="fail" if hard else "pass"),
                    measurement(f"[{index}] {joint}: fault mode", mode, "",
                                outcome="fail" if mode is None or mode in HARD_FAULT_MODES else "pass"),
                    measurement(f"[{index}] {joint}: bus voltage", volts, "V", None, board.max_voltage),
                ]
                seen.setdefault(joint, []).append({"fault": fault, "mode": mode, "voltage": volts, "temp_c": health.get("temp_c"),
                                                   "age_s": health.get("age_s")})
        for joint in self.boards:
            measurements += [measurement(f"{joint}: lost replies", None, "", outcome="not_run"),
                             measurement(f"{joint}: refused commands", None, "", outcome="not_run")]
        status = _status(measurements)
        evidence = self._evidence(document, per_joint=seen, samples=self.samples, interval_s=self.interval_s,
                                  rule="a fault code outside 96-105, mode 1/11, a stale reading or a voltage over max_voltage fails")
        if status == "partial":
            evidence["reason"] = f"every reading clean; lost replies and refused commands are {NOT_OBSERVABLE}"
        return {"status": status, "measurements": measurements, "evidence": evidence}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m driver_moteus.fivebar_service_path", description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="verb", required=True)
    one = sub.add_parser("gate", help="run one gate read-only against the cell service, print one JSON line")
    one.add_argument("deployment", choices=DEPLOYMENTS)
    one.add_argument("gate")
    source = one.add_mutually_exclusive_group()
    source.add_argument("--url", default=DEFAULT_URL)
    source.add_argument("--response", type=Path, help="a recorded /api/boards answer (no network)")
    one.add_argument("--samples", type=int, default=3)
    args = parser.parse_args(argv)
    driver = FiveBarServiceAcceptance(args.deployment, url=args.url, response=args.response, samples=args.samples)
    print(json.dumps(driver.run_gate(args.gate), default=str))
    return 0


if __name__ == "__main__":
    sys.exit(main())
