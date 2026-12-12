"""Five-bar Milestone 1 ("Connected") on the firmware twin for bam-fb-arm and fivebar-bench: the arm's servo.S1, servo.S2,
servo.S3, servo.S5 and A1, every board of the deployment on ONE simulated CAN-FD bus, each gate measured on every board.

    from driver_moteus.fivebar_acceptance import FiveBarTwinAcceptance
    arm = FiveBarTwinAcceptance("bam-fb-arm")                     # 7 boards of record (CAN 11-17) on fdcanusb 0607623A
    arm.run_gate("servo.S3")                                       # {"status", "measurements", "evidence", ...}
    FiveBarTwinAcceptance("bam-fb-arm", faults=("j2.S3",)).run_gate("servo.S3")   # its control: J2's motor reversed

    python -m driver_moteus.fivebar_acceptance gate bam-fb-arm servo.S1 --backend release
    python -m driver_moteus.fivebar_acceptance gate bam-fb-arm servo.S2 [--fault j2.S2]
    python -m driver_moteus.fivebar_acceptance controls fivebar-bench [--out FILE]   # every gate nominal + every fault
    python -m driver_moteus.fivebar_acceptance gate bam-fb-arm A5     # M3: read from sim2real's newest A5 receipt

Five-bar M3's A5 (speed ladder) and A6 (claw cycles) are not measured here: ``receipt_gate`` reads sim2real's versioned
simulation receipts (``~/.local/share/sim2real/fivebar-a5|a6/<deployment>-<sha12>.json``), checks their own hashes and
copies their verdict; missing or tampered reads not_run.

``tools/record_fivebar_acceptance.py`` hands this to robot_skills' arm tree (``servo`` is the arm's in-place child, so
``servo.S1`` is ONE gate over every joint: it fails when any board fails, is partial when any board is).

Where each fact comes from (WHY, the parts M1 owner 2026-12-10: "take facts from that folder, not the older record: the
J2/C1 uuids changed in the 11-22 CAN 12/13 board swap"):

- **The folder** ``bam_robot_descriptions/hardware/bam_fb_v2`` at bam_dev_pkgs ``origin/main`` (read with ``git archive``,
  its hwc lock verified by ``load_hardware_folder``): which joints, CAN ids, adapter, board part (-> twin image), sign,
  cap_nm, period_s, uuid prefix and firmware of record.
- **The board records** ``bam_rack_twin/records/{fivebar-bench,bam-fb-arm}/deployment.json`` (same commit): the full uuid
  and the 16 config-check keys (``rack_acceptance.CONFIG_ROWS``) of the component whose CAN id, adapter and uuid prefix
  match the folder's joint. A joint with no such component is ``RecordMissing`` -> the gate is not_run, never pass.
- **Inventory per deployment**: bam-fb-arm is the whole bam_fb_v2 arm (seven joints); fivebar-bench is the joints its own
  record lists (CAN 11, 12, 13, 17: J1, J2, C1 and the claw). Nothing else is invented.

What is the twin's, not the record's (``twin_only`` in every evidence): the firmware (a port of moteus e158ce7, so S1's
firmware-of-record row is not_run and S1 reads ``partial``, as on the rack), each joint's plant (round numbers from
bam_fb_v2_command_check.TWIN that rehearse the code path, never a fit: M1 judges comms and sign, not dynamics), the bus
voltage (36 V, the arm's supply), and the closed chain (J2 and C1 are separate joints here; the five-bar coupling is not
modelled). S3 compares each board's encoder delta with its plant's own delta against the record's output_sign (J2 +1, the other six
-1: both configurations in every run); the description's sign (J2 = -1) is the host's map from board to joint and is
reported, not judged, on a one-joint plant.

It reuses the rack harness through its public names only (``SharedTwinBus``, ``CONFIG_ROWS``) and acceptance's helpers; it
never touches rack_acceptance's slots, record or receipts.
"""

from __future__ import annotations

import argparse
import asyncio
import hashlib
import io
import json
import math
import os
import subprocess
import sys
import tarfile
import tempfile
import time
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from datetime import datetime, timezone
from functools import lru_cache
from pathlib import Path
from typing import Any
from uuid import UUID

import numpy as np

from .acceptance import (
    BOARD_MAX_BUS_V, DEG, HARD_FAULT_MODES, LIMIT_CODES, MOVED_DEG, ReversedMotor, measurement, rotor_position_rad,
    twin_firmware_profile,
)
from .rack_acceptance import CONFIG_ROWS, SharedTwinBus

BAM_DEV_PKGS = Path("/home/bam/bam_ws/src/dev/bam_dev_pkgs")
REV = "origin/main"
FOLDER = "src/core/bam_robot_descriptions/hardware/bam_fb_v2"
RECORDS = ("src/dev/bam_rack_twin/records/fivebar-bench/deployment.json",
           "src/dev/bam_rack_twin/records/bam-fb-arm/deployment.json")
DEPLOYMENTS = ("bam-fb-arm", "fivebar-bench")
JOINTS = ("j1", "j2", "c1", "w1", "w2", "w3", "claw")
GATE_IDS = ("servo.S1", "servo.S2", "A1", "servo.S3", "servo.S5")
TWIN_IMAGE = {"mjbots-moteus-r4-11": "r4.11", "mjbots-moteus-c1": "c1"}  # = bam_fb_v2_read_only_check.TWIN_IMAGE
# WHY these plants: bam_fb_v2_command_check.TWIN (bam_dev_pkgs 20202ff94), "round numbers that rehearse the path ... never
# a fit". M1 is identity, sign and health on nominal values; the fitted plants are M2's (sim2real).
JMC_PLANT = {"inertia_kg_m2": 0.2, "damping_nm_s_rad": 0.05, "gravity_nm": 3.0}
GIM_PLANT = {"inertia_kg_m2": 0.005, "damping_nm_s_rad": 0.005, "gravity_nm": 0.1}
BUS_V = 36.0  # bam_fb_v2_command_check VOLTAGE_WINDOW_V's WHY: the arm's 36 V supply
# WHY J2 <-> C1 for A1's fault: it is the real mistake of 2026-11-22 ("I put them on the wrong way", records' can12 note)
SWAP = ("j2", "c1")

FAULTS = {
    "S1": "the joint's twin board answers on another CAN id (the next id no board on the bus uses)",
    "S1.image": "the joint's twin board runs another image (git telemetry reports moteus 1.0.0's build 6f063a9 vs the "
                "twin's profile)",
    "S1.uuid": "another board in the joint: the next joint's board of record (its uuid) answers on this CAN id",
    "S2": "servo.pid_position.kp x1.5 on the joint's twin board",
    "S3": "the joint's motor turns it backwards (plant torque and encoder both negated)",
    "S5": "the shared supply steps above the joint board's servo.max_voltage mid-run (the firmware faults)",
    "A1": "J2's and C1's boards answer on each other's CAN ids (the 2026-11-22 reassembly mistake)",
}
OTHER_IMAGE = "6f063a90a97012dc9f6ccc420390c5a6cc55fac7"


class RecordMissing(LookupError):
    """A value the gates need is not in the folder or the records: not_run, never pass."""


@dataclass(frozen=True)
class ArmBoard:
    joint: str
    can_id: int
    adapter_serial: str
    driver_part: str
    image: str
    uuid: str
    firmware: str
    config_of_record: Mapping[str, float]
    output_sign: int
    description_sign: int
    cap_nm: float
    max_voltage: float
    plant: Mapping[str, float]
    sources: Mapping[str, str] = field(default_factory=dict)
    measured_driver: str = ""
    measured_git: str = ""


# ---------------------------------------------------------------------------------------------------------- the record


@lru_cache(maxsize=4)
def _snapshot(rev: str = REV) -> tuple[str, str]:
    """(commit sha, temp dir) holding the folder and the records at ``rev``, extracted read-only with git archive (the
    local checkout may be behind or dirty: a peer's; it is never touched)."""

    sha = subprocess.run(["git", "-C", str(BAM_DEV_PKGS), "rev-parse", rev], check=True, capture_output=True,
                         text=True).stdout.strip()
    blob = subprocess.run(["git", "-C", str(BAM_DEV_PKGS), "archive", "--format=tar", sha, FOLDER, *RECORDS],
                          check=True, capture_output=True).stdout
    out = tempfile.mkdtemp(prefix=f"bam_fb_v2-{sha[:9]}-")
    with tarfile.open(fileobj=io.BytesIO(blob)) as tar:
        tar.extractall(out, filter="data")
    return sha, out


def read_arm(deployment: str, rev: str = REV) -> tuple[dict[str, ArmBoard], str]:
    """The deployment's boards from the folder + records at ``rev``, and the commit read. Raises RecordMissing."""

    from robot_msgs.control.hardware_folder import load_hardware_folder

    if deployment not in DEPLOYMENTS:
        raise RecordMissing(f"{deployment!r} is not a five-bar deployment ({', '.join(DEPLOYMENTS)})")
    sha, root = _snapshot(rev)
    folder = Path(root) / FOLDER
    load_hardware_folder(folder)  # the whole arm against its lock: a stale child is refused
    records = {path: json.loads((Path(root) / path).read_text()) for path in RECORDS}
    bench = records[RECORDS[0]]
    inventory = JOINTS if deployment == "bam-fb-arm" else None
    bench_ids = {int(c["can_id"]) for c in bench.get("components", []) if c.get("can_id") is not None}
    boards: dict[str, ArmBoard] = {}
    for name in JOINTS:
        hw = load_hardware_folder(folder / name).hardware
        spec = hw.components[0]
        if inventory is None and spec.can_id not in bench_ids:
            continue  # fivebar-bench: only the joints its own record lists
        adapter = hw.bus.split(":", 1)[1]
        prefix = str((spec.identity or {}).get("uuid_prefix") or "")
        found = [(path, c) for path, rec in records.items() for c in rec.get("components", [])
                 if c.get("can_id") == spec.can_id and c.get("adapter_serial") == adapter
                 and str(c.get("controller_uuid") or "") == prefix]
        if len(found) != 1:
            raise RecordMissing(f"{name}: {len(found)} record components with CAN {spec.can_id} on {adapter} and uuid "
                                f"{prefix!r} (need exactly one)")
        path, comp = found[0]
        config = comp.get("moteus_config") or {}
        declared = {key: float(config[key]) for key in CONFIG_ROWS if config.get(key) is not None}
        # WHY a missing key is not fatal: it reads not_run in S2/A1 (the gate is then partial), as on the rack; the
        # wrist boards' record (bam-fb-arm can14-16) declares no position_min/max. The uuid, sign and voltage are needed.
        # configcheck._record_config writes an explicitly unbounded servopos limit as JSON null.
        # An absent key has no reading of record and must remain absent.
        for bound in ("position_min", "position_max"):
            if bound in config and config[bound] is None:
                declared[bound] = math.nan
        needed = [k for k in ("output_sign", "max_voltage") if k not in declared]
        if needed or not comp.get("controller_uuid_full"):
            raise RecordMissing(f"{name}: {path} {comp.get('id')} lacks a full uuid or {needed}")
        driver = next(p.part_id for p in spec.parts if p.role == "driver")
        if driver not in TWIN_IMAGE:
            raise RecordMissing(f"{name}: no twin board image for driver part {driver!r}")
        current_images = [entry["git"] for entry in comp.get("firmware_history", [])
                          if entry.get("git") and not entry.get("until_utc")]
        boards[name] = ArmBoard(
            measured_driver=comp.get("driver", ""),
            measured_git=current_images[0] if len(current_images) == 1 else "",
            joint=name, can_id=int(spec.can_id), adapter_serial=adapter, driver_part=driver, image=TWIN_IMAGE[driver],
            uuid=str(comp["controller_uuid_full"]), firmware=str((spec.identity or {}).get("firmware") or "not on record"),
            config_of_record=declared, output_sign=int(declared["output_sign"]), description_sign=int(spec.sign),
            cap_nm=float(hw.settings["cap_nm"]), max_voltage=declared["max_voltage"],
            plant=JMC_PLANT if TWIN_IMAGE[driver] == "r4.11" else GIM_PLANT,
            sources={"record_sha256": hashlib.sha256((Path(root) / path).read_bytes()).hexdigest(),
                     "folder": f"bam_dev_pkgs {sha[:9]}:{FOLDER}/{name}", "record": f"bam_dev_pkgs {sha[:9]}:{path} "
                     f"components[{comp.get('id')}] ({config.get('source', '')})"})
    if not boards:
        raise RecordMissing(f"{deployment}: no joint of the folder is in its inventory")
    return boards, sha


# ---------------------------------------------------------------------------------------------------------- helpers


def _replies_to(bus: Any, can_id: int) -> list[int]:
    from .hardware import _load_moteus

    replies = asyncio.run(bus.cycle([_load_moteus().Controller(id=can_id).make_query()]))
    return [int(getattr(reply, "id", -1)) for reply in replies or ()]


def _uuid_answers(bus: Any, can_id: int) -> list[tuple[int, str]]:
    from .diagnostics import _uuid_of, _uuid_query
    from .hardware import _load_moteus

    moteus = _load_moteus()
    replies = asyncio.run(bus.cycle([_uuid_query(moteus.Controller(id=can_id), moteus)]))
    return [(int(getattr(r, "id", -1)), _uuid_of(r)) for r in replies or ()]


def _close_enough(want: float, got: float | None, tolerance: str) -> bool:
    if got is None or not math.isfinite(float(got)):
        return False
    if tolerance == "exact":
        return float(got) == want
    if tolerance == "+-10 %":
        return abs(float(got) - want) <= 0.1 * abs(want)
    return math.isclose(float(got), want, rel_tol=1e-3, abs_tol=1e-9)


def _status(measurements: list[dict]) -> str:
    if any(m["outcome"] == "fail" for m in measurements):
        return "fail"
    if not measurements or any(m["outcome"] != "pass" for m in measurements):
        return "partial"
    return "pass"


def _fault_split(fault: str) -> tuple[str, str]:
    """'j2.S1.uuid' -> ('j2', 'S1.uuid'); 'A1' -> ('', 'A1')."""
    if fault == "A1":
        return "", "A1"
    joint, _, kind = fault.partition(".")
    return joint, kind


# ---------------------------------------------------------------------------------------------------------- the driver


class FiveBarTwinAcceptance:
    """robot_skills acceptance driver (``run_gate``, ``home``, ``calibrate``, ``execute_joint_trajectory``) for a five-bar
    deployment on the firmware twin."""

    acceptance_mode = "twin"
    motion_refused = ""

    def __init__(self, deployment: str, faults: Iterable[str] = (), *, rev: str = REV, backend: str = "twin") -> None:
        if backend not in ("release", "twin"):
            raise ValueError(f"unknown firmware backend {backend!r}")
        self.backend = backend
        self.deployment, self.rev = deployment, rev
        self.boards, self.commit = read_arm(deployment, rev)
        self.period_s = 0.02  # bam_fb_v2 settings.period_s (the full arm's 50 Hz on one bus)
        self.faults = frozenset(faults)
        for fault in self.faults:
            joint, kind = _fault_split(fault)
            if kind not in FAULTS or (joint and joint not in self.boards):
                raise ValueError(f"no fault {fault!r} on {deployment}: <joint>.<kind> with joints {sorted(self.boards)} "
                                 f"and kinds {sorted(FAULTS)}, or A1")
        if "A1" in self.faults and not set(SWAP) <= set(self.boards):
            raise ValueError(f"A1's fault swaps {SWAP}, not both on {deployment}")
        self.profile = twin_firmware_profile()
        self._clock_s = 0.0
        self.last_warmup: dict = {}

    def _faulted(self, joint: str, kind: str) -> bool:
        return f"{joint}.{kind}" in self.faults

    def _free_can_id(self, can_id: int) -> int:
        used = {b.can_id for b in self.boards.values()}
        while True:
            can_id = can_id % 126 + 1
            if can_id not in used:
                return can_id

    def _next_board(self, joint: str) -> ArmBoard:
        names = list(self.boards)
        return self.boards[names[(names.index(joint) + 1) % len(names)]]

    def arm(self):
        """(bus, {joint: twin}): every board of the deployment on one SharedTwinBus with one clock, the record's config
        written on each (a commissioning config-write), the faults applied."""
        from robot_models.joint_model import RigidJointModel

        from .config import MoteusConfig
        from .firmware_twin import MoteusServoTwin, VirtualClock
        from .twin_wire import FirmwareTwinWire

        clock = VirtualClock()
        wires, twins = [], {}
        swapped = {SWAP[0]: self.boards[SWAP[1]].can_id, SWAP[1]: self.boards[SWAP[0]].can_id} if "A1" in self.faults \
            else {}
        for joint, board in self.boards.items():
            plant = RigidJointModel(**board.plant)
            can_id = swapped.get(joint, board.can_id)
            if self._faulted(joint, "S1"):
                can_id = self._free_can_id(board.can_id)
            twin = MoteusServoTwin(MoteusConfig(), can_id, clock=clock, image=board.image, bus_voltage_v=BUS_V,
                                   model=ReversedMotor(plant) if self._faulted(joint, "S3") else plant)
            for name, value in board.config_of_record.items():
                key, tolerance = CONFIG_ROWS[name]
                asyncio.run(twin.conf_set(key, int(value) if tolerance == "exact" else value))
            if self._faulted(joint, "S2"):
                asyncio.run(twin.conf_set("servo.pid_position.kp", board.config_of_record["kp"] * 1.5))
            uuid = self._next_board(joint).uuid if self._faulted(joint, "S1.uuid") else board.uuid
            image = {"firmware_git_hash": OTHER_IMAGE} if self._faulted(joint, "S1.image") else {}
            wires.append(FirmwareTwinWire(twin, period_s=self.period_s, board_uuid=UUID(uuid), **image))
            twins[joint] = twin
        return SharedTwinBus(wires, clock), twins

    def servo(self, bus: Any, board: ArmBoard, *, commanding: bool = False):
        from .config import MoteusConfig
        from .part import MoteusServoPart

        options: dict[str, Any] = {}
        if commanding:
            options = {"read_only": False, "max_effort_nm": self.effort_nm(bus, board), "max_velocity_rad_s": 0.5,
                       "position_window_rad": (-10 * DEG, 10 * DEG), "watchdog_timeout_s": 0.25}
        return MoteusServoPart(f"{board.joint}_can{board.can_id}", MoteusConfig(), backend="real", can_id=board.can_id,
                               transport=bus, clock=bus.clock.monotonic, period_s=self.period_s, **options)

    def effort_nm(self, bus: Any, board: ArmBoard) -> float:
        """The effort cap of a commanding part: the smaller of the folder's cap_nm and the board's own ceiling (its
        servo.max_current_A x Kt x ratio, read with conf get). WHY (bam_fb_v2 j2/hardware.py cap_nm's WHY): "the board's
        own configured servo.max_current_A is read at run time and may clamp lower (the checks take the smaller)"."""
        reader = self.servo(bus, board)
        ceiling = float(np.asarray(reader.board_settings().max_effort).ravel()[0])
        reader.close()
        return min(board.cap_nm, ceiling)

    def _evidence(self, **extra: Any) -> dict:
        return {"backend": "driver_moteus SharedTwinBus of FirmwareTwinWire boards under MoteusServoPart(backend='real')",
                "deployment": self.deployment, "facts": f"bam_dev_pkgs {self.commit} ({self.rev}): {FOLDER} + "
                f"{', '.join(RECORDS)}", "faults": sorted(self.faults),
                "injected": [FAULTS[_fault_split(f)[1]] for f in sorted(self.faults)],
                "boards": {j: {"can_id": b.can_id, "uuid": b.uuid, "driver": b.driver_part, "twin_image": b.image,
                               "firmware_of_record": b.firmware, **b.sources} for j, b in self.boards.items()},
                "twin_only": {
                    "firmware": "a port of moteus e158ce7 (data/twin_firmware_profile.json), not the folder's firmware",
                    "uuid": "provisioned from the record onto each twin board (as a real board's is burned in)",
                    "plant": f"per joint RigidJointModel {JMC_PLANT} (JMC joints) / {GIM_PLANT} (GIM joints): "
                             "bam_fb_v2_command_check.TWIN's rehearsal numbers, at rest at zero, never a fit",
                    "chain": "J2 and C1 are independent joints; the five-bar's closed chain is not modelled",
                    "bus_voltage_v": f"{BUS_V} V constant (the arm's supply), no regen",
                    "adapter": "the boards' frames travel on SharedTwinBus; the fdcanusb itself is not twinned here"},
                **extra}

    # ------------------------------------------------------------------ robot_skills' driver protocol
    def run_gate(self, gate_id: str) -> dict:
        if gate_id in RECEIPT_GATES:
            return receipt_gate(self.deployment, gate_id)
        began = time.perf_counter()
        gates = {"servo.S1": self._gate_S1, "servo.S2": self._gate_S2, "A1": self._gate_A1, "servo.S3": self._gate_S3,
                 "servo.S5": self._gate_S5}
        if gate_id not in gates:
            return {"status": "not_run", "evidence": {"reason": f"{gate_id} is not a Five-bar M1 gate ({GATE_IDS})"}}
        try:
            if self.backend == "release":
                from .fivebar_release import identity_gate

                if gate_id != "servo.S1":
                    raise RecordMissing("the release backend implements servo.S1")
                answer = identity_gate(self)
            else:
                answer = gates[gate_id]()
        except RecordMissing as missing:
            answer = {"status": "not_run", "evidence": {"reason": str(missing)}}
        except Exception as error:  # noqa: BLE001 - a driver error is a failed gate, with its reason
            answer = {"status": "fail", "evidence": self._evidence(error=f"{type(error).__name__}: {error}")}
        answer.setdefault("duration_s", round(time.perf_counter() - began, 4))
        return answer

    def unit(self) -> dict:
        return {"firmware": None, "config_hash": None, "station": f"{self.deployment} (twin)", "serial": None}

    def clock_s(self) -> float:
        return self._clock_s

    # WHY no motion (PreflightCheck before S3): M1 is nominal values; the twin joints start at rest at zero. Homing is S4/M2.
    def home(self) -> bool:
        return True

    def calibrate(self) -> bool:
        return True

    def execute_joint_trajectory(self, name: str, time_factor: float) -> dict:
        """The PreflightCheck warm-up flown on the twin arm: each board in turn out +5 deg and back, on the shared bus;
        reports peak_bus_voltage_v against the 44 V rating (CheckBusHealth fails closed on an unmeasured number)."""
        if not (isinstance(time_factor, (int, float)) and 0.0 < float(time_factor) <= 1.0):
            return {"ok": False, "reason": f"time_factor {time_factor!r} not in (0, 1]"}
        bus, _ = self.arm()
        per_joint, rows_all = {}, []
        for joint, board in self.boards.items():
            rows, error = self._out_and_back(bus, board)
            hard = [r for r in rows if (r["fault"] and r["fault"] not in LIMIT_CODES) or r["mode"] in HARD_FAULT_MODES]
            per_joint[joint] = {"ok": error is None and not hard and bool(rows), "replies": len(rows),
                                "hard_fault_replies": len(hard), "error": error}
            rows_all += rows
        self._clock_s = bus.clock.monotonic()
        volts = [r["v"] for r in rows_all if math.isfinite(r["v"])]
        peak_v = max(volts) if rows_all and len(volts) == len(rows_all) else None
        ok = all(j["ok"] for j in per_joint.values())
        self.last_warmup = {"name": name, "joints": per_joint, "peak_bus_voltage_v": peak_v}
        return {"ok": ok, "joints": per_joint, "peak_bus_voltage_v": peak_v, "max_bus_voltage_v": BOARD_MAX_BUS_V,
                "reason": "" if ok else "a board's warm-up was not clean"}

    # ------------------------------------------------------------------ motion
    def _move(self, servo: Any, bus: Any, board: ArmBoard, target_rad: float, seconds: float, on_tick=None,
              rows: list[dict] | None = None) -> list[dict]:
        from robot_msgs.control import ServoCommand

        # WHY a caller-owned `rows`: a reply that raises mid-move (S5's overvoltage at tick 100) must not discard the
        # samples already read; with a local list, `rows += self._move(...)` reported replies=0 and peak voltage None.
        rows = [] if rows is None else rows
        for tick in range(int(round(seconds / self.period_s))):
            if on_tick is not None:
                on_tick(tick)
            servo.command(ServoCommand(name=(servo.name,), position=np.array([target_rad]),
                                       max_effort=np.array([servo.max_effort])))
            state = servo.read()
            meta = getattr(state.header, "meta", None) or {}
            rows.append({"t": bus.clock.monotonic(), "q": float(state.position[0]),
                         "v": float(np.asarray(state.voltage).ravel()[0]) if state.voltage is not None else math.nan,
                         "fault": int(np.asarray(state.fault).ravel()[0]) if state.fault is not None else 0,
                         "mode": meta.get("mode")})
        return rows

    def _out_and_back(self, bus: Any, board: ArmBoard, on_tick=None) -> tuple[list[dict], str | None]:
        servo, rows, error = self.servo(bus, board, commanding=True), [], None
        try:
            q0 = float(servo.read().position[0])
            self._move(servo, bus, board, q0 + 5 * DEG, 2.0, on_tick, rows=rows)
            self._move(servo, bus, board, q0, 2.0, rows=rows)
        except Exception as caught:  # noqa: BLE001
            error = f"{type(caught).__name__}: {caught}"
        self._last_servo = {"lost": int(servo.lost_replies), "refused": list(servo.command_errors)}
        servo.close()
        return rows, error

    # ------------------------------------------------------------------ the gates
    def _gate_S1(self) -> dict:
        """Every board answers on its CAN id, alone, with its uuid of record; the twin's image matches its profile; the
        firmware of record is not judged on this twin (not_run -> partial)."""
        bus, _ = self.arm()
        expected = str(self.profile["ported_commit"]).lower()
        measurements, seen = [], {}
        for joint, board in self.boards.items():
            servo = self.servo(bus, board)
            try:
                identity, answered = servo.identity(), True
            except Exception as error:  # noqa: BLE001
                identity, answered = {"error": f"{type(error).__name__}: {error}"}, False
            servo.close()
            answering, stray = _replies_to(bus, board.can_id), _replies_to(bus, self._free_can_id(board.can_id))
            uuid = str(identity.get("uuid") or "").lower()
            git_hash = (identity.get("git_hash") or "").lower() or None
            measurements += [
                measurement(f"{joint}: replies to CAN {board.can_id}", len(answering), "", 1, 1),
                measurement(f"{joint}: replies to a free CAN id", len(stray), "", 0, 0),
                measurement(f"{joint}: uuid vs record {board.uuid[:8]}", uuid or None, "",
                            outcome="pass" if answered and uuid == board.uuid.lower() else "fail"),
                measurement(f"{joint}: twin git hash vs profile", git_hash, "",
                            outcome="pass" if git_hash == expected else "fail"),
                measurement(f"{joint}: firmware of record {board.firmware}", git_hash, "", outcome="not_run"),
            ]
            seen[joint] = {"answering_ids": answering, "stray_ids": stray, "uuid": uuid or None, "git_hash": git_hash}
        self._clock_s = bus.clock.monotonic()
        status = _status(measurements)
        evidence = self._evidence(seen=seen, expected_ported_commit=expected)
        if status == "partial":
            evidence["reason"] = ("CAN id, routing and uuid measured on the shared bus for every board, the twin's image "
                                  "matches its profile; the firmware of record (folder identity.firmware) is NOT shown: "
                                  "the twin runs a port of e158ce7. Partial until a twin of the record's image exists.")
        return {"status": status, "measurements": measurements, "evidence": evidence}

    def _config_rows(self, bus: Any, board: ArmBoard) -> tuple[list[dict], dict]:
        servo = self.servo(bus, board)
        live = servo._run(servo._conf_read(tuple(key for key, _ in CONFIG_ROWS.values())))
        servo.close()
        rows, diff = [], {}
        for name, (key, tolerance) in CONFIG_ROWS.items():
            got = live.get(key)
            is_bound = name in ("position_min", "position_max")
            live_unbounded = is_bound and got is not None and math.isnan(got)
            reading = "unbounded" if live_unbounded else got
            if got is not None and not math.isfinite(got) and not live_unbounded:
                reading = str(got)
            if name not in board.config_of_record:
                rows.append(measurement(f"{board.joint}: {key}", reading, "", outcome="not_run"))
                continue
            want = board.config_of_record[name]
            unbounded = is_bound and math.isnan(want)
            ok = live_unbounded if unbounded else _close_enough(want, got, tolerance)
            limit = want if math.isfinite(want) else None
            rows.append(measurement(f"{board.joint}: {key}", reading, "", limit, limit, outcome="pass" if ok else "fail"))
            if not ok:
                diff[key] = {"record": "unbounded" if unbounded else want, "live": reading, "tolerance": tolerance}
        return rows, diff

    def _gate_S2(self) -> dict:
        """Every board's config equals the record's: config-check's 16 keys read back with conf get, its tolerances."""
        bus, _ = self.arm()
        measurements, diffs = [], {}
        for joint, board in self.boards.items():
            rows, diff = self._config_rows(bus, board)
            measurements += rows
            if diff:
                diffs[joint] = diff
        self._clock_s = bus.clock.monotonic()
        undeclared = {j: sorted(set(CONFIG_ROWS) - set(b.config_of_record)) for j, b in self.boards.items()
                      if set(CONFIG_ROWS) - set(b.config_of_record)}
        status = _status(measurements)
        evidence = self._evidence(diff=diffs, keys_not_declared=undeclared,
                                  scope="config-check's 16 keys per board; firmware is S1's")
        if status == "partial":
            evidence["reason"] = f"the records do not declare: {undeclared}"
        return {"status": status, "measurements": measurements, "evidence": evidence}

    def _gate_A1(self) -> dict:
        """Every board on its bus id with the config of record: one UUID query per CAN id answered once, from that id,
        with the record's uuid; and every board's config diff empty."""
        bus, _ = self.arm()
        measurements, seen, diffs = [], {}, {}
        for joint, board in self.boards.items():
            answers = _uuid_answers(bus, board.can_id)
            ok = len(answers) == 1 and answers[0][0] == board.can_id and answers[0][1].lower() == board.uuid.lower()
            measurements.append(measurement(f"{joint}: CAN {board.can_id} answers uuid {board.uuid[:8]}",
                                            answers[0][1] if len(answers) == 1 else None, "",
                                            outcome="pass" if ok else "fail"))
            seen[joint] = [{"id": i, "uuid": u} for i, u in answers]
        for joint, board in self.boards.items():
            rows, diff = self._config_rows(bus, board)
            undeclared = [r["name"] for r in rows if r["outcome"] == "not_run"]
            measurements.append(measurement(f"{joint}: config diff empty", len(diff), "", 0, 0,
                                            outcome="fail" if diff else "not_run" if undeclared else "pass"))
            if diff:
                diffs[joint] = diff
        self._clock_s = bus.clock.monotonic()
        status = _status(measurements)
        evidence = self._evidence(uuid_answers=seen, diff=diffs)
        if status == "partial":
            undeclared = {j: sorted(set(CONFIG_ROWS) - set(b.config_of_record)) for j, b in self.boards.items()
                          if set(CONFIG_ROWS) - set(b.config_of_record)}
            evidence["reason"] = (f"every board answers its CAN id alone with its uuid of record; no config diff, but the "
                                  f"records do not declare: {undeclared}")
        return {"status": status, "measurements": measurements, "evidence": evidence}

    def _gate_S3(self) -> dict:
        """Every board's encoder reads and its sign matches the record: +5 deg from rest, the board's encoder delta
        against its joint's own rotation read from the plant (never through the board), expected = output_sign."""
        bus, twins = self.arm()
        measurements, seen = [], {}
        for joint, board in self.boards.items():
            servo = self.servo(bus, board, commanding=True)
            q0, truth0 = float(servo.read().position[0]), rotor_position_rad(twins[joint])
            self._move(servo, bus, board, q0 + 5 * DEG, 2.0)
            q1, truth1 = float(servo.read().position[0]), rotor_position_rad(twins[joint])
            servo.close()
            encoder_deg, truth_deg = (q1 - q0) / DEG, (truth1 - truth0) / DEG
            moved = abs(encoder_deg) >= MOVED_DEG and abs(truth_deg) >= MOVED_DEG
            sign = int(np.sign(truth_deg * encoder_deg)) if moved else 0
            # WHY expected = the record's output_sign: moteus negates the output position, velocity and torque under
            # motor_position.output.sign, so a -1 board's encoder runs against its joint (the firmware twin applies it since
            # the dispatcher's output.sign fix, 2026-12-10). The joint delta is read from the plant, never via the board.
            measurements += [measurement(f"{joint}: encoder delta", round(abs(encoder_deg), 4), "deg", MOVED_DEG, None),
                             measurement(f"{joint}: joint delta", round(abs(truth_deg), 4), "deg", MOVED_DEG, None),
                             measurement(f"{joint}: sign joint/encoder vs record output_sign", sign, "",
                                         board.output_sign, board.output_sign)]
            seen[joint] = {"encoder_deg": round(encoder_deg, 4), "joint_deg": round(truth_deg, 4),
                           "output_sign_of_record": board.output_sign, "description_sign": board.description_sign}
        self._clock_s = bus.clock.monotonic()
        status = _status(measurements)
        return {"status": status, "measurements": measurements, "evidence": self._evidence(
            per_joint=seen, scope=("each board's encoder against its own plant, expected the record's output_sign (+1 and -1 "
                                   "boards both present); the description's board-to-joint sign is the host's map and "
                                   "is reported, not judged, on a one-joint plant"))}

    def _gate_S5(self) -> dict:
        """Diagnostics stay clean over the run: every board out +5 deg and back on the shared bus; every reply's mode and
        fault code, every lost reply and refused command counted."""
        bus, twins = self.arm()
        measurements, seen = [], {}
        for joint, board in self.boards.items():
            over_v = board.max_voltage + 5.0

            def fault_mid_run(tick: int, joint=joint, over_v=over_v) -> None:
                if self._faulted(joint, "S5") and tick == 50:
                    for twin in twins.values():  # one shared supply
                        twin.set_environment(bus_voltage_v=over_v)

            rows, error = self._out_and_back(bus, board, fault_mid_run)
            own = twins[joint].board
            hard = [r for r in rows if r["fault"] and r["fault"] not in LIMIT_CODES]
            modes = [r for r in rows if r["mode"] in HARD_FAULT_MODES]
            end_fault = 0 if own.fault in (0, None) or own.fault in LIMIT_CODES else int(own.fault)
            lost, refused = self._last_servo["lost"], self._last_servo["refused"]
            measurements += [measurement(f"{joint}: replies", len(rows), "", 200, None),
                             measurement(f"{joint}: hard fault replies", len(hard), "", 0, 0),
                             measurement(f"{joint}: fault mode replies", len(modes), "", 0, 0),
                             measurement(f"{joint}: board fault at end", end_fault, "", 0, 0),
                             measurement(f"{joint}: lost replies", lost, "", 0, 0),
                             measurement(f"{joint}: refused commands", len(refused), "", 0, 0),
                             measurement(f"{joint}: driver error", 0 if error is None else 1, "", 0, 0)]
            volts = [r["v"] for r in rows if math.isfinite(r["v"])]
            seen[joint] = {"error": error, "peak_bus_voltage_v": max(volts) if volts else None,
                           "board_fault_at_end": own.fault, "refused": refused[:3]}
        self._clock_s = bus.clock.monotonic()
        return {"status": _status(measurements), "measurements": measurements, "evidence": self._evidence(
            per_joint=seen, rule="a fault code outside 96-105 or mode 1/11, a lost reply or a refused command fails")}


# ------------------------------------------------------------------------------------- M3: A5 / A6 from sim receipts
#
# A5 (speed ladder) and A6 (claw cycles) are measured by sim2real's five-bar simulations (Codex's M3 runs), each into a
# versioned receipt named <deployment>-<sha256[:12] of its bytes>.json. This module only READS them, as
# tools/pilot_m2_acceptance.py's unit_s6 reads the unit-twin S6 receipt: the gate's status is the receipt's own verdict,
# never recomputed here (WHY, the M3 brief 2026-12-12: "Never compute a pass from anything except the receipt's own
# verdict"). A receipt that is missing, or fails its own hash check, reads not_run, never pass.

RECEIPT_GATES = ("A5", "A6")
RECEIPT_SCHEMA = {"A5": "sim2real/fivebar-a5/1", "A6": "sim2real/fivebar-a6/1"}
_SIM2REAL = Path.home() / ".local/share/sim2real"
RECEIPT_FOLDERS_ENV = {"A5": "FIVEBAR_A5_RECEIPTS", "A6": "FIVEBAR_A6_RECEIPTS"}
# a deployment with no receipt of its own (drafts without schema/status do not count) says why (WHY: the bench's CAN17 jaw run is not the arm's A6, even though the
# arm's record points at the same board)
NO_RECEIPT_REASON = {("bam-fb-arm", "A6"): "no independent full-arm A6 run; the fivebar-bench CAN17 jaw receipt does not "
                                           "cover the arm"}
LADDER = (0.1, 0.25, 0.5, 0.75, 1.0)


class ReceiptRefused(LookupError):
    """The receipt fails its own checks: not_run, never pass."""


def receipt_folders(gate: str) -> tuple[Path, ...]:
    default = str(_SIM2REAL / ("fivebar-" + gate.lower()))
    return tuple(Path(p) for p in os.environ.get(RECEIPT_FOLDERS_ENV[gate], default).split(os.pathsep) if p)


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _check_file(path: str, want: str, what: str) -> None:
    file = Path(path)
    if not file.is_file():
        raise ReceiptRefused(f"{what} {path} is missing")
    if _sha256(file) != want:
        raise ReceiptRefused(f"{what} {path} fails its hash check")


def _read_receipt(path: Path, deployment: str, gate: str) -> dict:
    """The receipt's JSON once its own hashes hold: the file name's sha256 prefix over its bytes, and every file it pins."""
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest()[:12] != path.stem.rsplit("-", 1)[-1]:
        raise ReceiptRefused(f"{path} fails its hash check (its name pins sha256 {path.stem.rsplit('-', 1)[-1]})")
    data = json.loads(raw)
    for key, want in (("schema", RECEIPT_SCHEMA[gate]), ("gate", gate), ("deployment", deployment)):
        if data.get(key) != want:
            raise ReceiptRefused(f"{path}: {key} is {data.get(key)!r}, not {want!r}")
    if data.get("status") not in ("pass", "fail", "partial"):
        raise ReceiptRefused(f"{path} carries no verdict (status {data.get('status')!r})")
    if gate == "A5":
        for group in ("nominal", "halved_j2_kp", "candidate"):
            for row in data.get(group, ()):
                _check_file(row["trace"], row["trace_sha256"], f"{group} trace")
    else:
        _check_file(data["reference"], data["reference_sha256"], "reference recording")
        # the recipe is the seek/cycle runner the receipt pins, by hash, among the evidence root's scripts
        root = Path(data["evidence_root"])
        if not any(_sha256(f) == data["recipe_sha256"] for f in root.glob("*.py")):
            raise ReceiptRefused(f"no script in {root} matches the recipe hash {data['recipe_sha256'][:12]}")
    return data


def _receipt_evidence(path: Path, data: dict) -> dict:
    stamp = datetime.fromtimestamp(path.stat().st_mtime, timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    return {"backend": "sim2real five-bar simulation receipt (read, not measured, by driver_moteus)",
            "receipt_schema": data["schema"], "receipt": str(path.resolve()), "receipt_stamp": stamp,
            "receipt_stamp_source": "the receipt file's mtime (the receipt carries no stamp of its own)",
            "receipt_sha256": _sha256(path), "receipt_status": data.get("status"),
            "simulated": bool(data.get("simulated")), "provisional": bool(data.get("provisional")),
            "recipe": data.get("recipe"), "recipe_sha256": data.get("recipe_sha256"),
            "deployment_commit": data.get("deployment_commit"),
            "dependency_revisions": data.get("dependency_revisions"), "evidence_root": data.get("evidence_root")}


def _first_failure(rows: list[dict]) -> float | None:
    return next((r["factor"] for r in rows if r["tracking"] != "SUCCESS" or r["bus"] != "SUCCESS"), None)


def _a5(path: Path, data: dict) -> dict:
    limit_deg = math.degrees(float(data["tracking_limit_rad"]))
    by_factor = {float(r["factor"]): r for r in data["nominal"]}
    if data["status"] == "pass":
        # A stopped ladder can support a failure; a passing verdict requires evidence from every speed.
        if len(data["nominal"]) != len(LADDER) or set(by_factor) != set(LADDER):
            raise ReceiptRefused("passing A5 requires one nominal trace at each ladder speed")
        if not math.isfinite(limit_deg) or limit_deg <= 0:
            raise ReceiptRefused("passing A5 has an invalid tracking tolerance")
        for row in data["nominal"]:
            peak, voltage = float(row["peak_deg"]), float(row["bus_model_v"])
            if (row["tracking"] != "SUCCESS" or row["bus"] != "SUCCESS" or row["fault"] is not False
                    or type(row["samples"]) is not int or row["samples"] <= 0
                    or not 0 <= peak <= limit_deg or not math.isfinite(voltage)):
                raise ReceiptRefused(f"passing A5 contradicts nominal evidence at speed {row['factor']}")
    rows = []
    for factor in LADDER:
        row = by_factor.get(factor)
        name = f"rung {factor:g}"
        if row is None:
            rows += [measurement(f"{name}: peak tracking error", None, "deg", high=limit_deg, outcome="not_run"),
                     measurement(f"{name}: modelled bus peak", None, "V", outcome="not_run")]
            continue
        # the outcome is the receipt's own CheckTrackingError / CheckBusHealth verdict, copied, never re-judged
        rows += [measurement(f"{name}: peak tracking error", row["peak_deg"], "deg", high=limit_deg,
                             outcome="pass" if row["tracking"] == "SUCCESS" else "fail"),
                 measurement(f"{name}: modelled bus peak", row["bus_model_v"], "V",
                             outcome="pass" if row["bus"] == "SUCCESS" else "fail")]
    unmeasured = [str(f) for f in LADDER if f not in by_factor]
    halved, bus = data.get("halved_j2_kp", []), data.get("bus_fault", {})
    controls = [
        {"name": "J2 kp halved", "caught": _first_failure(halved) is not None, "failed_at": _first_failure(halved),
         "rungs": [{"factor": r["factor"], "tracking": r["tracking"], "j2_deg": r["per_axis_deg"].get("j2")} for r in halved]},
        {"name": "45 V source", "caught": bus.get("status") == "FAILURE", "failed_at": bus.get("rung"),
         "source_v": bus.get("source_v"), "peak_bus_v": bus.get("peak_bus_v"), "limit_v": bus.get("limit_v")}]
    worst = next((r for r in data["nominal"] if r["tracking"] != "SUCCESS"), None)
    evidence = _receipt_evidence(path, data) | {
        "tracking_limit_deg": limit_deg,
        "per_axis_deg": {f"{r['factor']:g}": r["per_axis_deg"] for r in data["nominal"]},
        "first_failure": ({"factor": worst["factor"], "joint": max(worst["per_axis_deg"], key=worst["per_axis_deg"].get),
                           "peak_deg": worst["peak_deg"], "limit_deg": limit_deg} if worst else None),
        "controls": controls,
        "other_trials": {"j2_velocity_targets": [{"factor": r["factor"], "tracking": r["tracking"],
                                                  "peak_deg": r["peak_deg"]} for r in data.get("candidate", [])],
                         "j2_velocity_targets_stop": data.get("candidate_stop")},
        "source_capture": data.get("source_capture"),
        "not_covered": [f"rung {', '.join(unmeasured)} unmeasured: the ladder stops at its first failing rung"]
                       * bool(unmeasured)
                       + [f"bus model: {data.get('model_limits')}", "simulated plant only: no real-arm tracking at speed"]}
    return {"status": data["status"], "measurements": rows, "evidence": evidence}


def _a6(path: Path, data: dict) -> dict:
    nominal = data["scores"]["nominal"]
    ok = "pass" if nominal["pass_gate"] else "fail"  # the receipt's own scorer verdict, copied
    rows = [measurement("claw cycles", nominal["events"] // 2, "", outcome=ok),
            measurement("stops contact-confirmed (of 200)", nominal["events"], "", outcome=ok),
            measurement("largest stop angle vs the recorded jog", nominal["max_reference_error_deg"], "deg",
                        high=5.0, outcome=ok),
            measurement("stale replies (ideal simulated transport: not measured)", nominal["stale"], "",
                        outcome="not_run")]
    if "stock_board_span_deg" in data:
        rows.append(measurement("stock claw range (reference_deg from the recorded jog)", data["stock_board_span_deg"],
                                "deg", outcome=ok))
    controls = [{"name": name, "caught": not data["scores"][key]["pass_gate"],
                 "refused_at_cycle": data["scores"][key]["last"]["cycle"], "events": data["scores"][key]["events"],
                 "max_reference_error_deg": data["scores"][key]["max_reference_error_deg"]}
                for key, name in (("blocked", "object blocks the claw half-open"), ("moved", "open stop moved 12 deg"))
                if key in data["scores"]]
    not_covered = [f"real stale replies: the simulated transport was ideal (0 stale of {nominal['exchanges']} exchanges "
                   "says nothing about the real fdcanusb)",
                   "the 5 deg comparison band is provisional (draft diagnostic choice from the recorded jog margin)"]
    if data["deployment"] == "fivebar-bench":
        not_covered += [f"real stop accuracy: the stops are configured from the 11-13 recording ({data.get('reference')}), "
                        "so matching them is by construction",
                        "the full arm: this is the isolated CAN17 jaw on the bench"]
    else:
        not_covered += ["no real run"]
    if isinstance(data.get("candidate"), dict):
        not_covered.append(f"candidate draft {Path(data['candidate'].get('receipt', '')).stem.rsplit('-', 1)[-1]} "
                           "not scored")
    evidence = _receipt_evidence(path, data) | {
        "scope": data.get("scope"), "reference": data.get("reference"), "reference_sha256": data.get("reference_sha256"),
        "reference_deg": data.get("reference_deg"), "stock_board_span_deg": data.get("stock_board_span_deg"),
        "report_commit": data.get("report_commit"), "shared_arm_component": data.get("shared_arm_component"),
        "judge_assumption": data.get("judge_assumption"), "controls": controls, "not_covered": not_covered}
    return {"status": data["status"], "measurements": rows, "evidence": evidence}


def _is_draft(path: Path) -> bool:
    """A JSON object without schema or status is a draft (a runner's candidate), never a receipt: it is skipped, so it is
    neither scored nor allowed to mask a real receipt. Unreadable bytes are NOT a draft: they are read, and refused."""
    try:
        data = json.loads(path.read_bytes())
    except (OSError, ValueError):
        return False
    return isinstance(data, dict) and not ("schema" in data and "status" in data)


def receipt_gate(deployment: str, gate: str, folders: Iterable[Path] | None = None) -> dict:
    """A5 / A6 of ``deployment`` from its newest sim2real receipt; not_run when there is none or it fails its checks."""
    began = time.perf_counter()
    folders = tuple(Path(f) for f in (folders if folders is not None else receipt_folders(gate)))
    files = [p for folder in folders for p in folder.glob(f"{deployment}-*.json")
             if p.stem[len(deployment) + 1:].isalnum()]
    drafts = [p for p in files if _is_draft(p)]
    found = [p for p in files if p not in drafts]
    skipped = [f"candidate draft {p.stem.rsplit('-', 1)[-1]} not scored" for p in drafts]
    if not found:
        reason = (f"only draft receipts (no schema/status) for {deployment} {gate}: {', '.join(p.name for p in drafts)}"
                  if drafts else NO_RECEIPT_REASON.get((deployment, gate)) or
                  f"no {gate} simulation receipt for {deployment} in {', '.join(map(str, folders))}")
        answer = {"status": "not_run", "evidence": {"reason": reason, "looked_in": [str(f) for f in folders],
                                                    "skipped_drafts": skipped}}
    else:
        newest = max(found, key=lambda p: p.stat().st_mtime)
        try:
            data = _read_receipt(newest, deployment, gate)
            answer = (_a5 if gate == "A5" else _a6)(newest, data)
            if answer["status"] not in ("pass", "fail", "partial"):
                answer = {"status": "not_run", "evidence": {**answer["evidence"],
                                                            "reason": f"receipt verdict {answer['status']!r}"}}
        except (ReceiptRefused, KeyError, TypeError, ValueError, OSError) as refused:
            answer = {"status": "not_run", "evidence": {"reason": f"{type(refused).__name__}: {refused}",
                                                        "receipt": str(newest)}}
        if skipped:
            answer["evidence"]["skipped_drafts"] = skipped
    answer["duration_s"] = round(time.perf_counter() - began, 4)
    return answer


# ---------------------------------------------------------------------------------------------------------- controls


def fault_ids(gate: str, joints: Iterable[str]) -> list[str]:
    """The faults that must turn ``gate`` red: every joint's own fault(s) for a servo gate; A1's swap for A1."""
    if gate == "A1":
        return ["A1"]
    kind = gate.split(".", 1)[1]
    kinds = [kind] + ([f"{kind}.image", f"{kind}.uuid"] if kind == "S1" else [])
    return [f"{joint}.{k}" for joint in joints for k in kinds]


def controls(deployment: str, gates: Iterable[str] = GATE_IDS) -> dict:
    """Every gate nominal, then under each of its faults. ``ok``: no nominal gate fails and every fault turns it red."""
    nominal_driver = FiveBarTwinAcceptance(deployment)
    rows = []
    for gate in gates:
        nominal = nominal_driver.run_gate(gate)
        for fault in fault_ids(gate, nominal_driver.boards):
            faulted = FiveBarTwinAcceptance(deployment, faults=(fault,)).run_gate(gate)
            red = [m["name"] for m in faulted.get("measurements", []) if m["outcome"] == "fail"]
            rows.append({"gate": gate, "nominal": nominal["status"], "fault_id": fault,
                         "fault": FAULTS[_fault_split(fault)[1]], "under_fault": faulted["status"],
                         "control_red": faulted["status"] == "fail", "red_measurements": red})
    ok = all(r["nominal"] != "fail" and r["control_red"] for r in rows)
    return {"schema": "driver_moteus/fivebar-twin-controls/1", "deployment": deployment, "commit": nominal_driver.commit,
            "ok": ok, "rows": rows}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m driver_moteus.fivebar_acceptance", description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="verb", required=True)
    one = sub.add_parser("gate", help="run one gate, print one JSON line")
    one.add_argument("deployment", choices=DEPLOYMENTS)
    one.add_argument("gate")
    one.add_argument("--backend", choices=("twin", "release"), default="twin")
    one.add_argument("--rev", default=REV, help="deployment record revision")
    one.add_argument("--fault", action="append", default=[])
    warm = sub.add_parser("warmup", help="the PreflightCheck warm-up on the twin arm, one JSON line")
    warm.add_argument("deployment", choices=DEPLOYMENTS)
    warm.add_argument("name")
    warm.add_argument("--time-factor", type=float, default=0.1)
    both = sub.add_parser("controls", help="every gate nominal + under its faults (exit 1 if a control stays green)")
    both.add_argument("deployment", choices=DEPLOYMENTS)
    both.add_argument("--gate", action="append", default=[])
    both.add_argument("--out", type=Path)
    args = parser.parse_args(argv)
    if args.verb == "gate" and args.gate in RECEIPT_GATES:
        # M3's A5/A6 read a sim receipt: no twin bus, no record read (WHY: a receipt answer must not depend on the twin)
        print(json.dumps(receipt_gate(args.deployment, args.gate), default=str))
        return 0
    if args.verb == "gate":
        driver = FiveBarTwinAcceptance(args.deployment, faults=args.fault, rev=args.rev, backend=args.backend)
        print(json.dumps(driver.run_gate(args.gate), default=str))
        return 0
    if args.verb == "warmup":
        print(json.dumps(FiveBarTwinAcceptance(args.deployment).execute_joint_trajectory(args.name, args.time_factor),
                         default=str))
        return 0
    result = controls(args.deployment, args.gate or GATE_IDS)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(result, indent=1, default=str) + "\n")
    for row in result["rows"]:
        print(f"{row['fault_id']:<14} {row['gate']:<9} nominal {row['nominal']:<8} under fault {row['under_fault']}")
    print("controls ok" if result["ok"] else "CONTROLS NOT OK")
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
