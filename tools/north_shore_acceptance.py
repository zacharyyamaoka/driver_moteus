"""North Shore M1 ("Connected") for north_shore_transfer_station on a whole-facility twin: what of the facility has a
driver and a twin is placed on ONE like_keras Deployment (one network), commanded and read; what has none reads not_run
with its reason, never pass.

    python -m north_shore_acceptance gate sorting_line.sorting_row.station.ST1     # nominal + every control, one JSON line
    python -m north_shore_acceptance network --fault belt.unplugged                 # one network run, one JSON line
    python -m north_shore_acceptance warmup <trajectory name> --time-factor 0.1     # PreflightCheck's warm-up on the arm

(run as ``python tools/north_shore_acceptance.py ...`` from robot_components' environment, as the pilot cell app runs:
``tools/record_north_shore_acceptance.py`` does that and hands each answer to robot_skills' transfer_station tree.)

WHAT THE FACILITY IS (robot_skills ``models.NORTH_SHORE``, the only record of this deployment: bam_dev_pkgs has no
``src/deployments/`` folder for it, and Deployment DB lists no slots or units): sorting_line = staircase_up (a VRC lift,
"not bought") -> sorting_row (s17: seven BAM five-bars + a hand line; ONE station node, "one of the row's pick
stations") -> baler ("baler not chosen").

WHERE EACH MACHINE'S IDENTITY OF RECORD COMES FROM (WHY: North Shore names no unit; the composition says its arm is "a BAM
five-bar", and the only built BAM station is the pilot's, so the twin copies that design and says so in every receipt):

- **the station's arm**: bam_fb_v2's folder + board records at bam_dev_pkgs ``origin/main`` (``fivebar_acceptance.read_arm
  ("bam-fb-arm")``): seven moteus boards CAN 11-17 on fdcanusb 0607623A. Its servo.S1/S2/S3/S5 and A1 are
  ``FiveBarTwinAcceptance`` (servo.S1 through the recorded releases, as Five-bar M1).
- **the station's camera and belt segment**: the pilot station's overhead D435 (serial from the pilot's calibration folder)
  and its belt drive (``ConveyorPart`` CAN 51 on fdcanusb 12038DC8), read by ``bam_pilot_cell_acceptance.read_record``.
- **the row's computer**: none named anywhere: not_run, so the row's C1 cannot pass (its target names PCs).
- **SR1** is the sorting row box's own ``belt_speed_ok`` (the check gates.py names) on the deployment's row design (s17's
  row.json) and its North Shore case (north-shore-rwc-row1): the set speed against fly-off and every station's rating.
- **staircase_up, baler**: no driver, no twin, no CAD: their C1 and SC1 read not_run.

Every gate runs its must-fail controls inside the gate (the pilot C1's rule): a control that stays green turns the gate
red, whatever the nominal run said.
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

DRIVER = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DRIVER / "src"))

from bam_pilot_cell_acceptance import (  # noqa: E402 - the driver's sources go on the path first
    BOARDS, DeviceOfRecord, PilotCellTwinAcceptance, _Placed, add_driver_sources, c1_status, read_record, repo_shas,
)
from driver_moteus.fivebar_acceptance import REV, FiveBarTwinAcceptance  # noqa: E402

DEPLOYMENT = "north_shore_transfer_station"
RECEIPT_SCHEMA = "driver_moteus/north-shore-m1-twin/1"
ROW, STATION = "sorting_line.sorting_row", "sorting_line.sorting_row.station"
ARM = f"{STATION}.arm"
STATION_DEVICES = ("arm_adapter", *BOARDS, "overhead_d435", "belt_adapter", "belt")
ROW_BOX = Path(os.environ.get("SORTING_ROW_BOX", "/home/bam/sorting_row_cell_agent"))
ROW_SOLUTION = "s17-five-bar-target-card-resized"  # models.NORTH_SHORE's sorting_row note
# WHY a scratch home for the release boots: rack_release_image.RUNS is under /archive, read-only in the device-free
# sandbox; the boots' run folders are scratch, nothing reads them back.
RELEASE_RUNS = Path(os.environ.get("NORTH_SHORE_RELEASE_RUNS", Path.home() / ".cache/driver_moteus/north_shore_release_runs"))

NETWORK_CONTROLS = {
    "camera.unplugged": "the station's overhead D435 unplugged: no device enumerates with its serial (ST1's own fault)",
    "overhead.wrong_serial": "the station's camera answers the pilot's side D435 serial (another camera in its place)",
    "belt.unplugged": "the row's belt drive unplugged: CAN 51 absent from its bus (C1's own fault)",
    "belt.wrong_can_id": "the belt board flashed as CAN 52 instead of 51",
    "arm.j2_wrong_can_id": "the arm's J2 board answers on a CAN id no board of record uses",
}
GATE_CONTROLS = {
    f"{STATION}.ST1": ("camera.unplugged", "overhead.wrong_serial", "belt.unplugged", "arm.j2_wrong_can_id"),
    f"{ROW}.C1": ("belt.unplugged", "belt.wrong_can_id", "camera.unplugged"),
    "sorting_line.L1": ("belt.unplugged",),
}
ARM_GATES = {f"{ARM}.servo.S1": "servo.S1", f"{ARM}.servo.S2": "servo.S2", f"{ARM}.servo.S3": "servo.S3",
             f"{ARM}.servo.S5": "servo.S5", f"{ARM}.A1": "A1"}
# One joint's faults per gate (fivebar_acceptance.FAULTS): J2, the board of the 2026-11-22 swap.
ARM_CONTROLS = {"servo.S1": ("j2.S1", "j2.S1.uuid", "j2.S1.image"), "servo.S2": ("j2.S2",), "servo.S3": ("j2.S3",),
                "servo.S5": ("j2.S5",), "A1": ("A1",)}
NO_TWIN = {
    "sorting_line.staircase_up.C1": "staircase_up has no device of record: robot_skills models.NORTH_SHORE says "
                                    "'one VRC lift with a conveyor deck ... not bought'; no driver or twin exists for it",
    "sorting_line.staircase_up.SC1": "'fits its envelope AS BUILT' (human witness): nothing is built and no CAD of the "
                                     "lift exists; staircase_cell_agent's fits_* gates judge a paper design, not a twin",
    "sorting_line.baler.C1": "the baler is not chosen (models.NORTH_SHORE: 'no track yet; baler not chosen'): no device "
                             "of record, no driver, no twin",
}
TWIN_ONLY = {
    "arm": "bam_fb_v2's seven firmware-twin boards (a port of moteus e158ce7; servo.S1 boots the recorded releases), "
           "at rest; the identities of record are bam-fb-arm's, the one built BAM five-bar",
    "station": "the pilot station's camera + belt identities (the only built BAM station); North Shore names no unit",
    "belt": "conveyor.py's TWIN_CONFIG board with CELL_BELT's load (the pilot's belt drive), not a 17 m row belt",
    "camera": "driver_realsense FirmwareTwin over an ideal scene (no optics)",
    "adapters": "FdcanusbPart.twin: the adapter's text line simulated",
    "network": "every twinned device in ONE like_keras Deployment (realtime False); staircase_up and baler place nothing",
}


def _status(verdicts: list[str]) -> str:
    """fail if any fails; pass only when all pass; partial when any passes; else not_run (the roadmap's five states)."""
    if "fail" in verdicts:
        return "fail"
    if verdicts and all(v == "pass" for v in verdicts):
        return "pass"
    return "partial" if any(v in ("pass", "partial") for v in verdicts) else "not_run"


# ------------------------------------------------------------------------------------------------- the network twin


class NorthShoreTwin(PilotCellTwinAcceptance):
    """The facility's twinned devices in one like_keras Deployment, judged with the pilot app's identity + readback
    (``run_c1``). Reuses its record readers and judges; builds only North Shore's station + row."""

    def __init__(self, faults=(), *, rev: str = REV) -> None:  # noqa: D107 - the pilot's __init__ reads the mini PC
        self.faults = frozenset(faults)
        unknown = sorted(self.faults - set(NETWORK_CONTROLS))
        if unknown:
            raise ValueError(f"no fault {unknown} on North Shore's network; faults: {sorted(NETWORK_CONTROLS)}")
        self.rev = rev
        add_driver_sources()
        pilot, self.commit = read_record(rev)
        self.side_serial = pilot["side_d435"].identity["serial"]
        self.devices = {name: pilot[name] for name in STATION_DEVICES}
        self.devices["row_computer"] = DeviceOfRecord(
            "row_computer", "computer", {}, "robot_skills models.NORTH_SHORE (the sorting row names no computer)",
            note="no computer of record for the row: C1's target names PCs")
        self.mini_pc = None
        self._clock_s = 0.0

    def _parts(self):
        from driver_moteus.fdcanusb_part import FdcanusbPart
        from driver_realsense import FirmwareTwin, IdealScene
        from driver_realsense.part import RealSenseCameraPart

        built: dict[str, _Placed] = {}
        errors: dict[str, str] = {}

        def build(name: str, make) -> None:
            try:
                built[name] = make()
            except Exception as error:  # noqa: BLE001 - a device that cannot be built fails, with its reason
                errors[name] = f"{type(error).__name__}: {error}"

        arm_faults = ("j2.S1",) if "arm.j2_wrong_can_id" in self.faults else ()
        arm = FiveBarTwinAcceptance("bam-fb-arm", faults=arm_faults, rev=self.rev)
        arm_bus, _ = arm.arm()
        build("arm_adapter", lambda: _Placed("CanBusComponent", FdcanusbPart.twin(
            "arm_adapter", serial=self.devices["arm_adapter"].identity["serial"])))
        for joint, board in arm.boards.items():
            build(joint, lambda board=board: _Placed("ServoComponent", arm.servo(arm_bus, board), arm_bus))
        build("belt_adapter", lambda: _Placed("CanBusComponent", FdcanusbPart.twin(
            "belt_adapter", serial=self.devices["belt_adapter"].identity["serial"])))
        build("belt", self._belt)  # the pilot's: honours belt.unplugged / belt.wrong_can_id
        serial = self.devices["overhead_d435"].identity["serial"]
        if "camera.unplugged" in self.faults:
            errors["overhead_d435"] = f"unplugged: no RealSense enumerates with serial {serial}"
        else:
            if "overhead.wrong_serial" in self.faults:
                serial = self.side_serial
            build("overhead_d435", lambda: _Placed("RgbdCameraComponent", RealSenseCameraPart(
                "overhead_d435", FirmwareTwin(IdealScene(depth_m=0.5), serial=serial))))
        return built, errors

    def network(self) -> dict:
        result = self.run_c1()
        row = result["devices"]["row_computer"]
        row["reason"] = row.pop("note", None) or self.devices["row_computer"].note
        result["deployment"]["system"] = ("pilot_cell: bam_pilot_cell_acceptance.run_c1's System name; it holds North "
                                          "Shore's station + row devices here")
        return result


def _row_of(network: dict, names) -> dict:
    devices = {n: network["devices"][n] for n in names}
    return {"status": c1_status(r["verdict"] for r in devices.values()) if devices else "not_run", "devices": devices}


def judge(gate_id: str, network: dict) -> dict:
    """One network gate's status + rows, from one network run."""
    if gate_id == f"{STATION}.ST1":
        return _row_of(network, STATION_DEVICES)
    if gate_id == f"{ROW}.C1":
        return _row_of(network, (*STATION_DEVICES, "row_computer"))
    if gate_id == "sorting_line.L1":
        row = _row_of(network, (*STATION_DEVICES, "row_computer"))
        present = row["status"]
        cells = {
            "sorting_row": {"present": present, "handshake": "not_run",
                            "verdict": "fail" if present == "fail" else "partial" if present != "not_run" else "not_run",
                            "reason": "present = the row's C1 devices on the network; handshake: no ready/upstream "
                                      "signal port exists in robot_components or the row's record, so none is judged"},
            "staircase_up": {"present": "not_run", "handshake": "not_run", "verdict": "not_run",
                             "reason": NO_TWIN["sorting_line.staircase_up.C1"]},
            "baler": {"present": "not_run", "handshake": "not_run", "verdict": "not_run",
                      "reason": NO_TWIN["sorting_line.baler.C1"]},
        }
        failing = {n: r for n, r in row["devices"].items() if r["verdict"] == "fail"}
        return {"status": _status([c["verdict"] for c in cells.values()]), "cells": cells, "failing_devices": failing}
    raise KeyError(gate_id)


def _network_gate(gate_id: str, rev: str) -> dict:
    nominal_run = NorthShoreTwin(rev=rev).network()
    nominal = judge(gate_id, nominal_run)
    controls = {}
    for fault in GATE_CONTROLS[gate_id]:
        faulted = judge(gate_id, NorthShoreTwin((fault,), rev=rev).network())
        rows = faulted.get("devices") or faulted.get("failing_devices") or {}
        red = [n for n, r in rows.items() if r["verdict"] == "fail"]
        controls[fault] = {"injected": NETWORK_CONTROLS[fault], "expected": "fail", "got": faulted["status"],
                           "caught": faulted["status"] == "fail", "failing_devices": red,
                           "devices": {n: rows[n] for n in red}}
    evidence = {"receipt_schema": RECEIPT_SCHEMA, "deployment": DEPLOYMENT, "gate": gate_id,
                "backend": "North Shore's twinned devices, each the real driver's part on its own twin in its typed "
                           "robot_components component, all in ONE like_keras Deployment",
                "facts": f"bam_dev_pkgs {NorthShoreTwin(rev=rev).commit} ({rev}) via bam_pilot_cell_acceptance.read_record",
                **{k: v for k, v in nominal.items() if k != "status"},
                "deployment_run": nominal_run["deployment"], "controls": controls, "twin_only": TWIN_ONLY,
                "partial_because": {n: r.get("reason") or (r.get("identity") or {}).get("reason")
                                    for n, r in nominal_run["devices"].items() if r["verdict"] in ("partial", "not_run")}}
    return _with_controls(nominal["status"], evidence, controls)


def _with_controls(status: str, evidence: dict, controls: dict) -> dict:
    blind = [f for f, c in controls.items() if not c["caught"]]
    if blind:  # WHY: a check its own fault cannot turn red proves nothing, whatever the nominal run says
        status = "fail"
        evidence["error"] = f"controls stayed green: {blind}"
    return {"status": status, "evidence": evidence}


# ------------------------------------------------------------------------------------------------- the arm (bam_fb_v2)


def _release_home() -> None:
    from driver_moteus import rack_release_image

    RELEASE_RUNS.mkdir(parents=True, exist_ok=True)
    rack_release_image.RUNS = RELEASE_RUNS


def _arm_gate(gate_id: str, rev: str) -> dict:
    inner = ARM_GATES[gate_id]
    backend = "release" if inner == "servo.S1" else "twin"
    if backend == "release":
        _release_home()
    nominal = FiveBarTwinAcceptance("bam-fb-arm", rev=rev, backend=backend).run_gate(inner)
    controls = {}
    for fault in ARM_CONTROLS[inner]:
        faulted = FiveBarTwinAcceptance("bam-fb-arm", faults=(fault,), rev=rev, backend=backend).run_gate(inner)
        red = [m["name"] for m in faulted.get("measurements", []) if m.get("outcome") == "fail"]
        controls[fault] = {"injected": f"fivebar_acceptance fault {fault}", "expected": "fail", "got": faulted["status"],
                           "caught": faulted["status"] == "fail", "red_measurements": red}
    evidence = {**(nominal.get("evidence") or {}), "receipt_schema": RECEIPT_SCHEMA, "deployment": DEPLOYMENT,
                "gate": gate_id, "measured_as": f"bam-fb-arm {inner} ({backend} backend)",
                "arm_of_record": "North Shore's row station arm is 'a BAM five-bar' (models.NORTH_SHORE); its boards of "
                                 "record are bam_fb_v2's (bam-fb-arm), the only built one", "controls": controls}
    answer = _with_controls(nominal["status"], evidence, controls)
    if nominal.get("measurements"):
        answer["measurements"] = nominal["measurements"]
    return answer


def warmup(name: str, time_factor: float) -> dict:
    return FiveBarTwinAcceptance("bam-fb-arm").execute_joint_trajectory(name, time_factor)


# ------------------------------------------------------------------------------------------------- SR1 (the row's ruler)


def _git(*args: str) -> str:
    return subprocess.run(["git", "-C", str(ROW_BOX), *args], check=True, capture_output=True, text=True).stdout.strip()


def _sr1(rev: str) -> dict:
    sys.path.insert(0, str(ROW_BOX))
    from ruler import model, score

    design = json.loads((ROW_BOX / "solutions" / ROW_SOLUTION / "row.json").read_text())
    params = json.loads((ROW_BOX / "ruler" / "params.json").read_text())
    cases = [c for c in score.read_cases(ROW_BOX, "dev") if c["id"].startswith("north-shore")]
    cards = score.read_cards(ROW_BOX, design)

    def run(row: dict) -> dict:
        out = {}
        for case in cases:
            result = model.evaluate_case(row, case, params, cards)
            out[case["id"]] = {"belt_speed_ok": result["gates"]["belt_speed_ok"],
                               "unknown": [u for u in result.get("unknown", []) if "belt" in u or "speed" in u]}
        return out

    fly_off = params["belt"]["fly_off_speed_m_s"]["value"]
    nominal = run(design)
    faulted_design = json.loads(json.dumps(design))
    faulted_design["belt"]["speed_m_s"] = round(fly_off * 1.2, 6)
    faulted = run(faulted_design)
    parts = {"robot_arm_agent card (s4-bam-five-bar-target)": "fly-off (the card publishes no limit)",
             "human_sorter_bc": params["parts"]["human_sorter_bc"]["max_belt_speed_m_s"]["value"]}
    ok = bool(nominal) and all(r["belt_speed_ok"] for r in nominal.values())
    caught = bool(faulted) and not any(r["belt_speed_ok"] for r in faulted.values())
    controls = {"belt.above_fly_off": {"injected": f"the row belt set 20 % above fly-off ({fly_off * 1.2:g} m/s; "
                                                  "SR1's own fault)", "expected": "fail",
                                       "got": "pass" if all(r["belt_speed_ok"] for r in faulted.values()) else "fail",
                                       "caught": caught, "cases": faulted}}
    dirty = bool(_git("status", "--porcelain", "--untracked-files=no", "--", "ruler", f"solutions/{ROW_SOLUTION}"))
    evidence = {"receipt_schema": RECEIPT_SCHEMA, "deployment": DEPLOYMENT, "gate": f"{ROW}.SR1",
                "backend": "sorting_row_cell_agent ruler.model.evaluate_case gate belt_speed_ok (the check gates.py "
                           "names) on the deployment's row design, every North Shore case",
                "design": f"sorting_row_cell_agent {_git('rev-parse', 'HEAD')[:9]}:solutions/{ROW_SOLUTION}/row.json"
                          f"{' (dirty)' if dirty else ''}",
                "belt_speed_m_s": design["belt"]["speed_m_s"], "fly_off_speed_m_s": fly_off,
                "station_ratings_m_s": parts, "cases": nominal, "controls": controls,
                "twin_only": {"belt": "design-level: the row's set speed from its design; no row belt drive is chosen, "
                                      "so none is twinned or read back"}}
    return _with_controls("pass" if ok else "fail", evidence, controls)


# ------------------------------------------------------------------------------------------------- robot_skills' driver


def run_gate(gate_id: str, rev: str = REV) -> dict:
    began = time.perf_counter()
    try:
        if gate_id in NO_TWIN:
            answer = {"status": "not_run", "evidence": {"receipt_schema": RECEIPT_SCHEMA, "reason": NO_TWIN[gate_id]}}
        elif gate_id in ARM_GATES:
            answer = _arm_gate(gate_id, rev)
        elif gate_id in GATE_CONTROLS:
            answer = _network_gate(gate_id, rev)
        elif gate_id == f"{ROW}.SR1":
            answer = _sr1(rev)
        else:
            answer = {"status": "not_run", "evidence": {"reason": f"{gate_id} is not a North Shore M1 gate"}}
        if answer["status"] != "not_run":
            answer["evidence"]["drivers"] = repo_shas(("driver_moteus", "bam_pilot_cell_acceptance", "driver_realsense",
                                                       "robot_components", "like_keras", "robot_msgs"))
    except Exception as error:  # noqa: BLE001 - a driver error is a failed gate, with its reason
        answer = {"status": "fail", "evidence": {"receipt_schema": RECEIPT_SCHEMA, "error": f"{type(error).__name__}: {error}"}}
    answer["duration_s"] = round(time.perf_counter() - began, 4)
    return answer


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="north_shore_acceptance", description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="verb", required=True)
    one = sub.add_parser("gate", help="one gate (nominal + its controls), one JSON line")
    one.add_argument("gate")
    one.add_argument("--rev", default=REV)
    net = sub.add_parser("network", help="one network run, optionally under faults, one JSON line")
    net.add_argument("--fault", action="append", default=[], choices=sorted(NETWORK_CONTROLS))
    warm = sub.add_parser("warmup", help="PreflightCheck's warm-up on the twin arm, one JSON line")
    warm.add_argument("name")
    warm.add_argument("--time-factor", type=float, default=0.1)
    args = parser.parse_args(argv)
    if args.verb == "gate":
        print(json.dumps(run_gate(args.gate, args.rev), default=str))
    elif args.verb == "network":
        print(json.dumps(NorthShoreTwin(args.fault).network(), default=str))
    else:
        print(json.dumps(warmup(args.name, args.time_factor), default=str))
    return 0


if __name__ == "__main__":
    sys.exit(main())
