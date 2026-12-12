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
- **the row's computer**: ASSUMED the pilot cell's mini PC class (robot_skills ``models.NORTH_SHORE_ASSUMED``, robotparts
  beelink-mini-pc-unidentified, as cell-3lf70284): its twin is driver_computer's ``ReplayComputer`` playing the pilot
  mini PC's archived Dec 8 sample under the row's placeholder hostname, read through its ComputePart on the Deployment.
- **SR1** is the sorting row box's own ``belt_speed_ok`` (the check gates.py names) on the deployment's row design (s17's
  row.json) and its North Shore case (north-shore-rwc-row1): the set speed against fly-off and every station's rating.
- **staircase_up, baler**: CANDIDATE MODELS, ASSUMED, NOT BOUGHT (``models.NORTH_SHORE_ASSUMED``): the PFlow M Series VRC
  and the Harmony HM-2R185 baler, each a twin + driver stub in ``north_shore_candidates`` in its ConveyorComponent on
  the same Deployment; their C1 passes in SIM only, and every row says "candidate model, assumed, not bought". SC1
  ("fits its envelope AS BUILT", a human witness) stays not_run: nothing is built.
- **L1's handshake**: one robot_components ``ReadySignal`` per cell, wired downstream to upstream (baler -> sorting_row
  -> staircase_up), each fed by its cell controller's ready bit (twinned: no controller exists). A cell handshakes when
  its ``ready`` is on, which needs its own bit and everything downstream; the control drops the baler's.

Every pick is read from robot_skills' committed ``models.py`` (``ROBOT_SKILLS_REV``, default origin/main), so one edit
there changes the twin; the receipt names the commit.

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
    BOARDS, HZ, DeviceOfRecord, PilotCellTwinAcceptance, _check, _Placed, _Rows, _short, _verdict,
    add_driver_sources, c1_status, read_record, repo_shas,
)
from bam_pilot_cell_acceptance.mini_pc import ARCHIVE, MiniPcArchive  # noqa: E402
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
ROBOT_SKILLS = Path(os.environ.get("ROBOT_SKILLS_DIR", "/home/bam/robot_skills"))
ROBOT_SKILLS_REV = os.environ.get("ROBOT_SKILLS_REV", "origin/main")
MODELS_PY = "src/robot_skills/tasks/acceptance/models.py"
CANDIDATE = "candidate model, assumed, not bought"
CELLS = ("staircase_up", "sorting_row", "baler")  # flow order: upstream first
# WHY longer than the pilot's 0.3 s: each ReadySignal hears its neighbour one tick later (measured 2026-12-11: the baler
# on at tick 2, the row at 3, the staircase at 4), so the line's handshake settles after len(CELLS) + 1 ticks; judged on
# the last value, with every tick's value in the receipt (`trace`).
NS_RUN_S = 1.0
ROW_DEVICES = (*STATION_DEVICES, "row_computer")
CELL_DEVICES = {"staircase_up": ("lift",), "sorting_row": ROW_DEVICES, "baler": ("baler",)}
RELEASE_RUNS = Path(os.environ.get("NORTH_SHORE_RELEASE_RUNS", Path.home() / ".cache/driver_moteus/north_shore_release_runs"))

NETWORK_CONTROLS = {
    "camera.unplugged": "the station's overhead D435 unplugged: no device enumerates with its serial (ST1's own fault)",
    "overhead.wrong_serial": "the station's camera answers the pilot's side D435 serial (another camera in its place)",
    "belt.unplugged": "the row's belt drive unplugged: CAN 51 absent from its bus (C1's own fault)",
    "belt.wrong_can_id": "the belt board flashed as CAN 52 instead of 51",
    "arm.j2_wrong_can_id": "the arm's J2 board answers on a CAN id no board of record uses",
    "row_computer.unplugged": "the row computer off the network: its ComputePart answers nothing",
    "row_computer.wrong_hostname": "another mini PC answers in the row computer's place (hostname cell-00000000)",
    "lift.unplugged": "the staircase lift's candidate twin unplugged: no answer to read or identity",
    "lift.wrong_model": "another lift answers in its place (PFlow F Series, not the M Series of record)",
    "baler.unplugged": "the baler's candidate twin unplugged: no answer to read or identity",
    "baler.wrong_model": "another baler answers in its place (Harmony HM-60, not the HM-2R185 of record)",
    "baler.ready_never_asserted": "the baler's controller never asserts ready (L1's own fault: drop one cell's ready)",
    "sorting_row.ready_never_asserted": "the sorting row's controller never asserts ready",
}
WRONG_MODEL = {"lift": ("PFlow", "F Series"), "baler": ("Harmony", "HM-60")}
GATE_CONTROLS = {
    f"{STATION}.ST1": ("camera.unplugged", "overhead.wrong_serial", "belt.unplugged", "arm.j2_wrong_can_id"),
    f"{ROW}.C1": ("belt.unplugged", "belt.wrong_can_id", "camera.unplugged", "row_computer.unplugged",
                  "row_computer.wrong_hostname"),
    "sorting_line.staircase_up.C1": ("lift.unplugged", "lift.wrong_model"),
    "sorting_line.baler.C1": ("baler.unplugged", "baler.wrong_model"),
    "sorting_line.L1": ("baler.ready_never_asserted", "sorting_row.ready_never_asserted", "belt.unplugged",
                        "lift.unplugged"),
}
ARM_GATES = {f"{ARM}.servo.S1": "servo.S1", f"{ARM}.servo.S2": "servo.S2", f"{ARM}.servo.S3": "servo.S3",
             f"{ARM}.servo.S5": "servo.S5", f"{ARM}.A1": "A1"}
# One joint's faults per gate (fivebar_acceptance.FAULTS): J2, the board of the 2026-11-22 swap.
ARM_CONTROLS = {"servo.S1": ("j2.S1", "j2.S1.uuid", "j2.S1.image"), "servo.S2": ("j2.S2",), "servo.S3": ("j2.S3",),
                "servo.S5": ("j2.S5",), "A1": ("A1",)}
NO_TWIN = {
    "sorting_line.staircase_up.SC1": "'fits its envelope AS BUILT' (human witness): nothing is built (the lift is a "
                                     f"{CANDIDATE}) and no CAD of it exists; a twin of an unbought machine never "
                                     "witnesses an as-built fit",
}
TWIN_ONLY = {
    "arm": "bam_fb_v2's seven firmware-twin boards (a port of moteus e158ce7; servo.S1 boots the recorded releases), "
           "at rest; the identities of record are bam-fb-arm's, the one built BAM five-bar",
    "station": "the pilot station's camera + belt identities (the only built BAM station); North Shore names no unit",
    "belt": "conveyor.py's TWIN_CONFIG board with CELL_BELT's load (the pilot's belt drive), not a 17 m row belt",
    "camera": "driver_realsense FirmwareTwin over an ideal scene (no optics)",
    "adapters": "FdcanusbPart.twin: the adapter's text line simulated",
    "row_computer": "driver_computer ReplayComputer of the pilot mini PC's archived Dec 8 sample under the row's "
                    "placeholder hostname (the row computer is ASSUMED the same class; nothing is provisioned)",
    "lift": f"{CANDIDATE}: north_shore_candidates.PflowMSeriesLift twin (robotparts pflow-m-series)",
    "baler": f"{CANDIDATE}: north_shore_candidates.HarmonyHm2r185Baler twin (robotparts harmony-hm-2r185)",
    "ready": "each cell controller's ready bit is twinned (asserted every step; no controller exists); the ReadySignal "
             "chain between the cells is robot_components' own",
    "network": "every twinned device and every cell's ReadySignal in ONE like_keras Deployment 'north_shore' "
               "(realtime False)",
}


def _status(verdicts: list[str]) -> str:
    """fail if any fails; pass only when all pass; partial when any passes; else not_run (the roadmap's five states)."""
    if "fail" in verdicts:
        return "fail"
    if verdicts and all(v == "pass" for v in verdicts):
        return "pass"
    return "partial" if any(v in ("pass", "partial") for v in verdicts) else "not_run"


# ------------------------------------------------------------------------------------------------- the network twin


def read_assumed(rev: str = ROBOT_SKILLS_REV) -> tuple[dict, str]:
    """robot_skills' ``models.NORTH_SHORE_ASSUMED`` at a committed ref (never the shared checkout's working tree, which
    peers edit), read with ast.literal_eval: ({cell path: pick}, "robot_skills <sha>:models.py")."""
    import ast

    sha = subprocess.run(["git", "-C", str(ROBOT_SKILLS), "rev-parse", rev], check=True, capture_output=True,
                         text=True).stdout.strip()
    source = subprocess.run(["git", "-C", str(ROBOT_SKILLS), "show", f"{sha}:{MODELS_PY}"], check=True,
                            capture_output=True, text=True).stdout
    for node in ast.parse(source).body:
        if isinstance(node, ast.Assign) and any(getattr(t, "id", "") == "NORTH_SHORE_ASSUMED" for t in node.targets):
            return ast.literal_eval(node.value), f"robot_skills {sha[:9]} ({rev}):{MODELS_PY} NORTH_SHORE_ASSUMED"
    raise LookupError(f"robot_skills {sha[:9]}:{MODELS_PY} has no NORTH_SHORE_ASSUMED")


def _cell_controller():
    """The twin of a cell controller's ready bit: on every step, or never asserted (None) under its fault."""
    import dataclasses

    import like_keras as lk
    from robot_msgs.control import SwitchState

    class CellControllerTwin(lk.Component):
        ready = lk.Out("control/SwitchState")

        @dataclasses.dataclass(frozen=True)
        class Params:
            asserted: bool = True

        def forward(self):
            return SwitchState(name=("ready",), on=True) if self.params.asserted else None

    return CellControllerTwin


class NorthShoreTwin(PilotCellTwinAcceptance):
    """The facility's twinned devices and every cell's ready handshake in one like_keras Deployment, each device judged
    with the pilot app's identity + readback. Reuses its record readers and judges; builds only North Shore's cells."""

    def __init__(self, faults=(), *, rev: str = REV, assumed: tuple[dict, str] | None = None,
                 mini_pc: MiniPcArchive | None = None) -> None:  # noqa: D107 - the pilot's __init__ reads its mini PC
        self.faults = frozenset(faults)
        unknown = sorted(self.faults - set(NETWORK_CONTROLS))
        if unknown:
            raise ValueError(f"no fault {unknown} on North Shore's network; faults: {sorted(NETWORK_CONTROLS)}")
        self.rev = rev
        add_driver_sources()
        pilot, self.commit = read_record(rev)
        self.side_serial = pilot["side_d435"].identity["serial"]
        self.devices = {name: pilot[name] for name in STATION_DEVICES}
        self.assumed, self.assumed_source = assumed or read_assumed()
        computer = self.assumed["sorting_line/sorting_row"]
        self.devices["row_computer"] = DeviceOfRecord(
            "row_computer", "computer", {"hostname": computer["hostname"]},
            f"{self.assumed_source}['sorting_line/sorting_row']", "driver_computer", "ComputePart",
            note=f"ASSUMED: {computer['assumption']} (robotparts {computer['part']})")
        for cell, device in (("staircase_up", "lift"), ("baler", "baler")):
            pick = self.assumed[f"sorting_line/{cell}"]
            self.devices[device] = DeviceOfRecord(
                device, device, {"manufacturer": pick["manufacturer"], "model": pick["model"]},
                f"{self.assumed_source}['sorting_line/{cell}']", "north_shore_candidates", "ConveyorComponent",
                note=f"{CANDIDATE}: {pick['assumption']} (robotparts {pick['part']})")
        self.mini_pc = mini_pc or MiniPcArchive.read(Path(os.environ.get("BAM_PILOT_MINIPC_ARCHIVE", ARCHIVE)),
                                                     {"hostname": "cell-3lf70284"})
        self._clock_s = 0.0

    # ------------------------------------------------------------------ the row computer's twin
    def _row_computer_snapshot(self) -> tuple[dict, str]:
        """The pilot mini PC's archived sample (same class, assumed) under the row's hostname, else a nominal one."""
        hostname = self.devices["row_computer"].identity["hostname"]
        if "row_computer.wrong_hostname" in self.faults:
            hostname = "cell-00000000"
        if self.mini_pc.snapshot is not None:
            readings = {**self.mini_pc.snapshot["readings"], "hostname": hostname}
            return ({"time": self.mini_pc.snapshot["time"], "readings": readings},
                    f"pilot mini PC cell-3lf70284's archived sample {self.mini_pc.state_source.get('path')} "
                    f"(sha256 {str(self.mini_pc.state_source.get('sha256'))[:12]}), hostname replaced")
        reason = self.mini_pc.state_source.get("reason", "no archive")
        return ({"time": 1.0e9, "readings": {"hostname": hostname, "boot_time": 1.0e9 - 3600.0,
                                             "loadavg": [0.5, 0.5, 0.5]}},
                f"nominal sample (the pilot archive was not readable: {reason})")

    def _parts(self):
        from driver_computer.computer import ReplayComputer
        from driver_moteus.fdcanusb_part import FdcanusbPart
        from driver_realsense import FirmwareTwin, IdealScene
        from driver_realsense.part import RealSenseCameraPart
        from north_shore_candidates import MACHINES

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
        if "row_computer.unplugged" in self.faults:
            errors["row_computer"] = "unplugged: no computer answers on the row's network"
        else:
            snapshot, self.row_computer_seed = self._row_computer_snapshot()
            build("row_computer", lambda: _Placed("ComputePart", ReplayComputer([snapshot])))  # named by its hostname
        for device in ("lift", "baler"):
            build(device, lambda device=device: _Placed("ConveyorComponent", MACHINES[device](
                device, unplugged=f"{device}.unplugged" in self.faults,
                answers_as=WRONG_MODEL[device] if f"{device}.wrong_model" in self.faults else None)))
        return built, errors

    # ------------------------------------------------------------------ identity of the North Shore-only devices
    def _identity(self, name, placed, last):
        if name in ("lift", "baler"):
            want = dict(self.devices[name].identity)
            found = placed.part.identity()
            got = {key: found.get(key) for key in want}
            wrong = sorted(key for key in want if got[key] != want[key])
            return _check("fail" if wrong else "pass", want=want, got=got, differs=wrong or None,
                          candidate=found.get("candidate"), unknown=found.get("unknown"),
                          route=f"{name}'s driver identity(): {found.get('route')}")
        if name == "row_computer":
            state = last.get("read")
            got = getattr(state, "name", None)
            want = dict(self.devices[name].identity)
            return _check("pass" if got == want["hostname"] else "fail", want=want, got={"hostname": got},
                          route="ComputerState.name (the host name) through the like_keras Deployment",
                          assumed=self.devices[name].note)
        return super()._identity(name, placed, last)

    def _readback_computer(self, seen: dict, seed: str) -> dict:
        state, dx = seen.get("read"), seen.get("diagnostics")
        level = getattr(dx, "level", None)
        readings = {}
        if state is not None:
            readings = {"name": state.name, "uptime_s": state.uptime, "load_average": list(state.load_average)}
        ok = state is not None and level in ("ok", "warn")
        return _check("pass" if ok else "fail", readings=readings, seed=seed,
                      diagnostics={"level": level, "message": getattr(dx, "message", None)},
                      route="like_keras Deployment 'north_shore' -> ComputePart.read")

    # ------------------------------------------------------------------ the run
    def network(self) -> dict:
        """Build every twin and every cell's ReadySignal, place them in ONE like_keras Deployment, run it, then judge
        each device's identity + readback and each cell's ready."""
        import like_keras as lk
        import robot_components as rc
        from like_keras.data_recorder import DataRecorder
        from robot_components.hardware import part_component
        from robot_components.ready import asserted

        began = time.perf_counter()
        self.row_computer_seed = None
        placed, errors = self._parts()
        rows = _Rows()
        components: dict = {}
        controller = _cell_controller()
        with lk.System("north_shore") as facility:
            for name, item in placed.items():
                if item.component == "ComputePart":
                    component = part_component(item.part, item.part.contract, hz=HZ)
                else:
                    component = getattr(rc, item.component)(driver=item.part)
                facility.add(component, name)
                components[name] = component
            downstream = None
            for cell in reversed(CELLS):  # WHY downstream first: each cell hears the one it feeds
                bit = facility.add(controller(asserted=f"{cell}.ready_never_asserted" not in self.faults),
                                   f"{cell}_controller")
                wires = {"local_ready": bit.o.ready}
                if downstream is not None:
                    wires["downstream_ready"] = downstream.o.ready
                signal = facility.add(rc.ReadySignal(end_of_line=downstream is None), f"{cell}_ready", **wires)
                components[f"{cell}_controller"], components[f"{cell}_ready"] = bit, signal
                downstream = signal
        deployment = lk.Deployment(facility, realtime=False, recorder=DataRecorder(rows))
        for component in components.values():
            deployment.place(component, hz=HZ)
        deployment.start(until=NS_RUN_S)
        deployment.stop()
        last: dict[str, dict] = {}
        ready_trace: dict[str, list] = {}
        for topic, value, _ in rows.rows:
            _, name, port = topic.split(".", 2) if topic.count(".") >= 2 else ("", topic, "")
            last.setdefault(name, {})[port] = value
            if port == "ready":
                ready_trace.setdefault(name, []).append(getattr(value, "on", None))

        devices: dict[str, dict] = {}
        for name, record in self.devices.items():
            row = {"kind": record.kind, "driver": record.driver, "component": record.component,
                   "record": dict(record.identity), "record_source": record.source}
            if name in ("lift", "baler"):
                row["candidate"] = CANDIDATE
            if name in errors:
                row.update(verdict="fail", reason=f"could not build its twin: {errors[name]}",
                           identity=_check("not_run"), readback=_check("not_run"))
            else:
                seen = last.get(name, {})
                if name == "row_computer":
                    readback = self._readback_computer(seen, self.row_computer_seed)
                else:
                    readings = {p: _short(seen[p]) for p in ("current_state", "current_config") if p in seen}
                    dx = seen.get("diagnostics")
                    level = getattr(dx, "level", None)
                    readback = _check("pass" if readings and level != "error" else "fail", readings=readings,
                                      diagnostics={"level": level, "message": getattr(dx, "message", None)},
                                      route=f"like_keras Deployment 'north_shore' -> {record.component}"
                                            ".current_state / current_config")
                try:
                    identity = self._identity(name, placed[name], seen)
                except Exception as error:  # noqa: BLE001 - an identity query that raised is a failed identity
                    identity = _check("fail", error=f"{type(error).__name__}: {error}")
                row.update(verdict=_verdict(identity["status"], readback["status"]), identity=identity,
                           readback=readback)
            if record.note:
                row["note"] = record.note
            devices[name] = row
        ready = {cell: {"ready": asserted(last.get(f"{cell}_ready", {}).get("ready")),
                        "local_ready": asserted(last.get(f"{cell}_controller", {}).get("ready")),
                        "heard": f"north_shore.{cell}_ready.ready",
                        "trace": ready_trace.get(f"{cell}_ready", [])} for cell in CELLS}
        for item in placed.values():
            try:
                item.part.close()
            except Exception:  # noqa: BLE001, S110 - closing a twin never changes a verdict
                pass
        self._clock_s += time.perf_counter() - began
        return {"status": c1_status(r["verdict"] for r in devices.values()), "faults": sorted(self.faults),
                "devices": devices, "ready": ready,
                "deployment": {"system": "north_shore", "hz": HZ, "run_s": NS_RUN_S, "realtime": False,
                               "components": {n: type(c).__name__ for n, c in components.items()}},
                "assumed": {"source": self.assumed_source, "picks": self.assumed},
                "duration_s": round(time.perf_counter() - began, 3)}


def _row_of(network: dict, names) -> dict:
    devices = {n: network["devices"][n] for n in names}
    return {"status": c1_status(r["verdict"] for r in devices.values()) if devices else "not_run", "devices": devices}


def judge(gate_id: str, network: dict) -> dict:
    """One network gate's status + rows, from one network run."""
    if gate_id == f"{STATION}.ST1":
        return _row_of(network, STATION_DEVICES)
    for cell, devices in CELL_DEVICES.items():
        if gate_id == f"sorting_line.{cell}.C1":
            row = _row_of(network, devices)
            if cell != "sorting_row":
                row["candidate"] = CANDIDATE
            return row
    if gate_id == "sorting_line.L1":
        cells = {}
        for cell, devices in CELL_DEVICES.items():
            present = _row_of(network, devices)["status"]
            ready = network["ready"][cell]
            handshake = "pass" if ready["ready"] else "fail"
            cells[cell] = {"present": present, "handshake": handshake,
                           "verdict": "fail" if "fail" in (present, handshake) else present,
                           "ready": ready["ready"], "local_ready": ready["local_ready"], "heard_on": ready["heard"],
                           "reason": "present = the cell's C1 devices on the network; handshake = its ReadySignal "
                                     "on, which needs its own ready and every cell downstream of it"}
            if cell != "sorting_row":
                cells[cell]["candidate"] = CANDIDATE
        failing = {n: r for n, r in network["devices"].items() if r["verdict"] == "fail"}
        return {"status": c1_status(c["verdict"] for c in cells.values()), "cells": cells, "failing_devices": failing}
    raise KeyError(gate_id)


def _network_gate(gate_id: str, rev: str) -> dict:
    first = NorthShoreTwin(rev=rev)
    shared = {"rev": rev, "assumed": (first.assumed, first.assumed_source), "mini_pc": first.mini_pc}
    nominal_run = first.network()
    nominal = judge(gate_id, nominal_run)
    controls = {}
    for fault in GATE_CONTROLS[gate_id]:
        faulted = judge(gate_id, NorthShoreTwin((fault,), **shared).network())
        rows = faulted.get("devices") or faulted.get("failing_devices") or {}
        red = [n for n, r in rows.items() if r["verdict"] == "fail"]
        controls[fault] = {"injected": NETWORK_CONTROLS[fault], "expected": "fail", "got": faulted["status"],
                           "caught": faulted["status"] == "fail", "failing_devices": red,
                           "devices": {n: rows[n] for n in red}}
        if "cells" in faulted:
            controls[fault]["failing_cells"] = {c: {k: v for k, v in r.items() if k != "reason"}
                                                for c, r in faulted["cells"].items() if r["verdict"] == "fail"}
    candidates = sorted(n for n in nominal.get("devices", {}) if n in ("lift", "baler"))
    if gate_id == "sorting_line.L1":
        candidates = ["lift", "baler"]
    evidence = {"receipt_schema": RECEIPT_SCHEMA, "deployment": DEPLOYMENT, "gate": gate_id,
                "backend": "North Shore's twinned devices, each the real driver's part (or a candidate's twin) in its "
                           "typed robot_components component, and every cell's ReadySignal, all in ONE like_keras "
                           "Deployment",
                "facts": f"bam_dev_pkgs {first.commit} ({rev}) via bam_pilot_cell_acceptance.read_record; picks from "
                         f"{first.assumed_source}",
                **({"candidate": f"{CANDIDATE}: {', '.join(candidates)} are twins of machines nobody has bought; this "
                                 "is sim evidence of the interface, never of a real machine"} if candidates else {}),
                **{k: v for k, v in nominal.items() if k != "status"},
                "assumed": nominal_run["assumed"],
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
                                                       "north_shore_candidates", "driver_computer", "robot_drivers",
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
