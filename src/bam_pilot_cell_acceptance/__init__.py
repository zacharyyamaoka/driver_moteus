"""Pilot cell M1 gate C1 ("every device of the system/wiring description present") for bam_fb_pilot_nov_28_2026, on a
whole-deployment twin: every device of record, each the real driver's part on its own twin inside its typed
robot_components component, all placed in ONE like_keras Deployment; each answers its identity + one readback, matched
against the identity of record.

    from bam_pilot_cell_acceptance import PilotCellTwinAcceptance
    PilotCellTwinAcceptance().run_c1()                                  # {"status", "devices": {name: row}, ...}
    PilotCellTwinAcceptance(faults=("belt.unplugged",)).run_c1()        # the negative control: C1 must read fail
    PilotCellTwinAcceptance().run_gate("C1")                            # nominal + every control (robot_skills' driver)

    python -m bam_pilot_cell_acceptance gate C1
    python -m bam_pilot_cell_acceptance c1 --fault belt.unplugged

``tools/record_pilot_cell_acceptance.py`` hands this to robot_skills' pick_cell tree (``only=C1``), as
record_fivebar_acceptance.py does for the arm: the pilot application measures, robot_skills records.

The cell (rows, in the order the receipt lists them):

- **arm_adapter** fdcanusb 0607623A (``FdcanusbPart.twin`` in ``CanBusComponent``) and the five-bar's seven moteus boards
  j1..claw, CAN 11-17 (``MoteusServoPart`` on one ``SharedTwinBus`` of firmware-twin boards, each in ``ServoComponent``):
  the boards of record are fivebar_acceptance.read_arm("bam-fb-arm"): the bam_fb_v2 folder + record at bam_dev_pkgs.
- **belt_adapter** fdcanusb 12038DC8 and the **belt**, ``ConveyorPart`` on CAN 51 (``ConveyorComponent``), its board a
  firmware twin on its own bus. No folder exists for the belt drive (bam_robot_descriptions hardware/README "Not made"),
  so its identity of record is the CAN id + adapter alone (conveyor.py CELL_BELT_*), no uuid.
- **overhead_d435 / side_d435** (driver_realsense ``FirmwareTwin``, serial-matched, ``RgbdCameraComponent``).
- **obsbot** (driver_obsbot firmware twin, ``CameraComponent``); **hikrobot** MV-CL043 (driver_hikrobot,
  ``CameraComponent``); **chnspec** FS-19S (driver_chnspec, ``HyperspectralCameraComponent``); **lamps** (driver_iot_relay
  ``LightPart``, ``SwitchComponent``).
- **mini_pc**: compare the hostname in the pulled recorder status to cell-3lf70284. Separately, replay the Dec 8
  uptime and kernel load sample from that mini PC archive into its typed ComputePart. Each observation carries its own
  time and source. **feeder_belt**: no driver: not_run.

Identity is matched against the record. Readback requires a measured state or configuration on the Deployment
and checks the component's diagnostics. ComputePart publishes its ComputerState on ``read``. A device fails if
either check fails, passes if both pass, and is partial if only one passes. Two unavailable checks give not_run. C1: fail if any device fails, pass only when every device passes, else partial.

What is the twin's (``twin_only`` in the evidence): apart from the archived mini PC, each twin identity is seeded from
the record. A nominal match proves the simulated path; the controls exercise mismatches.
Identity route: the adapters' serial arrives in ``current_state`` (CanBusStatus.adapter) through the Deployment; the
boards' uuid / the belt's CAN reply are asked of the bus after the run (no robot_components port carries an identity
yet); the D435s' and the Hikrobot's serial is the opened device's. The OBSBOT, FS-19S and lamps are judged through their
driver's own ``identity()`` (``DRIVER_IDENTITY``): the OBSBOT's USB descriptor (model, 3564:fef4; the Tiny 4K reports no
USB serial, so none is matched), the FS-19S's GetModel / GetSN on its SDK serial channel, each twin seeded from the record
and each with a wrong-identity control. The lamps' path has no identity query at all (relay sketch, relay server and the
IoT relay itself carry no id or version): their identity reads not_run with the driver's reason, so they stay partial.
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any

from .mini_pc import ARCHIVE, MiniPcArchive

from driver_moteus.fivebar_acceptance import BAM_DEV_PKGS, REV, FiveBarTwinAcceptance, read_arm

DEPLOYMENT = "bam_fb_pilot_nov_28_2026"
GATE = "C1"
RECEIPT_SCHEMA = "driver_moteus/pilot-cell-c1-twin/1"
HOME = Path.home()
# WHY sources on sys.path (as robot_components' tests/test_conveyor_and_camera_parts.py): each driver has its own venv,
# and the cell needs them all in one process; a driver's env variable points at a worktree instead.
DRIVER_REPOS = ("driver_realsense", "driver_obsbot", "driver_hikrobot", "driver_chnspec", "driver_iot_relay",
                "robot_drivers", "driver_computer")
PILOT = "src/deployments/bam_fb_pilot_nov_28_2026"
SIDE_SERIAL_RECORD = ("trajectory_tracking_agent",
                      "experiments/physical_tracking/bam_fb_clock_bridge_readiness.json")
HZ = 10.0
RUN_S = 0.3
CONTROLS = {
    "belt.unplugged": "the belt drive unplugged: CAN 51 absent from its twin bus (the gate's own fault)",
    "belt.wrong_can_id": "the belt board flashed as CAN 52 instead of 51",
    "overhead.wrong_serial": "the overhead D435 answers the side camera's serial (cables crossed)",
    "obsbot.wrong_model": "another OBSBOT in the cell's USB socket: its twin answers 3564:1234 'OBSBOT Meet 2'",
    "chnspec.wrong_serial": "another FS-19S sensor on COM11: its twin answers GetSN ZP000000000000000X",
}
# The three devices judged through their driver's own identity(): record key -> identity() key.
DRIVER_IDENTITY = {"obsbot": {"model": "model", "usb_vendor": "usb_vendor", "usb_product": "usb_product"},
                   "chnspec": {"model": "model", "serial": "serial_number"},
                   "lamps": {}}
# Measured where the FS-19S's identity of record was read: GetModel / GetSN on COM11, 2026-11-14.
CHNSPEC_RECORD = ("hyper_rgb", "docs/hsi-com-port-scan.md")
BOARDS = ("j1", "j2", "c1", "w1", "w2", "w3", "claw")


def add_driver_sources() -> None:
    for repo in DRIVER_REPOS:
        source = Path(os.environ.get(f"{repo.upper()}_SRC", HOME / repo)) / "src"
        if source.is_dir() and str(source) not in sys.path:
            sys.path.insert(0, str(source))


def _git(repo: Path, *args: str) -> str:
    return subprocess.run(["git", "-C", str(repo), *args], check=True, capture_output=True, text=True).stdout.strip()


# ---------------------------------------------------------------------------------------------------------- the record


@dataclass(frozen=True)
class DeviceOfRecord:
    name: str
    kind: str
    identity: Mapping[str, Any]
    source: str
    driver: str = ""  # the repo of its driver; "" = no driver exists
    component: str = ""
    note: str = ""


def read_record(rev: str = REV) -> tuple[dict[str, DeviceOfRecord], str]:
    """Every device of the pilot cell with its identity of record and where that was read. Returns (devices, the
    bam_dev_pkgs commit read)."""
    from driver_moteus.conveyor import CELL_BELT_CAN_ID, CELL_BELT_FDCANUSB

    boards, sha = read_arm("bam-fb-arm", rev)
    adapters = {b.adapter_serial for b in boards.values()}
    if len(adapters) != 1:
        raise ValueError(f"bam_fb_v2's boards name {len(adapters)} adapters: {sorted(adapters)}")
    (arm_adapter,) = adapters
    devices: dict[str, DeviceOfRecord] = {
        "arm_adapter": DeviceOfRecord("arm_adapter", "can_bus", {"serial": arm_adapter},
                                      f"bam_dev_pkgs {sha[:9]}:src/core/bam_robot_descriptions/hardware/bam_fb_v2 (bus)",
                                      "driver_moteus", "CanBusComponent")}
    for joint, board in boards.items():
        devices[joint] = DeviceOfRecord(joint, "servo", {"can_id": board.can_id, "uuid": board.uuid},
                                        f"{board.sources['folder']} + {board.sources['record']}", "driver_moteus",
                                        "ServoComponent")
    devices["belt_adapter"] = DeviceOfRecord(
        "belt_adapter", "can_bus", {"serial": CELL_BELT_FDCANUSB},
        "driver_moteus conveyor.py CELL_BELT_FDCANUSB (hyper_rgb belt_config port)", "driver_moteus", "CanBusComponent")
    devices["belt"] = DeviceOfRecord(
        "belt", "conveyor", {"can_id": CELL_BELT_CAN_ID, "adapter": CELL_BELT_FDCANUSB},
        "driver_moteus conveyor.py CELL_BELT_CAN_ID / CELL_BELT_FDCANUSB (hyper_rgb belt_config)", "driver_moteus",
        "ConveyorComponent", note=f"no hardware folder for the belt drive (bam_dev_pkgs {sha[:9]}:"
        "src/core/bam_robot_descriptions/hardware/README.md 'Not made'): no uuid of record")
    calibration = [Path(p).name for p in _git(BAM_DEV_PKGS, "ls-tree", "--name-only", sha, f"{PILOT}/calibration/")
                   .splitlines()]
    overhead = [n.removeprefix("overhead_d435_") for n in calibration if n.startswith("overhead_d435_")]
    if len(overhead) != 1:
        raise ValueError(f"{PILOT}/calibration names {len(overhead)} overhead D435s")
    devices["overhead_d435"] = DeviceOfRecord(
        "overhead_d435", "camera_rgbd", {"serial": overhead[0]},
        f"bam_dev_pkgs {sha[:9]}:{PILOT}/calibration/overhead_d435_{overhead[0]}", "driver_realsense",
        "RgbdCameraComponent")
    repo, path = SIDE_SERIAL_RECORD
    side_repo = HOME / "bam_ws" / "src" / "dev" / repo
    side_sha = _git(side_repo, "rev-parse", "HEAD")
    side = json.loads(_git(side_repo, "show", f"{side_sha}:{path}"))["camera_and_scorer"]["bam_fb_side_d435_serial"]
    devices["side_d435"] = DeviceOfRecord(
        "side_d435", "camera_rgbd", {"serial": side},
        f"{repo} {side_sha[:9]}:{path} camera_and_scorer.bam_fb_side_d435_serial", "driver_realsense",
        "RgbdCameraComponent", note="the pilot deployment folder names no side camera; this is the arm's tracking record")
    from driver_obsbot.devices import OBSBOT_TINY_4K

    devices["obsbot"] = DeviceOfRecord(
        "obsbot", "camera_rgb", {"model": "OBSBOT Tiny 4K", "usb_vendor": f"{OBSBOT_TINY_4K.vendor_id:04x}",
                                 "usb_product": f"{OBSBOT_TINY_4K.product_id:04x}"},
        f"bam_dev_pkgs {sha[:9]}:{PILOT}/description/system.py ObservabilityCamera (part 'OBSBOT Tiny 4K') + "
        "driver_obsbot devices.py OBSBOT_TINY_4K (Usb 3564:fef4)", "driver_obsbot", "CameraComponent",
        note="real route: the mini PC's door (LAN :47911); twinned here. No serial of record: the Tiny 4K reports no "
             "USB serial (driver_obsbot identity() 'unknown')")
    from driver_hikrobot.part import HikrobotConfig

    devices["hikrobot"] = DeviceOfRecord(
        "hikrobot", "camera_rgb", {"serial": HikrobotConfig().serial},
        "driver_hikrobot part.py HikrobotConfig.serial (read back on the real MV-CL043 2026-12-03)", "driver_hikrobot",
        "CameraComponent")
    from driver_chnspec.base import SENSOR_MODEL, SENSOR_SERIAL

    repo, path = CHNSPEC_RECORD
    measured = HOME / repo
    try:
        where = f"{repo} {_git(measured, 'rev-parse', 'HEAD')[:9]}:{path}"
    except (OSError, subprocess.CalledProcessError):
        where = f"{repo}:{path}"
    devices["chnspec"] = DeviceOfRecord(
        "chnspec", "camera_hyperspectral", {"model": SENSOR_MODEL, "serial": SENSOR_SERIAL},
        f"{where} (GetModel / GetSN on COM11, measured 2026-11-14), as driver_chnspec base.py SENSOR_MODEL / "
        "SENSOR_SERIAL", "driver_chnspec", "HyperspectralCameraComponent",
        note="FSP261001 (the CHNSpec instrument's calibration file) is reported as identity.instrument, not matched: "
             "it is a file on the box, not a device answer")
    devices["lamps"] = DeviceOfRecord(
        "lamps", "switch", {"part": "8 x 150 W halogen bars behind an IoT power relay"},
        f"bam_dev_pkgs {sha[:9]}:{PILOT}/description/system.py HalogenLamps", "driver_iot_relay", "SwitchComponent")
    devices["mini_pc"] = DeviceOfRecord(
        "mini_pc", "computer", {"hostname": "cell-3lf70284"},
        f"bam_dev_pkgs {sha[:9]}:src/core/bam_robot_descriptions/hardware/README.md (mini PC cell-3lf70284)",
        "driver_computer", "ComputePart")
    devices["feeder_belt"] = DeviceOfRecord(
        "feeder_belt", "conveyor", {"part": "the 2025 feeder belt"},
        f"bam_dev_pkgs {sha[:9]}:{PILOT}/description/system.py BufferBelt ('no driver or code')")
    return devices, sha


# ---------------------------------------------------------------------------------------------------------- helpers


class _Rows:
    """A like_keras data-recorder backend that keeps every row in memory (driver_realsense plot_02's Rows)."""

    def __init__(self) -> None:
        self.rows: list[tuple[str, Any, float]] = []

    def open(self, *arguments: Any, **keywords: Any) -> None:
        pass

    def write(self, topic: str, value: Any, stamp: float, *arguments: Any, **keywords: Any) -> None:
        self.rows.append((topic, value, stamp))

    def frame(self, *arguments: Any, **keywords: Any) -> None:
        pass

    def close(self) -> None:
        pass


def _check(status: str, **evidence: Any) -> dict:
    return {"status": status, **evidence}


def _verdict(identity: str, readback: str) -> str:
    if "fail" in (identity, readback):
        return "fail"
    if identity == readback == "pass":
        return "pass"
    if identity == readback == "not_run":
        return "not_run"
    return "partial"


def c1_status(verdicts: Iterable[str]) -> str:
    verdicts = list(verdicts)
    if "fail" in verdicts:
        return "fail"
    return "pass" if verdicts and all(v == "pass" for v in verdicts) else "partial"


def _short(value: Any, limit: int = 160) -> str:
    text = repr(value)
    return text if len(text) <= limit else text[: limit - 3] + "..."


def repo_shas(modules: Iterable[str]) -> dict[str, dict]:
    """The git commit (and whether its tree was dirty) of each imported module's repo: the code this run used."""
    out: dict[str, dict] = {}
    for name in modules:
        module = sys.modules.get(name)
        if module is None or not getattr(module, "__file__", None):
            continue
        folder = Path(module.__file__).resolve().parent
        try:
            top = Path(_git(folder, "rev-parse", "--show-toplevel"))
            sha = _git(top, "rev-parse", "HEAD")
            dirty = _git(top, "status", "--porcelain", "--untracked-files=no", "--", str(folder))
        except (OSError, subprocess.CalledProcessError):
            continue
        out[name] = {"sha": sha, "repo": str(top), "dirty": bool(dirty)}
    return out


def _driver_identity(name: str, found: Mapping[str, Any], want: Mapping[str, Any]) -> dict:
    """Judge a device through its driver's ``identity()``: each record key against the answer's field
    (``DRIVER_IDENTITY``). A field the device cannot report (None, its reason in ``unknown``) is not judged; when none of
    the record's keys can be, identity is not_run with the driver's reason, never a pass."""

    keys = DRIVER_IDENTITY[name]
    route = f"{name}'s driver identity(): {found.get('route')}"
    got = {key: found.get(field) for key, field in keys.items()}
    judged = {key: value for key, value in got.items() if value is not None}
    if not judged:
        reasons = sorted(set((found.get("unknown") or {}).values())) or ["the driver answered no identity field"]
        return _check("not_run", want=dict(want), got={k: found.get(k) for k in ("manufacturer", "model",
                      "serial_number", "firmware_version")}, reason="; ".join(reasons), route=route)
    wrong = sorted(key for key, value in judged.items() if str(value) != str(want.get(key)))
    unjudged = sorted(set(keys) - set(judged))
    row = _check("fail" if wrong or unjudged else "pass", want=dict(want), got=got, route=route,
                 unknown=dict(found.get("unknown") or {}))
    if wrong:
        row["differs"] = wrong
    if unjudged:  # WHY fail: a field of record the device stopped answering is not a match
        row["not_answered"] = unjudged
    return row


# ---------------------------------------------------------------------------------------------------------- the driver


@dataclass
class _Placed:
    component: str
    part: Any
    bus: Any = None


class PilotCellTwinAcceptance:
    """robot_skills acceptance driver for bam_fb_pilot_nov_28_2026's C1 on the whole-deployment twin."""

    acceptance_mode = "twin"
    motion_refused = ""

    def __init__(self, faults: Iterable[str] = (), *, rev: str = REV, mini_pc: MiniPcArchive | None = None) -> None:
        self.faults = frozenset(faults)
        unknown = sorted(self.faults - set(CONTROLS))
        if unknown:
            raise ValueError(f"no fault {unknown} on the pilot cell; faults: {sorted(CONTROLS)}")
        self.rev = rev
        add_driver_sources()
        self.devices, self.commit = read_record(rev)
        self.mini_pc = mini_pc or MiniPcArchive.read(
            Path(os.environ.get("BAM_PILOT_MINIPC_ARCHIVE", ARCHIVE)), self.devices["mini_pc"].identity)
        self._clock_s = 0.0

    # ------------------------------------------------------------------ the twins, each in its typed component
    def _parts(self) -> tuple[dict[str, _Placed], dict[str, str]]:
        """{device: placed part} and {device: why it could not be built} (a construction error is a failed device)."""
        built: dict[str, _Placed] = {}
        errors: dict[str, str] = {}

        def build(name: str, make) -> None:
            try:
                built[name] = make()
            except Exception as error:  # noqa: BLE001 - a device that cannot be built fails, with its reason
                errors[name] = f"{type(error).__name__}: {error}"

        from driver_moteus.fdcanusb_part import FdcanusbPart

        arm = FiveBarTwinAcceptance("bam-fb-arm", rev=self.rev)
        arm_bus, _ = arm.arm()
        build("arm_adapter", lambda: _Placed("CanBusComponent", FdcanusbPart.twin(
            "arm_adapter", serial=self.devices["arm_adapter"].identity["serial"])))
        for joint, board in arm.boards.items():
            build(joint, lambda board=board: _Placed("ServoComponent", arm.servo(arm_bus, board), arm_bus))
        build("belt_adapter", lambda: _Placed("CanBusComponent", FdcanusbPart.twin(
            "belt_adapter", serial=self.devices["belt_adapter"].identity["serial"])))
        build("belt", self._belt)

        from driver_realsense import FirmwareTwin, IdealScene
        from driver_realsense.part import RealSenseCameraPart

        for name in ("overhead_d435", "side_d435"):
            serial = self.devices[name].identity["serial"]
            if name == "overhead_d435" and "overhead.wrong_serial" in self.faults:
                serial = self.devices["side_d435"].identity["serial"]
            build(name, lambda name=name, serial=serial: _Placed("RgbdCameraComponent", RealSenseCameraPart(
                name, FirmwareTwin(IdealScene(depth_m=0.5), serial=serial))))

        from driver_chnspec.part import ChnspecConfig, ChnspecPart
        from driver_hikrobot.part import HikrobotConfig, HikrobotPart
        from driver_iot_relay.part import LightPart
        from driver_obsbot.part import ObsbotPart

        from driver_obsbot.discovery import TINY_4K_DESCRIPTOR

        usb = TINY_4K_DESCRIPTOR
        if "obsbot.wrong_model" in self.faults:
            usb = replace(TINY_4K_DESCRIPTOR, product_id="1234", product="OBSBOT Meet 2")
        build("obsbot", lambda: _Placed("CameraComponent", ObsbotPart("obsbot", usb=usb)))
        build("hikrobot", lambda: _Placed("CameraComponent", HikrobotPart(
            "hikrobot", config=HikrobotConfig(height=32, width=128))))
        # WHY seeded from the record: a twin's identity is the record's (a real device's is burned in)
        chnspec = self.devices["chnspec"].identity
        serial = "ZP000000000000000X" if "chnspec.wrong_serial" in self.faults else chnspec["serial"]
        build("chnspec", lambda: _Placed("HyperspectralCameraComponent", ChnspecPart(
            "chnspec", config=ChnspecConfig(lines=4, model=chnspec["model"], serial=serial))))
        build("lamps", lambda: _Placed("SwitchComponent", LightPart("lamps")))
        if self.mini_pc.snapshot is not None:
            build("mini_pc", lambda: _Placed("ComputePart", self.mini_pc.replay()))
        return built, errors

    def _belt(self) -> _Placed:
        """The belt's board as a firmware twin alone on its bus (fdcanusb 12038DC8), the ConveyorPart on it read-only."""
        from driver_moteus.conveyor import TWIN_CONFIG, ConveyorPart, reflected_joint_model
        from driver_moteus.firmware_twin import MoteusServoTwin, VirtualClock
        from driver_moteus.rack_acceptance import SharedTwinBus
        from driver_moteus.twin_wire import FirmwareTwinWire

        can_id = int(self.devices["belt"].identity["can_id"])
        flashed = can_id + 1 if "belt.wrong_can_id" in self.faults else can_id
        clock = VirtualClock()
        wires = []
        if "belt.unplugged" not in self.faults:
            config = replace(TWIN_CONFIG, extra={**TWIN_CONFIG.extra, "id.id": flashed})
            twin = MoteusServoTwin(config, flashed, clock=clock, model=reflected_joint_model(), joint_name="belt")
            wires.append(FirmwareTwinWire(twin, period_s=0.01))
        bus = SharedTwinBus(wires, clock)
        part = ConveyorPart("belt", backend="real", can_id=can_id, transport=bus, clock=clock.monotonic, period_s=0.01)
        return _Placed("ConveyorComponent", part, bus)

    # ------------------------------------------------------------------ identity
    def _identity(self, name: str, placed: _Placed, last: Mapping[str, Any]) -> dict:
        want = dict(self.devices[name].identity)
        kind = self.devices[name].kind
        if kind == "can_bus":
            state = last.get("current_state")
            adapter = getattr(state, "adapter", None)
            got = getattr(adapter, "serial", None)
            return _check("pass" if got == want["serial"] else "fail", want=want, got={"serial": got},
                          route="CanBusStatus.adapter.serial through the like_keras Deployment")
        if kind == "servo":
            from driver_moteus.rack_acceptance import _uuid_answers

            answers = _uuid_answers(placed.bus, int(want["can_id"]))
            ok = answers == [(int(want["can_id"]), want["uuid"])]
            return _check("pass" if ok else "fail", want=want, got={"answers": [list(a) for a in answers]},
                          route="moteus UUID query on CAN id of record, the arm's twin bus (after the run)")
        if kind == "conveyor":
            from driver_moteus.rack_acceptance import _replies_to

            replies = _replies_to(placed.bus, int(want["can_id"]))
            return _check("pass" if replies == [int(want["can_id"])] else "fail", want=want,
                          got={"replies_from": replies, "adapter": self.devices["belt_adapter"].identity["serial"]},
                          route="moteus query on CAN id of record, the belt's twin bus (after the run)",
                          note=self.devices[name].note)
        if kind == "camera_rgbd":
            got = placed.part.driver.description.serial
            return _check("pass" if got == want["serial"] else "fail", want=want, got={"serial": got},
                          route="the opened device's CameraDescription.serial (driver_realsense)")
        if name == "hikrobot":
            device = getattr(placed.part.camera, "device", None)
            got = getattr(device, "serial", None)
            return _check("pass" if got == want["serial"] else "fail", want=want, got={"serial": got},
                          route="the device driver_hikrobot enumerated and opened by serial")
        if name in DRIVER_IDENTITY:
            return _driver_identity(name, placed.part.identity(), want)
        return _check("not_run", want=want, reason="no identity check for this device")

    # ------------------------------------------------------------------ the run
    def run_c1(self) -> dict:
        """Build every twin, place each in its typed component in ONE like_keras Deployment, run it, then judge each
        device's identity + readback against the record."""
        import like_keras as lk
        import robot_components as rc
        from like_keras.data_recorder import DataRecorder

        began = time.perf_counter()
        placed, errors = self._parts()
        rows = _Rows()
        components: dict[str, Any] = {}
        with lk.System("pilot_cell") as cell:
            for name, item in placed.items():
                if name == "mini_pc":
                    from robot_components.hardware import part_component

                    component = part_component(item.part, item.part.contract, hz=HZ)
                else:
                    component = getattr(rc, item.component)(driver=item.part)
                cell.add(component, name)
                components[name] = component
        deployment = lk.Deployment(cell, realtime=False, recorder=DataRecorder(rows))
        for component in components.values():
            deployment.place(component, hz=HZ)
        deployment.start(until=RUN_S)
        deployment.stop()
        last: dict[str, dict[str, Any]] = {}
        first_computer_state = None
        for topic, value, _ in rows.rows:
            _, name, port = topic.split(".", 2) if topic.count(".") >= 2 else ("", topic, "")
            last.setdefault(name, {})[port] = value
            # Replay shifts timestamps on each lap. Judge the first recording at the original capture time.
            if name == "mini_pc" and port == "read" and first_computer_state is None:
                first_computer_state = value

        devices: dict[str, dict] = {}
        for name, record in self.devices.items():
            row = {"kind": record.kind, "driver": record.driver, "component": record.component,
                   "record": dict(record.identity), "record_source": record.source}
            if name == "mini_pc":
                identity = self.mini_pc.identity
                readback = (_check("fail", reason=errors[name]) if name in errors
                            else self.mini_pc.readback(first_computer_state, last.get(name, {}).get("diagnostics")))
                row.update(verdict=_verdict(identity["status"], readback["status"]), identity=identity, readback=readback)
                # Recorder disk counters have their own capture time; they are not fields of the Dec 8 replay.
                if self.mini_pc.recorder_disk:
                    row["recorder_disk"] = self.mini_pc.recorder_disk
                if row["verdict"] in ("partial", "not_run"):
                    row["reason"] = "; ".join(check["reason"] for check in (identity, readback) if check.get("reason"))
            elif name in errors:
                row.update(verdict="fail", reason=f"could not build its twin: {errors[name]}",
                           identity=_check("not_run"), readback=_check("not_run"))
            elif name not in placed:
                reason = "no driver exists for it" if not record.driver else "no twin placed"
                row.update(verdict="not_run", reason=reason, identity=_check("not_run"), readback=_check("not_run"))
            else:
                seen = last.get(name, {})
                readings = {p: _short(seen[p]) for p in ("current_state", "current_config") if p in seen}
                dx = seen.get("diagnostics")
                level = getattr(dx, "level", None)
                ok = bool(readings) and level != "error"
                readback = _check("pass" if ok else "fail", readings=readings,
                                  diagnostics={"level": level, "message": getattr(dx, "message", None)},
                                  route=f"like_keras Deployment 'pilot_cell' -> {record.component}.current_state / "
                                        "current_config")
                try:
                    identity = self._identity(name, placed[name], seen)
                except Exception as error:  # noqa: BLE001 - an identity query that raised is a failed identity
                    identity = _check("fail", error=f"{type(error).__name__}: {error}")
                row.update(verdict=_verdict(identity["status"], readback["status"]), identity=identity,
                           readback=readback)
                if record.note:
                    row["note"] = record.note
            devices[name] = row
        for item in placed.values():
            try:
                item.part.close()
            except Exception:  # noqa: BLE001, S110 - closing a twin never changes a verdict
                pass
        self._clock_s += time.perf_counter() - began
        return {"status": c1_status(r["verdict"] for r in devices.values()), "faults": sorted(self.faults),
                "devices": devices, "deployment": {"system": "pilot_cell", "hz": HZ, "run_s": RUN_S,
                                                    "realtime": False,
                                                    "components": {n: placed[n].component for n in placed}},
                "duration_s": round(time.perf_counter() - began, 3)}

    def _evidence(self, nominal: dict, controls: dict) -> dict:
        import like_keras  # noqa: F401
        import robot_components  # noqa: F401

        uncovered = {n: r.get("reason") or r["identity"].get("reason") for n, r in nominal["devices"].items()
                     if r["verdict"] in ("partial", "not_run")}
        modules = ("driver_moteus", "driver_realsense", "driver_obsbot", "driver_hikrobot", "driver_chnspec",
                   "driver_iot_relay", "driver_computer", "robot_drivers", "robot_components", "like_keras", "robot_msgs")
        return {"receipt_schema": RECEIPT_SCHEMA, "deployment": DEPLOYMENT, "gate": GATE,
                "backend": "every device of record on its own twin, the real driver's part, in its typed "
                           "robot_components component, all in ONE like_keras Deployment",
                "facts": f"bam_dev_pkgs {self.commit} ({self.rev})",
                "devices": nominal["devices"], "deployment_run": nominal["deployment"],
                "partial_because": uncovered,
                "controls": controls, "drivers": repo_shas(modules),
                "twin_only": {
                    "identity": "the mini PC answers from archived host status; other identities come from the twin "
                                "seeds. The fault controls test the matches.",
                    "boards": "fivebar_acceptance's firmware-twin boards (a port of moteus e158ce7), at rest",
                    "belt": "conveyor.py's TWIN_CONFIG board with CELL_BELT's assumed load, read-only",
                    "cameras": "driver firmware twins over ideal scenes (no optics of the cell)",
                    "adapters": "FdcanusbPart.twin: the adapter's text line simulated"}}

    # ------------------------------------------------------------------ robot_skills' driver protocol
    def run_gate(self, gate_id: str) -> dict:
        began = time.perf_counter()
        if gate_id != GATE:
            return {"status": "not_run", "evidence": {"reason": f"{gate_id} is not run on the pilot cell twin ({GATE})"}}
        try:
            nominal = self.run_c1()
            controls = {}
            for fault, what in CONTROLS.items():
                faulted = PilotCellTwinAcceptance(faults=(fault,), rev=self.rev, mini_pc=self.mini_pc).run_c1()
                red = [n for n, r in faulted["devices"].items() if r["verdict"] == "fail"]
                controls[fault] = {"injected": what, "expected": "fail", "c1": faulted["status"],
                                   "caught": faulted["status"] == "fail", "failing_devices": red,
                                   "devices": {n: faulted["devices"][n] for n in red}}
            status = nominal["status"]
            blind = [f for f, c in controls.items() if not c["caught"]]
            evidence = self._evidence(nominal, controls)
            if blind:  # WHY: a check its own fault cannot turn red proves nothing, whatever the nominal run says
                status = "fail"
                evidence["error"] = f"controls stayed green: {blind}"
            answer = {"status": status, "evidence": evidence}
        except Exception as error:  # noqa: BLE001 - a driver error is a failed gate, with its reason
            answer = {"status": "fail", "evidence": {"receipt_schema": RECEIPT_SCHEMA,
                                                     "error": f"{type(error).__name__}: {error}"}}
        answer["duration_s"] = round(time.perf_counter() - began, 4)
        return answer

    def unit(self) -> dict:
        return {"firmware": None, "config_hash": None, "station": f"{DEPLOYMENT} (whole-deployment twin)",
                "serial": None}

    def clock_s(self) -> float:
        return self._clock_s

    # WHY no motion: C1 is identity + readback, read-only; nothing here homes or moves
    def home(self) -> bool:
        return True

    def calibrate(self) -> bool:
        return True

    def execute_joint_trajectory(self, name: str, time_factor: float) -> dict:  # robot_bt's robot protocol needs it
        return {"ok": False, "reason": "C1 is read-only: the pilot cell twin flies no trajectory"}


def main(argv: list[str] | None = None, *, prog: str = "python -m bam_pilot_cell_acceptance") -> int:
    parser = argparse.ArgumentParser(prog=prog,
                                     description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="verb", required=True)
    one = sub.add_parser("gate", help="run one gate (nominal + every control), print one JSON line")
    one.add_argument("gate")
    run = sub.add_parser("c1", help="one C1 run, optionally under faults, print one JSON line")
    run.add_argument("--fault", action="append", default=[], choices=sorted(CONTROLS))
    args = parser.parse_args(argv)
    if args.verb == "gate":
        print(json.dumps(PilotCellTwinAcceptance().run_gate(args.gate), default=str))
        return 0
    print(json.dumps(PilotCellTwinAcceptance(faults=args.fault).run_c1(), default=str))
    return 0
