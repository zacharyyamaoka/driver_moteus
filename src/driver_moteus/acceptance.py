"""Servo Milestone 1 on the firmware twin: gates S1, S2, S3 and S5 of ``can16-bench-rotor`` measured, never assumed.

    from driver_moteus.acceptance import ServoTwinAcceptance
    bench = ServoTwinAcceptance()                    # CAN 16 bench rotor, nominal values, no fault
    bench.run_gate("S3")                             # {"status", "evidence", "measurements", "duration_s"}
    ServoTwinAcceptance(faults=("S3",)).run_gate("S3")   # the gate's negative control: the motor turned backwards

    python -m driver_moteus.acceptance gate S3 [--fault S3]      # one gate, one JSON line
    python -m driver_moteus.acceptance controls [--out DIR]      # every gate nominal + under its own fault

It is a robot_skills acceptance driver (duck-typed: ``run_gate``, ``acceptance_mode``, ``unit``, ``clock_s``), so
``run_acceptance_test(("can16-bench-rotor", "servo"), robot=ServoTwinAcceptance(), only=("S2",))`` records it. This
module imports nothing above the driver; ``tools/record_bench_rotor_acceptance.py`` is the bridge into robot_skills.

WHY the real part over ``FirmwareTwinWire`` and not the twin part (2026-12-10, Servo M1 CAN16 sim rung): every gate
here goes through ``MoteusServoPart(backend="real")`` - its ``conf get`` bracket, its query frames, its clamps and
``CommandGuardTransport`` - with only the adapter swapped for the firmware twin. So the code that answers S1-S5 on
the twin is the code that will answer them on the metal; the hardware rung swaps the transport, nothing else.

WHY each negative control is a PHYSICAL fault in the twin, never a status flip (robot_skills gates.py
``injected_fault``): S1 the board answers on CAN 17; S2 ``servo.pid_position.kp`` x1.5 on the board; S3 the motor
turns the rotor backwards (the plant sees the board's torque negated, the board's encoder reads the plant negated);
S5 the bus rises above ``servo.max_voltage`` mid-run, so the firmware's own over-voltage check faults (code 34).

WHY fail closed (Zach: "a gate's first test is every input missing must not pass"): a missing record value, a
non-finite reading, or a reading the twin cannot give is ``partial`` / ``not_run`` / ``fail``, never ``pass``.
Twin-only reference values (what the twin board is flashed with that no record of the bench rotor states) are listed
in every answer's ``evidence.twin_only`` so a reader never mistakes them for the unit's record.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from collections.abc import Iterable, Mapping
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

DEG = math.pi / 180.0
GATES = ("S1", "S2", "S3", "S5")
FAULTS = {
    "S1": "the twin board answers on CAN 17 (the record says 16)",
    "S2": "servo.pid_position.kp x1.5 on the twin board",
    "S3": "the motor turns the rotor backwards (plant torque and encoder both negated)",
    "S5": "bus voltage stepped above servo.max_voltage mid-run (the firmware faults, code 34)",
    "S1.image": "the twin board runs another image (its git telemetry reports a different 20-byte revision)",
}
WRONG_IMAGE = "657b5c5d1fdca6ceddd066752c2ba26f3d0b3629"  # moteus firmware 1.1.2's revision: a real, different build
HARD_FAULT_MODES = (1, 11)
# WHY 44 V: the board's rating (moteus r4.11 "Voltage Input: 10-44V"; deployment.json driver "moteus r4.11"), the
# ceiling sim2real's pendulum driver uses for CheckBusHealth. The twin's bus is a constant (twin_only bus_voltage_v).
BOARD_MAX_BUS_V = 44.0  # moteus kFault, kPositionTimeout
LIMIT_CODES = range(96, 106)  # safety.LIMITER_CODES: a limit is not a fault (messages.to_servo_state)
JUL28 = Path("/home/bam/bam_ws/src/core/mdp/agent/actor/trajectory_generation/traj_integration_tests/out/"
             "baseline_2026-07-28")


@dataclass(frozen=True)
class BenchRotorRecord:
    """What is ON RECORD for one bench rotor, each value with where it comes from. ``None``: no record states it."""

    deployment: str
    can_id: int
    firmware: str | None
    config_of_record: Mapping[str, float]
    config_source: str
    description_sign: int
    description_sign_source: str
    rotor_inertia_kg_m2: float
    rotor_inertia_source: str
    host_max_torque_nm: float
    host_max_torque_source: str
    observed_runs: tuple[str, ...] = ()
    twin_only: Mapping[str, str] = field(default_factory=dict)
    bus_voltage_v: float = 24.0
    temperature_c: float = 30.0


# WHY these values (2026-12-10): can16-bench-rotor is the Jul 28 bench (JMC 60ASM400 + 10:1, nothing on the output;
# bam_dev_pkgs src/deployments/can16-bench-rotor/deployment.json). Its board UUID and flashed firmware are unknown. Its
# board gains were read OFF THE BOARD that day (manifest.json hardware.hardware_pid). Today's CAN 16 board dump
# (/archive/datasets/bam_rig/rack_2026-11-13/config_backups/can16-*-before.cfg: motor.poles 28, five-bar W3) is a
# different motor, so it is NOT this unit's config of record. Inertia is the datasheet's, never the Jul 28 fit
# (M1 is nominal values: robotparts jmc-60asm400-5-1024c rotor_inertia 0.347 kg.cm^2, reflected through 10:1).
CAN16_BENCH_ROTOR = BenchRotorRecord(
    deployment="can16-bench-rotor",
    can_id=16,
    firmware=None,
    config_of_record={"servo.pid_position.kp": 2.0, "servo.pid_position.kd": 0.01, "servo.pid_position.ki": 0.0,
                      "servo.pid_position.ilimit": 0.0, "servo.pid_position.iratelimit": -1.0,
                      "motor_position.rotor_to_output_ratio": 0.1, "servo.pwm_rate_hz": 30000},
    config_source=(f"{JUL28}/manifest.json hardware.hardware_pid (read off CAN 16, 2026-07-28T17:02); "
                   "rotor_to_output_ratio 0.1 from deployment.json gearbox '10:1'; PWM rate from July 28 17:32Z conf get servo.pwm_rate_hz"),
    description_sign=1,
    description_sign_source=("nominal +1: deployment.json names no axis direction; cross-checked against the Jul 28 "
                             "real runs (measured position follows the target with a positive slope)"),
    rotor_inertia_kg_m2=0.347e-4 * 10.0 ** 2,
    rotor_inertia_source="robotparts jmc-60asm400-5-1024c rotor_inertia 0.347 kg.cm^2 x ratio^2 (10:1); gearbox "
                         "inertia not on record (left out)",
    host_max_torque_nm=0.25,
    host_max_torque_source=f"{JUL28}/manifest.json config.safety.maximum_torque_nm",
    observed_runs=tuple(f"{JUL28}/{name}__real__ff_fb.npz" for name in ("gentle_step", "fast_step", "chirp")),
    # WHY fixed: July 28 17:32Z CAN 16 query measured this stopped state; no rail transient was logged.
    bus_voltage_v=36.5,
    temperature_c=25.0,
    twin_only={
        "firmware": ("the twin reports its port's source revision (data/twin_firmware_profile.json ported_commit "
                     "e158ce7), not a flashed build; the unit's own firmware is not on record"),
        "uuid": "the twin answers UUID 0 (FirmwareTwinWire); no controller_uuid on record",
        "servo.max_current_A": "twin image default 4.0 A (no bench record)",
        "motor.Kv": "twin image default (no bench record)",
        "servo.max_voltage": "twin image default 46 V (no bench record)",
        "bus_voltage_v": ("held constant at the July stopped-board reading; the twin models no regenerative voltage rise"),
        "friction": "0 (nominal: the Jul 28 Coulomb 53 mN.m is a fit, M2)",
    },
)


class ReversedMotor:
    """The S3 fault: the motor turns the rotor backwards. The plant sees the board's torque negated and the board's
    encoder reads the plant negated, so the board's own loop stays stable and only an outside look can tell."""

    def __init__(self, plant: Any) -> None:
        self.plant = plant

    @property
    def position_rad(self) -> float:
        return -self.plant.position_rad

    @property
    def velocity_rad_s(self) -> float:
        return -self.plant.velocity_rad_s

    def step(self, torque_nm: float, dt_s: float) -> None:
        self.plant.step(-torque_nm, dt_s)


# WHY 1 deg (zero motion is a fail, peer driver-moteus-0b 2026-12-10): a +5 deg ask that moves less than 1 deg on
# either side did not show the encoder reads or the rotor turns, so its sign is not measured.
MOVED_DEG = 1.0


def rotor_position_rad(twin: Any) -> float:
    """The plant's own angle, read live from the twin's current model (the twin replaces the model object every step,
    so a reference kept from construction goes stale); under ``ReversedMotor`` the plant beneath it."""

    model = twin.model
    return float(model.plant.position_rad if isinstance(model, ReversedMotor) else model.position_rad)


def twin_firmware_profile() -> dict:
    """The firmware twin's identity profile (data/twin_firmware_profile.json): what it ports and what it can report."""

    return json.loads((Path(__file__).parent / "data" / "twin_firmware_profile.json").read_text())


def _replies_to(wire: Any, can_id: int) -> list[int]:
    """The ids that answered one plain query frame addressed to ``can_id`` (moteus's own Controller builds it)."""

    import asyncio

    from .hardware import _load_moteus

    moteus = _load_moteus()
    replies = asyncio.run(wire.cycle([moteus.Controller(id=can_id).make_query()]))
    return [int(getattr(reply, "id", -1)) for reply in replies or ()]


def measurement(name: str, value: Any, unit: str = "", low: float | None = None, high: float | None = None,
                outcome: str | None = None) -> dict:
    if outcome is None:
        ok = isinstance(value, (int, float)) and math.isfinite(float(value))
        ok = ok and (low is None or float(value) >= low) and (high is None or float(value) <= high)
        outcome = "pass" if ok else "fail"
    return {"name": name, "value": value, "unit": unit, "low": low, "high": high, "outcome": outcome}


def sign_of_observed_run(path: str | Path) -> dict:
    """The slope of measured position against target in one real run (least squares, deg/deg); its sign is what the
    real rotor did when asked to move positive. Missing file or flat target: None."""

    try:
        with np.load(path) as data:
            target, measured = np.asarray(data["q_target"], float), np.asarray(data["q_meas"], float)
    except (OSError, KeyError, ValueError):
        return {"run": str(path), "slope": None}
    target, measured = target - target[0], measured - measured[0]
    if not np.all(np.isfinite(target)) or float(np.dot(target, target)) < 1e-9:
        return {"run": str(path), "slope": None}
    return {"run": str(path), "slope": round(float(np.dot(target, measured) / np.dot(target, target)), 4),
            "target_span_deg": round(float(np.ptp(target)) / DEG, 2)}


class ServoTwinAcceptance:
    """robot_skills acceptance driver for one bench rotor on the firmware twin (module docstring)."""

    acceptance_mode = "twin"

    def __init__(self, record: BenchRotorRecord = CAN16_BENCH_ROTOR, faults: Iterable[str] = (), *,
                 period_s: float = 0.01, profile: Mapping[str, Any] | None = None) -> None:
        unknown = sorted(set(faults) - set(FAULTS))
        if unknown:
            raise ValueError(f"no twin fault for {unknown}; faults exist for {sorted(FAULTS)}")
        self.record, self.faults, self.period_s = record, frozenset(faults), float(period_s)
        self.motion_refused = ""
        self._clock_s = 0.0
        self.profile = dict(profile) if profile is not None else twin_firmware_profile()

    # ------------------------------------------------------------------ the bench: twin board + real part
    def bench(self, *, commanding: bool = False):
        from robot_models.joint_model import RigidJointModel

        from .config import MoteusConfig, MoteusPidConfig
        from .firmware_twin import MoteusServoTwin, VirtualClock
        from .part import MoteusServoPart
        from .twin_wire import FirmwareTwinWire

        rec = self.record.config_of_record
        gains = MoteusPidConfig(kp=rec["servo.pid_position.kp"], ki=rec["servo.pid_position.ki"],
                                kd=rec["servo.pid_position.kd"], ilimit=rec["servo.pid_position.ilimit"],
                                iratelimit=rec["servo.pid_position.iratelimit"])
        if "S2" in self.faults:
            gains = MoteusPidConfig(**{**asdict(gains), "kp": gains.kp * 1.5})
        config = MoteusConfig(rotor_to_output_ratio=rec["motor_position.rotor_to_output_ratio"], pid=gains,
                              pwm_rate_hz=rec.get("servo.pwm_rate_hz"))
        plant = RigidJointModel(inertia_kg_m2=self.record.rotor_inertia_kg_m2)
        board_can_id = 17 if "S1" in self.faults else self.record.can_id
        twin = MoteusServoTwin(config, board_can_id, clock=VirtualClock(),
                               bus_voltage_v=self.record.bus_voltage_v, temperature_c=self.record.temperature_c,
                               model=ReversedMotor(plant) if "S3" in self.faults else plant)
        image = {"firmware_git_hash": WRONG_IMAGE} if "S1.image" in self.faults else {}
        wire = FirmwareTwinWire(twin, period_s=self.period_s, **image)
        options: dict[str, Any] = {}
        if commanding:
            options = {"read_only": False, "max_effort_nm": self.record.host_max_torque_nm,
                       "max_velocity_rad_s": 0.5, "position_window_rad": (-10 * DEG, 10 * DEG),
                       "watchdog_timeout_s": 0.25}
        servo = MoteusServoPart(f"can{self.record.can_id}_rotor", MoteusConfig(), backend="real",
                                can_id=self.record.can_id, transport=wire, clock=wire.clock.monotonic,
                                period_s=self.period_s, **options)
        return twin, wire, servo, plant

    def _evidence(self, **extra: Any) -> dict:
        return {"backend": "driver_moteus FirmwareTwinWire under MoteusServoPart(backend='real')",
                "record": self.record.deployment, "faults": sorted(self.faults),
                "injected": [FAULTS[f] for f in sorted(self.faults)], "twin_only": dict(self.record.twin_only),
                **extra}

    # ------------------------------------------------------------------ robot_skills' driver protocol
    def run_gate(self, gate_id: str) -> dict:
        gate = gate_id.split(".")[-1]
        method = getattr(self, f"_gate_{gate}", None)
        if method is None:
            return {"status": "not_run", "evidence": {"reason": f"{gate}: no check in this driver ({', '.join(GATES)})"}}
        began = time.perf_counter()
        try:
            answer = method()
        except Exception as error:  # noqa: BLE001 - a driver error is a failed gate, with its reason
            answer = {"status": "fail", "evidence": self._evidence(error=f"{type(error).__name__}: {error}")}
        answer.setdefault("duration_s", round(time.perf_counter() - began, 4))
        return answer

    def unit(self) -> dict:
        return {"firmware": None, "config_hash": None, "station": f"bench:{self.record.deployment} (twin)",
                "serial": None}

    def clock_s(self) -> float:
        return self._clock_s

    # WHY home/calibrate answer True with no motion (robot_skills' PreflightCheck, before S3): Servo M1 is nominal
    # values, no homing reference exists on a bare rotor, so the power-up encoder position is the zero. A homing gate
    # (S4) is M2 and is not answered here.
    def home(self) -> bool:
        return True

    def calibrate(self) -> bool:
        return True

    def execute_joint_trajectory(self, name: str, time_factor: float) -> dict:
        """robot_bt's warm-up (PreflightCheck asks ``warmup_pick_place``): a REAL twin move, out +5 deg and back on a
        raised cosine at ``time_factor`` of a 1 s leg, through the commanding real part. ``ok`` only when it completes
        with clean health (S5's rule) and the rotor, read from the plant, ends within MOVED_DEG of where it began.

        WHY one move for any name (2026-12-10): a bare rotor has no pick-and-place; its warm-up is a small out-and-back
        of the joint. The name is recorded in the trace so a reader sees what was asked and what ran."""

        if not (isinstance(time_factor, (int, float)) and 0.0 < float(time_factor) <= 1.0):
            return {"ok": False, "reason": f"time_factor {time_factor!r} not in (0, 1]"}
        twin, wire, servo, _ = self.bench(commanding=True)
        leg_s = 1.0 / float(time_factor)
        ticks = int(round(leg_s / self.period_s))
        rows, error = [], None
        try:
            q0, rotor0 = float(servo.read().position[0]), rotor_position_rad(twin)
            for out in (True, False):
                for tick in range(ticks):
                    phase = 0.5 - 0.5 * math.cos(math.pi * (tick + 1) / ticks)
                    target = q0 + 5 * DEG * (phase if out else 1.0 - phase)
                    row = self._move(servo, wire, target, self.period_s)[0]
                    rows.append({**row, "target": target, "rotor": rotor_position_rad(twin)})
            for _ in range(int(round(1.0 / self.period_s))):  # settle at the start pose
                row = self._move(servo, wire, q0, self.period_s)[0]
                rows.append({**row, "target": q0, "rotor": rotor_position_rad(twin)})
        except Exception as caught:  # noqa: BLE001 - a fault reply raises after the stop: a failed warm-up
            error = f"{type(caught).__name__}: {caught}"
        lost, refused = int(servo.lost_replies), list(servo.command_errors)
        fault_end = twin.board.fault
        servo.close()
        self._clock_s = wire.clock.monotonic()
        peak_deg = max((abs(r["target"] - r["q"]) / DEG for r in rows), default=float("nan"))
        hard = [r for r in rows if (r["fault"] and r["fault"] not in LIMIT_CODES) or r["mode"] in HARD_FAULT_MODES]
        returned_deg = abs(rows[-1]["rotor"] - rotor0) / DEG if rows and error is None else float("nan")
        health = {"replies": len(rows), "hard_fault_replies": len(hard), "lost_replies": lost,
                  "refused_commands": len(refused), "board_fault_at_end": fault_end, "error": error}
        ok = (error is None and not hard and lost == 0 and not refused and rows
              and (fault_end in (0, None) or fault_end in LIMIT_CODES) and returned_deg <= MOVED_DEG)
        volts = [r["v"] for r in rows if math.isfinite(r["v"])]
        peak_v = max(volts) if len(volts) == len(rows) and rows else None  # WHY: one unmeasured reply -> unmeasured
        self.last_warmup = {"name": name, "time_factor": float(time_factor), "ran": "raised cosine 0 -> +5 deg -> 0",
                            "leg_s": leg_s, "health": health, "returned_deg": returned_deg,
                            "peak_bus_voltage_v": peak_v, "max_bus_voltage_v": BOARD_MAX_BUS_V,
                            "trace": [{k: r[k] for k in ("t", "target", "q", "rotor", "v", "fault", "mode")} for r in rows]}
        return {"ok": bool(ok), "peak_tracking_error_deg": round(peak_deg, 4), "returned_deg": round(returned_deg, 4),
                "peak_bus_voltage_v": peak_v, "max_bus_voltage_v": BOARD_MAX_BUS_V,
                "health": health, "reason": "" if ok else (error or "unclean health or the rotor did not return")}

    # ------------------------------------------------------------------ the gates
    def _gate_S1(self) -> dict:
        """Answers on its CAN id with the firmware of record: the conf bracket's id.id, a query reply, the identity."""

        from .hardware import MoteusCommunicationError

        _, wire, servo, _ = self.bench()
        # WHY: one board can answer the identity console while a second answers the same telemetry address.
        answering = _replies_to(wire, self.record.can_id)
        count = measurement("replies_on_configured_can_id", answering.count(self.record.can_id), "", 1, 1,
                            outcome="pass" if answering == [self.record.can_id] else "fail")
        if answering != [self.record.can_id]:
            servo.close()
            return {"status": "fail", "measurements": [count],
                    "evidence": self._evidence(asked_can_id=self.record.can_id, answering_ids=answering,
                                               reason="expected exactly one reply from the configured CAN id")}
        try:
            id_seen = servo._run(servo._conf_read(()))  # conf get id.id, twice: raises unless it is the asked id
            state = servo.read()
        except MoteusCommunicationError as error:
            servo.close()
            return {"status": "fail", "evidence": self._evidence(error=str(error), asked_can_id=self.record.can_id),
                    "measurements": [measurement("answered_on_can_id", None, "", outcome="fail")]}
        try:
            identity = servo.identity()
        except Exception as error:  # noqa: BLE001 - the twin has no ``tel get git``: firmware not readable
            identity = {"error": f"{type(error).__name__}: {error}"}
        # WHY a frame to ANOTHER id (2026-12-10, peer driver-moteus-0b: the twin wire answered frames sent to the wrong
        # CAN id): "answers on its CAN id" includes "and on no other". A reply to a query for can_id+1 is a fail.
        wrong_id = self.record.can_id % 126 + 1
        stray = _replies_to(wire, wrong_id)
        servo.close()
        self._clock_s = wire.clock.monotonic()
        measurements = [count, measurement("answered_on_can_id", self.record.can_id, "", self.record.can_id,
                                    self.record.can_id),
                        measurement("query_reply_position_rad", float(state.position[0]), "rad"),
                        measurement(f"replies_to_can_{wrong_id}", len(stray), "", 0, 0)]
        if stray:
            return {"status": "fail", "measurements": measurements, "evidence": self._evidence(
                id_bracket=id_seen, stray_reply_ids=stray,
                reason=f"a query addressed to CAN {wrong_id} was answered (by id {stray}); it must get no reply")}
        profile = self.profile
        git_hash = (identity.get("git_hash") or "").lower() or None
        reported = {"uuid": identity.get("uuid"), "git_hash": git_hash, "release": identity.get("firmware") or None,
                    "error": identity.get("error")}
        if git_hash is not None:
            # WHY the TWIN PROFILE, not the unit's record (peer driver-moteus-5f, 2026-12-10): the twin reports the source
            # revision its port copies; that is not a flashed build, so it is judged against the twin's own profile and
            # never against (or reported as) the physical firmware release, which is unknown for this unit.
            expected = str(profile["ported_commit"]).lower()
            ok = git_hash == expected
            measurements.append(measurement("twin_git_hash_vs_profile", git_hash, "", outcome="pass" if ok else "fail"))
            return {"status": "pass" if ok else "fail", "measurements": measurements, "evidence": self._evidence(
                id_bracket=id_seen, identity_reported=reported, expected_ported_commit=expected,
                firmware_record=self.record.firmware,
                scope=("twin identity only: the twin's reported git hash against its profile "
                       "(data/twin_firmware_profile.json); the unit's flashed release is unknown and not judged"))}
        measurements.append(measurement("twin_git_hash_vs_profile", None, "", outcome="not_run"))
        return {"status": "partial", "measurements": measurements, "evidence": self._evidence(
            id_bracket=id_seen, identity_reported=reported, twin_firmware_profile=profile,
            firmware_record=self.record.firmware,
            reason=("CAN id measured: the board answered conf get id.id and a query on CAN "
                    f"{self.record.can_id}, and nothing answered CAN {wrong_id}. Identity NOT judged: the twin "
                    "answered no git hash (tel get git), so there is nothing to compare with its profile's "
                    "ported_commit; the unit's own firmware release is not on record."))}

    def _gate_S2(self) -> dict:
        """Board config equals the config of record: every recorded key read back through conf get, diffed."""

        _, wire, servo, _ = self.bench()
        keys = tuple(self.record.config_of_record)
        live = servo._run(servo._conf_read(keys))
        servo.close()
        self._clock_s = wire.clock.monotonic()
        measurements, diff = [], {}
        for key in keys:
            want, got = float(self.record.config_of_record[key]), live.get(key)
            # WHY rel 1e-6: the board stores C floats (part.py "Float32"); a recorded 0.01 reads 0.00999999978
            ok = got is not None and math.isfinite(got) and math.isclose(got, want, rel_tol=1e-6, abs_tol=1e-9)
            measurements.append(measurement(key, got, "", want, want, outcome="pass" if ok else "fail"))
            if not ok:
                diff[key] = {"record": want, "live": got}
        return {"status": "pass" if not diff else "fail", "measurements": measurements,
                "evidence": self._evidence(diff=diff, config_source=self.record.config_source,
                                           keys_on_record=len(keys),
                                           scope=("only the keys the bench record states; the rest of the board "
                                                  "(max current, Kv, voltage) has no record and is twin_only"))}

    def _move(self, servo: Any, wire: Any, target_rad: float, seconds: float, on_tick=None,
              rows: list[dict] | None = None) -> list[dict]:
        from robot_msgs.control import ServoCommand

        # WHY a caller-owned `rows`: a reply that raises mid-move (S5's overvoltage at tick 100) must not discard the
        # samples already read; with a local list, `rows += self._move(...)` reported replies=0 and peak voltage None.
        rows = [] if rows is None else rows
        for tick in range(int(round(seconds / self.period_s))):
            if on_tick is not None:
                on_tick(tick)
            servo.command(ServoCommand(name=(servo.name,), position=np.array([target_rad]),
                                       max_effort=np.array([self.record.host_max_torque_nm])))
            state = servo.read()
            meta = getattr(state.header, "meta", None) or {}
            rows.append({"t": wire.clock.monotonic(), "q": float(state.position[0]),
                         "v": float(np.asarray(state.voltage).ravel()[0]) if state.voltage is not None else math.nan,
                         "fault": int(np.asarray(state.fault).ravel()[0]) if state.fault is not None else 0,
                         "mode": meta.get("mode"), "limit_code": meta.get("limit_code")})
        return rows

    def _gate_S3(self) -> dict:
        """Encoder reads and the direction sign matches the description: a slow +5 deg move, the board's encoder delta
        against the plant's own rotation (read from the plant, not through the board)."""

        twin, wire, servo, _ = self.bench(commanding=True)
        q0, truth0 = float(servo.read().position[0]), rotor_position_rad(twin)
        self._move(servo, wire, q0 + 5 * DEG, 2.0)
        q1, truth1 = float(servo.read().position[0]), rotor_position_rad(twin)
        servo.close()
        self._clock_s = wire.clock.monotonic()
        encoder_deg, truth_deg = (q1 - q0) / DEG, (truth1 - truth0) / DEG
        moved = abs(encoder_deg) >= MOVED_DEG and abs(truth_deg) >= MOVED_DEG
        seen_sign = int(np.sign(truth_deg * encoder_deg)) if moved else 0
        observed = [sign_of_observed_run(path) for path in self.record.observed_runs]
        measurements = [measurement("encoder_delta_deg", round(encoder_deg, 4), "deg", MOVED_DEG, None),
                        measurement("rotor_delta_deg", round(abs(truth_deg), 4), "deg", MOVED_DEG, None),
                        measurement("sign_rotor_over_encoder", seen_sign, "", self.record.description_sign,
                                    self.record.description_sign)]
        status = "pass" if all(m["outcome"] == "pass" for m in measurements) else "fail"
        return {"status": status, "measurements": measurements, "evidence": self._evidence(
            commanded_deg=5.0, encoder_deg=round(encoder_deg, 4), rotor_deg=round(truth_deg, 4),
            rotor_state="the plant's own position (the twin's RigidJointModel, read live), never through the board",
            description_sign=self.record.description_sign, description_sign_source=self.record.description_sign_source,
            observed_real_runs=observed, clamps=dict(servo.clamps),
            limits={"max_effort_nm": self.record.host_max_torque_nm, "max_velocity_rad_s": 0.5,
                    "window_deg": [-10, 10]})}

    def _gate_S5(self) -> dict:
        """Diagnostics stay clean over the run: out +5 deg and back, every reply's mode and fault code, every lost
        reply and every refused command counted."""

        twin, wire, servo, _ = self.bench(commanding=True)
        over_v = float(twin.board.conf_get("servo.max_voltage")) + 5.0

        def fault_mid_run(tick: int) -> None:
            if "S5" in self.faults and tick == 100:
                twin.set_environment(bus_voltage_v=over_v)

        rows, error = [], None
        try:
            q0 = float(servo.read().position[0])
            self._move(servo, wire, q0 + 5 * DEG, 2.0, fault_mid_run, rows=rows)
            self._move(servo, wire, q0, 2.0, rows=rows)
        except Exception as caught:  # noqa: BLE001 - the part raises on a fault reply after sending the stop
            error = f"{type(caught).__name__}: {caught}"
        mode_now, fault_now = twin.board.mode, twin.board.fault
        lost, refused = int(servo.lost_replies), list(servo.command_errors)
        servo.close()
        self._clock_s = wire.clock.monotonic()
        hard = [r for r in rows if r["fault"] and r["fault"] not in LIMIT_CODES]
        hard_modes = [r for r in rows if r["mode"] in HARD_FAULT_MODES]
        board_fault = 0 if fault_now in (0, None) or fault_now in LIMIT_CODES else int(fault_now)
        measurements = [measurement("replies", len(rows), "", 400, None),
                        measurement("hard_fault_replies", len(hard), "", 0, 0),
                        measurement("fault_mode_replies", len(hard_modes), "", 0, 0),
                        measurement("board_fault_code_at_end", board_fault, "", 0, 0),
                        measurement("lost_replies", lost, "", 0, 0),
                        measurement("refused_commands", len(refused), "", 0, 0),
                        measurement("driver_error", 0 if error is None else 1, "", 0, 0)]
        status = "pass" if all(m["outcome"] == "pass" for m in measurements) else "fail"
        return {"status": status, "measurements": measurements, "evidence": self._evidence(
            error=error, board_mode_at_end=mode_now, board_fault_at_end=fault_now, refused=refused[:3],
            limit_replies=sum(1 for r in rows if r["fault"] in LIMIT_CODES),
            rule="a fault code outside 96-105 or mode 1/11 in any reply, a lost reply or a refused command fails")}


# ---------------------------------------------------------------------------------------------------------- the CLI


def controls(record: BenchRotorRecord = CAN16_BENCH_ROTOR) -> dict:
    """Every gate nominal and under its own fault. ``ok``: no nominal gate is a fail, and every fault turns its gate red."""

    rows = []
    for gate in GATES:
        nominal = ServoTwinAcceptance(record).run_gate(gate)
        faulted = ServoTwinAcceptance(record, faults=(gate,)).run_gate(gate)
        rows.append({"gate": gate, "nominal": nominal["status"], "fault": FAULTS[gate], "under_fault": faulted["status"],
                     "control_red": faulted["status"] == "fail", "nominal_answer": nominal, "fault_answer": faulted})
    # S1's second control: the board runs another image, so its own git telemetry reports another revision
    faulted = ServoTwinAcceptance(record, faults=("S1.image",)).run_gate("S1")
    rows.append({"gate": "S1", "nominal": rows[0]["nominal"], "fault": FAULTS["S1.image"],
                 "under_fault": faulted["status"], "control_red": faulted["status"] == "fail",
                 "nominal_answer": rows[0]["nominal_answer"], "fault_answer": faulted})
    ok = all(r["control_red"] and r["nominal"] != "fail" for r in rows)
    return {"schema": "driver_moteus/servo-twin-controls/1", "deployment": record.deployment, "ok": ok, "rows": rows}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m driver_moteus.acceptance", description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="verb", required=True)
    warm = sub.add_parser("warmup", help="the warm-up trajectory on the twin, print one JSON line")
    warm.add_argument("name")
    warm.add_argument("--time-factor", type=float, default=0.1)
    warm.add_argument("--trace", type=Path, help="write the warm-up's trace and terminal health here")
    one = sub.add_parser("gate", help="run one gate, print one JSON line")
    one.add_argument("gate", choices=GATES)
    one.add_argument("--fault", action="append", default=[], choices=sorted(FAULTS))
    both = sub.add_parser("controls", help="every gate nominal + under its own fault (exit 1 if a control stays green)")
    both.add_argument("--out", type=Path, help="also write the JSON here")
    args = parser.parse_args(argv)
    if args.verb == "warmup":
        bench = ServoTwinAcceptance()
        answer = bench.execute_joint_trajectory(args.name, args.time_factor)
        if args.trace:
            args.trace.parent.mkdir(parents=True, exist_ok=True)
            args.trace.write_text(json.dumps({**bench.last_warmup, "answer": answer}, default=str) + "\n")
        print(json.dumps(answer, default=str))
        return 0
    if args.verb == "gate":
        print(json.dumps(ServoTwinAcceptance(faults=args.fault).run_gate(args.gate), default=str))
        return 0
    result = controls()
    text = json.dumps(result, indent=1, default=str)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(text + "\n")
    for row in result["rows"]:
        print(f"{row['gate']}: nominal {row['nominal']:<8} under fault {row['under_fault']:<8} ({row['fault']})")
    print("controls ok" if result["ok"] else "CONTROLS NOT OK")
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
