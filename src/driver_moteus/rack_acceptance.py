"""Pendulum Milestone 1 on the firmware twin for the One Dof Test Rack composite (``one-dof-test-rack``, model
``pendulum_rack``): each installed slot's S1, S2, S3, S5 and the rack's R1, measured on ONE simulated CAN-FD bus; and,
kept apart, a hypothetical scenario for the four empty slots built only from the parts their records declare.

    from driver_moteus.rack_acceptance import RackTwinAcceptance
    rack = RackTwinAcceptance()                                        # both installed boards of record on one twin bus
    rack.run_gate("wrist_pendulum.servo.S3")                           # {"status", "evidence", "measurements", ...}
    RackTwinAcceptance(faults=("R1",)).run_gate("R1")                  # R1's negative control: another board in a slot
    RackTwinAcceptance(hypothetical=True).run_gate("wrist_free.S2")    # an EMPTY slot with its declared parts (never scored)

    python -m driver_moteus.rack_acceptance gate shoulder_pendulum.servo.S2 [--fault <gate id>]
    python -m driver_moteus.rack_acceptance controls [--out FILE]      # every installed gate nominal + under its faults
    python -m driver_moteus.rack_acceptance hypothetical [--out DIR] [--copy DIR]   # the empty slots, outside every scored root

It is the rack-sized sibling of ``acceptance.ServoTwinAcceptance`` (the CAN 16 bench rotor) and reuses its pieces: the
real ``MoteusServoPart(backend="real")`` drives each board over ``FirmwareTwinWire``, so the code that answers the gates
here is the code that answers them on the metal. ``tools/record_rack_acceptance.py`` is the bridge into robot_skills.

What is simulated, device by device (WHY, the dispatcher 2026-12-10: "model the devices separately and correctly"):

- **The bus** (``SharedTwinBus``): one CAN-FD bus per adapter. Every frame reaches every board on it; each board answers
  only frames addressed to it (``FirmwareTwinWire``'s routing, 1108d3b). One clock for the bus: the boards share one
  ``VirtualClock``, so an idle board's joint keeps living while another is driven.
- **Each board** (``FirmwareTwinWire`` over its own ``MoteusServoTwin``): its CAN id, its uuid provisioned from the
  record the way a real board's uuid is burned in, the board image of its type (``conf_table.BOARD_IMAGES``, 0b46df4),
  the config of record written onto it (a commissioning config-write), its own joint model.
- **The adapter** (``FdcanusbPart.twin``, serial of record): its own text line (``can status``, ``conf get can.*``). It
  does NOT carry the boards' frames: the frame path is ``SharedTwinBus`` (a gap, listed in ``twin_only``).

The rack record of record is read at run time (``RACK_RECORD``); a missing record, slot or value is ``not_run``, never a
pass. A gate whose pass leaned on a value no record declares (``RackBoard.assumed``) reads ``partial``, never ``pass``.

WHY S1 is ``partial`` on this twin (2026-12-10): the record's firmware is 1.1.2 (git 657b5c5); the firmware twin is a
port of moteus e158ce7 (data/twin_firmware_profile.json) and its ported ``fw/bldc_servo_control.h`` differs from
657b5c5's in 44 lines (diff of ~/.cache/robotparts/moteus-src/<commit>/fw/, 2026-12-10). So "with the firmware of
record" cannot be shown on this twin: S1 measures the CAN id, the routing, the uuid and the twin's own image against its
profile, and reports the firmware of record as not judged. Its faults (another CAN id, another image, another uuid)
all turn it ``fail``.

WHY the empty slots' scenario is written OUTSIDE every scored root (dispatcher, 2026-12-10): bam_roadmap's build.py
scores any subfolder of ``robot_acceptance_twin/one-dof-test-rack/`` as ``<sub>.<gate>``; a receipt there would turn
the cell's empty-slot gates green with no unit installed. The scenario's receipts go to
``~/.local/share/robot_acceptance_hypothetical`` under their own schema, which build.py never reads.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import sys
import os
import time
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any
from uuid import UUID

import numpy as np

from .acceptance import (
    BOARD_MAX_BUS_V, DEG, HARD_FAULT_MODES, LIMIT_CODES, MOVED_DEG, ReversedMotor, measurement, rotor_position_rad,
    twin_firmware_profile,
)

DEPLOYMENT = "one-dof-test-rack"
RACK_RECORD = Path("/archive/datasets/bam_rig/rack_2026-12-02/acceptance_laned/record/"
                   "deployment_origin_main_da4b6c24a.json")
HYPOTHETICAL_ROOT = Path.home() / ".local/share/robot_acceptance_hypothetical"
SCENARIO = "hypothetical: declared parts, no unit installed"
GRAVITY_M_S2 = 9.81
SERVO_GATES = ("S1", "S2", "S3", "S5")
# "twin": every gate on the firmware twin (a port of e158ce7). "release": S1 and S2 only, on the installed boards'
# GENUINE release images in Renode on one simulated bus (rack_release_image.py); S3/S5 need a motor model and stay on
# the twin.
BACKENDS = {"twin": "firmware twin (port of e158ce7)",
            "release": "genuine release images in Renode on one simulated CAN-FD bus (S1, S2 only)"}
RELEASE_GATES = ("S1", "S2")
# WHY these units in these slots: robot_skills Linked Deployments (links.py installs.jsonl) installs moteus:e68d08fb in
# shoulder_pendulum and moteus:3d5b7053 in wrist_pendulum; the bridge re-checks that against links.unit_in before a run.
SLOT_UNITS = {"shoulder_pendulum": "e68d08fb", "wrist_pendulum": "3d5b7053"}
# The empty slots as Deployment DB declares them (bam_ws src/dev/deployment-db/src/deployment_db/links.py SLOTS, read
# 2026-12-10): (CAN id, adapter the slot names or None, the slot's own words). installs.jsonl installs nothing in them.
EMPTY_SLOT_DECLARED: Mapping[str, tuple[int, str | None, str]] = {
    "shoulder_free": (12, None, "CAN 12; balanced hub"),
    "shoulder_hardstop": (13, None, "CAN 13; stop on a bolt"),
    "wrist_free": (14, "272813EF", "CAN 14 on 272813EF; balanced disc (board of record c3414184)"),
    "wrist_hardstop": (1, "272813EF", "CAN 1 on 272813EF; chained stops (board of record 32bb145a)"),
}
EMPTY_SLOTS = tuple(EMPTY_SLOT_DECLARED)
GATE_IDS = tuple(f"{slot}.servo.{gate}" for gate in SERVO_GATES for slot in SLOT_UNITS) + ("R1",)
HYPOTHETICAL_GATE_IDS = tuple(f"{slot}.{gate}" for slot in EMPTY_SLOTS for gate in SERVO_GATES)
# A real, different moteus build for the image fault: 1.0.0 (6f063a9), whose source is in the robotparts cache. WHY not
# acceptance.WRONG_IMAGE: that is 657b5c5, the rack's firmware of record.
OTHER_IMAGE = "6f063a90a97012dc9f6ccc420390c5a6cc55fac7"

# The config-check rows (bam_rack_twin configcheck, the real S2 of 2026-12-03: evidence/20261203T001630Z/*-config-check-
# can1{1,5}.txt): record name -> (board key, tolerance). Same 16 keys, same tolerances; its 17th row (firmware) is S1's.
CONFIG_ROWS: Mapping[str, tuple[str, str]] = {
    "kp": ("servo.pid_position.kp", "rel 1e-3"), "ki": ("servo.pid_position.ki", "rel 1e-3"),
    "kd": ("servo.pid_position.kd", "rel 1e-3"),
    "rotor_to_output_ratio": ("motor_position.rotor_to_output_ratio", "rel 1e-3"),
    "max_current_A": ("servo.max_current_A", "rel 1e-3"), "default_timeout_s": ("servo.default_timeout_s", "rel 1e-3"),
    "timeout_mode": ("servo.timeout_mode", "exact"), "output_sign": ("motor_position.output.sign", "exact"),
    "position_min": ("servopos.position_min", "rel 1e-3"), "position_max": ("servopos.position_max", "rel 1e-3"),
    "Kv": ("motor.Kv", "+-10 %"), "resistance_ohm": ("motor.resistance_ohm", "+-10 %"), "poles": ("motor.poles", "exact"),
    "max_voltage": ("servo.max_voltage", "rel 1e-3"), "voltage_mode_control": ("servo.voltage_mode_control", "exact"),
    "ilimit": ("servo.pid_position.ilimit", "rel 1e-3"),
}

FAULTS = {
    "S1": "the slot's twin board answers on another CAN id (the next id no board on its bus uses)",
    "S1.image": "the slot's twin board runs another image (git telemetry reports moteus 1.0.0, 6f063a9)",
    "S1.uuid": ("another board in the slot: a real board of the record installed in no rack slot (the slot's own "
                "previous_boards first, else the first other component with a uuid of record)"),
    "S2": "servo.pid_position.kp x1.5 on the slot's board (conf set after boot, not written)",
    # release backend only: the wrist S2 experiments' controls (wrist-config-9fH7UL, wrist-coldboot-ri4wgI)
    "S2.stale": ("the slot's page provisioned from its base config dump alone (no later logged write, no readback): "
                 "CAN 11 20261211T022558Z kp 1600 / kd 39.3144, CAN 15 2026-11-15 kp 75 / kd 1 / timeout 0.1"),
    "S2.address_only": "the slot's page holds only its address (the S1 page): every other key at image defaults",
    "S2.erased": "the slot's board cold-boots from an erased config page (the image answers id 1, not its id)",
    "S3": "the slot's motor turns its joint backwards (plant torque and encoder both negated)",
    "S5": "the bus's shared supply stepped above the slot board's servo.max_voltage mid-run (the firmware faults)",
    "R1": "another board in the wrist_pendulum slot (uuid of CAN 15's previous board 22fb62f0, record previous_boards)",
}


class RecordMissing(LookupError):
    """A value the gates need is not in the record of record: the gate is not_run, never pass."""


@dataclass(frozen=True)
class RackBoard:
    """One slot's board as the record states it, every value with where it comes from. ``None``: not declared."""

    slot: str
    component: str
    can_id: int
    uuid: str | None  # controller_uuid_full
    adapter_serial: str
    board: str  # the record's "driver" (the board variant as recorded)
    image: str  # the twin board image used (conf_table.BOARD_IMAGES key)
    motor: str
    firmware: str
    firmware_git: str
    config_of_record: Mapping[str, float]  # record names (CONFIG_ROWS) -> value; a key the record lacks is absent
    config_source: str
    inertia_kg_m2: float | None
    gravity_nm: float | None
    plant_source: str
    host_max_torque_nm: float | None
    host_max_torque_source: str
    description_sign: int
    description_sign_source: str
    other_uuid: str | None  # a real other board for the uuid faults, else None
    assumed: Mapping[str, str] = field(default_factory=dict)  # undeclared values the twin needed: a pass reads partial
    caveats: Mapping[str, Any] = field(default_factory=dict)  # what the record says that limits the scenario
    twin_only: Mapping[str, str] = field(default_factory=dict)
    # WHY (2026-12-10, after the twin began honouring motor_position.output.sign): S3 judges the joint/encoder sign only
    # against a description sign backed by an INDEPENDENT physical observation (CAN 11: the D405 camera sign of record).
    # A nominal +1 backed only by the record's output_sign is the twin's own sign handling read back: circular, so the
    # observed sign is reported unjudged (S3 partial), never passed and never failed against an assumption.
    sign_evidenced: bool = False


def _need(component: Mapping[str, Any], key: str) -> Any:
    value = component.get(key)
    if value in (None, ""):
        raise RecordMissing(f"record component {component.get('id')!r} has no {key!r}")
    return value


def _load(record_path: Path) -> dict:
    try:
        return json.loads(Path(record_path).read_text())
    except (OSError, json.JSONDecodeError) as error:
        raise RecordMissing(f"rack record unreadable: {record_path}: {error}") from error


def _image_of(comp: Mapping[str, Any], record: Mapping[str, Any]) -> tuple[str, str]:
    """The twin board image for a component's recorded board, and why. WHY: 0b46df4 gives the twin a c1 and an r4.11 image;
    a board is twinned as the type the record names, else as the record's summary names its plate's boards."""

    driver = str(comp.get("driver") or "")
    if driver.endswith("r4.11"):
        return "r4.11", f"record driver {driver!r}"
    if driver.endswith("c1"):
        return "c1", f"record driver {driver!r}"
    station = str(comp.get("station") or "")
    if "GIM43" in station and "moteus-c1" in str(record.get("summary") or ""):
        return "c1", (f"record driver {driver!r} names no variant; the record summary says the GIM43 plate's boards are "
                      "'moteus-c1' (written 2026-10-21; sim2real pendulum_can15 also calls CAN 15 a moteus-c1). "
                      "Not read off the board")
    return "r4.11", f"record driver {driver!r} names no variant: the twin's default r4.11 image (an assumption)"


# WHY (2026-12-10, driver-moteus-8c): bam_rack_twin configcheck._record_config writes an explicitly UNBOUNDED position
# limit as JSON null and omits an input it never had. So a null bound is a declared value, moteus's NaN ("no limit"),
# and only a key that is absent is undeclared (S2 not_run). A null on any other key is still not a value: undeclared.
UNBOUNDED_WHEN_NULL = ("position_min", "position_max")


def _declared_config(config: Mapping[str, Any]) -> dict[str, float]:
    declared = {name: float(config[name]) for name in CONFIG_ROWS if config.get(name) is not None}
    declared.update({name: math.nan for name in UNBOUNDED_WHEN_NULL if name in config and config[name] is None})
    return declared


def _board(slot: str, comp: Mapping[str, Any], record: Mapping[str, Any], record_path: Path, *,
           plant: Mapping[str, Any], installed: bool) -> RackBoard:
    config = comp.get("moteus_config") or {}
    declared = _declared_config(config)
    if installed and len(declared) != len(CONFIG_ROWS):
        raise RecordMissing(f"{slot}: record moteus_config lacks {sorted(set(CONFIG_ROWS) - set(declared))}")
    if not declared:
        raise RecordMissing(f"{slot}: record component {comp.get('id')} has no moteus_config")
    # WHY a real board of the record for "another board in the slot": the slot's own previous board when the record has
    # one (CAN 15: 22fb62f0), else the first record board installed in no slot (CAN 11 has no previous board).
    others = [p.get("controller_uuid_full") for p in comp.get("previous_boards") or [] if p.get("controller_uuid_full")]
    others += [str(c["controller_uuid_full"]) for c in record.get("components", [])
               if c.get("controller_uuid_full") and c.get("controller_uuid") not in SLOT_UNITS.values()
               and c.get("controller_uuid_full") != comp.get("controller_uuid_full")]
    image, image_source = _image_of(comp, record)
    assumed = dict(plant.get("assumed") or {})
    if image_source.endswith("(an assumption)"):
        assumed["board_image"] = image_source
    uuid = comp.get("controller_uuid_full")
    board = RackBoard(
        slot=slot, component=str(comp["id"]), can_id=int(_need(comp, "can_id")), uuid=str(uuid) if uuid else None,
        adapter_serial=str(_need(comp, "adapter_serial")), board=str(comp.get("driver") or ""), image=image,
        motor=str(comp.get("motor") or ""), firmware=str(_need(comp, "firmware")),
        firmware_git=str(_need(comp, "firmware_git")), config_of_record=declared,
        config_source=f"{record_path} components[{comp['id']}].moteus_config ({config.get('source', '')})",
        inertia_kg_m2=plant.get("inertia"), gravity_nm=plant.get("gravity"), plant_source=str(plant["source"]),
        host_max_torque_nm=plant.get("cap"), host_max_torque_source=str(plant.get("cap_source") or "not declared"),
        description_sign=1, description_sign_source=str(plant["sign_source"]),
        other_uuid=others[0] if others else None, assumed=assumed, caveats=dict(plant.get("caveats") or {}),
        twin_only={}, sign_evidenced=bool(plant.get("sign_evidenced")))
    return RackBoard(**{**board.__dict__, "twin_only": _twin_only(board, comp, image_source)})


def read_rack(record_path: Path = RACK_RECORD) -> dict[str, RackBoard]:
    """The installed slots' boards from the rack record of record. Raises ``RecordMissing`` for anything absent."""

    record = _load(record_path)
    by_uuid = {str(c.get("controller_uuid") or ""): c for c in record.get("components", [])}
    boards = {}
    for slot, prefix in SLOT_UNITS.items():
        comp = by_uuid.get(prefix)
        if comp is None:
            raise RecordMissing(f"{slot}: no record component with controller_uuid {prefix}")
        measured = comp.get("measured_2026_11_15") or {}
        if comp["id"] == "can11":
            # WHY nominal, not fitted (M1 is nominal values): inertia = the record's datasheet-composed prior; gravity =
            # CAD v1 one_dof_arm 1.99 kg x 9.81 x 0.217 m (the record's measured_2026_11_15.link names the CAD body).
            plant = {"inertia": float(_need(comp, "inertia_prior_kg_m2")["value"]),
                     "gravity": 1.99 * GRAVITY_M_S2 * 0.217,
                     "source": ("inertia: record inertia_prior_kg_m2 0.01313 (datasheet rotor + gearbox band + unweighed "
                                "link, 'prior, not identified'); gravity: CAD v1 one_dof_arm 1.99 kg x 9.81 x 0.217 m"),
                     "cap": 12.6, "cap_source": "sim2real pendulum_acceptance _can11 cap_nm (can11_speed_sweep_v2 "
                                                "REAL_COMMAND.txt)",
                     "sign_source": ("nominal +1: the rack description is a bare hinge (axis 0 0 1); the record's "
                                     "output_sign is +1 and the D405 camera sign of record is +1 (sim2real "
                                     "pendulum_acceptance camera_sign_of_record)"),
                     "sign_evidenced": True}
        else:
            # WHY from the 11-15 bringup: the GIM43 joint is not in the v1 CAD export, so no CAD mass exists; the only
            # stated link numbers are the bringup's gravity torque and COM radius. inertia = point mass m r^2 = G r / g.
            gravity, com = float(_need(measured, "gravity_nm")), float(_need(measured, "com_m"))
            plant = {"inertia": gravity * com / GRAVITY_M_S2, "gravity": gravity,
                     "source": (f"gravity {gravity} N.m and com {com} m: record measured_2026_11_15 (bringup, not a "
                                f"fit); inertia = point mass G r / g (motor rotor and gear not on record)"),
                     "cap": 1.5, "cap_source": "sim2real.hardware.pendulum_can15.CAP_NM (every CAN 15 ladder step's cap)",
                     "sign_source": ("CAN15 output link, tag 2 on D405 218622274411: positive encoder travel is "
                                     "clockwise in the recorded image. See docs/evidence/wrist-output-sign.json."),
                     "sign_evidenced": comp.get("controller_uuid_full") == "3d5b7053-3d4b-4ec5-82a6-5e78b8e27973"
                                       and int(comp["can_id"]) == 15}
        boards[slot] = _board(slot, comp, record, record_path, plant=plant, installed=True)
    return boards


def read_empty_slots(record_path: Path = RACK_RECORD) -> dict[str, RackBoard | RecordMissing]:
    """The empty slots' DECLARED parts (Deployment DB links.py SLOTS -> the record component of that CAN id and adapter),
    for the hypothetical scenario only. A slot whose parts cannot be found maps to its ``RecordMissing``."""

    record = _load(record_path)
    out: dict[str, RackBoard | RecordMissing] = {}
    for slot, (can_id, adapter, words) in EMPTY_SLOT_DECLARED.items():
        matches = [c for c in record.get("components", []) if c.get("can_id") == can_id
                   and (adapter is None or c.get("adapter_serial") == adapter)]
        if len(matches) != 1:
            out[slot] = RecordMissing(f"{slot}: {len(matches)} record components on CAN {can_id}"
                                      f"{' / ' + adapter if adapter else ''}, want 1")
            continue
        comp = matches[0]
        caveats: dict[str, Any] = {"slot_declared": words, "motor_declared": comp.get("motor"),
                                   "gearbox_declared": comp.get("gearbox"), "station_of_record": comp.get("station")}
        if "(inferred)" in str(comp.get("motor") or ""):
            caveats["motor_inferred"] = "the record's motor is '(inferred)', not read off a nameplate"
        if comp.get("retired"):
            caveats["retired"] = comp["retired"]
        if adapter is None:
            caveats["adapter"] = (f"the slot names no adapter; the record's only CAN {can_id} station is on "
                                  f"{comp.get('adapter_serial')}, not the rack's 272813EF")
        if not comp.get("controller_uuid_full"):
            caveats["uuid"] = "no controller_uuid on record: S1's uuid check and the uuid fault are not run"
        missing_cfg = sorted(set(CONFIG_ROWS) - set(_declared_config(comp.get("moteus_config") or {})))
        if missing_cfg:
            caveats["config_not_declared"] = missing_cfg
        balanced = "balanced" in words
        prior = comp.get("inertia_prior_kg_m2") or {}
        assumed: dict[str, str] = {
            "description_sign": "no description of this slot's joint: nominal +1 (+q of the board turns the joint +)",
            "host_max_torque_nm": ("no runner torque cap on record for this station: 1.0 N.m (small against the "
                                   "board's own max_current_A clamp)"),
        }
        if not balanced:
            assumed["gravity"] = f"'{words}' declares no balance and no link mass: gravity taken 0"
        if "stop" in words:
            assumed["fixture"] = (f"'{words}': the stop's angle and stiffness are not declared, so the twin has no stop; "
                                  "a +5 deg move may not be free on the real fixture")
        plant = {"inertia": float(prior["value"]) if prior.get("value") is not None else None,
                 "gravity": 0.0,
                 "source": (f"inertia: record inertia_prior_kg_m2 {prior.get('value')} ({prior.get('status')}; "
                            f"{str(prior.get('source', ''))[:140]})" if prior.get("value") is not None else
                            "inertia: NOT DECLARED (no inertia_prior_kg_m2 on record; no robotparts part for "
                            f"{comp.get('motor')!r}): no motion gate can run")
                 + ("; gravity 0: the slot declares it balanced" if balanced else "; gravity 0 (assumed)"),
                 "cap": 1.0, "cap_source": "assumed (no cap on record)",
                 "sign_source": "assumed nominal +1 (no joint description for this slot)",
                 "assumed": assumed, "caveats": caveats}
        try:
            out[slot] = _board(slot, comp, record, record_path, plant=plant, installed=False)
        except RecordMissing as missing:
            out[slot] = missing
    return out


def _twin_only(board: RackBoard, comp: Mapping[str, Any], image_source: str) -> dict[str, str]:
    """What the twin supplies for this board that no record states, or states differently (never the unit's record)."""

    plant = board.plant_source
    if board.inertia_kg_m2 is not None:
        plant += f" (inertia used {board.inertia_kg_m2:.4g} kg.m^2, gravity {board.gravity_nm:.4g} N.m)"
    return {
        "uuid": (f"provisioned: the twin board answers the record's uuid {board.uuid} (FirmwareTwinWire board_uuid, the "
                 "way a real board's uuid is burned in); the twin does not derive it" if board.uuid else
                 "none on record: the twin board answers UUID 0"),
        "firmware": (f"the twin runs a port of moteus e158ce7 (data/twin_firmware_profile.json), not the record's "
                     f"{comp.get('firmware')} ({comp.get('firmware_git')}); fw/bldc_servo_control.h differs in 44 lines"),
        "board_variant": (f"twinned with the {board.image!r} board image (conf_table.BOARD_IMAGES): {image_source}. The "
                          "image sets the board's config table (current-sense clamp, defaults); its voltage rating and "
                          "power stage are not simulated"),
        "config_of_record": "written onto the twin board (conf set, as a commissioning config-write); S2 reads it back",
        "other_config": "every key not in the record's moteus_config is the board image's default",
        "plant": f"{plant}; Coulomb and damping 0 (fits are M2); starts at rest at its gravity bottom",
        "bus_voltage_v": ("24 V constant (twin default; the rack's own 24 V supply since 2026-12-02 per sim2real; the "
                          f"record's bus_voltage_window_v {comp.get('bus_voltage_window_v')} is older); no regen"),
        "adapter": (f"FdcanusbPart.twin(serial {board.adapter_serial}): its text line (can status, conf get can.*) only; "
                    "the boards' frames travel on SharedTwinBus, not through the adapter twin, and no bus timing or "
                    "arbitration is modelled"),
    }


# ---------------------------------------------------------------------------------------------------------- the bus


class SharedTwinBus:
    """One CAN-FD bus with several firmware-twin boards on it: every frame reaches every board, and each board answers
    only the frames addressed to it (``FirmwareTwinWire.cycle``). The moteus transport protocol (``cycle``/``write``/
    ``read``/``close``), so ``MoteusServoPart(backend="real", transport=bus)`` drives one board on a shared bus."""

    def __init__(self, wires: Iterable[Any], clock: Any) -> None:
        self.wires = tuple(wires)
        self.clock = clock
        self.frames: list[bytes] = []

    async def cycle(self, commands: Any, *args: Any, **kwargs: Any) -> list[Any]:
        commands = list(commands)
        self.frames += [bytes(c.data) for c in commands]
        replies: list[Any] = []
        for wire in self.wires:
            replies += await wire.cycle(commands)
        return replies

    async def write(self, command: Any, *args: Any, **kwargs: Any) -> None:
        await self.cycle([command])

    async def read(self) -> None:
        await asyncio.Event().wait()

    def close(self) -> None:
        pass


def _replies_to(bus: Any, can_id: int) -> list[int]:
    from .hardware import _load_moteus

    moteus = _load_moteus()
    replies = asyncio.run(bus.cycle([moteus.Controller(id=can_id).make_query()]))
    return [int(getattr(reply, "id", -1)) for reply in replies or ()]


def _uuid_answers(bus: Any, can_id: int) -> list[tuple[int, str]]:
    """Every (id, uuid) answering one UUID query addressed to ``can_id`` on the bus (diagnostics' own query/decoder)."""
    from .diagnostics import _uuid_of, _uuid_query
    from .hardware import _load_moteus

    moteus = _load_moteus()
    replies = asyncio.run(bus.cycle([_uuid_query(moteus.Controller(id=can_id), moteus)]))
    return [(int(getattr(r, "id", -1)), _uuid_of(r)) for r in replies or ()]


def _detected_board(servo: Any) -> dict:
    """``tel get firmware`` from the board's own image: {"hw_version": "family F hwrev R", "model_id", ...}."""
    from .diagnostics import board_model_id, read_telemetry

    async def read() -> Any:
        stream = await servo._console()
        return await asyncio.wait_for(read_telemetry(stream, "firmware", servo.servo._moteus), servo.telemetry_timeout_s)

    try:
        info = servo._run(read())
        family, hwrev = int(info.family), int(info.hwrev)
    except Exception as error:  # noqa: BLE001
        return {"hw_version": None, "error": f"{type(error).__name__}: {error}"}
    return {"hw_version": f"family {family} hwrev {hwrev}", "model_id": board_model_id(family, hwrev),
            "firmware_version": f"0x{int(getattr(info, 'version', 0)):06x}"}


def _elf_git_hash(elf: Path) -> str | None:
    """The git hash an ELF carries as moteus::kGitHash (40 lowercase hex, NUL-terminated in .data)."""
    import re as _re

    found = _re.search(rb"\0([0-9a-f]{40})\0", Path(elf).read_bytes())
    return found.group(1).decode() if found else None


def _close_enough(want: float, got: float | None, tolerance: str) -> bool:
    if isinstance(want, float) and math.isnan(want):  # declared unbounded: the board must read back NaN (no limit)
        return got is not None and isinstance(got, float) and math.isnan(got)
    if got is None or not math.isfinite(got):
        return False
    if tolerance == "exact":
        return got == want
    if tolerance == "+-10 %":
        return abs(got - want) <= 0.1 * abs(want)
    return math.isclose(got, want, rel_tol=1e-3, abs_tol=1e-9)


def _grade_config(board: RackBoard, live: Mapping[str, Any]) -> tuple[list[dict], dict, str]:
    """config-check's 16 rows: the board's live values against the record's, with its tolerances (S2, both backends)."""
    measurements, diff = [], {}
    for name, (key, tolerance) in CONFIG_ROWS.items():
        got = live.get(key)
        if name not in board.config_of_record:
            measurements.append(measurement(key, got, "", outcome="not_run"))
            continue
        want = board.config_of_record[name]
        ok = _close_enough(want, got, tolerance)
        measurements.append(measurement(key, got, "", want, want, outcome="pass" if ok else "fail"))
        if not ok:
            diff[key] = {"record": want, "live": got, "tolerance": tolerance}
    # WHY S2 ignores RackBoard.assumed (motion-only values: cap, sign, gravity, fixture): S2 reads only the board
    return measurements, diff, _status(measurements)


def _status(measurements: list[dict], board: RackBoard | None = None) -> str:
    """fail on any failed measurement; partial when a measurement was not run or the pass leaned on an assumed value."""
    if any(m["outcome"] == "fail" for m in measurements):
        return "fail"
    if not measurements or any(m["outcome"] != "pass" for m in measurements) or (board is not None and board.assumed):
        return "partial"
    return "pass"


# ---------------------------------------------------------------------------------------------------------- the driver


class RackTwinAcceptance:
    """robot_skills acceptance driver for the rack composite on the firmware twin (module docstring).

    ``hypothetical=True`` answers the EMPTY slots' gates (``<slot>.S1``) from their declared parts instead; it is never
    handed to robot_skills and never writes under a scored root."""

    acceptance_mode = "twin"

    def __init__(self, faults: Iterable[str] = (), *, period_s: float = 0.01, record_path: Path = RACK_RECORD,
                 profile: Mapping[str, Any] | None = None, hypothetical: bool = False, backend: str = "twin") -> None:
        faults = tuple(faults)
        if backend not in BACKENDS:
            raise ValueError(f"backend {backend!r}: one of {sorted(BACKENDS)}")
        if backend == "release" and hypothetical:
            raise ValueError("the release backend runs the INSTALLED boards' images; the empty slots have none")
        self.backend = backend
        bad = [f for f in faults if _fault_kind(f) not in FAULTS]
        if bad:
            raise ValueError(f"no twin fault {bad}; a fault is a gate id (+ .image / .uuid on S1), kinds {sorted(FAULTS)}")
        self.faults, self.period_s, self.record_path = frozenset(faults), float(period_s), Path(record_path)
        self.hypothetical = bool(hypothetical)
        self.motion_refused = ""
        self._clock_s = 0.0
        self.profile = dict(profile) if profile is not None else twin_firmware_profile()
        self._boards: dict[str, RackBoard] | None = None
        self._empty: dict[str, RackBoard | RecordMissing] | None = None

    # ------------------------------------------------------------------ the record
    @property
    def boards(self) -> dict[str, RackBoard]:
        if self._boards is None:
            self._boards = read_rack(self.record_path)
        return self._boards

    def empty_slot(self, slot: str) -> RackBoard:
        if self._empty is None:
            self._empty = read_empty_slots(self.record_path)
        found = self._empty[slot]
        if isinstance(found, RecordMissing):
            raise found
        return found

    def _faulted(self, slot: str, kind: str) -> bool:
        if kind == "R1":
            return "R1" in self.faults and slot == "wrist_pendulum"
        return f"{slot}.servo.{kind}" in self.faults or f"{slot}.{kind}" in self.faults

    def _bus_boards(self, board: RackBoard | None) -> list[RackBoard]:
        """The boards of record on one bus: the installed ones on the board's adapter, plus the board itself."""
        on_bus = [b for b in self.boards.values() if board is None or b.adapter_serial == board.adapter_serial]
        if board is not None and board.slot not in SLOT_UNITS:
            on_bus.append(board)
        return on_bus

    def _free_can_id(self, board: RackBoard) -> int:
        used = {b.can_id for b in self._bus_boards(board)}
        can_id = board.can_id
        while True:
            can_id = can_id % 126 + 1
            if can_id not in used:
                return can_id

    # ------------------------------------------------------------------ the rack: one bus per adapter
    def rack(self, board: RackBoard | None = None):
        """(bus, {slot: twin}, {slot: plant}, adapter): the boards of record on ``board``'s adapter (every installed board
        when None) on one SharedTwinBus with one clock."""
        from robot_models.joint_model import RigidJointModel

        from .config import MoteusConfig
        from .fdcanusb_part import FdcanusbPart
        from .firmware_twin import MoteusServoTwin, VirtualClock
        from .twin_wire import FirmwareTwinWire

        clock = VirtualClock()
        wires, twins, plants = [], {}, {}
        members = self._bus_boards(board)
        for member in members:
            slot = member.slot
            plant = RigidJointModel(inertia_kg_m2=member.inertia_kg_m2 if member.inertia_kg_m2 is not None else 1e-3,
                                    gravity_nm=member.gravity_nm or 0.0)
            can_id = self._free_can_id(member) if self._faulted(slot, "S1") else member.can_id
            twin = MoteusServoTwin(MoteusConfig(), can_id, clock=clock, image=member.image,
                                   model=ReversedMotor(plant) if self._faulted(slot, "S3") else plant)
            for name, value in member.config_of_record.items():  # the commissioning config-write of the record's values
                asyncio.run(twin.conf_set(CONFIG_ROWS[name][0], int(value) if CONFIG_ROWS[name][1] == "exact" else value))
            if self._faulted(slot, "S2"):
                asyncio.run(twin.conf_set("servo.pid_position.kp", member.config_of_record["kp"] * 1.5))
            uuid = member.uuid
            if self._faulted(slot, "S1.uuid") or self._faulted(slot, "R1"):
                if member.other_uuid is None or member.uuid is None:
                    raise RecordMissing(f"{slot}: no uuid of record, or no other board on record to put in the slot")
                uuid = member.other_uuid
            image = {"firmware_git_hash": OTHER_IMAGE} if self._faulted(slot, "S1.image") else {}
            wires.append(FirmwareTwinWire(twin, period_s=self.period_s, board_uuid=UUID(uuid) if uuid else UUID(int=0),
                                          **image))
            twins[slot], plants[slot] = twin, plant
        adapter_serial = {b.adapter_serial for b in members}
        if len(adapter_serial) != 1:
            raise RecordMissing(f"the boards are on {sorted(adapter_serial)}, not one shared adapter")
        adapter = FdcanusbPart.twin("fdcanusb", serial=adapter_serial.pop(), clock=clock.monotonic)
        return SharedTwinBus(wires, clock), twins, plants, adapter

    def servo(self, bus: Any, board: RackBoard, *, commanding: bool = False):
        from .config import MoteusConfig
        from .part import MoteusServoPart

        options: dict[str, Any] = {}
        if commanding:
            options = {"read_only": False, "max_effort_nm": board.host_max_torque_nm, "max_velocity_rad_s": 0.5,
                       "position_window_rad": (-10 * DEG, 10 * DEG), "watchdog_timeout_s": 0.25}
        return MoteusServoPart(f"{board.slot}_can{board.can_id}", MoteusConfig(), backend="real", can_id=board.can_id,
                               transport=bus, clock=bus.clock.monotonic, period_s=self.period_s, **options)

    def _evidence(self, board: RackBoard | None, **extra: Any) -> dict:
        out = {"backend": "driver_moteus SharedTwinBus of FirmwareTwinWire boards under MoteusServoPart(backend='real')",
               "record": str(self.record_path), "faults": sorted(self.faults),
               "injected": [FAULTS[_fault_kind(f)] for f in sorted(self.faults)]}
        if self.hypothetical:
            out["scenario"] = SCENARIO
        if board is not None:
            out.update({"slot": board.slot, "component": board.component, "can_id": board.can_id,
                        "adapter_serial": board.adapter_serial, "record_uuid": board.uuid, "record_board": board.board,
                        "twin_image": board.image, "record_motor": board.motor, "twin_only": dict(board.twin_only)})
            if board.assumed:
                out["assumed"] = dict(board.assumed)
            if board.caveats:
                out["caveats"] = dict(board.caveats)
        else:
            out["twin_only"] = {slot: dict(b.twin_only) for slot, b in self.boards.items()}
        return {**out, **extra}

    # ------------------------------------------------------------------ robot_skills' driver protocol
    def run_gate(self, gate_id: str) -> dict:
        began = time.perf_counter()
        slot, _, rest = gate_id.partition(".servo.")
        head, _, tail = gate_id.partition(".")
        board = None
        try:
            if gate_id == "R1":
                answer = self._gate_R1() if not self.hypothetical else {"status": "not_run", "evidence": {
                    "reason": "R1 is the installed rack's gate; the hypothetical scenario does not answer it"}}
            elif self.backend == "release" and not (slot in SLOT_UNITS and rest in RELEASE_GATES):
                answer = {"status": "not_run", "evidence": {
                    "reason": f"{gate_id}: the release backend answers the installed slots' S1 and S2 only; "
                              "motion gates run on the twin backend"}}
            elif slot in SLOT_UNITS and rest in SERVO_GATES and not self.hypothetical:
                board = self.boards[slot]
                answer = (getattr(self, f"_gate_{rest}_release")(board) if self.backend == "release"
                          else getattr(self, f"_gate_{rest}")(board))
            elif head in EMPTY_SLOTS and tail in SERVO_GATES:
                if not self.hypothetical:
                    answer = {"status": "not_run", "evidence": {"reason": "the slot is empty (no unit installed)"}}
                else:
                    board = self.empty_slot(head)
                    answer = getattr(self, f"_gate_{tail}")(board)
            else:
                answer = {"status": "not_run", "evidence": {
                    "reason": f"{gate_id}: no check in this driver "
                              f"({', '.join(HYPOTHETICAL_GATE_IDS if self.hypothetical else GATE_IDS)})"}}
        except RecordMissing as missing:
            # WHY not _evidence(None): with no board it lists every installed board, which reads the record again
            answer = {"status": "not_run", "evidence": {**(self._evidence(board) if board is not None else
                                                           {"record": str(self.record_path)}),
                                                        "reason": f"record: {missing}"}}
        except Exception as error:  # noqa: BLE001 - a driver error is a failed gate, with its reason
            answer = {"status": "fail", "evidence": self._evidence(board, error=f"{type(error).__name__}: {error}")}
        evidence = answer.setdefault("evidence", {})
        if answer["status"] == "partial" and board is not None and board.assumed and "reason" not in evidence:
            evidence["reason"] = ("no measurement failed, but the run leaned on values no record declares: "
                                  + ", ".join(sorted(board.assumed)) + " (evidence.assumed)")
        answer.setdefault("duration_s", round(time.perf_counter() - began, 4))
        return answer

    def unit(self) -> dict:
        return {"firmware": None, "config_hash": None, "station": f"rack:{DEPLOYMENT} (twin)", "serial": None}

    def clock_s(self) -> float:
        return self._clock_s

    # WHY home/calibrate answer True with no motion (robot_skills' PreflightCheck, before S3): Pendulum M1 is nominal
    # values; the twin joints start at rest at their gravity bottom, which is their zero. Homing (S4) is M2.
    def home(self) -> bool:
        return True

    def calibrate(self) -> bool:
        return True

    def execute_joint_trajectory(self, name: str, time_factor: float) -> dict:
        """The PreflightCheck warm-up, flown for REAL on the twin rack: each installed board in turn, out +5 deg and back on
        a raised cosine at ``time_factor`` of a 1 s leg, on the shared bus. ``ok`` only when every board completes with
        clean health and its joint, read from its plant, ends within MOVED_DEG of where it began.

        Measured for the ramp's CheckBusHealth: ``peak_bus_voltage_v`` (the highest voltage any board reported in any
        reply; None if one reply carried none) against ``max_bus_voltage_v`` 44 V. WHY 44 V (2026-12-10): one supply
        feeds both boards, so the lowest rating on it bounds it: the r4.11's 'Voltage Input: 10-44V' (acceptance.
        BOARD_MAX_BUS_V); CAN 15's board rating is not on record. WHY it is reported (the 04-03-26Z run's S3 FAIL
        "PreflightCheck failed"): CheckBusHealth fails closed on an unmeasured number, and this warm-up returned none."""

        if not (isinstance(time_factor, (int, float)) and 0.0 < float(time_factor) <= 1.0):
            return {"ok": False, "reason": f"time_factor {time_factor!r} not in (0, 1]"}
        bus, twins, _, _ = self.rack()
        leg_s = 1.0 / float(time_factor)
        ticks = int(round(leg_s / self.period_s))
        per_slot, ok_all, all_rows = {}, True, []
        for slot, board in self.boards.items():
            servo, rows, error = self.servo(bus, board, commanding=True), [], None
            try:
                q0, rotor0 = float(servo.read().position[0]), rotor_position_rad(twins[slot])
                for out in (True, False):
                    for tick in range(ticks):
                        phase = 0.5 - 0.5 * math.cos(math.pi * (tick + 1) / ticks)
                        target = q0 + 5 * DEG * (phase if out else 1.0 - phase)
                        self._move(servo, bus, board, target, self.period_s, rows=rows, tag={"target": target})
                self._move(servo, bus, board, q0, 1.0, rows=rows, tag={"target": q0})
                returned = abs(rotor_position_rad(twins[slot]) - rotor0) / DEG
            except Exception as caught:  # noqa: BLE001
                error, returned = f"{type(caught).__name__}: {caught}", float("nan")
            lost, refused = int(servo.lost_replies), list(servo.command_errors)
            servo.close()
            hard = [r for r in rows if (r["fault"] and r["fault"] not in LIMIT_CODES) or r["mode"] in HARD_FAULT_MODES]
            ok = error is None and not hard and lost == 0 and not refused and bool(rows) and returned <= MOVED_DEG
            ok_all = ok_all and ok
            all_rows += rows
            per_slot[slot] = {"ok": ok, "replies": len(rows), "hard_fault_replies": len(hard), "lost_replies": lost,
                              "refused_commands": len(refused), "returned_deg": round(returned, 4), "error": error,
                              "peak_tracking_error_deg": round(max((abs(r["target"] - r["q"]) / DEG for r in rows),
                                                                   default=float("nan")), 4)}
        self._clock_s = bus.clock.monotonic()
        volts = [r["v"] for r in all_rows if math.isfinite(r["v"])]
        peak_v = max(volts) if all_rows and len(volts) == len(all_rows) else None  # one unmeasured reply -> unmeasured
        peak_err = max((s["peak_tracking_error_deg"] for s in per_slot.values()), default=None)
        self.last_warmup = {"name": name, "time_factor": float(time_factor), "ran": "each board 0 -> +5 deg -> 0",
                            "slots": per_slot, "peak_bus_voltage_v": peak_v, "max_bus_voltage_v": BOARD_MAX_BUS_V}
        return {"ok": ok_all, "slots": per_slot, "peak_bus_voltage_v": peak_v, "max_bus_voltage_v": BOARD_MAX_BUS_V,
                "peak_tracking_error_deg": peak_err,
                "reason": "" if ok_all else "a board's warm-up was not clean"}

    # ------------------------------------------------------------------ the gates
    def _gate_S1(self, board: RackBoard) -> dict:
        """Answers on its CAN id (and only it) with the board and firmware of record: the conf bracket's id.id, a query
        reply from exactly this id on the shared bus, no reply on a free id, the uuid, the image's git hash."""
        from .hardware import MoteusCommunicationError

        bus, _, _, _ = self.rack(board)
        servo = self.servo(bus, board)
        try:
            id_seen = servo._run(servo._conf_read(()))
            state = servo.read()
        except MoteusCommunicationError as error:
            servo.close()
            return {"status": "fail", "measurements": [measurement("answered_on_can_id", None, outcome="fail")],
                    "evidence": self._evidence(board, error=str(error))}
        try:
            identity = servo.identity()
        except Exception as error:  # noqa: BLE001
            identity = {"error": f"{type(error).__name__}: {error}"}
        answering = _replies_to(bus, board.can_id)
        free = self._free_can_id(board)
        stray = _replies_to(bus, free)
        servo.close()
        self._clock_s = bus.clock.monotonic()
        uuid = str(identity.get("uuid") or "").lower()
        git_hash = (identity.get("git_hash") or "").lower() or None
        expected = str(self.profile["ported_commit"]).lower()
        uuid_outcome = ("not_run" if board.uuid is None and "S1.uuid" not in {_fault_kind(f) for f in self.faults}
                        else "pass" if board.uuid and uuid == board.uuid.lower() else "fail")
        measurements = [
            measurement("answered_on_can_id", board.can_id, "", board.can_id, board.can_id),
            measurement("query_reply_position_rad", float(state.position[0]), "rad"),
            measurement(f"replies_to_can_{board.can_id}_on_the_shared_bus", len(answering), "", 1, 1),
            measurement(f"replies_to_free_can_{free}", len(stray), "", 0, 0),
            measurement("board_uuid_vs_record", uuid or None, "", outcome=uuid_outcome),
            measurement("twin_git_hash_vs_profile", git_hash, "", outcome="pass" if git_hash == expected else "fail"),
            measurement(f"firmware_of_record_{board.firmware}_{board.firmware_git}", git_hash, "", outcome="not_run"),
        ]
        evidence = self._evidence(board, id_bracket=id_seen, answering_ids=answering, stray_reply_ids=stray,
                                  identity_reported={"uuid": uuid or None, "git_hash": git_hash,
                                                     "release": identity.get("firmware") or None,
                                                     "error": identity.get("error")},
                                  record_firmware=board.firmware, record_firmware_git=board.firmware_git,
                                  expected_ported_commit=expected)
        status = _status(measurements, board)
        if status != "fail":
            evidence["reason"] = (
                f"CAN id and routing measured on the shared bus"
                f"{', uuid against the record' if board.uuid else ' (no uuid on record: not judged)'}, and the twin's "
                f"image matches its profile; the firmware of record ({board.firmware}, {board.firmware_git}) is NOT "
                "shown: the twin runs a port of e158ce7, which differs from 657b5c5 (twin_only.firmware). Partial until "
                "a twin of the record's image exists.")
        return {"status": status, "measurements": measurements, "evidence": evidence}

    def _gate_S1_release(self, board: RackBoard) -> dict:
        """S1 on the GENUINE release images (rack_release_image.py): every installed board on the adapter boots its
        measured release ELF with its measured UUID in OTP (simulation input) from the config page the image itself
        wrote, all on one simulated bus. Same questions as the twin's S1; the firmware of record is JUDGED here."""
        from .hardware import MoteusCommunicationError
        from .rack_release_image import RUNS, ReleaseMember, ReleaseUnavailable, measured_board, release_bus, release_elf

        members = []
        for member in self._bus_boards(board):
            measured = measured_board(member.adapter_serial, member.can_id)
            if measured.sw_version is None:
                raise RecordMissing(f"{member.slot}: no measured firmware version for CAN {member.can_id} in the "
                                    "identity readback")
            can_id = self._free_can_id(member) if self._faulted(member.slot, "S1") else member.can_id
            otp_uuid = measured.uuid
            if self._faulted(member.slot, "S1.uuid") or self._faulted(member.slot, "R1"):
                if member.other_uuid is None:
                    raise RecordMissing(f"{member.slot}: no other board on record to put in the slot")
                otp_uuid = member.other_uuid
            try:
                elf = release_elf("1.0.0" if self._faulted(member.slot, "S1.image") else measured.sw_version)
            except ReleaseUnavailable as error:
                raise RecordMissing(str(error)) from None
            members.append(ReleaseMember(member.slot, can_id, measured, otp_uuid, elf))
        run_dir = RUNS / f"{time.strftime('%Y-%m-%dT%H-%M-%SZ', time.gmtime())}-{board.slot}-S1-{os.getpid()}"
        try:
            bus, booted = release_bus(members, run_dir)
        except ReleaseUnavailable as error:
            return {"status": "not_run", "evidence": {**self._evidence(board), "backend": BACKENDS["release"],
                                                      "reason": f"release backend unavailable: {error}"}}
        try:
            servo = self.servo(bus, board)
            try:
                id_seen = servo._run(servo._conf_read(()))
                state = servo.read()
            except (MoteusCommunicationError, TimeoutError, asyncio.TimeoutError) as error:
                # nothing answered on the board's id within the part's bounds: the image is not at that id
                servo.close()
                return {"status": "fail", "measurements": [measurement("answered_on_can_id", None, outcome="fail")],
                        "evidence": {**self._evidence(board, error=f"{type(error).__name__}: {error}"),
                                     "backend": BACKENDS["release"], "boards": booted,
                                     "answering_ids_on_free_probe": _replies_to(bus, self._free_can_id(board))}}
            try:
                identity = servo.identity()
            except Exception as error:  # noqa: BLE001
                identity = {"error": f"{type(error).__name__}: {error}"}
            # The board the IMAGE detected from its straps (stock `tel get firmware`: family, hwrev), independent of
            # the OTP / config inputs. WHY (driver-moteus-d8, 2026-12-10): a c1 platform given the shoulder's OTP still
            # reads family 2 hwrev 0, so this row catches a wrong board model in the slot that uuid and git cannot.
            detected = _detected_board(servo)
            answering = _replies_to(bus, board.can_id)
            free = self._free_can_id(board)
            stray = _replies_to(bus, free)
            servo.close()
            self._clock_s = bus.clock.monotonic()
        finally:
            bus.close()
        uuid = str(identity.get("uuid") or "").lower()
        git_hash = (identity.get("git_hash") or "").lower() or None
        own_elf = next(m.elf for m in members if m.slot == board.slot)
        elf_hash = _elf_git_hash(own_elf)
        uuid_outcome = "not_run" if board.uuid is None else "pass" if uuid == board.uuid.lower() else "fail"
        measured_hw = next(m.measured.hw_version for m in members if m.slot == board.slot)
        of_record = bool(git_hash and git_hash.startswith(board.firmware_git.lower())
                         and identity.get("firmware") == board.firmware)
        measurements = [
            measurement("answered_on_can_id", board.can_id, "", board.can_id, board.can_id),
            measurement("query_reply_position_rad", float(state.position[0]), "rad"),
            measurement(f"replies_to_can_{board.can_id}_on_the_shared_bus", len(answering), "", 1, 1),
            measurement(f"replies_to_free_can_{free}", len(stray), "", 0, 0),
            measurement("board_uuid_vs_record", uuid or None, "", outcome=uuid_outcome),
            measurement("image_git_hash_vs_its_elf", git_hash, "", outcome="pass" if git_hash == elf_hash else "fail"),
            measurement("detected_board_vs_readback", detected.get("hw_version"), "",
                        outcome="pass" if detected.get("hw_version") and detected["hw_version"] == measured_hw
                        else "fail"),
            measurement(f"firmware_of_record_{board.firmware}_{board.firmware_git}", git_hash, "",
                        outcome="pass" if of_record else "fail"),
        ]
        evidence = {**self._evidence(board, id_bracket=id_seen, answering_ids=answering, stray_reply_ids=stray,
                                     identity_reported={"uuid": uuid or None, "git_hash": git_hash,
                                                        "release": identity.get("firmware") or None,
                                                        "error": identity.get("error")},
                                     record_firmware=board.firmware, record_firmware_git=board.firmware_git),
                    "backend": BACKENDS["release"], "boards": booted, "bus_frames": len(bus.frames),
                    "detected_board": detected, "measured_board": measured_hw,
                    "virtual_s": round(self._clock_s, 6)}
        evidence.pop("twin_image", None)
        evidence.pop("twin_only", None)
        status = _status(measurements, board)
        if status != "fail":
            evidence["reason"] = ("CAN id, routing, uuid and the firmware of record answered by the genuine release "
                                  "images on one simulated bus (inputs: measured UUID as OTP, image-written config page)")
        return {"status": status, "measurements": measurements, "evidence": evidence}

    def _gate_S2(self, board: RackBoard) -> dict:
        """Board config equals the config of record: config-check's 16 keys read back through conf get, diffed with its
        own tolerances. A key the record does not declare is not_run (the gate then reads partial)."""

        bus, _, _, _ = self.rack(board)
        servo = self.servo(bus, board)
        keys = tuple(key for key, _ in CONFIG_ROWS.values())
        live = servo._run(servo._conf_read(keys))
        servo.close()
        self._clock_s = bus.clock.monotonic()
        measurements, diff, status = _grade_config(board, live)
        return {"status": status, "measurements": measurements, "evidence": self._evidence(
            board, diff=diff, config_source=board.config_source, keys_on_record=len(board.config_of_record),
            keys_not_declared=sorted(set(CONFIG_ROWS) - set(board.config_of_record)),
            **({"reason": "the record's moteus_config does not declare: "
                          + ", ".join(sorted(set(CONFIG_ROWS) - set(board.config_of_record)))}
               if status == "partial" else {}),
            scope="config-check's 16 keys and tolerances; its firmware row is S1's (twin_only.firmware)")}

    def _gate_S2_release(self, board: RackBoard) -> dict:
        """S2 on the GENUINE release images: every installed board on the adapter cold-boots its measured release ELF
        from the page the IMAGE wrote when given the board's MEASURED config (rack_release_image.measured_config: base
        dump of that board's UUID -> logged writes -> 2026-12-11 readback); the same 16 keys and tolerances as the
        twin's S2 are read back through the part and graded against the RECORD (conf get of 2026-11-17 / 11-30), which
        never feeds the image."""
        from .hardware import MoteusCommunicationError
        from .rack_release_image import (RUNS, ReleaseMember, ReleaseUnavailable, console_line, measured_board,
                                         measured_config, release_bus, release_elf)

        names = {name: key for name, (key, _) in CONFIG_ROWS.items()}
        members, inputs = [], {}
        for member in self._bus_boards(board):
            measured = measured_board(member.adapter_serial, member.can_id)
            if measured.sw_version is None or measured.uuid is None:
                raise RecordMissing(f"{member.slot}: CAN {member.can_id} has no measured identity in the readback")
            try:
                config = measured_config(member.adapter_serial, member.can_id, measured.uuid, names)
                elf = release_elf(measured.sw_version)
            except ReleaseUnavailable as error:
                raise RecordMissing(str(error)) from None
            values = config.values
            if self._faulted(member.slot, "S2.stale"):
                values = config.stale
            if self._faulted(member.slot, "S2.address_only"):
                values = {}
            members.append(ReleaseMember(member.slot, member.can_id, measured, measured.uuid, elf, config=values,
                                         erased_page=self._faulted(member.slot, "S2.erased")))
            inputs[member.slot] = {**config.__dict__, "provisioned": values}
        run_dir = RUNS / f"{time.strftime('%Y-%m-%dT%H-%M-%SZ', time.gmtime())}-{board.slot}-S2-{os.getpid()}"
        try:
            bus, booted = release_bus(members, run_dir)
        except ReleaseUnavailable as error:
            return {"status": "not_run", "evidence": {**self._evidence(board), "backend": BACKENDS["release"],
                                                      "reason": f"release backend unavailable: {error}"}}
        error_text = None
        try:
            if self._faulted(board.slot, "S2"):  # as the twin's fault: kp x1.5 set in RAM after boot, not written
                kp = float(inputs[board.slot]["values"][CONFIG_ROWS["kp"][0]]) * 1.5
                asyncio.run(console_line(bus, board.can_id, f"conf set {CONFIG_ROWS['kp'][0]} {kp:g}"))
            servo = self.servo(bus, board)
            try:
                live = servo._run(servo._conf_read(tuple(names.values())))
            except (MoteusCommunicationError, TimeoutError, asyncio.TimeoutError) as error:
                live, error_text = None, f"{type(error).__name__}: {error}"
            servo.close()
            self._clock_s = bus.clock.monotonic()
            answering_on_1 = _replies_to(bus, 1) if live is None else None
        finally:
            bus.close()
        common = {"backend": BACKENDS["release"], "boards": booted, "config_inputs": inputs,
                  "bus_frames": len(bus.frames), "virtual_s": round(self._clock_s, 6)}
        if live is None:  # nothing answered on the board's id: its config cannot be read, so it is not the record's
            evidence = {**self._evidence(board, error=error_text), **common, "answering_on_can_1": answering_on_1}
            evidence.pop("twin_image", None)
            evidence.pop("twin_only", None)
            return {"status": "fail", "measurements": [measurement(f"config_read_on_can_{board.can_id}", None,
                                                                   outcome="fail")], "evidence": evidence}
        measurements, diff, status = _grade_config(board, live)
        sources = inputs[board.slot]["sources"]
        evidence = {**self._evidence(board, diff=diff, config_source=board.config_source,
                                     keys_on_record=len(board.config_of_record),
                                     scope="config-check's 16 keys and tolerances, on the genuine image after a cold "
                                           "boot from the page it wrote; the image's other keys stay at its defaults"),
                    **common, "value_sources": {key: sources[key] for key in names.values()}}
        evidence.pop("twin_image", None)
        evidence.pop("twin_only", None)
        if status != "fail":
            evidence["reason"] = ("the board's measured config, written and cold-booted by its genuine release image, "
                                  "reads back equal to the config of record on all 16 keys")
        return {"status": status, "measurements": measurements, "evidence": evidence}

    def _move(self, servo: Any, bus: Any, board: RackBoard, target_rad: float, seconds: float, on_tick=None,
              rows: list[dict] | None = None, tag: dict | None = None) -> list[dict]:
        from robot_msgs.control import ServoCommand

        # WHY a caller-owned `rows`: a reply that raises mid-move (S5's overvoltage at tick 100) must not discard the
        # samples already read; with a local list, `rows += self._move(...)` reported replies=0 and peak voltage None.
        rows = [] if rows is None else rows
        for tick in range(int(round(seconds / self.period_s))):
            if on_tick is not None:
                on_tick(tick)
            servo.command(ServoCommand(name=(servo.name,), position=np.array([target_rad]),
                                       max_effort=np.array([board.host_max_torque_nm])))
            state = servo.read()
            meta = getattr(state.header, "meta", None) or {}
            rows.append({"t": bus.clock.monotonic(), "q": float(state.position[0]),
                         "v": float(np.asarray(state.voltage).ravel()[0]) if state.voltage is not None else math.nan,
                         "fault": int(np.asarray(state.fault).ravel()[0]) if state.fault is not None else 0,
                         "mode": meta.get("mode"), **(tag or {})})
        return rows

    def _motion_inputs(self, board: RackBoard) -> None:
        if board.inertia_kg_m2 is None or board.host_max_torque_nm is None:
            raise RecordMissing(f"{board.slot}: {board.plant_source}")

    def _gate_S3(self, board: RackBoard) -> dict:
        """Encoder reads and the direction sign matches the description: +5 deg from the gravity bottom, the board's
        encoder delta against the joint's own rotation (read from the plant, never through the board)."""

        self._motion_inputs(board)
        bus, twins, _, _ = self.rack(board)
        twin = twins[board.slot]
        servo = self.servo(bus, board, commanding=True)
        q0, truth0 = float(servo.read().position[0]), rotor_position_rad(twin)
        self._move(servo, bus, board, q0 + 5 * DEG, 2.0)
        q1, truth1 = float(servo.read().position[0]), rotor_position_rad(twin)
        servo.close()
        self._clock_s = bus.clock.monotonic()
        encoder_deg, truth_deg = (q1 - q0) / DEG, (truth1 - truth0) / DEG
        moved = abs(encoder_deg) >= MOVED_DEG and abs(truth_deg) >= MOVED_DEG
        seen_sign = int(np.sign(truth_deg * encoder_deg)) if moved else 0
        measurements = [measurement("encoder_delta_deg", round(encoder_deg, 4), "deg", MOVED_DEG, None),
                        measurement("joint_delta_deg", round(abs(truth_deg), 4), "deg", MOVED_DEG, None),
                        measurement("sign_joint_over_encoder", seen_sign, "", board.description_sign,
                                    board.description_sign,
                                    outcome=None if board.sign_evidenced else "not_run")]
        return {"status": _status(measurements, board), "measurements": measurements, "evidence": self._evidence(
            board, commanded_deg=5.0, encoder_deg=round(encoder_deg, 4), joint_deg=round(truth_deg, 4),
            joint_state="the plant's own position (RigidJointModel with gravity, read live), never through the board",
            description_sign=board.description_sign, description_sign_source=board.description_sign_source,
            sign_judged=board.sign_evidenced,
            sign_not_judged_because=None if board.sign_evidenced else (
                "no independent physical observation of this joint's + direction (no camera sign of record); the "
                "nominal +1 rests only on the record's output_sign, which the twin itself applies: circular"),
            limits={"max_effort_nm": board.host_max_torque_nm, "max_effort_source": board.host_max_torque_source,
                    "max_velocity_rad_s": 0.5, "window_deg": [-10, 10]})}

    def _gate_S5(self, board: RackBoard) -> dict:
        """Diagnostics stay clean over the run: out +5 deg and back on the shared bus, every reply's mode and fault code,
        every lost reply and every refused command counted."""

        self._motion_inputs(board)
        bus, twins, _, _ = self.rack(board)
        over_v = float(twins[board.slot].board.conf_get("servo.max_voltage")) + 5.0

        def fault_mid_run(tick: int) -> None:
            if self._faulted(board.slot, "S5") and tick == 100:
                for twin in twins.values():  # one shared supply: every board on the bus sees it
                    twin.set_environment(bus_voltage_v=over_v)

        servo = self.servo(bus, board, commanding=True)
        rows, error = [], None
        try:
            q0 = float(servo.read().position[0])
            self._move(servo, bus, board, q0 + 5 * DEG, 2.0, fault_mid_run, rows=rows)
            self._move(servo, bus, board, q0, 2.0, rows=rows)
        except Exception as caught:  # noqa: BLE001
            error = f"{type(caught).__name__}: {caught}"
        own = twins[board.slot].board
        mode_now, fault_now = own.mode, own.fault
        lost, refused = int(servo.lost_replies), list(servo.command_errors)
        servo.close()
        self._clock_s = bus.clock.monotonic()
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
        volts = [r["v"] for r in rows if math.isfinite(r["v"])]
        return {"status": _status(measurements, board), "measurements": measurements, "evidence": self._evidence(
            board, error=error, board_mode_at_end=mode_now, board_fault_at_end=fault_now, refused=refused[:3],
            peak_bus_voltage_v=max(volts) if volts else None, board_rating_v=BOARD_MAX_BUS_V,
            limit_replies=sum(1 for r in rows if r["fault"] in LIMIT_CODES),
            rule="a fault code outside 96-105 or mode 1/11 in any reply, a lost reply or a refused command fails")}

    def _gate_R1(self) -> dict:
        """Every installed slot's board answers on the shared bus with its uuid of record: one UUID query per slot's CAN
        id, exactly one answer, from that id, carrying the record's uuid; the adapter answers as the record's serial."""

        bus, _, _, adapter = self.rack()
        measurements, seen = [], {}
        for slot, board in self.boards.items():
            answers = _uuid_answers(bus, board.can_id)
            seen[slot] = {"can_id": board.can_id, "answers": [{"id": i, "uuid": u} for i, u in answers],
                          "record_uuid": board.uuid}
            ok = (len(answers) == 1 and answers[0][0] == board.can_id and board.uuid is not None
                  and answers[0][1].lower() == board.uuid.lower())
            measurements.append(measurement(f"{slot}: CAN {board.can_id} uuid {(board.uuid or '')[:8]}",
                                            answers[0][1] if len(answers) == 1 else None, "",
                                            outcome="pass" if ok else "fail"))
        serial = next(iter(self.boards.values())).adapter_serial
        try:
            reading = adapter.read()
            identify = dict(adapter.run("identify").values)
            adapter_seen = {"identify": identify, "state": reading.state, "nominal_bitrate": reading.nominal_bitrate,
                            "data_bitrate": reading.data_bitrate}
        except Exception as error:  # noqa: BLE001
            adapter_seen = {"error": f"{type(error).__name__}: {error}"}
        got_serial = (adapter_seen.get("identify") or {}).get("serial")
        measurements.append(measurement(f"adapter answers as serial of record {serial}", got_serial, "",
                                        outcome="pass" if got_serial == serial else "fail"))
        measurements.append(measurement("adapter bus state", adapter_seen.get("state"), "",
                                        outcome="pass" if adapter_seen.get("state") == "active" else "fail"))
        self._clock_s = bus.clock.monotonic()
        return {"status": _status(measurements), "measurements": measurements,
                "evidence": self._evidence(None, slots=seen, adapter=adapter_seen, empty_slots=list(EMPTY_SLOTS),
                                           scope="installed slots only; empty slots have no board to answer")}


def _fault_kind(fault: str) -> str:
    """'wrist_pendulum.servo.S1.uuid' -> 'S1.uuid'; 'wrist_free.S3' -> 'S3'; 'R1' -> 'R1'."""
    if fault == "R1":
        return "R1"
    slot, _, rest = fault.partition(".servo.")
    if slot in SLOT_UNITS:
        return rest
    head, _, tail = fault.partition(".")
    return tail if head in EMPTY_SLOTS else f"?{fault}"


def _variants(gate: str, backend: str = "twin") -> list[str]:
    extra = [f"{gate}.image", f"{gate}.uuid"] if gate.endswith(".S1") else []
    if backend == "release" and gate.endswith(".S2"):  # the wrist S2 experiments' cold-boot / erased controls
        extra = [f"{gate}.stale", f"{gate}.address_only", f"{gate}.erased"]
    return [gate] + extra


# ---------------------------------------------------------------------------------------------------------- the CLI


def controls(record_path: Path = RACK_RECORD, *, hypothetical: bool = False, backend: str = "twin") -> dict:
    """Every gate nominal and under each of its own faults. ``ok``: no nominal gate fails, and every fault that could be
    injected turns red (a fault whose input is not on record reads not_run and is reported, not counted green)."""

    rows = []
    gates = HYPOTHETICAL_GATE_IDS if hypothetical else GATE_IDS
    if backend == "release":
        gates = tuple(g for g in gates if g.rpartition(".")[2] in RELEASE_GATES)
    for gate in gates:
        nominal = RackTwinAcceptance(record_path=record_path, hypothetical=hypothetical, backend=backend).run_gate(gate)
        for fault in _variants(gate, backend):
            faulted = RackTwinAcceptance(faults=(fault,), record_path=record_path, hypothetical=hypothetical,
                                         backend=backend).run_gate(gate)
            rows.append({"gate": gate, "nominal": nominal["status"], "fault": FAULTS[_fault_kind(fault)],
                         "fault_id": fault, "under_fault": faulted["status"],
                         "control_red": faulted["status"] == "fail",
                         "control_judgeable": (faulted.get("evidence") or {}).get("sign_judged", True),
                         "nominal_answer": nominal, "fault_answer": faulted})
    # WHY a not_run control is allowed only in the hypothetical scenario: there a fault can need an input the record
    # lacks (no uuid for S1.uuid, no inertia for S3/S5); each such row is reported as not_run, never counted red
    # WHY an S3 control on a board whose sign is not independently evidenced is not counted red: the reversed motor
    # shows only as a sign flip, which that board cannot judge; it must merely never read pass (reported as such)
    ok = all(r["nominal"] != "fail" and (r["control_red"] or (hypothetical and r["under_fault"] == "not_run")
                                         or (not r["control_judgeable"] and r["under_fault"] != "pass"))
             for r in rows)
    return {"schema": "driver_moteus/rack-twin-controls/1", "deployment": DEPLOYMENT, "backend": backend,
            "scenario": SCENARIO if hypothetical else "installed", "ok": ok, "rows": rows}


def declared_vs_missing(record_path: Path = RACK_RECORD) -> dict:
    """Per empty slot: what its record declares and what is missing (the scenario's inputs, plainly)."""
    out = {}
    for slot, found in read_empty_slots(record_path).items():
        if isinstance(found, RecordMissing):
            out[slot] = {"error": str(found)}
            continue
        out[slot] = {"component": found.component, "can_id": found.can_id, "adapter_serial": found.adapter_serial,
                     "board": found.board, "twin_image": found.image, "motor": found.motor,
                     "firmware": f"{found.firmware} ({found.firmware_git})", "uuid": found.uuid,
                     "config_declared": sorted(found.config_of_record),
                     "config_missing": sorted(set(CONFIG_ROWS) - set(found.config_of_record)),
                     "inertia_kg_m2": found.inertia_kg_m2, "assumed": dict(found.assumed),
                     "caveats": dict(found.caveats)}
    return out


def hypothetical(out_root: Path = HYPOTHETICAL_ROOT, copy_to: Path | None = None,
                 record_path: Path = RACK_RECORD) -> dict:
    """Run the empty slots' scenario and write one receipt per slot under ``out_root/<deployment>/<slot>/`` (never a
    scored root), schema ``driver_moteus/rack-hypothetical/1``."""

    scored = [Path.home() / ".local/share/robot_acceptance", Path.home() / ".local/share/robot_acceptance_twin"]
    resolved = Path(out_root).expanduser().resolve()
    if any(resolved == s.resolve() or s.resolve() in resolved.parents for s in scored):
        raise ValueError(f"{out_root} is a scored acceptance root: a hypothetical receipt there would score empty slots")
    result = controls(record_path, hypothetical=True)
    declared = declared_vs_missing(record_path)
    stamp = time.strftime("%Y-%m-%dT%H-%M-%SZ", time.gmtime())
    receipts = {}
    for slot in EMPTY_SLOTS:
        rows = [r for r in result["rows"] if r["gate"].startswith(slot + ".")]
        gates = {}
        for r in rows:
            gates.setdefault(r["gate"], {"status": r["nominal"], "answer": r["nominal_answer"], "controls": []})
            gates[r["gate"]]["controls"].append({"fault_id": r["fault_id"], "fault": r["fault"],
                                                 "under_fault": r["under_fault"], "control_red": r["control_red"]})
        receipt = {"schema": "driver_moteus/rack-hypothetical/1", "deployment": DEPLOYMENT, "slot": slot,
                   "scenario": SCENARIO, "stamp": stamp, "mode": "hypothetical", "installed": None,
                   "declared": declared[slot],
                   "note": ("NOT acceptance evidence for the rack: no unit is installed in this slot. These are the "
                            "gates the slot's DECLARED parts would answer on the firmware twin."),
                   "gates": gates}
        for root in [resolved] + ([Path(copy_to)] if copy_to else []):
            folder = root / DEPLOYMENT / slot if root == resolved else root / slot
            folder.mkdir(parents=True, exist_ok=True)
            (folder / f"{stamp}.json").write_text(json.dumps(receipt, indent=1, default=str) + "\n")
        receipts[slot] = {g: v["status"] for g, v in gates.items()}
    return {"stamp": stamp, "root": str(resolved / DEPLOYMENT), "receipts": receipts, "controls_ok": result["ok"],
            "controls": [{k: r[k] for k in ("fault_id", "nominal", "under_fault")} for r in result["rows"]]}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m driver_moteus.rack_acceptance", description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="verb", required=True)
    warm = sub.add_parser("warmup", help="the warm-up on the twin rack, print one JSON line")
    warm.add_argument("name")
    warm.add_argument("--time-factor", type=float, default=0.1)
    warm.add_argument("--trace", type=Path)
    one = sub.add_parser("gate", help="run one gate, print one JSON line")
    one.add_argument("gate")
    one.add_argument("--fault", action="append", default=[])
    one.add_argument("--hypothetical", action="store_true", help="answer an empty slot from its declared parts")
    one.add_argument("--backend", choices=sorted(BACKENDS), default="twin")
    both = sub.add_parser("controls", help="every gate nominal + under its own faults (exit 1 if a control stays green)")
    both.add_argument("--out", type=Path)
    both.add_argument("--backend", choices=sorted(BACKENDS), default="twin")
    hyp = sub.add_parser("hypothetical", help="the empty slots' scenario, written outside every scored root")
    hyp.add_argument("--out", type=Path, default=HYPOTHETICAL_ROOT)
    hyp.add_argument("--copy", type=Path, help="also write each slot's receipt here (e.g. the committed evidence folder)")
    args = parser.parse_args(argv)
    if args.verb == "warmup":
        rack = RackTwinAcceptance()
        answer = rack.execute_joint_trajectory(args.name, args.time_factor)
        if args.trace:
            args.trace.parent.mkdir(parents=True, exist_ok=True)
            args.trace.write_text(json.dumps({**getattr(rack, "last_warmup", {}), "answer": answer}, default=str) + "\n")
        print(json.dumps(answer, default=str))
        return 0
    if args.verb == "gate":
        print(json.dumps(RackTwinAcceptance(faults=args.fault, hypothetical=args.hypothetical,
                                            backend=args.backend).run_gate(args.gate), default=str))
        return 0
    if args.verb == "hypothetical":
        summary = hypothetical(args.out, args.copy)
        print(json.dumps(summary, indent=1))
        return 0
    result = controls(backend=args.backend)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(result, indent=1, default=str) + "\n")
    for row in result["rows"]:
        print(f"{row['fault_id']:<36} nominal {row['nominal']:<8} under fault {row['under_fault']:<8} ({row['fault']})")
    print("controls ok" if result["ok"] else "CONTROLS NOT OK")
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
