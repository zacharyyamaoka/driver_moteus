"""robot_models' shared driver rulers (``DriverRulers``, robot_models PEP 0008) on the moteus firmware twin.

One record, ``SPEC``; the rulers live in robot_models and are inherited:

- ``test_twin_conformance[<check>]``: robot_models' Servo conformance suite on ``MoteusServoPart`` over the firmware
  twin. It replaced ``tests/test_robot_models_servo.py``, which ran the same checks on the same case.
- ``test_recorded_sessions_replay_identically``: the D2 ruler, through this driver's own replay
  (``driver_moteus.replay``: conf get/set lines against the board's recorded replies) over the rack's recorded sessions.
- ``test_a_doctored_recording_fails_the_replay``: one recorded accept flipped to the board's refusal line.
- ``test_a_twin_that_ignores_commands_fails_conformance``: the board made deaf to command frames
  (``ignore_step("twin.board.command")``) must fail an acting check.
- ``test_inner_model_conformance[<check>]``: the INNER seam (robot_models PEP 0011, ``JOINT_MODEL``) on the physics
  model part exactly as the firmware twin builds it (``FirmwareTwin(...).joint``); and
  ``test_an_inner_model_that_ignores_commands_fails_conformance``, that part made deaf, held red.

The case's two fields, and why the suite could not derive them (docs/explanation/robot-models.md):

- ``change``: the suite's default is half the first positive setting (max_effort 1.4639... N.m); the board stores it
  as a C float, which reads back ~1e-8 off, over the contract's 1e-9. A float32-exact board value reads back exactly:
  ``servo.max_velocity`` 250 rev/s, i.e. 250 x 2 pi rad/s.
- ``refused``: every ServoSettings field is supported, and the board refuses no value; this outside refuses a
  ``max_effort`` the board's current sense cannot reach (the board would clamp it silently).

Backends: only ``"twin"``. ``MoteusServoPart`` wraps the firmware twin alone today; the real board's halves are
``tests/test_conformance.py`` and ``tests/test_d1_vendor_tool.py``, gated on ``DRIVER_MOTEUS_REAL=1``.
"""

from __future__ import annotations

import math
from dataclasses import replace
from pathlib import Path

import pytest

pytest.importorskip("robot_models")

from robot_drivers import SERVO  # noqa: E402
from robot_drivers.driver_rulers import DriverRulers  # noqa: E402
from robot_drivers.driver_spec import DriverSpec, ignore_step  # noqa: E402
from robot_drivers.ladder import MessageCodec  # noqa: E402
from robot_msgs.control import ServoSettings  # noqa: E402

from driver_moteus import FirmwareTwin, MoteusConfig, MoteusPidConfig, RigidJointModel, VirtualClock, replay  # noqa: E402
from driver_moteus.codec import MoteusCodec, standard_samples  # noqa: E402
from driver_moteus.conf_table import DEFAULT_IMAGE  # noqa: E402
from driver_moteus.part import MoteusServoPart  # noqa: E402

PID = MoteusPidConfig(kp=200.0, ki=0.0, kd=4.0, ilimit=0.0)
# The rack's guarded writes, 2026-11-15/16 (bam_rack_twin), as tests/test_replay.py reads them.
RECORDED = Path("/archive/datasets/bam_rig/onedof_2026-11-15/config_backups")
SHIPPED_IMAGE = Path(replay.__file__).parent / "data" / DEFAULT_IMAGE


def moteus_twin_part() -> MoteusServoPart:
    return MoteusServoPart("hinge", MoteusConfig(pid=PID),
                           model=RigidJointModel(inertia_kg_m2=0.01, damping_nm_s_rad=0.05))


def moteus_inner_joint():
    """The physics model behind the twin, as the twin builds it: a JOINT_MODEL part on its physics step's clock."""
    twin = FirmwareTwin(MoteusConfig(pid=PID), 11, clock=VirtualClock(),
                        model=RigidJointModel(inertia_kg_m2=0.01, damping_nm_s_rad=0.05))
    return twin.joint


def replay_recorded(path: Path) -> list[replay.Mismatch]:
    return replay.replay(replay.load(path))


def replay_doctored() -> list[replay.Mismatch]:
    """The first recorded session with its first accepted ``conf set`` doctored into the board's refusal line. Off the
    rack's machine, the same doctoring on a session over the shipped image (so the ruler still runs in CI)."""

    sessions = sorted(RECORDED.glob("*-write.json")) if RECORDED.is_dir() else []
    if sessions:
        session = replay.load(sessions[0])
    else:
        session = replay.Session(SHIPPED_IMAGE, (replay.Step("set", "servo.pid_position.kp", "40", "OK"),),
                                 "shipped image")
    first_set = next(index for index, step in enumerate(session.steps) if step.op == "set" and step.reply == "OK")
    steps = list(session.steps)
    steps[first_set] = replace(steps[first_set], reply="ERR error setting")
    return replay.replay(replace(session, steps=tuple(steps)))


def d1_codec(make_part) -> MessageCodec:
    """D1 (``DriverSpec.messages``): ``driver_moteus.codec`` for the twin's own board (its conf and gains, snapshotted by
    ``MoteusCodec.for_board``), over one of each SERVO standard message (``codec.standard_samples``). WHY the twin's
    board and not a fixed one: the scales (stiffness as a fraction of kp, the sensable max_effort) are the board's."""

    twin = make_part().twin
    codec = MoteusCodec.for_board({"hinge": twin.can_id}, twin.board.conf, twin.board.config)
    return MessageCodec(samples=standard_samples(codec), to_vendor=codec.to_vendor, from_vendor=codec.from_vendor)


SPEC = DriverSpec(
    name="moteus firmware twin (r4.11 CAN 11 image)",
    contract=SERVO,
    parts={"twin": moteus_twin_part},
    replay_bundle=RECORDED,
    session_glob="*-write.json",
    replay=replay_recorded,
    doctored_replay=replay_doctored,
    # WHY the board's command intake: it is where the firmware latches a frame (moteus fw/moteus_controller.cc fills
    # command_), so the deaf twin still answers queries and conf, and only acting on commands is gone.
    mutate_twin=ignore_step("twin.board.command"),
    change=ServoSettings(max_velocity=250.0 * 2.0 * math.pi),
    refused=ServoSettings(max_effort=1e6),
    inner=moteus_inner_joint,  # inner_contract defaults from SERVO: JOINT_MODEL
    messages=d1_codec(moteus_twin_part),
)


class TestMoteusDriverRulers(DriverRulers):
    spec = SPEC


# ---- the same rulers on the moteus-c1's own board image (the GIM4305 stations: pendulum rack CAN 1 / 14, the wrist)
def c1_twin_part() -> MoteusServoPart:
    return MoteusServoPart("hinge", MoteusConfig(pid=PID), image="c1",
                           model=RigidJointModel(inertia_kg_m2=0.01, damping_nm_s_rad=0.05))


def c1_inner_joint():
    twin = FirmwareTwin(MoteusConfig(pid=PID), 1, clock=VirtualClock(), image="c1",
                        model=RigidJointModel(inertia_kg_m2=0.01, damping_nm_s_rad=0.05))
    return twin.joint


# WHY no replay here: the recorded sessions are the r4.11 CAN 11 board's (SPEC above replays them); no c1 session is
# recorded yet, so D2 skips for this spec, saying so, rather than replay another board's wire.
SPEC_C1 = replace(SPEC, name="moteus firmware twin (c1 image)", parts={"twin": c1_twin_part}, replay_bundle=None,
                  replay=None, doctored_replay=None, inner=c1_inner_joint, messages=d1_codec(c1_twin_part))


class TestMoteusC1DriverRulers(DriverRulers):
    spec = SPEC_C1
