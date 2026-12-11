"""The firmware twin's opt-in release control core (moteus 1.1.2, 657b5c5, compiled on host) and the rack on it."""

from __future__ import annotations

import hashlib
import math
import sys
from pathlib import Path

import pytest

from driver_moteus.release_core import BUILD_ROOT, LIBRARY, RELEASE_COMMIT, ReleaseCoreBoard, manifest
from driver_moteus.types import MoteusCommand

pytestmark = pytest.mark.skipif(not LIBRARY.exists(), reason=f"release core not built: {LIBRARY} "
                                "(python3 native/build_release_core.py)")
MUTATED = BUILD_ROOT / "pid-error-sign" / "librelease_core.so"
DEG = math.pi / 180.0


def test_the_build_is_the_release_tree_unmodified_and_its_hashes_are_the_files():
    built = manifest()
    assert built["source_head"] == RELEASE_COMMIT and built["tracked_files_modified"] == []
    assert built["is_release_tree"] and built["mutated_overlay"] is None
    source = Path(built["source_tree"])
    for name in ("fw/bldc_servo_control.h", "fw/bldc_servo_position.h", "fw/pid.h"):
        assert built["release_files_compiled"][name] == hashlib.sha256((source / name).read_bytes()).hexdigest()
    assert built["library"]["sha256"] == hashlib.sha256(LIBRARY.read_bytes()).hexdigest()


@pytest.mark.parametrize("family", ["r4.11", "c1"])
def test_every_image_key_lands_in_a_release_struct_field(family):
    board = ReleaseCoreBoard(family, family=family)
    assert board.keys_without_a_release_field == []
    for key in ("servo.pid_position.kp", "servo.max_current_A", "motor.Kv", "motor_position.rotor_to_output_ratio",
                "motor_position.output.sign", "servo.timeout_mode"):
        assert board.release_conf(key) == pytest.approx(float(board.conf[key]), rel=1e-6)


def _hold(target_rad: float) -> MoteusCommand:
    return MoteusCommand(position_rad=target_rad, velocity_rad_s=0.0, watchdog_timeout_s=0.25)


def test_the_release_mode_machine_calibrates_before_position_mode():
    board = ReleaseCoreBoard("r4.11", family="r4.11")
    board.command(_hold(0.0))
    modes = [board.tick(0.0, 0.0).mode for _ in range(300)]
    assert modes[0] in (2, 3)  # kEnabling / kCalibrating: the release's own path out of STOPPED
    assert 10 not in modes[:255] and modes[-1] == 10  # 256 ADC calibration ISRs, then kPosition


def test_the_release_faults_over_voltage_itself():
    board = ReleaseCoreBoard("r4.11", family="r4.11")
    board.command(_hold(0.0))
    for _ in range(300):
        board.tick(0.0, 0.0)
    board.bus_voltage_v = float(board.conf["servo.max_voltage"]) + 5.0
    for _ in range(3000):
        tick = board.tick(0.0, 0.0)
    assert (tick.mode, tick.fault, tick.torque_nm) == (1, 34, 0.0)


def test_a_copy_is_an_independent_native_board():
    board = ReleaseCoreBoard("r4.11", family="r4.11")
    board.command(_hold(0.1))
    for _ in range(300):
        board.tick(0.0, 0.0)
    fork = board.copy()
    a = [board.tick(0.0, 0.0).torque_nm for _ in range(5)]
    fork.stop()
    b = [fork.tick(0.0, 0.0) for _ in range(5)]
    assert board.mode == 10 and b[-1].mode == 0 and b[-1].torque_nm == 0.0 and a[-1] != 0.0


# ---------------------------------------------------------------------------------------------- the rack on it

rack_acceptance = pytest.importorskip("driver_moteus.rack_acceptance")
needs_record = pytest.mark.skipif(not rack_acceptance.RACK_RECORD.exists(), reason="rack record not on this machine")


@needs_record
def test_the_default_rack_path_is_still_the_port():
    answer = rack_acceptance.RackTwinAcceptance().run_gate("shoulder_pendulum.servo.S2")
    assert "control_core" not in answer["evidence"]


@needs_record
@pytest.mark.parametrize("gate,expected", [
    ("shoulder_pendulum.servo.S1", "partial"), ("wrist_pendulum.servo.S1", "partial"),
    ("shoulder_pendulum.servo.S2", "pass"), ("wrist_pendulum.servo.S2", "pass"),
    ("shoulder_pendulum.servo.S3", "pass"), ("wrist_pendulum.servo.S3", "partial"),
    ("shoulder_pendulum.servo.S5", "pass"), ("wrist_pendulum.servo.S5", "pass"), ("R1", "pass")])
def test_the_rack_gates_on_the_release_core(gate, expected):
    from driver_moteus.rack_release_core import ReleaseCoreRack

    answer = ReleaseCoreRack().run_gate(gate)
    assert answer["status"] == expected, answer
    core = answer["evidence"]["control_core"]
    assert core["name"] == "release-657b5c5" and core["full_image"]["executed"] is False
    assert core["library"]["sha256"] == manifest()["library"]["sha256"]


@needs_record
def test_s1_on_the_release_core_says_what_ran_and_what_did_not():
    from driver_moteus.rack_release_core import ReleaseCoreRack

    answer = ReleaseCoreRack().run_gate("shoulder_pendulum.servo.S1")
    reason = answer["evidence"]["reason"]
    assert reason.startswith("control core: genuine 657b5c5 bldc_servo_control compiled on host (sha256s: library "
                             + manifest()["library"]["sha256"])
    assert "full image: not executed (missing: " in reason and "STM32G474" in reason
    by_name = {m["name"]: m for m in answer["measurements"]}
    assert by_name["firmware_of_record_1.1.2_657b5c5"]["outcome"] == "not_run"


@needs_record
@pytest.mark.parametrize("fault", ["shoulder_pendulum.servo.S2", "shoulder_pendulum.servo.S3",
                                   "wrist_pendulum.servo.S5", "R1"])
def test_the_rack_faults_turn_red_on_the_release_core(fault):
    from driver_moteus.rack_release_core import ReleaseCoreRack

    assert ReleaseCoreRack((fault,)).run_gate(fault)["status"] == "fail"


@needs_record
@pytest.mark.skipif(not MUTATED.exists(), reason="mutation not built (native/build_release_core.py --mutation ...)")
def test_a_one_line_release_mutation_turns_the_bus_path_s3_red():
    from driver_moteus.rack_release_core import ReleaseCoreRack

    rack = ReleaseCoreRack(library=MUTATED)
    assert rack.build["mutated_overlay"]["files"].keys() == {"fw/pid.h"}
    assert rack.run_gate("shoulder_pendulum.servo.S3")["status"] == "fail"
    assert "MUTATED" not in (ReleaseCoreRack().run_gate("shoulder_pendulum.servo.S1")["evidence"]["reason"])


@needs_record
def test_both_cores_settle_alike_and_turn_the_physical_joint_the_record_sign_way():
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
    import asyncio

    import release_core_differential as diff

    board = rack_acceptance.RackTwinAcceptance().boards["shoulder_pendulum"]
    port = asyncio.run(diff._run(*diff._rack(board, None), diff.TAPES["step_5deg_hold"]))
    release = asyncio.run(diff._run(*diff._rack(board, LIBRARY), diff.TAPES["step_5deg_hold"]))
    compared = diff._compare(port, release)
    assert compared["settled_max_position_delta_deg"] < 0.05 and compared["mode_or_fault_mismatches"] == 0
    # output.sign -1: the plant's own joint angle (ground truth) turns opposite to the encoder for both cores
    sign = diff._sign_case(board, LIBRARY)
    for core in sign.values():
        assert core["encoder_end_deg"] == pytest.approx(5.0, abs=0.1)
        assert core["plant_joint_end_deg"] == pytest.approx(-5.0, abs=0.1)
