"""Pendulum M1 rack gates on the firmware twin (driver_moteus.rack_acceptance): two boards of record on one shared twin bus,
every gate measured, every gate's own physical fault turns it red, S1 never claims the firmware of record, empty slots
are never answered, and a missing record is not_run.
"""

from __future__ import annotations

import json

import pytest

pytest.importorskip("robot_models")

from driver_moteus.rack_acceptance import (  # noqa: E402
    EMPTY_SLOTS, GATE_IDS, RACK_RECORD, RackTwinAcceptance, read_rack,
)

pytestmark = pytest.mark.skipif(not RACK_RECORD.exists(), reason=f"rack record of record not on this machine: {RACK_RECORD}")

# WHY wrist S3 is not here: CAN 15 has no independent observation of its joint's + direction, so its sign is
# reported unjudged (partial); see test_s3_judges_the_sign_only_where_an_independent_observation_backs_it
SIGN_UNEVIDENCED = ["wrist_pendulum.servo.S3"]
PASSING = [g for g in GATE_IDS if not g.endswith(".S1") and g not in SIGN_UNEVIDENCED]


def test_the_record_gives_two_boards_on_one_adapter():
    boards = read_rack()
    assert {b.can_id for b in boards.values()} == {11, 15}
    assert boards["shoulder_pendulum"].uuid == "e68d08fb-bc19-4e80-9d59-26e1c9624cde"
    assert boards["wrist_pendulum"].uuid == "3d5b7053-3d4b-4ec5-82a6-5e78b8e27973"
    assert {b.adapter_serial for b in boards.values()} == {"272813EF"}
    assert boards["shoulder_pendulum"].board == "moteus-r4.11"


@pytest.mark.parametrize("gate", PASSING)
def test_a_measured_gate_passes_on_the_nominal_twin_rack(gate):
    answer = RackTwinAcceptance().run_gate(gate)
    assert answer["status"] == "pass", answer
    assert answer["measurements"] and all(m["outcome"] == "pass" for m in answer["measurements"])
    assert answer["evidence"]["twin_only"], "twin-only values are named in every answer"


@pytest.mark.parametrize("slot", ["shoulder_pendulum", "wrist_pendulum"])
def test_s1_is_partial_never_pass_the_twin_does_not_run_the_firmware_of_record(slot):
    answer = RackTwinAcceptance().run_gate(f"{slot}.servo.S1")
    assert answer["status"] == "partial", answer
    by_name = {m["name"]: m for m in answer["measurements"]}
    assert by_name["board_uuid_vs_record"]["outcome"] == "pass"
    assert by_name[f"replies_to_can_{read_rack()[slot].can_id}_on_the_shared_bus"]["value"] == 1
    assert by_name["firmware_of_record_1.1.2_657b5c5"]["outcome"] == "not_run"


@pytest.mark.parametrize("fault", [*(g for g in GATE_IDS if g not in SIGN_UNEVIDENCED), "shoulder_pendulum.servo.S1.image", "wrist_pendulum.servo.S1.image",
                                   "shoulder_pendulum.servo.S1.uuid", "wrist_pendulum.servo.S1.uuid"])
def test_each_gates_own_physical_fault_turns_it_red(fault):
    gate = fault if fault == "R1" else fault.rsplit(".", 1)[0] if fault.endswith((".image", ".uuid")) else fault
    answer = RackTwinAcceptance(faults=(fault,)).run_gate(gate)
    assert answer["status"] == "fail", answer


def test_s3_judges_the_sign_only_where_an_independent_observation_backs_it():
    shoulder = RackTwinAcceptance().run_gate("shoulder_pendulum.servo.S3")
    assert shoulder["status"] == "pass" and shoulder["evidence"]["sign_judged"] is True  # D405 camera sign of record
    wrist = RackTwinAcceptance().run_gate("wrist_pendulum.servo.S3")
    by_name = {m["name"]: m for m in wrist["measurements"]}
    assert wrist["status"] == "partial" and wrist["evidence"]["sign_judged"] is False
    assert by_name["sign_joint_over_encoder"]["outcome"] == "not_run"
    assert by_name["encoder_delta_deg"]["outcome"] == by_name["joint_delta_deg"]["outcome"] == "pass"


def test_an_unjudgeable_sign_fault_never_reads_pass():
    """The reversed motor on CAN 15 shows only as a sign flip it cannot judge: never green, reported as unjudged."""
    answer = RackTwinAcceptance(faults=("wrist_pendulum.servo.S3",)).run_gate("wrist_pendulum.servo.S3")
    assert answer["status"] != "pass" and answer["evidence"]["sign_judged"] is False


def test_a_fault_in_one_slot_leaves_the_other_slot_green():
    assert RackTwinAcceptance(faults=("wrist_pendulum.servo.S2",)).run_gate("shoulder_pendulum.servo.S2")["status"] == "pass"


@pytest.mark.parametrize("slot", EMPTY_SLOTS)
def test_an_empty_slot_is_never_answered(slot):
    assert RackTwinAcceptance().run_gate(f"{slot}.S1")["status"] == "not_run"


def test_a_missing_record_is_not_run(tmp_path):
    answer = RackTwinAcceptance(record_path=tmp_path / "missing.json").run_gate("R1")
    assert answer["status"] == "not_run"


def test_a_record_without_the_slot_unit_is_not_run(tmp_path):
    record = json.loads(RACK_RECORD.read_text())
    record["components"] = [c for c in record["components"] if c.get("controller_uuid") != "3d5b7053"]
    path = tmp_path / "record.json"
    path.write_text(json.dumps(record))
    assert RackTwinAcceptance(record_path=path).run_gate("wrist_pendulum.servo.S2")["status"] == "not_run"


def test_an_unknown_fault_is_refused():
    with pytest.raises(ValueError):
        RackTwinAcceptance(faults=("shoulder_free.servo.S1",))


# ------------------------------------------------------------------ the warm-up PreflightCheck reads


def test_the_warm_up_reports_the_bus_voltage_checkbushealth_needs():
    # WHY (2026-12-11T04-03-26Z run: S3 "PreflightCheck failed"): CheckBusHealth fails closed on a missing number
    answer = RackTwinAcceptance().execute_joint_trajectory("warmup_pick_place", 1.0)
    assert answer["ok"], answer
    assert answer["peak_bus_voltage_v"] is not None and answer["max_bus_voltage_v"] == 44.0
    assert answer["peak_bus_voltage_v"] <= answer["max_bus_voltage_v"]


# ------------------------------------------------------------------ the empty slots' hypothetical scenario

from driver_moteus.rack_acceptance import (  # noqa: E402
    HYPOTHETICAL_GATE_IDS, declared_vs_missing, hypothetical, read_empty_slots,
)


def test_the_empty_slots_map_to_their_declared_record_parts_with_every_caveat():
    found = read_empty_slots()
    assert {s: b.component for s, b in found.items()} == {
        "shoulder_free": "can12", "shoulder_hardstop": "can13", "wrist_free": "can14", "wrist_hardstop": "can1"}
    assert found["shoulder_free"].adapter_serial == "0607623A" and "adapter" in found["shoulder_free"].caveats
    assert found["shoulder_free"].uuid is None and "retired" in found["shoulder_free"].caveats
    assert "motor_inferred" in found["shoulder_hardstop"].caveats
    assert found["wrist_free"].uuid == "c3414184-2877-48ea-ad90-ff44da460156" and "retired" in found["wrist_free"].caveats
    assert found["wrist_hardstop"].inertia_kg_m2 is None, "no GIM4305 inertia on record: never invented"


@pytest.mark.parametrize("gate", HYPOTHETICAL_GATE_IDS)
def test_a_hypothetical_gate_is_never_a_plain_pass_when_it_leans_on_an_assumption(gate):
    answer = RackTwinAcceptance(hypothetical=True).run_gate(gate)
    assert answer["status"] in ("pass", "partial", "not_run"), answer
    if answer["status"] == "pass":
        assert gate.endswith(".S2"), "only a board-only gate with a fully declared config can pass"
    assert answer["evidence"].get("scenario", "").startswith("hypothetical") or answer["status"] == "not_run"


def test_motion_without_a_declared_inertia_is_not_run():
    answer = RackTwinAcceptance(hypothetical=True).run_gate("wrist_free.S3")
    assert answer["status"] == "not_run" and "NOT DECLARED" in answer["evidence"]["reason"]


def test_an_empty_slot_with_no_uuid_on_record_cannot_take_the_uuid_fault():
    assert RackTwinAcceptance(faults=("shoulder_free.S1.uuid",), hypothetical=True).run_gate(
        "shoulder_free.S1")["status"] == "not_run"


@pytest.mark.parametrize("fault", ["shoulder_free.S1", "shoulder_hardstop.S2", "shoulder_hardstop.S5",
                                   "wrist_free.S1.uuid", "wrist_hardstop.S2"])
def test_hypothetical_faults_turn_red(fault):
    gate = fault.rsplit(".", 1)[0] if fault.endswith(".uuid") else fault
    assert RackTwinAcceptance(faults=(fault,), hypothetical=True).run_gate(gate)["status"] == "fail"


def test_a_hypothetical_s3_reports_the_observed_sign_unjudged():
    """CAN 13 is output_sign -1 by record: with the twin honouring it the encoder reads +5 deg while the joint turns
    -5 deg. No joint description backs either sign, so the sign is reported, never judged (partial, not fail)."""
    answer = RackTwinAcceptance(hypothetical=True).run_gate("shoulder_hardstop.S3")
    by_name = {m["name"]: m for m in answer["measurements"]}
    assert answer["status"] == "partial" and answer["evidence"]["sign_judged"] is False
    assert by_name["sign_joint_over_encoder"]["outcome"] == "not_run"
    reversed_ = RackTwinAcceptance(faults=("shoulder_free.S3",), hypothetical=True).run_gate("shoulder_free.S3")
    assert reversed_["status"] != "pass"


def test_the_hypothetical_receipts_refuse_a_scored_root(tmp_path):
    from pathlib import Path
    with pytest.raises(ValueError):
        hypothetical(Path.home() / ".local/share/robot_acceptance_twin")
    with pytest.raises(ValueError):
        hypothetical(Path.home() / ".local/share/robot_acceptance" / "x")


def test_declared_vs_missing_names_the_gaps():
    table = declared_vs_missing()
    # WHY not position_min/max: can14 records them as explicit null = declared unbounded (configcheck), not missing
    assert table["wrist_free"]["config_missing"] == ["ilimit"]
    assert table["shoulder_free"]["config_missing"] == []


def test_an_explicit_null_bound_is_declared_unbounded_and_an_absent_key_is_not_declared():
    """configcheck writes an explicitly unbounded position limit as JSON null and omits what it never had (8c, 12-10)."""
    import math
    from driver_moteus.rack_acceptance import _close_enough, _declared_config
    declared = _declared_config({"position_min": None, "position_max": None, "kp": 2.0, "ki": None})
    assert math.isnan(declared["position_min"]) and math.isnan(declared["position_max"])
    assert "ilimit" not in declared and "ki" not in declared  # absent, and a null on a non-bound key: undeclared
    assert _close_enough(math.nan, math.nan, "rel 1e-3")
    assert not _close_enough(math.nan, 1.0, "rel 1e-3") and not _close_enough(math.nan, None, "rel 1e-3")
    answer = RackTwinAcceptance(hypothetical=True).run_gate("wrist_free.S2")  # can14: null bounds, no ilimit
    by_name = {m["name"]: m for m in answer["measurements"]}
    assert by_name["servopos.position_min"]["outcome"] == by_name["servopos.position_max"]["outcome"] == "pass"
    assert by_name["servo.pid_position.ilimit"]["outcome"] == "not_run" and answer["status"] == "partial"
