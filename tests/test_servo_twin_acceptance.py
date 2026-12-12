"""Servo M1 on the firmware twin (driver_moteus.acceptance): every gate measured, and every gate's own physical fault
turns it red (the negative controls). A gate the twin cannot measure is partial, never pass.
"""

from __future__ import annotations

import pytest

pytest.importorskip("robot_models")

from driver_moteus.acceptance import (  # noqa: E402
    CAN16_BENCH_ROTOR, FAULTS, GATES, ServoTwinAcceptance, sign_of_observed_run, twin_firmware_profile,
)


@pytest.mark.parametrize("gate", GATES)
def test_a_measured_gate_passes_on_the_nominal_twin(gate):
    answer = ServoTwinAcceptance().run_gate(gate)
    assert answer["status"] == "pass", answer
    assert answer["measurements"] and all(m["outcome"] == "pass" for m in answer["measurements"])
    assert answer["evidence"]["twin_only"], "twin-only reference values are named in every answer"


@pytest.mark.parametrize("gate", sorted(FAULTS))
def test_each_gates_own_physical_fault_turns_it_red(gate):
    answer = ServoTwinAcceptance(faults=(gate,)).run_gate(gate.split(".")[0])
    assert answer["status"] == "fail", answer
    assert answer["evidence"]["injected"] == [FAULTS[gate]]


def test_s1_judges_the_reported_hash_against_the_twin_profile_and_invents_no_release():
    answer = ServoTwinAcceptance().run_gate("S1")
    names = {m["name"]: m for m in answer["measurements"]}
    assert answer["status"] == "pass", answer
    assert names["answered_on_can_id"]["value"] == 16 and names["replies_to_can_17"]["value"] == 0
    reported = answer["evidence"]["identity_reported"]
    assert reported["git_hash"] == twin_firmware_profile()["ported_commit"]
    assert reported["release"] is None, "a ported source revision is not a release"
    assert CAN16_BENCH_ROTOR.firmware is None, "the unit's flashed release is not on record; never invent one"


def test_s1_fails_when_the_board_runs_another_image():
    answer = ServoTwinAcceptance(faults=("S1.image",)).run_gate("S1")
    assert answer["status"] == "fail"
    assert answer["measurements"][-1]["name"] == "twin_git_hash_vs_profile"


def test_s1_against_a_profile_naming_another_commit_fails():
    wrong = {**twin_firmware_profile(), "ported_commit": "0" * 40}
    assert ServoTwinAcceptance(profile=wrong).run_gate("S1")["status"] == "fail"


def test_s1_with_no_hash_answered_is_partial_never_pass(monkeypatch):
    from driver_moteus.part import RealMoteusServoPart

    def no_git(self):
        raise TimeoutError("tel get git")

    monkeypatch.setattr(RealMoteusServoPart, "identity", no_git)
    assert ServoTwinAcceptance().run_gate("S1")["status"] == "partial"


def test_s3_zero_motion_is_a_fail(monkeypatch):
    bench = ServoTwinAcceptance()
    monkeypatch.setattr(bench, "_move", lambda *args, **kwargs: [])
    answer = bench.run_gate("S3")
    assert answer["status"] == "fail"
    assert answer["measurements"][0]["outcome"] == "fail"


def test_a_missing_observed_run_has_no_slope(tmp_path):
    assert sign_of_observed_run(tmp_path / "missing.npz")["slope"] is None


def test_an_unknown_gate_is_not_run_and_an_unknown_fault_is_refused():
    assert ServoTwinAcceptance().run_gate("S9")["status"] == "not_run"
    with pytest.raises(ValueError):
        ServoTwinAcceptance(faults=("S9",))


def test_the_warm_up_is_a_real_twin_move_that_comes_back_with_its_bus_measured():
    bench = ServoTwinAcceptance()
    answer = bench.execute_joint_trajectory("warmup_pick_place", 0.5)
    assert answer["ok"] is True, answer
    assert answer["returned_deg"] <= 1.0 and 0.0 < answer["peak_tracking_error_deg"] < 5.0
    assert answer["peak_bus_voltage_v"] is not None and answer["peak_bus_voltage_v"] <= answer["max_bus_voltage_v"]
    assert len(bench.last_warmup["trace"]) == answer["health"]["replies"] > 0


def test_a_warm_up_that_faults_or_is_asked_nonsense_is_not_ok(monkeypatch):
    assert ServoTwinAcceptance().execute_joint_trajectory("warmup_pick_place", 0.0)["ok"] is False
    bench = ServoTwinAcceptance()

    def faulted(*args, **kwargs):
        raise RuntimeError("board answered mode 1 fault 34")

    monkeypatch.setattr(bench, "_move", faulted)
    answer = bench.execute_joint_trajectory("warmup_pick_place", 0.5)
    assert answer["ok"] is False and answer["peak_bus_voltage_v"] is None


def test_july_bench_replays_the_stopped_boards_voltage_and_temperature():
    twin, _, servo, _ = ServoTwinAcceptance().bench()
    try:
        assert twin.state.board.bus_voltage_v == 36.5
        assert twin.state.board.temperature_c == 25.0
    finally:
        servo.close()


def test_july_pwm_readback_detects_another_rate(monkeypatch):
    bench = ServoTwinAcceptance()
    original = bench.bench

    def different_rate():
        twin, wire, servo, plant = original()
        twin.state.board.conf_set("servo.pwm_rate_hz", 24000)
        return twin, wire, servo, plant

    monkeypatch.setattr(bench, "bench", different_rate)
    result = bench.run_gate("S2")
    assert result["status"] == "fail"
    assert result["evidence"]["diff"] == {"servo.pwm_rate_hz": {"record": 30000, "live": 24000}}


def test_s1_rejects_two_query_replies_even_when_one_board_answers_the_console(monkeypatch):
    from driver_moteus.hardware import _load_moteus
    from driver_moteus.twin_wire import FirmwareTwinWire

    query = bytes(_load_moteus().Controller(id=16).make_query().data)
    original_cycle = FirmwareTwinWire.cycle

    async def duplicate_query_reply(wire, commands, *args, **kwargs):
        replies = await original_cycle(wire, commands, *args, **kwargs)
        if len(commands) == 1 and bytes(commands[0].data) == query:
            return replies + replies
        return replies

    monkeypatch.setattr(FirmwareTwinWire, "cycle", duplicate_query_reply)
    result = ServoTwinAcceptance().run_gate("S1")
    assert result["status"] == "fail"
    assert result["evidence"]["answering_ids"] == [16, 16]
