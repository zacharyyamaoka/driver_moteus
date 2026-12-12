"""The evidence robot_skills' free-joint empty-home rule (S4/R2, branch claude/free-joint-empty-home, proposed) needs from the
driver: for a station its deployment declares free, five empty-home calls on the firmware twin, each with the frames sent
to the joint's board, the defines among them and the board offset read before and after, plus the four must-fail
injections (a command, a define, a changed reference, an unreadable reference), each red by ITS OWN measurement only.
"""

from __future__ import annotations

import math

import pytest

pytest.importorskip("robot_models")

from driver_moteus.rack_acceptance import RACK_RECORD  # noqa: E402
from driver_moteus.rack_empty_home import (  # noqa: E402
    FAULTS, REQUIRED_CALLS, empty_home, record_calls, refuse_scored_root,
)

pytestmark = pytest.mark.skipif(not RACK_RECORD.exists(), reason=f"rack record of record not on this machine: {RACK_RECORD}")

FREE = {"shoulder_free": 12, "wrist_free": 14}  # the One Dof Test Rack's config/hardware.py, kind FREE


@pytest.mark.parametrize("slot", sorted(FREE))
def test_five_empty_home_calls_send_nothing_define_nothing_and_leave_the_reference(slot):
    out = record_calls(slot, can_id=FREE[slot])
    assert out["can_id"] == FREE[slot]
    calls = out["calls"]
    assert len(calls) == REQUIRED_CALLS == 5
    for call in calls:
        assert call["commands_sent"] == 0 and call["defines"] == 0, call
        assert math.isfinite(call["reference_before"]) and call["reference_before"] == call["reference_after"], call
    # the reads around each call DID reach the board: an empty log is not a silent board
    assert out["evidence"]["frames_to_board_outside_calls"] > 0


@pytest.mark.parametrize("slot", sorted(FREE))
@pytest.mark.parametrize("fault", sorted(FAULTS))
def test_each_injection_breaks_only_its_own_measurement_on_the_third_call(slot, fault):
    calls = record_calls(slot, can_id=FREE[slot], fault=fault)["calls"]
    good = [c for i, c in enumerate(calls) if i != 2]
    assert all(c["commands_sent"] == 0 and c["defines"] == 0 and c["reference_before"] == c["reference_after"]
               for c in good), good
    bad = calls[2]
    if fault == "command":
        assert bad["commands_sent"] >= 1 and bad["defines"] == 0 and bad["reference_before"] == bad["reference_after"]
    elif fault == "define":
        assert bad["defines"] >= 1 and bad["commands_sent"] >= 1  # a define is a frame sent to the board
    elif fault == "reference":
        assert bad["commands_sent"] == 0 and bad["defines"] == 0
        assert math.isfinite(bad["reference_after"]) and bad["reference_after"] != bad["reference_before"]
    elif fault == "unreadable":
        assert bad["commands_sent"] == 0 and bad["defines"] == 0 and math.isnan(bad["reference_after"])


def test_the_can_id_must_match_the_deployment():
    with pytest.raises(ValueError, match="CAN"):
        record_calls("wrist_free", can_id=99)


def test_an_empty_home_refuses_a_plan():
    empty_home(None)
    with pytest.raises(ValueError, match="not empty"):
        empty_home(object())


@pytest.mark.parametrize("path", ["~/.local/share/robot_acceptance_twin/x", "~/.local/share/robot_acceptance/one-dof"])
def test_the_evidence_never_goes_in_a_scored_root(path):
    from pathlib import Path

    with pytest.raises(SystemExit):
        refuse_scored_root(Path(path).expanduser())
    refuse_scored_root(Path("/archive/datasets/bam_rig/rack_2026-12-12/free-joint-empty-home"))
