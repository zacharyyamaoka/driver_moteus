"""North Shore M1 on the whole-facility twin (tools/north_shore_acceptance.py), the gates closed on 2026-12-11:

- the sorting row's C1 names its computer (ASSUMED the pilot cell's mini PC class, robot_skills NORTH_SHORE_ASSUMED)
  and the computer's driver_computer twin answers identity + readback, so the row's C1 can pass;
- staircase_up C1 and baler C1 run on the CANDIDATE twins (PFlow M Series, Harmony HM-2R185) and every row they give says
  "candidate model, assumed, not bought";
- L1 runs the ready handshake (robot_components ReadySignal, one per cell) and fails when one cell's ready is never
  asserted (the gate's own must-fail control);
- staircase_up SC1 (as built, a human witness) stays not_run on any twin.

Every control must turn its gate red; a control that stays green fails the gate.

Twins only, in robot_components' environment, behind the device-free wrapper:

    env -u VIRTUAL_ENV /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- \
        uv run --no-sync --frozen --directory /home/bam/robot_components --with moteus \
        python -m pytest -q /home/bam/driver_moteus/tests/test_north_shore_acceptance.py
"""

from __future__ import annotations

import importlib.util
import subprocess
import sys
from pathlib import Path

import pytest

pytest.importorskip("robot_components")
pytest.importorskip("like_keras")

TOOLS = Path(__file__).resolve().parents[1] / "tools"
sys.path.insert(0, str(TOOLS))

import north_shore_acceptance as ns  # noqa: E402
from driver_moteus.fivebar_acceptance import BAM_DEV_PKGS, REV  # noqa: E402


def _has(repo: Path, rev: str) -> bool:
    try:
        subprocess.run(["git", "-C", str(repo), "rev-parse", "--verify", rev], check=True, capture_output=True)
        return True
    except (OSError, subprocess.CalledProcessError):
        return False


def _assumed_landed() -> bool:
    try:
        ns.read_assumed()
        return True
    except (OSError, LookupError, subprocess.CalledProcessError):
        return False


ns.add_driver_sources()
MISSING = [p for p in ("driver_realsense", "driver_computer") if importlib.util.find_spec(p) is None]
pytestmark = [pytest.mark.skipif(not _has(BAM_DEV_PKGS, REV), reason=f"bam_dev_pkgs {REV} not on this machine"),
              pytest.mark.skipif(not _assumed_landed(), reason="robot_skills NORTH_SHORE_ASSUMED not at ROBOT_SKILLS_REV"),
              pytest.mark.skipif(bool(MISSING), reason=f"driver sources missing: {MISSING}")]


# ------------------------------------------------------------------------------------------------- the candidate parts


def test_candidate_twins_say_they_are_not_bought_and_stubs_refuse_a_real_transport():
    from north_shore_candidates import CANDIDATE, HarmonyHm2r185Baler, PflowMSeriesLift

    for cls, maker, model in ((PflowMSeriesLift, "PFlow", "M Series"), (HarmonyHm2r185Baler, "Harmony", "HM-2R185")):
        part = cls()
        found = part.identity()
        assert (found["manufacturer"], found["model"], found["candidate"]) == (maker, model, CANDIDATE)
        assert found["serial_number"] is None and "not bought" in found["unknown"]["serial_number"]
        assert part.read().name == (part.name,)
        with pytest.raises(NotImplementedError, match="not bought"):
            cls(transport="plc://192.0.2.1")
        with pytest.raises(ConnectionError):
            cls(unplugged=True).read()


def test_the_picks_come_from_the_deployment_description():
    picks, source = ns.read_assumed()
    assert "NORTH_SHORE_ASSUMED" in source
    assert picks["sorting_line/sorting_row"]["part"] == "beelink-mini-pc-unidentified"
    assert picks["sorting_line/staircase_up"]["part"] == "pflow-m-series"
    assert picks["sorting_line/baler"]["part"] == "harmony-hm-2r185"


# ------------------------------------------------------------------------------------------------- one network run


@pytest.fixture(scope="module")
def nominal():
    return ns.NorthShoreTwin().network()


def test_nominal_every_device_and_every_cell_answers(nominal):
    assert {n: r["verdict"] for n, r in nominal["devices"].items() if r["verdict"] != "pass"} == {}
    assert all(cell["ready"] for cell in nominal["ready"].values()), nominal["ready"]
    assert nominal["devices"]["row_computer"]["identity"]["got"] == {"hostname": "north-shore-sorting-row"}
    for device in ("lift", "baler"):
        row = nominal["devices"][device]
        assert row["candidate"] == ns.CANDIDATE and row["identity"]["candidate"] == ns.CANDIDATE


@pytest.mark.parametrize("gate", ["sorting_line.sorting_row.C1", "sorting_line.staircase_up.C1",
                                  "sorting_line.baler.C1", "sorting_line.L1"])
def test_gates_pass_in_sim_and_candidate_rows_are_labelled(nominal, gate):
    judged = ns.judge(gate, nominal)
    assert judged["status"] == "pass", judged
    if gate in ("sorting_line.staircase_up.C1", "sorting_line.baler.C1"):
        assert judged["candidate"] == ns.CANDIDATE
    if gate == "sorting_line.L1":
        assert {c["handshake"] for c in judged["cells"].values()} == {"pass"}
        assert judged["cells"]["staircase_up"]["candidate"] == judged["cells"]["baler"]["candidate"] == ns.CANDIDATE


@pytest.mark.parametrize("gate, fault", [(g, f) for g, faults in ns.GATE_CONTROLS.items()
                                          for f in faults if g != f"{ns.STATION}.ST1"])
def test_every_control_turns_its_gate_red(gate, fault, nominal):
    shared = ns.NorthShoreTwin()
    faulted = ns.NorthShoreTwin((fault,), assumed=(shared.assumed, shared.assumed_source),
                                mini_pc=shared.mini_pc).network()
    assert ns.judge(gate, faulted)["status"] == "fail", (gate, fault)


def test_l1_fails_when_the_baler_never_asserts_ready_and_upstream_holds():
    faulted = ns.NorthShoreTwin(("baler.ready_never_asserted",)).network()
    assert {c: r["ready"] for c, r in faulted["ready"].items()} == {"staircase_up": False, "sorting_row": False,
                                                                    "baler": False}
    judged = ns.judge("sorting_line.L1", faulted)
    assert judged["status"] == "fail" and judged["failing_devices"] == {}


def test_sc1_stays_not_run_on_a_twin():
    answer = ns.run_gate("sorting_line.staircase_up.SC1")
    assert answer["status"] == "not_run" and "not bought" in answer["evidence"]["reason"]
