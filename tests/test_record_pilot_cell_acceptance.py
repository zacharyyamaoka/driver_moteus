"""A stale C1 catalog must leave the last measured pilot receipt intact."""

import runpy
import sys
from dataclasses import replace
from pathlib import Path

import pytest


def test_recorder_refuses_catalog_without_a_c1_check_before_writing(tmp_path, monkeypatch):
    gates = pytest.importorskip("robot_skills.tasks.acceptance.gates")
    root = tmp_path / "robot_acceptance_twin"
    latest = root / "bam_fb_pilot_nov_28_2026" / "latest.json"
    latest.parent.mkdir(parents=True)
    latest.write_bytes(b'{"previous":"receipt"}\n')
    stale = tuple(replace(gate, check=None) if gate.id == "C1" else gate for gate in gates.CELL)
    monkeypatch.setattr(gates, "CELL", stale)
    monkeypatch.setenv("ROBOT_ACCEPTANCE", str(root))
    script = Path(__file__).resolve().parents[1] / "tools" / "record_pilot_cell_acceptance.py"
    monkeypatch.setattr(sys, "argv", [str(script)])

    with pytest.raises(SystemExit, match="has no C1 check"):
        runpy.run_path(str(script), run_name="__main__")

    assert latest.read_bytes() == b'{"previous":"receipt"}\n'
