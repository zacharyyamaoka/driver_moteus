"""The 1.1.2 emulation spike (emulator/): the genuine image reaches main and the firmware itself tells the two rack
boards apart by their straps. Skips where Renode, the ELF or pyelftools are absent."""

import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1] / "emulator"
ELF = Path.home() / ".cache/moteus-firmware/releases/firmware_v1.1.2/moteus-fw-1.1.2+g657b5c5d1f.elf"
RENODE = Path("/archive/datasets/bam_rig/pendulum_m1_sim/renode")

pytestmark = pytest.mark.skipif(not (ELF.exists() and RENODE.is_dir() and importlib.util.find_spec("elftools")),
                                reason="needs the 1.1.2 ELF, the Renode extract and pyelftools")


def run(stage: int, tmp_path: Path) -> dict:
    subprocess.run([sys.executable, str(ROOT / "run_emulation.py"), "--stage", str(stage), "--out", str(tmp_path)],
                   check=True, timeout=600)
    return json.loads((tmp_path / "receipt.json").read_text())


def test_r4_straps_reach_the_gate_driver_probe(tmp_path):
    receipt = run(2, tmp_path)
    assert "main" in receipt["milestones_reached"] and "detect_moteus_family" in receipt["milestones_reached"]
    assert "DetectGateDriver" in receipt["final_function"] and "mbed_die" not in receipt["milestones_reached"]


def test_c1_straps_reach_the_adc(tmp_path):
    receipt = run(3, tmp_path)
    assert "EnableAdc" in receipt["final_function"] and "mbed_die" not in receipt["milestones_reached"]


def test_no_gpio_model_dies_in_family_detection(tmp_path):
    """The negative control: without the GPIO ports the family code reads 0 and the firmware asserts."""
    receipt = run(1, tmp_path)
    assert receipt["final_function"] == "mbed_die"
