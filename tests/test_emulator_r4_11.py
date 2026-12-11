"""The genuine 1.1.2 image on the moteus r4.11 board (CAN 11's): past DetectGateDriver on a DRV8353S register model,
the hardware revision its own straps give, the main loop, and its answer on FDCAN1 with controls.

    uv run --project /home/bam/driver_moteus --with pyelftools --with pytest pytest -q tests/test_emulator_r4_11.py

Skips where Renode, the ELF or pyelftools are absent."""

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

GATE_DRIVER_LOOP = "_ZN6moteus12_GLOBAL__N_1L16DetectGateDriverEPNS_16MillisecondTimerE7PinNameS3_S3_S3_S3_"
FAMILY = "_ZN6moteus18DetectMoteusFamilyEPNS_16MillisecondTimerE"


def run_stage(stage: int, out: Path) -> tuple[dict, list[dict]]:
    subprocess.run([sys.executable, str(ROOT / "run_emulation.py"), "--stage", str(stage), "--out", str(out)],
                   check=True, capture_output=True, timeout=900)
    receipt = json.loads((out / "receipt.json").read_text())
    trace = [json.loads(line) for line in (out / "trace.jsonl").read_text().splitlines()]
    return receipt, trace


def hw_rev_pins(trace: list[dict]) -> int:
    """this_hw_pins as DetectMoteusFamily computes it (fw/moteus_hw.cc:186-191) from the IDR values it read."""
    reads = [r for r in trace if r.get("op") == "Read" and r["function"] == FAMILY and r["reg"].endswith("+0x010")]
    gpioc = next(int(r["value"], 16) for r in reads if r["reg"].startswith("GPIOC"))
    gpioa = next(int(r["value"], 16) for r in reads if r["reg"].startswith("GPIOA"))
    return 0x07 & ~(((gpioc >> 6) & 1) | (((gpioa >> 15) & 1) << 1) | (((gpioa >> 10) & 1) << 2))


def drv_frames(log: Path) -> list[str]:
    return [line.split("DRV8353S frame ", 1)[1] for line in log.read_text(errors="replace").splitlines()
            if "DRV8353S frame " in line]


def test_control_without_gate_driver_loops_in_detect_gate_driver(tmp_path):
    receipt, _ = run_stage(2, tmp_path)
    assert "detect_moteus_family" in receipt["milestones_reached"]
    assert "find_hardware_pins" not in receipt["milestones_reached"]
    assert receipt["stall"]["polled_register"]["function"] == GATE_DRIVER_LOOP


def test_existing_straps_read_hw_rev_3_not_the_board_of_record(tmp_path):
    receipt, trace = run_stage(10, tmp_path)
    assert "find_hardware_pins" in receipt["milestones_reached"]
    assert hw_rev_pins(trace) == 0  # kFamily0HardwareInterlock -> index 3 ("r4.1"), not 8


def test_r4_11_reaches_the_main_loop_through_its_drv8353s(tmp_path):
    receipt, trace = run_stage(15, tmp_path)
    milestones = receipt["milestones_reached"]
    assert {"find_hardware_pins", "hal_fdcan_start", "main_loop_poll_millisecond"} <= set(milestones)
    assert "mbed_die" not in milestones
    assert hw_rev_pins(trace) == 4  # kFamily0HardwareInterlock[8]: "r4.11"
    frames = drv_frames(tmp_path / "renode.log")
    # DetectGateDriver: reg 2 reads its 0x000 default, reg 3 its 0x3FF default (SLVSDY6A tables 14/15) -> found.
    assert any(f.startswith("0x9000 R addr=2 data=0x000 sdo=0x000") and "valid=True" in f for f in frames)
    assert any(f.startswith("0x9800 R addr=3 data=0x000 sdo=0x3FF") and "valid=True" in f for f in frames)
    # The main loop polls FDCAN1 (family 0's port) for frames.
    loop = next(i for i, r in enumerate(trace) if r.get("milestone") == "main_loop_poll_millisecond")
    assert any(r.get("reg") == "FDCAN1+0x090" for r in trace[loop:])


def test_query_on_fdcan1_answered_by_the_image_and_controls_silent(tmp_path):
    sys.path.insert(0, str(ROOT))
    import r4_11_query

    receipt = r4_11_query.run(tmp_path, identity=False)
    assert receipt["hw"] == {"family": 0, "hw_rev": 8, "hw_pins": 4}
    firmware = receipt["telemetry"]["firmware"]
    assert (firmware["family"], firmware["hwrev"]) == (0, 8)
    assert all(control["pass"] for control in receipt["controls"]), receipt["controls"]
    replies = receipt["query_id_1"]["exchange"]["replies"]
    assert len(replies) == 1 and (replies[0]["id"] >> 8) & 0x7F == 1
    assert replies[0]["txbar_function"] == "HAL_FDCAN_AddMessageToTxFifoQ"
    assert receipt["query_id_1"]["parsed_id"] == 1
    assert receipt["query_id_1"]["parsed"]["15"] == 0  # fault register: no fault reported
