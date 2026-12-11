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


def test_c1_adc_handshake_completes_and_its_negative_control_hangs_on_eoc(tmp_path):
    """Stage 4 (RM0440 21 ADC): past the hardware-revision read into FDCAN init. Stage 5 (EOC never sets): the firmware
    hangs in `while ((ADC2->ISR & ADC_ISR_EOC) == 0)` (fw/moteus_hw.cc:229-232) and never reaches FindHardwarePins."""
    ideal = run(4, tmp_path / "ideal")
    assert {"find_hardware_pins", "fdcan_ctor", "hal_fdcan_init"} <= set(ideal["milestones_reached"])
    control = run(5, tmp_path / "control")
    assert "find_hardware_pins" not in control["milestones_reached"]
    assert control["stall"]["polled_register"]["source"] == "fw/moteus_hw.cc:232"


def test_fdcan_init_handshake_reaches_start_and_without_it_init_times_out(tmp_path):
    """Stage 6 (RM0440 44 CCCR INIT/CCE): HAL_FDCAN_Start runs; the firmware's own bit timing lands in FDCAN2. Stage 4
    (no FDCAN) is the control: HAL_FDCAN_Init times out and the firmware dies."""
    started = run(6, tmp_path / "fdcan")
    assert "hal_fdcan_start" in started["milestones_reached"]
    rows = [json.loads(line) for line in Path(started["trace"]["path"]).read_text().splitlines()]
    writes = {r["reg"]: r["value"] for r in rows if r.get("op") == "Write" and str(r.get("reg", "")).startswith("FDCAN2")}
    assert writes["FDCAN2+0x01C"] == "0x1E00371B"  # NBTP: 85 tq at 85 MHz = 1 Mbit/s (fw/moteus.cc slow_bitrate)
    assert writes["FDCAN2+0x048"] == "0xD02"       # TDCR: tdc_offset 13, tdc_filter 2 (fw/moteus.cc)
    control = run(4, tmp_path / "control")
    assert "hal_fdcan_start" not in control["milestones_reached"] and "mbed_die" in control["milestones_reached"]


def test_c1_reaches_the_main_loop_and_polls_the_can_rx_fifo(tmp_path):
    """Stage 8 (+ ADC345, LPTIM1): MoteusController::PollMillisecond runs and the loop polls FDCAN2 RXF0S. Stage 7
    (no LPTIM1) is the control: BldcServo::Start spins on ISR.ARROK (fw/bldc_servo.cc:703)."""
    looping = run(8, tmp_path / "loop")
    assert "main_loop_poll_millisecond" in looping["milestones_reached"] and "mbed_die" not in looping["milestones_reached"]
    rows = [json.loads(line) for line in Path(looping["trace"]["path"]).read_text().splitlines()]
    assert sum(1 for r in rows if r.get("reg") == "FDCAN2+0x090" and r.get("op") == "Read") > 100
    control = run(7, tmp_path / "control")
    assert "main_loop_poll_millisecond" not in control["milestones_reached"]
    assert control["stall"]["polled_register"]["source"] == "fw/bldc_servo.cc:703"
