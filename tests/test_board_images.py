"""The firmware twin impersonates a moteus-c1, not only the r4.11 it was built from (five-bar Milestone 1, 2026-12-10).

bam_fb_v2 has four moteus-c1 boards (W1-W3 and the claw, CAN 14-17) beside three r4.11s. The twin's config table came from ONE
r4.11's dump, so a "c1" twin was an r4.11 with another id: wrong motor (Kv, poles), wrong gate-drive values and, the one that
moves a cap, the wrong current-sense resistor. The firmware clamps ``servo.max_current_A`` to what the shunt can sense
(moteus e158ce7 fw/bldc_servo.cc UpdateConfig: 0.95 x max_sense_V / current_sense_ohm, drv8323.cc max_sense_V = 0.5 x
(3.3 - 0.5) / csa_gain): the r4.11 senses 0.0005 ohm (133 A at gain 20), the c1 0.002 ohm (33.25 A). So a board image is named
by board type, and ``image="c1"`` is a real c1's dump (the five-bar's W1, CAN 14 on fdcanusb 0607623A, 2026-11-22).

    cd ~/driver_moteus
    env -u VIRTUAL_ENV uv run --group dev pytest -q tests/test_board_images.py
"""

from __future__ import annotations

import pytest

from driver_moteus import MoteusConfig
from driver_moteus.conf_table import BOARD_IMAGES, ConfTable
from driver_moteus.firmware_twin import MoteusServoTwin, VirtualClock

# moteus e158ce7 UpdateConfig's ceiling, from each dump's own drv8323_conf.csa_gain and servo.current_sense_ohm
C1_SENSE_CEILING_A = 0.95 * (0.5 * (3.3 - 0.5) / 20.0) / 0.002  # 33.25 A
R4_SENSE_CEILING_A = 0.95 * (0.5 * (3.3 - 0.5) / 20.0) / 0.0005  # 133.0 A


def twin(image, max_current_a, can_id=14):
    return MoteusServoTwin(MoteusConfig(max_current_a=max_current_a), can_id, clock=VirtualClock(), image=image)


def test_board_images_are_named_by_board_type():
    assert set(BOARD_IMAGES) >= {"r4.11", "c1"}


def test_the_c1_image_is_a_c1_dump_not_the_r4_11s():
    c1, r4 = ConfTable.from_image("c1"), ConfTable.from_image("r4.11")
    assert c1["servo.current_sense_ohm"] == pytest.approx(0.002)
    assert r4["servo.current_sense_ohm"] == pytest.approx(0.0005)
    assert c1["motor.poles"] == 28 and r4["motor.poles"] == 10  # GIM4305-10's 14 pole pairs vs the JMC's 5
    assert c1["motor_position.rotor_to_output_ratio"] == pytest.approx(0.1)
    assert sorted(c1.keys()) == sorted(r4.keys()), "same firmware ABI: the same keys, different values"


def test_a_c1_twin_clamps_max_current_where_a_c1_does():
    """40 A asked: a c1 keeps what its 2 mOhm shunt can sense, an r4.11 keeps the 40 A."""

    assert twin("c1", 40.0).state.board.conf_get("servo.max_current_A") == pytest.approx(C1_SENSE_CEILING_A, rel=1e-6)
    assert twin("r4.11", 40.0).state.board.conf_get("servo.max_current_A") == pytest.approx(40.0)
    assert R4_SENSE_CEILING_A > 40.0


def test_the_default_image_is_still_the_r4_11():
    assert ConfTable.from_image(None)["servo.current_sense_ohm"] == ConfTable.from_image("r4.11")["servo.current_sense_ohm"]


def test_a_path_still_loads_a_dump(tmp_path):
    dump = tmp_path / "board.cfg"
    dump.write_text("servo.max_current_A 3\nid.id 9\n")
    assert ConfTable.from_image(dump)["servo.max_current_A"] == 3
