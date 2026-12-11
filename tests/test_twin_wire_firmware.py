"""Use the same identity read as a bench board, over a twin-only transport."""
import pytest

pytest.importorskip("moteus")

from driver_moteus import MoteusConfig, VirtualClock
from driver_moteus.firmware_twin import FirmwareTwin
from driver_moteus.part import MoteusServoPart
from driver_moteus.twin_wire import FirmwareTwinWire


@pytest.mark.parametrize("image_hash", [None, "ab" * 20])
def test_part_reads_the_simulated_image_revision(image_hash, tmp_path):
    options = {"firmware_git_hash": image_hash} if image_hash else {}
    wire = FirmwareTwinWire(FirmwareTwin(MoteusConfig(), 16, clock=VirtualClock()), **options)
    servo = MoteusServoPart("rotor", backend="real", can_id=16, transport=wire,
                            firmware_cache=tmp_path)
    try:
        identity = servo.identity()
        assert identity["git_hash"] == (image_hash or "e158ce7e84b9e514611bdaa63b5e59a3aa8da01e")
        assert identity["firmware"] == ""
        assert b"tel get git" in wire.console_lines
    finally:
        servo.close()
