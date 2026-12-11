"""A firmware-twin board answers as the board at ITS CAN id, identity included (five-bar Milestone 1, 2026-12-10).

Two gaps the five-bar's read-only check found when it put the twin on CAN 12-17 (the pendulum only ever ran it on CAN 11):

- ``conf get id.id`` answered the IMAGE's id (11 for the r4.11 dump, 14 for the c1's), so the real part's settings read, which
  brackets its reads with ``id.id`` (part.py ID_KEY), refused every board but the one the dump came from (fixed for the r4.11
  in 6d20f49; pinned here for the c1 image too);
- ``check_comms`` on such a twin then reads the identity the wire reports since 6834aef / 17cc5b2 (the ported firmware's git
  hash over ``tel get git``, a zero UUID): not a release, so ``firmware`` reads "". Pinned here per board type and id.

    cd ~/driver_moteus
    env -u VIRTUAL_ENV uv run --group dev pytest -q tests/test_twin_wire_identity.py
"""

from __future__ import annotations

import pytest

pytest.importorskip("moteus")

from driver_moteus import MoteusConfig, VirtualClock  # noqa: E402
from driver_moteus.firmware_twin import MoteusServoTwin  # noqa: E402
from driver_moteus.part import MoteusServoPart  # noqa: E402
from driver_moteus.twin_wire import FirmwareTwinWire  # noqa: E402
from driver_moteus.types import MOTEUS_FIRMWARE_REFERENCE  # noqa: E402


def part_on(can_id: int, image: str, tmp_path) -> MoteusServoPart:
    wire = FirmwareTwinWire(MoteusServoTwin(MoteusConfig(), can_id, clock=VirtualClock(), image=image), period_s=0.02)
    return MoteusServoPart(f"joint{can_id}", MoteusConfig(), backend="real", can_id=can_id, period_s=0.02, transport=wire,
                           clock=wire.clock.monotonic, firmware_cache=tmp_path)


@pytest.mark.parametrize(("can_id", "image"), [(12, "r4.11"), (17, "c1"), (11, "r4.11"), (14, "c1")])
def test_the_twin_board_is_the_id_it_was_built_on(can_id, image):
    twin = MoteusServoTwin(MoteusConfig(), can_id, clock=VirtualClock(), image=image)
    assert twin.board.conf_get("id.id") == can_id


def test_a_config_that_names_another_id_is_refused():
    # 6d20f49's rule (landed beside this one): a board's CAN id IS its id.id, so a config naming another is a mistake
    with pytest.raises(ValueError, match="id.id 5"):
        MoteusServoTwin(MoteusConfig(extra={"id.id": 5}), 12, clock=VirtualClock())


@pytest.mark.parametrize(("can_id", "image"), [(13, "r4.11"), (16, "c1")])
def test_the_real_part_reads_settings_from_a_twin_on_any_id(can_id, image, tmp_path):
    servo = part_on(can_id, image, tmp_path)
    try:
        settings = servo.settings()
        assert settings.max_effort > 0.0
    finally:
        servo.close()


@pytest.mark.parametrize(("can_id", "image"), [(12, "r4.11"), (15, "c1")])
def test_check_comms_reads_the_twins_identity(can_id, image, tmp_path):
    servo = part_on(can_id, image, tmp_path)
    try:
        identity = servo._check_comms()
    finally:
        servo.close()
    assert identity["can_id"] == can_id
    assert identity["git_hash"] == MOTEUS_FIRMWARE_REFERENCE
    assert identity["firmware"] == ""  # a development commit, not a release in the (empty) firmware cache
    assert identity["uuid"] is not None
