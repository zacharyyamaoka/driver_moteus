"""A firmware twin built for CAN N answers ``conf get id.id`` with N, as a commissioned board does.

Found 2026-12-10 (Servo M1 CAN16 sim rung): ``MoteusServoTwin(config, 16)`` answered ``id.id`` 11 (its image's
default, the CAN 11 dump), so the real part's id.id bracket refused every console read of a twin on any id but 11.
"""

from __future__ import annotations

import pytest

from driver_moteus import MoteusConfig
from driver_moteus.firmware_twin import MoteusServoTwin, VirtualClock


@pytest.mark.parametrize("can_id", [1, 11, 16, 126])
def test_the_twin_board_id_is_its_can_id(can_id):
    twin = MoteusServoTwin(MoteusConfig(), can_id, clock=VirtualClock())
    assert int(twin.board.conf_get("id.id")) == can_id


def test_a_config_naming_a_different_id_is_refused():
    with pytest.raises(ValueError, match="id.id"):
        MoteusServoTwin(MoteusConfig(extra={"id.id": 12}), 16, clock=VirtualClock())
