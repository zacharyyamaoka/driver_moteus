"""The hardware boot-stamp query reads the same counter and identity on the twin."""
import asyncio
from uuid import UUID

import pytest

moteus = pytest.importorskip("moteus")
from moteus.transport import _extract_uuid_from_result

from driver_moteus import MoteusConfig, VirtualClock
from driver_moteus.firmware_twin import FirmwareTwin
from driver_moteus.twin_wire import FirmwareTwinWire


def test_counter_restarts_with_board_while_host_time_and_board_identity_persist():
    clock = VirtualClock(start_s=0)
    board_uuid = UUID("c06c092a-1cfc-5201-8fa4-161616161616")
    registers = {moteus.Register.MILLISECOND_COUNTER: moteus.multiplex.INT32,
                 **{key: moteus.multiplex.INT32 for key in (moteus.Register.UUID1, moteus.Register.UUID2,
                                                            moteus.Register.UUID3, moteus.Register.UUID4)},
                 moteus.Register.UUID_MASK_CAPABLE: moteus.multiplex.INT8}

    def new_board():
        twin = FirmwareTwin(MoteusConfig(), 16, clock=clock)
        return moteus.Controller(id=16, transport=FirmwareTwinWire(twin, board_uuid=board_uuid))

    first = new_board()
    clock.advance(0.125)
    warm = asyncio.run(first.custom_query(registers))
    second = new_board()
    clock.advance(0.03125)
    reboot = asyncio.run(second.custom_query(registers))
    assert warm.values[moteus.Register.MILLISECOND_COUNTER] == 125
    assert reboot.values[moteus.Register.MILLISECOND_COUNTER] == 31
    assert _extract_uuid_from_result(warm) == _extract_uuid_from_result(reboot) == board_uuid.bytes
