"""A query on an absent address must stay unanswered during simulated discovery."""
import asyncio

import pytest

moteus = pytest.importorskip("moteus")

from driver_moteus import MoteusConfig, VirtualClock
from driver_moteus.firmware_twin import FirmwareTwin
from driver_moteus.twin_wire import FirmwareTwinWire


def test_twin_receives_only_its_address_and_the_bus_broadcast():
    clock = VirtualClock()
    wire = FirmwareTwinWire(FirmwareTwin(MoteusConfig(), 16, clock=clock))
    other = moteus.Controller(id=15, transport=wire)
    own = moteus.Controller(id=16, transport=wire)
    broadcast = moteus.Controller(id=127, transport=wire)
    other_prefix = moteus.Controller(id=16, can_prefix=1, transport=wire)

    commands = [other.make_query(), other.make_position(position=0.5, query=True),
                other_prefix.make_query(), own.make_query(), broadcast.make_query()]
    start = clock.monotonic()
    replies = asyncio.run(wire.cycle(commands))
    assert [reply.id for reply in replies] == [16, 16]
    assert all(reply.values[moteus.Register.MODE] == 0 for reply in replies)
    assert clock.monotonic() == start
    assert wire.frames == [bytes(command.data) for command in commands]
