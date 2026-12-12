"""``MoteusBusPart`` and ``SharedTwinBus``: every board on one adapter in ONE bounded exchange (robot_components'
ServoBusComponent drives it; its acceptance is robot_components tests/test_servo_bus.py).

Zach, 2026-12-12: "we basically never communciate directly to each servo." "You have a bus. you can always send a
message toa single servo on the bus by address by id basically.."

Twins and fakes only: no adapter, no tty, no CAN bus.
"""

from __future__ import annotations

import asyncio
import math
import time
import uuid

import numpy as np
import pytest

moteus = pytest.importorskip("moteus")

from robot_msgs.control import ServoCommand, ServoConfig  # noqa: E402

from driver_moteus import MoteusConfig, MoteusServoTwin, VirtualClock  # noqa: E402
from driver_moteus.bus_part import NOT_HEARD_FAULT, MoteusBusPart, bounded_cycle  # noqa: E402
from driver_moteus.part import CommandRefusal  # noqa: E402
from driver_moteus.twin_bus import SharedTwinBus  # noqa: E402
from driver_moteus.twin_wire import FirmwareTwinWire  # noqa: E402

PERIOD_S = 0.01
CHANNELS = {"j1": 11, "j2": 12, "j3": 13}


def twin_bus(channels=CHANNELS):
    clock = VirtualClock()
    wires = [FirmwareTwinWire(MoteusServoTwin(MoteusConfig(), can_id, clock=clock), period_s=0.0,
                              board_uuid=uuid.UUID(int=can_id)) for can_id in channels.values()]
    return SharedTwinBus(wires, clock, period_s=PERIOD_S)


def bus_part(bus, **options):
    options = {"read_only": False, "max_effort_nm": 0.5, "max_velocity_rad_s": 0.5, **options}
    return MoteusBusPart("arm_bus", CHANNELS, transport=bus, period_s=PERIOD_S, clock=bus.clock.monotonic, **options)


def hold(position=0.0, names=tuple(CHANNELS)):
    return ServoCommand(name=names, position=np.full(len(names), position))


# ---------------------------------------------------------------------------------------------------- the twin bus


def test_the_rack_harness_still_names_the_shared_twin_bus():
    from driver_moteus import rack_acceptance

    assert rack_acceptance.SharedTwinBus is SharedTwinBus


def test_one_exchange_carries_every_board_and_one_stamp():
    bus = twin_bus()
    part = bus_part(bus)
    state = part.exchange()
    assert bus.cycles == [3], "one exchange, three frames"
    assert state.name == tuple(CHANNELS) and np.all(np.isfinite(state.position))
    assert state.header.stamp == pytest.approx(bus.clock.monotonic()) and "not_heard" not in state.header.meta
    assert list(state.fault) == [0, 0, 0]
    assert bus.clock.monotonic() == pytest.approx(1000.0 + PERIOD_S), "one exchange is one period of the bus clock"


def test_a_command_is_sent_in_the_next_exchange_after_a_measured_position():
    bus = twin_bus()
    part = bus_part(bus)
    part.exchange(hold(0.2, names=("j2",)))  # j2 never heard: queried, never driven from an assumed 0
    assert not part.commanded
    part.exchange()
    assert part.commanded and bus.cycles == [3, 3]
    assert part.clamps["slew"] == 1, "0.2 rad in one period is over max_velocity: the target is slew-limited"
    target = part._last_target["j2"]
    assert target == pytest.approx(0.5 * PERIOD_S, abs=1e-6)


def test_a_silent_board_costs_only_itself():
    bus = twin_bus()
    bus.silence(13)
    part = bus_part(bus)
    state = part.exchange()
    assert state.header.meta["not_heard"] == "j3"
    assert math.isnan(state.position[2]) and int(state.fault[2]) == NOT_HEARD_FAULT
    assert np.all(np.isfinite(state.position[:2])) and list(state.fault[:2]) == [0, 0]
    assert part.lost_replies["j3"] == 1 and bus.cycles == [3]


def test_the_silent_board_does_not_add_wait():
    """The bound: with a silent board the exchange ends at the deadline, not never (moteus 1.0.0's cycle)."""
    bus = twin_bus({"j1": 11})
    bus.silence(11)
    part = MoteusBusPart("one", {"j1": 11}, transport=bus, period_s=PERIOD_S)
    began = time.perf_counter()
    state = part.exchange()
    took = time.perf_counter() - began
    assert state.header.meta["not_heard"] == "j1"
    assert took < 5 * PERIOD_S, f"{took * 1e3:.1f} ms"
    with pytest.raises((asyncio.TimeoutError, TimeoutError)):  # the unbounded cycle would wait for ever
        asyncio.run(asyncio.wait_for(bus.cycle([moteus.Controller(id=11).make_query()]), 0.05))


# ---------------------------------------------------------------------------------------------------- refusals


def test_read_only_refuses_commands_and_sends_queries_only():
    bus = twin_bus()
    part = bus_part(bus, read_only=True)
    with pytest.raises(ValueError, match="read-only"):
        part.exchange(hold())
    assert bus.cycles == [], "nothing sent"
    part.exchange()
    assert bus.cycles == [3] and not part.commanded


def test_an_unknown_joint_is_refused_and_nothing_is_sent():
    bus = twin_bus()
    part = bus_part(bus)
    with pytest.raises(ValueError, match="not channels"):
        part.exchange(hold(names=("j9",)))
    assert bus.cycles == []


def test_the_wire_guard_judges_every_frame_before_any_is_sent():
    bus = twin_bus()
    part = bus_part(bus)
    part.exchange()
    part.max_effort = 5.0  # past the wire's limits: a frame the guard must refuse (the part's own clamp is bypassed)
    part._wire_limits = lambda: {"max_effort": 0.5, "max_velocity": 0.5, "watchdog_timeout": 0.25,
                                 "position_window": None}
    part._guard._limits = part._wire_limits
    part.command(ServoCommand(name=("j1",), position=np.array([0.0]), max_effort=np.array([5.0])))
    with pytest.raises(CommandRefusal):
        part.exchange()
    assert bus.cycles == [3], "the refused exchange sent nothing"


def test_settings_are_the_bus_caps_and_configure_moves_them():
    part = bus_part(twin_bus())
    assert part.settings() == ServoConfig(max_effort=0.5, max_velocity=0.5, watchdog_timeout=0.25,
                                          header=part.settings().header)
    assert part.configure(ServoConfig(max_effort=0.25)).max_effort == 0.25
    with pytest.raises(ValueError):
        bus_part(twin_bus(), read_only=True).configure(ServoConfig(max_effort=0.25))


def test_a_stop_in_the_command_is_the_boards_stop():
    bus = twin_bus()
    part = bus_part(bus)
    part.exchange()
    part.exchange(ServoCommand(name=("j1",), position=np.array([math.nan])))
    assert "j1" not in part._targets, "a stop is sent once, then the joint is only queried"


# ---------------------------------------------------------------------------------------------------- moteus's Transport

REPLY = bytes.fromhex("2100002f01000000000000000000000000230d0000005050")  # a real query reply (test_emulator_shared_bus)


class FakeAdapter(moteus.TransportDevice):
    """One adapter under moteus's own Transport: answers every addressed query with REPLY, except the silent ids,
    whose transaction waits as moteus 1.0.0 does for a reply that never comes."""

    def __init__(self, silent=()):
        super().__init__()
        self.silent, self.transactions = set(silent), 0

    def parent(self):
        return None

    def empty_bus_tx_safe(self):
        return True

    async def transaction(self, requests, **kwargs):
        self.transactions += 1
        waiting = False
        for request in requests:
            can_id = request.frame.arbitration_id & 0x7F
            if can_id in self.silent:
                waiting = True
                continue
            request.responses.append(moteus.Frame(arbitration_id=(can_id << 8), data=REPLY, is_fd=True))
        if waiting:
            await asyncio.Event().wait()

    def close(self):
        pass


def test_moteus_transport_keeps_the_replies_that_arrived_before_the_deadline():
    adapter = FakeAdapter(silent={13})
    transport = moteus.Transport([adapter])
    commands = [moteus.Controller(id=can_id).make_query() for can_id in (11, 12, 13)]
    began = time.perf_counter()
    replies = asyncio.run(bounded_cycle(transport, commands, 0.02))
    took = time.perf_counter() - began
    assert sorted(reply.id for reply in replies) == [11, 12], "the silent board loses only its own reply"
    assert adapter.transactions == 1, "one transaction for the whole exchange"
    assert took < 0.2, f"{took * 1e3:.1f} ms"
    assert all(moteus.Register.POSITION in reply.values for reply in replies)
    with pytest.raises((asyncio.TimeoutError, TimeoutError)):  # moteus's own cycle: nothing until every reply
        asyncio.run(asyncio.wait_for(transport.cycle(commands), 0.05))


def test_the_bus_part_drives_moteus_transport_in_one_transaction():
    adapter = FakeAdapter(silent={13})
    part = MoteusBusPart("arm_bus", CHANNELS, transport=moteus.Transport([adapter]), period_s=PERIOD_S)
    state = part.exchange()
    assert adapter.transactions == 1
    assert state.header.meta["not_heard"] == "j3" and np.all(np.isfinite(state.position[:2]))
