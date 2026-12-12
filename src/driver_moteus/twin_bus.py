"""``SharedTwinBus``: one CAN-FD bus with several firmware-twin boards on it, a moteus transport.

    from driver_moteus.twin_bus import SharedTwinBus
    bus = SharedTwinBus([FirmwareTwinWire(twin_11), FirmwareTwinWire(twin_12)], clock, period_s=0.01)
    MoteusBusPart("arm_bus", {"j1": 11, "j2": 12}, transport=bus)      # one exchange per tick, every board in it
    MoteusServoPart("j1", backend="real", can_id=11, transport=bus)      # or one board at a time, as before

Every frame reaches every board, and each board answers only the frames addressed to it (``FirmwareTwinWire.cycle``).
Per-servo stays the level at which we mock (Zach, 2026-12-12: per-servo is "the level at which we mock"): each board is
its own ``FirmwareTwinWire`` over its own ``MoteusServoTwin``; the bus only carries their frames.

What it adds to a plain list of wires, for the bus component (``bus_part.MoteusBusPart``):

- ``cycles``: the number of frames of every exchange (``cycle`` / ``cycle_until`` call), so a test can count exchanges
  and frames per tick (the bus component's acceptance: one exchange per tick carrying every board's frame).
- ``silence(can_id)``: that board never answers again, as a real board that fell off the bus: moteus 1.0.0's cycle then
  waits for its reply with no bound (driver_moteus_owner's WHY on BOARD_HZ), and so does ``cycle`` here.
- ``cycle_until(commands, timeout_s)``: the bounded exchange: the replies that arrived before the deadline, the silent
  boards' missing (``bus_part.bounded_cycle`` uses it).
- ``period_s``: when set, the bus clock advances one period per exchange, once (the boards' wires then run with
  ``period_s=0``). WHY: each wire advances the shared clock by its own period on a position frame, so seven boards
  commanded in one exchange would move the bus clock seven periods; one exchange is one period of the bus.

Moved here from ``rack_acceptance`` (2026-12-12) so the bus component can import it as its twin transport;
``rack_acceptance.SharedTwinBus`` still names this class.
"""

from __future__ import annotations

import asyncio
from collections.abc import Iterable
from typing import Any

from .frame_budget import _address_of


class SharedTwinBus:
    """One CAN-FD bus with several firmware-twin boards on it (module docstring). The moteus transport protocol
    (``cycle``/``write``/``read``/``close``), so ``MoteusServoPart(backend="real", transport=bus)`` drives one board on a
    shared bus, and ``MoteusBusPart(transport=bus)`` drives all of them in one exchange."""

    def __init__(self, wires: Iterable[Any], clock: Any, *, period_s: float | None = None) -> None:
        self.wires = tuple(wires)
        self.clock = clock
        self.period_s = None if period_s is None else float(period_s)
        self.frames: list[bytes] = []
        self.cycles: list[int] = []  # frames per exchange, one entry per cycle / cycle_until call
        self.silent: set[int] = set()

    def silence(self, can_id: int) -> None:
        """Board ``can_id`` never answers again (its frames still reach it on the wire trace)."""
        self.silent.add(int(can_id))

    def _wire_id(self, wire: Any) -> int:
        return int(wire.twin.can_id)

    async def _answer(self, wire: Any, commands: list[Any]) -> list[Any]:
        if self._wire_id(wire) in self.silent and any(_address_of(c)[1] == self._wire_id(wire) for c in commands):
            await asyncio.Event().wait()  # WHY forever: a real board that fell off the bus never answers either
        return await wire.cycle(commands)

    def _record(self, commands: list[Any]) -> None:
        self.frames += [bytes(c.data) for c in commands]
        self.cycles.append(len(commands))

    def _tick(self) -> None:
        if self.period_s is not None:
            self.clock.advance(self.period_s)

    async def cycle(self, commands: Any, *args: Any, **kwargs: Any) -> list[Any]:
        commands = list(commands)
        self._record(commands)
        replies: list[Any] = []
        for wire in self.wires:
            replies += await self._answer(wire, commands)
        self._tick()
        return replies

    async def cycle_until(self, commands: Any, timeout_s: float) -> list[Any]:
        """One exchange bounded by ``timeout_s`` (wall seconds): every board's replies that arrived in time, in wire
        order; a silent board's are missing and cost no other board its reply."""
        commands = list(commands)
        self._record(commands)
        tasks = [asyncio.ensure_future(self._answer(wire, commands)) for wire in self.wires]
        done, pending = await asyncio.wait(tasks, timeout=float(timeout_s))
        for task in pending:
            task.cancel()
        if pending:
            await asyncio.gather(*pending, return_exceptions=True)
        self._tick()
        replies: list[Any] = []
        for task in tasks:
            if task in done:
                replies += task.result()  # WHY raise: a board twin that raised is a twin bug, never a silent board
        return replies

    async def write(self, command: Any, *args: Any, **kwargs: Any) -> None:
        await self.cycle([command])

    async def read(self) -> None:
        await asyncio.Event().wait()

    def close(self) -> None:
        pass


__all__ = ["SharedTwinBus"]
