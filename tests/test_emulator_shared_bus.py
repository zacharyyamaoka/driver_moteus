"""SharedEmulatedBus's collection window, on scripted boards (no Renode): every reply inside a query's window is
collected (a second board on the same id answering a slice late still counts) and none leaks into the next command.
WHY (driver-moteus-29, 2026-12-10): the bus stopped at the first matching reply, so a late duplicate was dropped."""

import asyncio
import importlib.util
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1] / "emulator"
pytestmark = pytest.mark.skipif(not importlib.util.find_spec("elftools"), reason="can_bridge needs pyelftools")


class ScriptedBoard:
    """Answers a query addressed to ``can_id`` after ``delay`` slices with a fixed frame (source = can_id)."""

    def __init__(self, can_id: int, delay: int) -> None:
        self.can_id, self.delay, self.virtual_s = can_id, delay, 0.0
        self.due: list[tuple[int, dict]] = []
        self.steps = 0
        self.heard: list[int] = []

    def send(self, arbitration_id, data, **flags):
        self.heard.append(arbitration_id)
        if arbitration_id & 0x7F == self.can_id and arbitration_id & 0x8000 and flags.get("origin") is None:
            frame = {"id": self.can_id << 8, "xtd": False, "fdf": True, "brs": True, "rtr": False,
                     "data": "2100002f01000000000000000000000000230d0000005050"}
            self.due.append((self.steps + 1 + self.delay, frame))

    def run(self, virtual_s):
        self.steps += 1
        self.virtual_s += virtual_s

    def transmitted(self):
        ready = [frame for step, frame in self.due if step <= self.steps]
        self.due = [(step, frame) for step, frame in self.due if step > self.steps]
        return ready

    def close(self):
        pass


@pytest.fixture()
def bridge():
    sys.path.insert(0, str(ROOT))
    import can_bridge

    return can_bridge


def test_a_second_board_on_the_same_id_answering_one_slice_late_is_collected(bridge):
    import moteus

    bus = bridge.SharedEmulatedBus({"prompt": ScriptedBoard(15, 0), "late": ScriptedBoard(15, 1)})
    replies = asyncio.run(bus.cycle([moteus.Controller(id=15).make_query()]))
    assert [r.id for r in replies] == [15, 15]
    assert sorted(r["board"] for r in bus.frames[-1]["replies"]) == ["late", "prompt"]


def test_a_reply_inside_the_window_never_leaks_into_the_next_command(bridge):
    import moteus

    bus = bridge.SharedEmulatedBus({"prompt": ScriptedBoard(15, 0), "late": ScriptedBoard(15, 3)})
    first = asyncio.run(bus.cycle([moteus.Controller(id=15).make_query()]))
    following = asyncio.run(bus.cycle([moteus.Controller(id=16).make_query()]))
    assert len(first) == 2 and following == [] and bus.frames[-1]["replies"] == []


def test_a_free_id_is_silent_and_every_board_hears_every_frame(bridge):
    import moteus

    a, b = ScriptedBoard(11, 0), ScriptedBoard(15, 0)
    bus = bridge.SharedEmulatedBus({"shoulder": a, "wrist": b})
    assert asyncio.run(bus.cycle([moteus.Controller(id=16).make_query()])) == []
    assert [r.id for r in asyncio.run(bus.cycle([moteus.Controller(id=11).make_query()]))] == [11]
    assert 0xB00 in b.heard  # the wrist board heard the shoulder's reply (relayed onto the bus)


@pytest.mark.parametrize("read", ["make_diagnostic_read", "make_diagnostic_read_flow"])
def test_console_poll_stops_when_the_board_answers(bridge, read):
    import moteus

    board = ScriptedBoard(1, 1)
    bus = bridge.SharedEmulatedBus({"wrist": board})
    command = getattr(moteus.Controller(id=1), read)()
    command.parse = lambda frame: frame
    assert len(asyncio.run(bus.cycle([command]))) == 1
    assert board.steps == 2
