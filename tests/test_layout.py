"""``driver_moteus.layout``: what hangs under one fdcanusb, for RobotDx's tree (the adapter itself, then one board per
answering CAN id, flat under it). Every test runs on fakes: no port is opened, nothing reaches real hardware.

Zach (2026-12-11): "the usb tells us the driver. and then I guess the driver can tell us the layout for like it and any
children that device may have".
"""

from __future__ import annotations

import asyncio
import json
import struct
from pathlib import Path
from types import SimpleNamespace

import moteus

from driver_moteus import layout as layout_module
from driver_moteus.layout import Child, Layout, Seams, board_part, from_json, layout, to_json

SERIAL = "272813EF"
UUID_11 = bytes(range(16))


def _by_id_dir(tmp_path: Path) -> Path:
    """A stand-in /dev/serial/by-id holding this adapter's link (a plain file: nothing ever opens it)."""
    directory = tmp_path / "by-id"
    directory.mkdir()
    (directory / f"usb-mjbots_fdcanusb_{SERIAL}-if01").write_text("")
    return directory


def _seams(tmp_path: Path, **overrides) -> Seams:
    options = {"port_holders": lambda port: [], "bus_lock": tmp_path / "bus.lock", "by_id_dir": _by_id_dir(tmp_path)}
    options.update(overrides)
    return Seams(**options)


def _adapter_child() -> Child:
    return Child(path="", name=f"fdcanusb {SERIAL}", kind="adapter", via="",
                 part="driver_moteus.fdcanusb_part:FdcanusbPart", args_list=(f"fdcanusb {SERIAL}",), args={"serial": SERIAL})


# ------------------------------------------------------------------------------------------------- a fake moteus bus


class FakeBus:
    """moteus's Fdcanusb, answered by boards on fixed ids; records every frame and every open/close."""

    def __init__(self, answering: dict[int, bytes], *, hang: bool = False) -> None:
        self.answering = answering
        self.hang = hang  # a real fdcanusb owed a reply waits with no bound (moteus 1.0.0)
        self.frames: list = []
        self.opens: list[str] = []
        self.closes = 0

    def module(self) -> SimpleNamespace:
        module = SimpleNamespace(**{name: getattr(moteus, name) for name in dir(moteus) if not name.startswith("__")})
        module.Fdcanusb = self.fdcanusb
        return module

    def fdcanusb(self, path=None, **kwargs):
        self.opens.append(path)
        return FakeTransport(self)


class FakeTransport:
    def __init__(self, bus: FakeBus) -> None:
        self.bus = bus

    async def cycle(self, commands, *args, **kwargs):
        replies = []
        for frame in commands:
            self.bus.frames.append(frame)
            uuid = self.bus.answering.get(frame.destination)
            if uuid is None:
                if self.bus.hang:
                    await asyncio.Event().wait()
                continue
            uuid_query = layout_module._uuid_query(moteus.Controller(id=frame.destination), moteus)
            if bytes(frame.data) == bytes(uuid_query.data):
                registers = (moteus.Register.UUID1, moteus.Register.UUID2, moteus.Register.UUID3, moteus.Register.UUID4)
                values = dict(zip(registers, struct.unpack("<iiii", uuid), strict=True))
                values[moteus.Register.UUID_MASK_CAPABLE] = 1
            else:
                values = {moteus.Register.MODE: 0, moteus.Register.FAULT: 0, moteus.Register.VOLTAGE: 24.0,
                          moteus.Register.TEMPERATURE: 30.0}
            replies.append(SimpleNamespace(id=frame.destination, values=values))
        return replies

    def close(self) -> None:
        self.bus.closes += 1


# ------------------------------------------------------------------------------------------------------------- tests


def test_no_scan_is_the_bus_alone_and_opens_nothing(tmp_path):
    def refuse(*args, **kwargs):
        raise AssertionError("a passive layout touched the port")

    result = layout(SERIAL, scan=False, seams=_seams(tmp_path, port_holders=refuse, scan=refuse))
    assert result.children == (_adapter_child(),)
    assert result.note == "not scanned"


def test_boards_come_from_the_scan_sorted_by_id(tmp_path):
    seen = {}

    def fake_scan(port, ids, timeout_s):
        seen.update(port=port, ids=ids, timeout_s=timeout_s)
        return {15: "", 11: "00010203-0405-0607-0809-0a0b0c0d0e0f"}

    result = layout(SERIAL, seams=_seams(tmp_path, scan=fake_scan))
    assert seen["port"].endswith(f"usb-mjbots_fdcanusb_{SERIAL}-if01") and seen["ids"] == range(1, 128)
    assert result.note == ""
    assert result.children[0] == _adapter_child()
    assert result.children[1:] == (
        Child(path="can11", name="CAN 11", kind="board", via="", part="driver_moteus.layout:board_part",
              args_list=("CAN 11",), args={"can_id": 11, "fdcanusb": SERIAL},
              hardware_id="00010203-0405-0607-0809-0a0b0c0d0e0f"),
        Child(path="can15", name="CAN 15", kind="board", via="", part="driver_moteus.layout:board_part",
              args_list=("CAN 15",), args={"can_id": 15, "fdcanusb": SERIAL}),
    )


def test_the_real_scan_path_sends_queries_only_and_closes_its_one_transport(tmp_path):
    bus = FakeBus({11: UUID_11, 14: UUID_11[::-1]})
    result = layout(SERIAL, scan_range=range(1, 20), seams=_seams(tmp_path, moteus=bus.module()))
    assert [child.path for child in result.children] == ["", "can11", "can14"]
    assert result.children[1].hardware_id == "00010203-0405-0607-0809-0a0b0c0d0e0f"
    assert result.note == ""
    assert len(bus.opens) == 1 and bus.closes == 1
    query_data = {bytes(moteus.Controller(id=can_id).make_query().data) for can_id in range(1, 20)}
    uuid_data = bytes(layout_module._uuid_query(moteus.Controller(id=11), moteus).data)
    # WHY by payload: a query frame and a UUID read are the only two shapes; a mode/stop/position frame is neither
    assert all(bytes(frame.data) in query_data | {uuid_data} for frame in bus.frames)
    assert {frame.destination for frame in bus.frames} == set(range(1, 20))


def test_a_held_port_is_refused_naming_the_holder_and_never_scanned(tmp_path):
    def refuse(*args, **kwargs):
        raise AssertionError("scanned a port another process holds")

    holders = lambda port: ["4242 dora-moteus"]
    result = layout(SERIAL, seams=_seams(tmp_path, port_holders=holders, scan=refuse))
    assert result.children == (_adapter_child(),)
    assert "4242 dora-moteus" in result.note and "held" in result.note


def test_a_held_bus_lock_is_refused(tmp_path):
    import fcntl

    lock = tmp_path / "bus.lock"
    with open(lock, "a") as handle:
        fcntl.flock(handle, fcntl.LOCK_EX)
        # flock is per open file description: a second open in this process contends like another process would
        result = layout(SERIAL, seams=_seams(tmp_path, bus_lock=lock, scan=lambda *a: {1: ""}))
    assert result.children == (_adapter_child(),)
    assert "bus lock" in result.note


def test_a_bus_that_never_answers_times_out_with_a_note(tmp_path):
    bus = FakeBus({}, hang=True)
    result = layout(SERIAL, timeout_s=0.3, seams=_seams(tmp_path, moteus=bus.module()))
    assert result.children == (_adapter_child(),)
    assert "timed out" in result.note
    assert bus.closes == len(bus.opens) == 1


def test_a_timeout_after_some_boards_answered_keeps_them(tmp_path):
    bus = FakeBus({3: UUID_11}, hang=True)
    result = layout(SERIAL, scan_range=range(1, 10), timeout_s=0.2, seams=_seams(tmp_path, moteus=bus.module()))
    assert [child.path for child in result.children] == ["", "can3"]
    assert "timed out" in result.note


def test_a_fake_scan_timing_out_is_a_note(tmp_path):
    def slow(port, ids, timeout_s):
        raise TimeoutError

    result = layout(SERIAL, timeout_s=1.5, seams=_seams(tmp_path, scan=slow))
    assert result.children == (_adapter_child(),) and "timed out after 1.5 s" in result.note


def test_a_missing_adapter_is_a_note(tmp_path):
    empty = tmp_path / "empty"
    empty.mkdir()
    result = layout(SERIAL, seams=_seams(tmp_path, by_id_dir=empty, scan=lambda *a: {1: ""}))
    assert result.children == (_adapter_child(),) and "not plugged in" in result.note


def test_child_and_layout_json_round_trip(tmp_path):
    original = layout(SERIAL, seams=_seams(tmp_path, scan=lambda *a: {11: "abc"}))
    line = json.dumps(to_json(original))
    assert from_json(json.loads(line)) == original
    plain = json.loads(line)
    assert plain["children"][1] == {
        "path": "can11", "name": "CAN 11", "kind": "board", "via": "", "part": "driver_moteus.layout:board_part",
        "args_list": ["CAN 11"], "args": {"can_id": 11, "fdcanusb": SERIAL}, "hardware_id": "abc",
    }


def test_board_part_is_a_read_only_real_part_that_opens_nothing(monkeypatch):
    from driver_moteus.part import RealMoteusServoPart

    def refuse(*args, **kwargs):
        raise AssertionError("building the part opened the adapter")

    monkeypatch.setattr(moteus, "Fdcanusb", refuse)
    part = board_part("CAN 11", can_id=11, fdcanusb=SERIAL)
    assert isinstance(part, RealMoteusServoPart)
    assert part.read_only and part._can_id == 11 and part._config.fdcanusb == SERIAL


def test_every_child_part_resolves_and_builds_from_its_own_args(tmp_path):
    import importlib

    for child in layout(SERIAL, seams=_seams(tmp_path, scan=lambda *a: {11: ""})).children:
        module, _, attribute = child.part.partition(":")
        built = getattr(importlib.import_module(module), attribute)(*child.args_list, **child.args)
        assert built.name == child.args_list[0]


def test_cli_prints_one_json_line(tmp_path, capsys, monkeypatch):
    monkeypatch.setattr(layout_module, "Seams", lambda: _seams(tmp_path))
    assert layout_module.main([SERIAL, "--no-scan"]) == 0
    out = capsys.readouterr().out
    assert out.count("\n") == 1 and json.loads(out) == to_json(Layout((_adapter_child(),), "not scanned"))
