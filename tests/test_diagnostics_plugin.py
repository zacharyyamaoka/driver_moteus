"""The IO diagnostics plugin (``driver_moteus.diagnostics``) on fakes: no test opens a real port.

A fake bus answers real moteus query frames (built by the real ``moteus.Controller`` and judged by
the real frame-budget guard) the way moteus 1.0.0 treats a real fdcanusb (an owed reply is never
bounded; a second transport in one event loop is never read), a fake console answers ``conf get``
/ ``conf enumerate`` / ``tel`` lines, and a fake raw line answers ``can status`` with the two lines
the fdcanusbs printed on 2026-10-21. One test runs the REAL moteus transport, reader and Stream
end to end on a pseudo-terminal whose boards are the repo's firmware oracle. Every record is parsed
back with io-diagnostics' frozen contract (``contract/record.py``, loaded by path, dev-only) and
must come out identical and conformant.

    cd ~/driver_moteus
    env -u VIRTUAL_ENV uv run --group dev pytest -q tests/test_diagnostics_plugin.py
"""

from __future__ import annotations

import argparse
import asyncio
import fcntl
import importlib.util
import io
import json
import os
import struct
import subprocess
import sys
import threading
import tty as tty_settings
from collections import Counter, deque
from dataclasses import dataclass, field
from pathlib import Path
from types import SimpleNamespace

import pytest

moteus = pytest.importorskip("moteus")

# Lifted: the firmware oracle's console boards live in tests/lifted here (tests/ in bam_ws).
sys.path.insert(0, str(Path(__file__).resolve().parent / "lifted"))

import h3_w6r3_console as pty_console  # noqa: E402 - the firmware oracle's console boards
import serial  # noqa: E402 - pyserial, moteus's own dependency
from moteus.fdcanusb_device import _append_checksum as append_checksum  # noqa: E402
from moteus.fdcanusb_device import _strip_and_validate_checksum as strip_checksum  # noqa: E402

from driver_moteus import diagnostics  # noqa: E402

# Kept before the tripwire replaces them: only the pty test uses them, on its own pseudo-terminal.
REAL_FDCANUSB, REAL_STREAM, REAL_SERIAL = moteus.Fdcanusb, moteus.Stream, serial.Serial
# The real executor, driven on the fake bus with a fake command runner (the act tests).
REAL_EXECUTE = diagnostics.execute_action

# WHY overridable: a contract field an io-diagnostics lane adds (Reading.sources, 2026-12-10) is checked against that lane first
CONTRACT_PATH = Path(os.environ.get("IO_DIAGNOSTICS_CONTRACT", "/home/bam/io-diagnostics/contract/record.py"))
HOST_PLUGINS_PATH = Path("/home/bam/io-diagnostics/io_diagnostics/plugins.py")
PLUGIN_DECLARATION_PATH = Path("/home/bam/io-diagnostics/plugins.d/moteus_servo.toml")
SERIAL = "272813EF"
NOW = 1_792_000_000.0
# What the two adapters printed for `can status` after one query on 2026-10-21 (orchestrator's raw
# read).
HEALTHY_CAN_STATUS = "lec=2 dlec=0 err=0 warn=0 busoff=0 pexc=0 tdc=25"
NO_ACK_CAN_STATUS = "lec=2 dlec=7 err=1 warn=1 busoff=0 pexc=0 tdc=0"
FW_1_1_2 = bytes.fromhex("657b5c5d1fdca6ceddd066752c2ba26f3d0b3629")
FW_1_0_0 = bytes.fromhex("6f063a90a9" + "00" * 15)
HEALTHY_CONFIG = {
    "motor_position.rotor_to_output_ratio": "0.1",
    "servo.pid_position.kp": "1",
    "servo.pid_position.ki": "0",
    "servo.pid_position.kd": "0.1",
    "servo.max_current_A": "20",
    "motor_position.output.sign": "1",
    "servo.default_timeout_s": "0.1",
    "servo.timeout_mode": "15",
    "servo.max_voltage": "46",
    "servo.derate_temperature": "50",
    "servo.fault_temperature": "75",
}
READ_ONLY_CONSOLE = (
    "tel stop",
    "conf get ",
    "conf enumerate uuid",
    "tel schema ",
    "tel fmt ",
    "tel get ",
)


# =========================================================================== the frozen contract


@pytest.fixture(scope="module")
def contract():
    if not CONTRACT_PATH.exists():
        pytest.skip(
            "io-diagnostics' contract/record.py is not on this machine (a dev-only conformance "
            "check)"
        )
    spec = importlib.util.spec_from_file_location("io_diagnostics_contract_record", CONTRACT_PATH)
    module = importlib.util.module_from_spec(spec)
    # its dataclasses resolve postponed annotations through sys.modules
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def conform(contract, records):
    """Each record survives a JSON line, parses into its contract type, validates, and re-serializes
    identically."""

    parsed = []
    for record in records:
        data = json.loads(json.dumps(record, allow_nan=False))
        data.pop("icon", None)  # the host's display hint on an entity line; not a contract field
        assert data["schema"] == contract.SCHEMA
        obj = contract.from_dict(data)
        assert contract.validate(obj) == [], (data, contract.validate(obj))
        assert contract.to_dict(obj) == data, "not the contract's own to_dict shape"
        parsed.append(obj)
    return parsed


def by_kind(records, kind):
    return [record for record in records if record["record"] == kind]


def status_named(records, suffix):
    found = [record for record in by_kind(records, "status") if record["name"].endswith(suffix)]
    assert len(found) == 1, (suffix, [record["name"] for record in by_kind(records, "status")])
    return found[0]


def keys_of(record):
    return {pair["key"]: pair["value"] for pair in record.get("values", [])} | {
        item["key"]: item.get("value") for item in record.get("measurements", [])
    }


# =========================================================================== no real port, ever


@pytest.fixture(autouse=True)
def no_real_hardware(monkeypatch):
    """A real Fdcanusb, moteus's default transport, a raw serial port or a real action raises."""

    def tripwire(what):
        def refuse(*args, **kwargs):
            raise AssertionError(f"{what} would touch real hardware in a test")

        return refuse

    monkeypatch.setattr(moteus, "Fdcanusb", tripwire("moteus.Fdcanusb"))
    monkeypatch.setattr(moteus.fdcanusb, "Fdcanusb", tripwire("moteus.fdcanusb.Fdcanusb"))
    for owner in (moteus, sys.modules["moteus.moteus"], sys.modules["moteus.transport_factory"]):
        monkeypatch.setattr(
            owner, "get_singleton_transport", tripwire("get_singleton_transport"), raising=False
        )
    monkeypatch.setattr(diagnostics, "_open_pyserial", tripwire("serial.Serial"))
    monkeypatch.setattr(diagnostics, "_load_moteus", tripwire("the real moteus module"))
    monkeypatch.setattr(diagnostics, "execute_action", tripwire("a real action"))
    monkeypatch.setattr(diagnostics, "_run_command", tripwire("a real subprocess"))
    monkeypatch.setattr(diagnostics, "_spawn_detached", tripwire("a real detached window"))


@pytest.fixture(autouse=True)
def short_reply_bounds(monkeypatch):
    """The fake boards answer at once and an owed reply never comes (as on a real fdcanusb), so an
    absent id costs exactly one bound: short bounds keep the suite fast and prove the same thing."""

    monkeypatch.setattr(diagnostics, "SCAN_REPLY_BOUND_S", 0.005)
    monkeypatch.setattr(diagnostics, "QUERY_REPLY_BOUND_S", 0.01)


# =========================================================================== telemetry blobs
# (moteus.reader format)


def varuint(number: int) -> bytes:
    out = bytearray()
    while True:
        byte, number = number & 0x7F, number >> 7
        out.append(byte | (0x80 if number else 0))
        if not number:
            return bytes(out)


def text(value: str) -> bytes:
    return varuint(len(value)) + value.encode()


U8, U32, BOOL = varuint(4) + b"\x01", varuint(4) + b"\x04", varuint(2)


def fixed_array(size: int, element: bytes) -> bytes:
    return varuint(19) + varuint(size) + element


def object_schema(fields) -> bytes:
    out = varuint(16) + varuint(0)
    for name, kind in fields:
        out += varuint(0) + text(name) + varuint(0) + kind + b"\x00"
    return out + varuint(0) + text("") + varuint(0) + varuint(0) + b"\x00"  # the final field


SCHEMAS = {
    "git": object_schema([("hash", fixed_array(20, U8)), ("dirty", BOOL), ("timestamp", U32)]),
    # family / hwrev: what moteus_tool reads to tell the boards apart (moteus-c1 is family 2)
    "firmware": object_schema(
        [
            ("version", U32),
            ("serial_number", fixed_array(3, U32)),
            ("model", U32),
            ("family", U8),
            ("hwrev", U8),
        ]
    ),
}


def test_the_fake_telemetry_blobs_read_with_moteus_own_reader():
    schema = moteus.reader.Type.from_binary(io.BytesIO(SCHEMAS["git"]))
    value = schema.read(moteus.reader.Stream(io.BytesIO(FW_1_1_2 + b"\x00" + struct.pack("<I", 7))))
    assert bytes(value.hash) == FW_1_1_2 and value.dirty is False and value.timestamp == 7


# =========================================================================== the fake bus


@dataclass
class FakeBoard:
    can_id: int
    mode: int = 0
    fault: int = 0
    voltage: float = 36.5
    temperature: float = 31.0
    answers: bool = True
    drop_every: int = 0  # every n-th query to this board goes unanswered
    stops_answering_after: int | None = None  # answers its first n queries (1 = the scan's) only
    config: dict = field(default_factory=lambda: dict(HEALTHY_CONFIG))
    git_hash: bytes = FW_1_1_2
    uuid: bytes = bytes(range(16))
    family: int = 2  # moteus-c1
    hwrev: int = 0
    uuid_registers: bool = True  # firmware that answers the UUID registers (0x150-0x158)
    stray_after: str | None = None  # a conf key followed by one stray queued line (a shift)
    telemetry_running: bool = False  # tview left telemetry streaming into the console
    queries: int = 0
    log: list = field(default_factory=list)  # console lines and flushes, in order
    queue: deque = field(default_factory=deque)

    def __post_init__(self):
        if self.telemetry_running:
            self.queue.extend([("line", b"servo_stats 1 2 3"), ("line", b"servo_stats 4 5 6")])

    def console(self, data: bytes) -> None:
        line = data.decode().strip()
        self.log.append(line)
        words = line.split()
        if line == "tel stop":
            return
        if words[:2] == ["conf", "get"]:
            key = words[2]
            answer = (
                str(self.can_id)
                if key == "id.id"
                else self.config.get(key, f"ERR error reading '{key}'")
            )
            self.queue.append(("line", answer.encode()))
            if key == self.stray_after:
                self.queue.append(("line", b"0.37"))
            return
        if line == "conf enumerate uuid":
            self.queue.extend(
                ("line", f"uuid.uuid.{index} {octet}".encode())
                for index, octet in enumerate(self.uuid)
            )
            self.queue.append(("line", b"OK"))
            return
        if words[:2] == ["tel", "schema"]:
            self.queue.extend(
                [("line", f"schema {words[2]}".encode()), ("blob", SCHEMAS[words[2]])]
            )
            return
        if words[:2] == ["tel", "fmt"]:
            self.queue.append(("line", b"OK"))
            return
        if words[:2] == ["tel", "get"]:
            if words[2] == "git":
                blob = self.git_hash + b"\x00" + struct.pack("<I", 1785858541)
            else:
                blob = (
                    struct.pack("<I", 0x110)
                    + struct.pack("<III", 0x5A0036, 0x54305017, 0x2039334E)
                    + struct.pack("<I", 0)
                    + struct.pack("<BB", self.family, self.hwrev)
                )
            self.queue.extend([("line", f"emit {words[2]}".encode()), ("blob", blob)])
            return
        self.queue.append(("line", b"ERR unknown command"))

    async def next(self, kind: str) -> bytes:
        if not self.queue:
            # a real console read waits until the caller's timeout cancels it
            await asyncio.Event().wait()
        got_kind, payload = self.queue.popleft()
        if got_kind != kind:
            raise RuntimeError(f"expected a {kind}, the console had a {got_kind}")
        return payload


class FakeBus:
    """Boards on one CAN bus behind one fake adapter; counts every opening.

    Faithful to moteus 1.0.0 on a real fdcanusb in the two ways that broke the plugin once:
    a cycle that is owed a reply that never comes waits forever (only the caller's bound ends it,
    and it returns none of the replies that did arrive), and a second transport opened in the same
    event loop is never read (``AioSerial.close`` leaves its fd in the loop's selector)."""

    def __init__(self, boards, can_status_line=HEALTHY_CAN_STATUS):
        self.boards = {}
        # two boards on one id (a new board ships as CAN 1): they take turns winning the wire
        self.sharing: dict[int, list] = {}
        for board in boards:
            self.boards.setdefault(board.can_id, board)
            self.sharing.setdefault(board.can_id, []).append(board)
        self.turns = Counter()
        self.can_status_line = can_status_line
        self.open_error: Exception | None = None  # what opening the adapter raises, if anything
        self.opens: list[dict] = []
        self.closes = 0
        self.frames: list = []
        self.serial_opens = 0
        self.serial_writes: list[bytes] = []
        self.fail_on: tuple[int, int] | None = None  # (CAN id, n): its n-th query raises
        self.reply_delay_s = 0.0
        self._loops_opened_in: list = []
        bus = self

        class FakeStream:  # moteus.Stream's interface, answered by the board's console
            def __init__(self, controller, verbose=False, channel=1, **kwargs):
                self.controller = controller
                self.channel = channel
                self.board = bus.boards[controller.id]

            async def write_message(self, data):
                self.board.console(data)

            async def readline(self):
                return await self.board.next("line")

            async def read_binary_blob(self):
                return await self.board.next("blob")

            async def read_until_OK(self):
                lines = []
                while True:
                    line = await self.readline()
                    if line.startswith(b"OK"):
                        return b"".join(item + b"\n" for item in lines)
                    if line.startswith(b"ERR"):
                        raise moteus.CommandError(line.decode())
                    lines.append(line)

            async def command(self, data, allow_any_response=False):
                await self.write_message(data)
                return await (self.readline() if allow_any_response else self.read_until_OK())

            async def flush_read(self, timeout=0.2):
                self.board.queue.clear()
                self.board.log.append("<flush>")

        self.stream_class = FakeStream

    def answering_board(self, can_id):
        boards = self.sharing.get(can_id, [])
        if not boards:
            return None
        self.turns[can_id] += 1
        return boards[(self.turns[can_id] - 1) % len(boards)]

    def fdcanusb(self, path=None, **kwargs):
        if self.open_error is not None:
            raise self.open_error
        # moteus's AioSerial registers its reader on the RUNNING loop: no loop, no transport
        loop = asyncio.get_running_loop()
        deaf = any(opened is loop for opened in self._loops_opened_in)
        self._loops_opened_in.append(loop)
        self.opens.append({"path": path, "deaf": deaf, **kwargs})
        return FakeTransport(self, deaf=deaf)

    def open_serial(self, path):
        if self.open_error is not None:
            raise self.open_error
        self.serial_opens += 1
        return FakeSerial(self)

    def module(self):
        """The real moteus (Controller, Register, reader...) whose Fdcanusb and Stream are this
        bus's."""

        module = SimpleNamespace(
            **{name: getattr(moteus, name) for name in dir(moteus) if not name.startswith("__")}
        )
        module.Fdcanusb = self.fdcanusb
        module.Stream = self.stream_class
        return module


def is_uuid_query(frame) -> bool:
    """A read of the UUID registers, as the plugin's id check builds it with moteus's own
    Controller."""

    query = diagnostics._uuid_query(moteus.Controller(id=frame.destination), moteus)
    return bytes(frame.data) == bytes(query.data)


class FakeTransport:
    def __init__(self, bus, deaf=False):
        self.bus = bus
        self.deaf = deaf

    async def cycle(self, commands, *args, **kwargs):
        replies = []
        owed = self.deaf  # a deaf transport never even reads its OK
        for frame in commands:
            self.bus.frames.append(frame)
            if not getattr(frame, "reply_required", False):
                continue
            board = self.bus.answering_board(frame.destination)
            if board is None or not board.answers:
                owed = True
                continue
            board.queries += 1
            if self.bus.fail_on == (board.can_id, board.queries):
                raise RuntimeError("transaction failed after 1 retries")
            if (
                board.stops_answering_after is not None
                and board.queries > board.stops_answering_after
            ) or (board.drop_every and board.queries % board.drop_every == 0):
                owed = True
                continue
            if self.bus.reply_delay_s:
                await asyncio.sleep(self.bus.reply_delay_s)
            if is_uuid_query(frame):
                registers = (moteus.Register.UUID1, moteus.Register.UUID2)
                registers += (moteus.Register.UUID3, moteus.Register.UUID4)
                values = {}
                if board.uuid_registers:
                    values = dict(zip(registers, struct.unpack("<iiii", board.uuid), strict=True))
                    values[moteus.Register.UUID_MASK_CAPABLE] = 1
            else:
                values = {
                    moteus.Register.MODE: board.mode,
                    moteus.Register.FAULT: board.fault,
                    moteus.Register.VOLTAGE: board.voltage,
                    moteus.Register.TEMPERATURE: board.temperature,
                }
            replies.append(SimpleNamespace(id=board.can_id, values=values))
        if owed:
            # moteus 1.0.0 on a real fdcanusb: asyncio.gather over every reply, with no bound
            await asyncio.Event().wait()
        return replies

    async def read(self, channel=None):
        await asyncio.Event().wait()

    def close(self):
        self.bus.closes += 1


class FakeSerial:
    def __init__(self, bus):
        self.bus = bus
        self.lines: deque[bytes] = deque()

    def reset_input_buffer(self):
        self.lines.clear()

    def write(self, data):
        self.bus.serial_writes.append(data)
        if data == b"can status\n" and self.bus.can_status_line is not None:
            # a late frame first, as on the rig: the reader must skip it
            self.lines.extend(
                [b"rcv 100 2100002F01 e B F\r\n", f"{self.bus.can_status_line}\r\n".encode()]
            )

    def readline(self):
        return self.lines.popleft() if self.lines else b""

    def close(self):
        pass


# =========================================================================== a fake machine: by-id,
# sysfs, caches


@pytest.fixture
def rig(tmp_path):
    dev = tmp_path / "dev"
    by_id = dev / "serial" / "by-id"
    by_id.mkdir(parents=True)
    tty = dev / "ttyACM0"
    tty.write_text("")
    (by_id / f"usb-mjbots_fdcanusb_{SERIAL}-if00").symlink_to(tty)
    sys_root = tmp_path / "sys"
    device_dir = sys_root / "devices" / "pci0000:00" / "usb1" / "1-3"
    interface = device_dir / "1-3:1.0"
    interface.mkdir(parents=True)
    for name, value in {
        "idVendor": "0483",
        "idProduct": "5740",
        "manufacturer": "mjbots",
        "product": "fdcanusb",
        "serial": SERIAL,
        "bcdDevice": "0100",
        "speed": "12",
    }.items():
        (device_dir / name).write_text(value + "\n")
    tty_class = sys_root / "class" / "tty" / "ttyACM0"
    tty_class.mkdir(parents=True)
    (tty_class / "device").symlink_to(interface)
    (tty_class / "dev").write_text("166:0\n")
    (interface / "tty" / "ttyACM0").mkdir(parents=True)
    # the rack PC's udev setup, as read 2026-10-22: mjbots' rule and the database record it made
    udev_rules = tmp_path / "udev" / "rules.d"
    udev_rules.mkdir(parents=True)
    (udev_rules / "70-fdcanusb.rules").write_text(
        "# A udev rule to create a /dev/fdcanusb symlink.\n" + diagnostics.UDEV_RULE
    )
    udev_data = tmp_path / "udev" / "data"
    udev_data.mkdir()
    (udev_data / "c166:0").write_text("E:ID_SERIAL_SHORT=272813EF\nE:ID_MM_DEVICE_IGNORE=1\n")
    usb_devices = sys_root / "bus" / "usb" / "devices"
    usb_devices.mkdir(parents=True)
    (usb_devices / "1-3").symlink_to(device_dir)
    for version, prefix in (("1.1.2", "657b5c5d1f"), ("1.0.0", "6f063a90a9")):
        release = tmp_path / "fw" / "releases" / f"firmware_v{version}"
        release.mkdir(parents=True)
        (release / f"moteus-fw-{version}+g{prefix}.elf").write_bytes(b"")
    inventory = tmp_path / "inventory"
    inventory.mkdir()
    board = {"motor_position.rotor_to_output_ratio": "75", "mode": 0, "fault": 0, "voltage": 36.5}
    (inventory / "2026-10-22T01:21:41Z.json").write_text(
        json.dumps(
            {
                "stamp": "2026-10-22T01:21:41Z",
                "adapters": {SERIAL: {"1": board, "14": board, "15": board}},
            }
        )
    )
    (inventory / "2026-10-22T01:34:00Z.json").write_text(
        json.dumps(  # newer, but the port was busy
            {
                "stamp": "2026-10-22T01:34:00Z",
                "adapters": {SERIAL: {"skipped": "busy ['640623 tview']"}},
            }
        )
    )
    (inventory / "latest.json").write_text("{}")
    # the actions' tools: present and executable, never run (the command runner is a fake)
    tools = tmp_path / "bin"
    tools.mkdir()
    for name in ("moteus_tool", "tview"):
        (tools / name).write_text("#!/bin/false\n")
        (tools / name).chmod(0o755)
    updater = tmp_path / "update_moteus_firmware.py"
    updater.write_text("raise SystemExit('never run in a test')\n")
    return SimpleNamespace(
        moteus_tool=str(tools / "moteus_tool"),
        tview=str(tools / "tview"),
        firmware_updater=updater,
        config_dir=tmp_path / "moteus-config",
        by_id_glob=str(by_id / "*fdcanusb*"),
        sysfs_root=sys_root,
        firmware_cache=tmp_path / "fw",
        inventory=inventory,
        bus_lock=tmp_path / "rack" / "bus.lock",
        by_id=str(by_id / f"usb-mjbots_fdcanusb_{SERIAL}-if00"),
        udev_rules=udev_rules,
        udev_data=udev_data,
        tmp=tmp_path,
    )


def options_for(rig, **overrides):
    fields = dict(
        firmware_cache=rig.firmware_cache,
        bus_lock=rig.bus_lock,
        inventory=rig.inventory,
        queries=20,
        timeout_s=10.0,
        expected_period_s=300.0,
        moteus_tool=rig.moteus_tool,
        firmware_updater=rig.firmware_updater,
        config_dir=rig.config_dir,
    )
    fields.update(overrides)
    return diagnostics.DiagnoseOptions(**fields)


def seams_for(rig, bus, holders=(), **overrides):
    fields = dict(
        moteus=bus.module(),
        port_holders=lambda port: list(holders),
        open_serial=bus.open_serial,
        by_id_glob=rig.by_id_glob,
        sysfs_root=rig.sysfs_root,
        clock=lambda: NOW,
        udev_rules_dirs=(rig.udev_rules,),
        udev_data_dir=rig.udev_data,
        access=lambda path: True,
        moteus_version=lambda: "1.0.0",
    )
    fields.update(overrides)
    return diagnostics.Seams(**fields)


def healthy_bus(board_overrides=None):
    boards = [FakeBoard(1), FakeBoard(14), FakeBoard(15)]
    for board in boards:
        for name, value in (board_overrides or {}).get(board.can_id, {}).items():
            setattr(board, name, value)
    return FakeBus(boards)


def assert_read_only(bus):
    """Query frames only on CAN (the default query, or the id check's UUID-register read), and
    nothing on any console but reads."""

    for frame in bus.frames:
        query = moteus.Controller(id=frame.destination).make_query()
        assert bytes(frame.data) == bytes(query.data) or is_uuid_query(frame), (
            f"CAN {frame.destination}: a frame that is not a query"
        )
    for board in bus.boards.values():
        for line in board.log:
            assert line == "<flush>" or line.startswith(READ_ONLY_CONSOLE), (
                f"CAN {board.can_id} was sent {line!r}"
            )


def lock_is_free(lock_path):
    with open(lock_path, "a") as handle:
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return False
        fcntl.flock(handle, fcntl.LOCK_UN)
        return True


# =========================================================================== describe


#  name, danger, scope: the frozen vocabulary's moteus column (actions-vocabulary-v0.1.md)
VOCABULARY = {
    "check_comms": ("query", "device"),
    "check_firmware": ("query", "device"),
    "update_firmware": ("changes", "node"),
    "calibrate": ("moves", "node"),
    "update_config": ("changes", "node"),
    "clear_faults": ("changes", "node"),
    "reboot": ("interrupts", "node"),
    "stop_all": ("interrupts", "device"),
    "set_id": ("changes", "node"),
    "open_console": ("interrupts", "device"),
}


def test_describe_registers_the_standard_actions_under_the_hosts_labels(contract):
    described = diagnostics.describe()
    assert described["name"] == "moteus_servo" and described["schema"] == contract.SCHEMA
    assert described["matches"] == ["usb:0483:5740", "by-id:*fdcanusb*"]
    actions = {action.name: action for action in conform(contract, described["actions"])}
    assert set(actions) == set(VOCABULARY)
    for name, (danger, scope) in VOCABULARY.items():
        action = actions[name]
        assert action.title == contract.STANDARD_ACTIONS[name], name  # same name, same label
        assert (action.danger, action.scope) == (danger, scope), name
        assert action.kind == ("touches" if danger == "query" else "changes"), name
        checks = [check for check, _text in action.preconditions]
        assert checks[:2] == ["port_free", "bus_lock_free"], name
    assert "board_answers" in [check for check, _ in actions["clear_faults"].preconditions]
    calibrate = actions["calibrate"]
    assert "joint_free" in [check for check, _ in calibrate.preconditions]
    assert "free to spin" in calibrate.confirm and "no hard stop in reach" in calibrate.confirm
    assert "joints under gravity fall" in actions["stop_all"].confirm.lower()
    set_id = actions["set_id"]
    assert [check for check, _ in set_id.preconditions][2:] == ["source_id_unique", "new_id_free"]
    assert "new board ships as CAN 1" in set_id.description and "alone" in set_id.description
    assert "tview" in actions["open_console"].description  # the label is generic, the tool named
    assert described["expected"] == []


def test_describe_lists_every_adapter_the_rack_inventory_has_seen_as_expected(tmp_path):
    inventory = tmp_path / "inventory"
    inventory.mkdir()
    snapshots = {
        "2026-10-22T01:18:35Z": {"272813EF": {"1": {"mode": 0}}, "28B3A25D": {}},
        "2026-10-22T01:21:41Z": {"272813EF": {"skipped": "busy ['640623 tview']"}},
    }
    for stamp, adapters in snapshots.items():
        (inventory / f"{stamp}.json").write_text(json.dumps({"stamp": stamp, "adapters": adapters}))
    (inventory / "latest.json").write_text(
        json.dumps({"stamp": "2026-10-23T00:49:20Z", "adapters": {"272813EF": {}}})
    )
    (inventory / "broken.json").write_text("{not json")
    expected = diagnostics.describe(inventory)["expected"]
    assert expected == [
        {
            "hardware_id": "usb:0483:5740:272813EF",
            "name": "fdcanusb 272813EF",
            "last_seen": "2026-10-23T00:49:20Z",
            "source": f"rack inventory {inventory}",
        },
        {
            "hardware_id": "usb:0483:5740:28B3A25D",
            "name": "fdcanusb 28B3A25D",
            "last_seen": "2026-10-22T01:18:35Z",
            "source": f"rack inventory {inventory}",
        },
    ]
    assert diagnostics.describe(tmp_path / "absent")["expected"] == []


def test_describe_runs_as_a_module_and_prints_one_json_line():
    environment = {key: value for key, value in os.environ.items() if key != "VIRTUAL_ENV"}
    completed = subprocess.run(
        [sys.executable, "-m", "driver_moteus.diagnostics", "describe"],
        capture_output=True,
        text=True,
        timeout=60,
        env=environment,
        check=True,
    )
    lines = completed.stdout.splitlines()
    assert len(lines) == 1 and json.loads(lines[0]) == diagnostics.describe()


def test_describe_matches_speak_the_hosts_vocabulary_and_are_claimed_in_robot_driver_toml():
    """Dev-only: the host's match kinds are read out of io-diagnostics' plugins.py SOURCE (never
    imported; the driver must not depend on the host) and its plugins.d entry is read as TOML.

    WHY: describe once said ``{"by_id": ...}`` while the host only knows ``by-id:<glob>`` and the
    toml said ``by-id:*fdcanusb*``; nothing failed because the host's describe is informational
    today, so this pins the two spellings together before it is not."""
    import ast

    tomllib = pytest.importorskip("tomllib")
    if not (HOST_PLUGINS_PATH.exists() and PLUGIN_DECLARATION_PATH.exists()):
        pytest.skip("io-diagnostics is not on this machine (a dev-only conformance check)")
    host_source = ast.parse(HOST_PLUGINS_PATH.read_text())
    match_kinds = next(
        ast.literal_eval(node.value)
        for node in host_source.body
        if isinstance(node, ast.Assign)
        and any(getattr(target, "id", None) == "MATCH_KINDS" for target in node.targets)
    )
    matches = diagnostics.describe()["matches"]
    for match in matches:
        # the host's parse_match on the string form: "<kind>:<pattern>", kind in MATCH_KINDS
        kind, separator, pattern = match.partition(":")
        assert separator and pattern.strip(), match
        assert kind in match_kinds, f"{match!r}: kind {kind!r} is not one of {match_kinds}"
    declared = tomllib.loads(PLUGIN_DECLARATION_PATH.read_text())
    assert declared["name"] == diagnostics.PLUGIN_NAME
    # WHY (io-monitor e2f2fba, PEP 0016, 2026-12-11): the host no longer lists matches in plugins.d; it reads this repo's
    # robot-driver.toml [[driver.match]] through the driver registry (io-monitor plugins.registry_matches, USB keys only). So
    # the declaration names this driver and lists nothing, and every USB id describe offers is one robot-driver.toml claims.
    assert "matches" not in declared, "plugins.d lists matches again: the registry is the one source (io-monitor PEP 0016)"
    assert declared.get("registry") == "driver_moteus"
    driver_toml = tomllib.loads((Path(__file__).resolve().parents[1] / "robot-driver.toml").read_text())
    (driver,) = [row for row in driver_toml["driver"] if row["name"] == "driver_moteus"]
    claimed = {":".join(match["key"].split(":")[:3]) for match in driver.get("match", []) if match["key"].startswith("usb:")}
    offered = {match for match in matches if match.startswith("usb:")}
    assert offered and offered <= claimed, f"describe offers {sorted(offered)}, robot-driver.toml claims {sorted(claimed)}"


# =========================================================================== diagnose


def test_a_healthy_bus_reports_every_entity_quiet_and_reads_config_and_identity(rig, contract):
    bus = healthy_bus()
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    parsed = conform(contract, records)

    entities = {record["path"]: record for record in by_kind(records, "entity")}
    root, can = f"fdcanusb-{SERIAL}", f"fdcanusb-{SERIAL}/can"
    assert set(entities) == {root, can, f"{can}/1", f"{can}/14", f"{can}/15"}
    assert [entities[path]["icon"] for path in (root, can, f"{can}/15")] == [
        "adapter",
        "bus",
        "servo",
    ]
    assert entities[root]["hardware_id"] == f"usb:0483:5740:{SERIAL}"
    assert entities[root]["identity"] == {
        "manufacturer": "mjbots",
        "model": "fdcanusb",
        "serial_number": SERIAL,
        "model_id": "mjbots-fdcanusb",
    }
    # every fake board reports family 2: moteus-c1, from its own firmware telemetry
    assert entities[f"{can}/15"]["identity"]["model_id"] == "mjbots-moteus-c1"
    assert entities[f"{can}/15"]["identity"]["hw_version"] == "family 2 hwrev 0"
    assert entities[can]["part_of"] == root and "hardware_id" not in entities[can]
    assert entities[f"{can}/15"]["via"] == can
    assert entities[f"{can}/15"]["hardware_id"] == "moteus:00010203-0405-0607-0809-0a0b0c0d0e0f"
    assert entities[f"{can}/15"]["identity"]["sw_version"] == "1.1.2"

    statuses = by_kind(records, "status")
    assert {record["level"] for record in statuses} == {"ok"}, [
        (r["name"], r["level"], r.get("message")) for r in statuses
    ]
    bus_status = status_named(records, ": CAN bus")
    values = keys_of(bus_status)
    assert values["answering_ids"] == "1, 14, 15" and values["can_state"] == "error-active"
    assert values["error_passive"] is False and values["tdc"] == 25 and values["query_cycles"] == 20
    assert all(
        record["expected_period_s"] == 300.0 and record["stamp"] == NOW for record in statuses
    )
    config = keys_of(status_named(records, "CAN 15: config"))
    assert (
        config["rotor_to_output_ratio"] == 0.1
        and config["output_sign"] == 1
        and config["timeout_mode"] == 15
    )
    servo = status_named(records, "CAN 15: servo")
    assert keys_of(servo)["voltage"] == 36.5 and keys_of(servo)["reply_loss"] == 0.0
    temperature = next(item for item in servo["measurements"] if item["key"] == "temperature")
    # from the board's own config
    assert (temperature["warn_high"], temperature["error_high"]) == (
        50.0,
        75.0,
    )
    assert status_named(records, "CAN 15: firmware")["message"] == "firmware 1.1.2 (latest)"
    identity_check = status_named(records, "CAN 15: id")
    assert identity_check["message"].startswith("one board answers CAN 15 (UUID 00010203, 5/5")
    setup = keys_of(status_named(records, ": setup"))
    assert setup["udev_rule"].startswith("present: ") and setup["moteus"].startswith("moteus 1.0")
    assert setup["modemmanager"] == "ignores it (ID_MM_DEVICE_IGNORE=1)"
    assert not any("what_to_check" in keys_of(record) for record in statuses), "quiet when ok"

    assert_read_only(bus)
    assert bus.serial_writes == [b"can status\n"]
    # ONE transport for scan, reply loss, config + identity (a second in the same loop is deaf)
    assert len(bus.opens) == bus.closes == 1 and not bus.opens[0]["deaf"]
    assert lock_is_free(rig.bus_lock), "the rack bus lock is released after the check"

    summary = contract.summarize(
        [p for p in parsed if isinstance(p, contract.Entity)],
        [p for p in parsed if isinstance(p, contract.DiagnosticStatus)],
        NOW,
    )
    assert summary[root].level == "ok" and summary[root].rollup.level == "ok"


def test_a_board_in_fault_33_is_its_own_error_and_the_bus_stays_ok(rig, contract):
    bus = healthy_bus({15: {"mode": 1, "fault": 33}})
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    parsed = conform(contract, records)
    servo = status_named(records, "CAN 15: servo")
    assert (servo["level"], servo["code"]) == ("error", "MoteusFault.33")
    assert "kMotorDriverFault" in servo["message"] and "motor driver" in servo["message"]
    assert (
        keys_of(servo)["fault"] == "33 kMotorDriverFault" and keys_of(servo)["mode"] == "fault (1)"
    )
    assert status_named(records, ": CAN bus")["level"] == "ok"
    assert status_named(records, "CAN 14: servo")["level"] == "ok"
    summary = contract.summarize(
        [p for p in parsed if isinstance(p, contract.Entity)],
        [p for p in parsed if isinstance(p, contract.DiagnosticStatus)],
        NOW,
    )
    root = summary[f"fdcanusb-{SERIAL}"]
    assert root.level == "ok" and root.rollup.level == "error"
    assert root.rollup.origin == f"fdcanusb-{SERIAL}/can/15"
    assert_read_only(bus)


def test_a_dead_bus_is_one_error_with_no_ack_and_its_expected_boards_collapse_under_it(
    rig, contract
):
    bus = FakeBus(
        [FakeBoard(1, answers=False), FakeBoard(14, answers=False), FakeBoard(15, answers=False)],
        can_status_line=NO_ACK_CAN_STATUS,
    )
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    parsed = conform(contract, records)
    bus_status = status_named(records, ": CAN bus")
    assert (bus_status["level"], bus_status["code"]) == ("error", "CanErrorPassiveNoAck")
    assert "nobody ACKs" in bus_status["message"]
    values = keys_of(bus_status)
    assert (
        values["error_passive"] is True and values["error_warning"] is True and values["tdc"] == 0
    )
    assert values["answering_ids"] == "none" and values["expected_ids"] == "1, 14, 15"
    for can_id in (1, 14, 15):
        servo = status_named(records, f"CAN {can_id}: servo")
        assert (servo["level"], servo["code"]) == ("error", "BoardNotAnswering")
        # the newest snapshot that read this adapter
        assert "2026-10-22T01:21:41Z" in servo["message"]
        assert keys_of(servo)["last_known_voltage"] == 36.5
    assert status_named(records, ": usb")["level"] == "ok"  # the adapter itself is fine
    # a dead bus costs the scan plus a few re-asks per silent board, never 20 full cycles each
    low, high = diagnostics.SCAN_RANGE
    assert len(bus.frames) == (high - low + 1) + 3 * diagnostics.SILENT_BOARD_QUERIES
    summary = contract.summarize(
        [p for p in parsed if isinstance(p, contract.Entity)],
        [p for p in parsed if isinstance(p, contract.DiagnosticStatus)],
        NOW,
    )
    root = summary[f"fdcanusb-{SERIAL}"]
    assert root.level == "ok" and root.rollup.level == "error"
    assert root.rollup.origin == f"fdcanusb-{SERIAL}/can" and dict(root.rollup.counts) == {
        "error": 1
    }
    assert len(root.rollup.knock_on) == 3, "one dead bus is one cause, not four"
    assert_read_only(bus)


@pytest.mark.parametrize("holders", [["640623 tview"]])
def test_a_held_port_is_a_blocked_status_and_nothing_is_opened(rig, contract, holders):
    bus = healthy_bus()
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus, holders=holders))
    conform(contract, records)
    bus_status = status_named(records, ": CAN bus")
    assert (bus_status["level"], bus_status["code"]) == ("unknown", "PortBusy")
    assert bus_status["message"] == "blocked: port held by 640623 tview"
    assert keys_of(status_named(records, ": usb"))["port_holders"] == "640623 tview"
    for can_id in (1, 14, 15):  # the boards the rack inventory last saw here, with what it read
        servo = status_named(records, f"CAN {can_id}: servo")
        assert (servo["level"], servo["code"]) == ("unknown", "PortBusy")
        voltage = next(
            item for item in servo["measurements"] if item["key"] == "last_known_voltage"
        )
        assert voltage["stamp"] == 1792632101.0  # 2026-10-22T01:21:41Z, read as UTC
    assert bus.opens == [] and bus.serial_opens == 0 and bus.frames == []
    assert not rig.bus_lock.exists(), (
        "a held port is refused before the rack bus lock is even touched"
    )


def test_a_held_rack_bus_lock_blocks_the_check(rig, contract):
    bus = healthy_bus()
    rig.bus_lock.parent.mkdir(parents=True)
    with open(rig.bus_lock, "w") as experiment:
        fcntl.flock(experiment, fcntl.LOCK_EX | fcntl.LOCK_NB)  # an experiment holds the bus
        records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    conform(contract, records)
    bus_status = status_named(records, ": CAN bus")
    assert (bus_status["level"], bus_status["code"]) == ("unknown", "BusLockHeld")
    assert bus_status["message"].startswith("blocked: rack bus lock held by")
    assert str(os.getpid()) in bus_status["message"]  # the holder is named from /proc/locks
    assert bus.opens == [] and bus.serial_opens == 0


@pytest.mark.parametrize(
    "stray_after, why",
    [
        # the shift lands the 20 A current in the sign: no sign is 20, and kd had already taken a
        # shifted 0.37
        (
            "servo.pid_position.ki",
            "motor_position.output.sign answered 20, which that key cannot hold",
        ),
        # every shifted answer happens to fit its key; the closing id.id read catches it
        ("servo.fault_temperature", "did not answer 14 after the reads"),
    ],
)
def test_a_shifted_conf_answer_discards_the_whole_config(rig, contract, stray_after, why):
    bus = healthy_bus({14: {"stray_after": stray_after}})
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    conform(contract, records)
    config = status_named(records, "CAN 14: config")
    assert (config["level"], config["code"]) == ("unknown", "ConfigReadMisaligned")
    assert why in config["message"], config["message"]
    assert "measurements" not in config and "values" not in config, (
        "a shifted value must never be shown"
    )
    # the other boards are read normally
    assert status_named(records, "CAN 15: config")["level"] == "ok"
    assert status_named(records, "CAN 14: servo")["level"] == "ok"
    assert_read_only(bus)


def test_a_key_the_board_refuses_is_shown_as_unread_and_the_rest_are_kept(rig, contract):
    config = dict(HEALTHY_CONFIG)
    del config["servo.pid_position.kd"]  # a key every firmware has: refusing it is not a firmware fact
    bus = healthy_bus({1: {"config": config}})
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    conform(contract, records)
    status = status_named(records, "CAN 1: config")
    assert (status["level"], status["code"]) == ("unknown", "ConfigUnread")
    values = keys_of(status)
    assert values["kd"].startswith("unread (ERR") and values["rotor_to_output_ratio"] == 0.1


def test_firmware_1_1_2_without_derate_temperature_reads_ok_and_derates_from_the_margin(rig, contract):
    """The rack's boards (fw 1.1.2, 2026-10-22) refuse servo.derate_temperature; they have temperature_margin."""

    config = dict(HEALTHY_CONFIG)
    del config["servo.derate_temperature"]
    config |= {"servo.temperature_margin": "20", "servo.fault_temperature": "80"}
    bus = healthy_bus({1: {"config": config}})
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    conform(contract, records)
    status = status_named(records, "CAN 1: config")
    assert status["level"] == "ok", status
    assert keys_of(status)["derate_temperature"].startswith("not on this firmware")
    servo = status_named(records, "CAN 1: servo")
    temperature = next(item for item in servo["measurements"] if item["key"] == "temperature")
    assert (temperature["warn_high"], temperature["error_high"]) == (60.0, 80.0)


def test_an_adapter_whose_frames_never_reach_the_bus_says_so_not_acked(rig, contract):
    """28B3A25D, 2026-10-22: no reply, error-active, and dlec 7 = no transfer and no error: nothing was sent."""

    bus = FakeBus([], can_status_line="lec=7 dlec=7 err=0 warn=0 busoff=0 pexc=0 tdc=0")
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    conform(contract, records)
    status = status_named(records, ": CAN bus")
    assert (status["level"], status["code"]) == ("error", "FramesNotSent")
    assert "never reached the bus" in status["message"] and "ACKed" not in status["message"]
    assert checklist(status)[0].startswith("1. Unplug the CAN cable at the board end")


def test_telemetry_left_running_by_tview_is_stopped_and_flushed_before_the_first_read(
    rig, contract
):
    bus = healthy_bus({15: {"telemetry_running": True}})
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    conform(contract, records)
    assert bus.boards[15].log[:3] == ["tel stop", "<flush>", "conf get id.id"]
    assert status_named(records, "CAN 15: config")["level"] == "ok"


def test_reply_loss_on_one_board_is_that_boards_warning_not_the_bus(rig, contract):
    bus = healthy_bus({14: {"drop_every": 4}})
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    conform(contract, records)
    servo = status_named(records, "CAN 14: servo")
    assert (servo["level"], servo["code"]) == ("warn", "ReplyLoss")
    assert keys_of(servo)["reply_loss"] > 0
    assert status_named(records, ": CAN bus")["level"] == "ok"


def test_one_board_alone_losing_a_reply_is_its_warning_not_the_shared_wire(rig, contract):
    bus = FakeBus([FakeBoard(1, drop_every=4)])
    records = diagnostics.diagnose(
        SERIAL, options_for(rig, inventory=None, expect_ids=(1,)), seams_for(rig, bus)
    )
    conform(contract, records)
    assert status_named(records, "CAN 1: servo")["code"] == "ReplyLoss"
    bus_status = status_named(records, ": CAN bus")
    assert bus_status["level"] == "ok", bus_status["message"]
    assert keys_of(bus_status)["multi_miss_cycles"] == 0


def test_a_check_that_fails_after_the_scan_is_never_green(rig, contract):
    """The scan finished; the reply-loss stage raised (moteus's "transaction failed"). Nothing that
    stage or the config stage would have measured may read ok."""

    bus = healthy_bus({15: {"mode": 1, "fault": 33}})
    bus.fail_on = (14, 2)  # CAN 14's first query after the scan
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    conform(contract, records)

    bus_status = status_named(records, ": CAN bus")
    assert (bus_status["level"], bus_status["code"]) == ("unknown", "CheckFailed")
    assert "during the reply loss" in bus_status["message"]
    values = keys_of(bus_status)
    assert values["error"] == "RuntimeError: transaction failed after 1 retries"
    assert values["interrupted_in"] == "reply loss" and values["stages_done"] == "scan"
    assert values["answering_ids"] == "1, 14, 15", "what the scan measured is kept"

    for can_id in (1, 14):
        servo = status_named(records, f"CAN {can_id}: servo")
        assert (servo["level"], servo["code"]) == ("unknown", "CheckFailed"), servo
        assert "answered the id scan" in servo["message"]
    # a latched hard fault the board reported in the scan is still its own evidence
    assert status_named(records, "CAN 15: servo")["code"] == "MoteusFault.33"
    for can_id in (1, 14, 15):
        config = status_named(records, f"CAN {can_id}: config")
        assert (config["level"], config["code"]) == ("unknown", "ConfigUnread")
        assert "failed (RuntimeError" in config["message"]
        assert "before this board's config was read" in config["message"]
        assert status_named(records, f"CAN {can_id}: firmware")["level"] == "unknown"
    assert [record["name"] for record in by_kind(records, "status") if record["level"] == "ok"] == [
        f"fdcanusb {SERIAL}: usb",
        f"fdcanusb {SERIAL}: setup",
    ], "only the adapter's own USB presence and the machine's setup are measured ok"
    for can_id in (1, 14, 15):
        assert status_named(records, f"CAN {can_id}: id")["code"] == "IdCheckUnavailable"
    assert bus.serial_writes == [b"can status\n"], "the adapter's can status is still read"
    assert len(bus.opens) == bus.closes == 1
    assert lock_is_free(rig.bus_lock)


def test_a_check_that_runs_out_of_time_mid_reply_loss_keeps_what_it_measured(
    rig, contract, monkeypatch
):
    monkeypatch.setattr(diagnostics, "QUERY_REPLY_BOUND_S", 0.1)
    # CAN 14 answers the scan, then never again: every cycle waits out its bound
    bus = healthy_bus({14: {"stops_answering_after": 1}, 15: {"mode": 1, "fault": 33}})
    records = diagnostics.diagnose(SERIAL, options_for(rig, timeout_s=0.8), seams_for(rig, bus))
    conform(contract, records)

    bus_status = status_named(records, ": CAN bus")
    assert (bus_status["level"], bus_status["code"]) == ("unknown", "CheckTimedOut")
    assert "ran out of time during the reply loss" in bus_status["message"]
    assert 0 < keys_of(bus_status)["query_cycles"] < 20, "the cycles that did run are shown"
    one = status_named(records, "CAN 1: servo")
    assert (one["level"], one["code"]) == ("unknown", "CheckTimedOut")
    assert 0 < keys_of(one)["queries"] < 20 and keys_of(one)["replies"] == keys_of(one)["queries"]
    assert status_named(records, "CAN 14: servo")["code"] == "CheckTimedOut"
    assert status_named(records, "CAN 15: servo")["code"] == "MoteusFault.33"
    assert "ran out of time" in status_named(records, "CAN 1: config")["message"]
    assert len(bus.opens) == bus.closes == 1, "the transport is closed when the budget runs out"
    assert lock_is_free(rig.bus_lock)


def test_old_firmware_reports_update_available_with_both_versions(rig, contract):
    bus = healthy_bus({1: {"git_hash": FW_1_0_0}})
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    conform(contract, records)
    firmware = status_named(records, "CAN 1: firmware")
    assert (firmware["level"], firmware["code"]) == ("warn", "UpdateAvailable")
    assert (
        keys_of(firmware)["installed_version"] == "1.0.0"
        and keys_of(firmware)["latest_version"] == "1.1.2"
    )


def test_a_passive_run_never_touches_the_bus(rig, contract):
    bus = healthy_bus()
    records = diagnostics.diagnose(SERIAL, options_for(rig, passive=True), seams_for(rig, bus))
    conform(contract, records)
    assert status_named(records, ": CAN bus")["code"] == "PassiveOnly"
    assert bus.opens == [] and bus.serial_opens == 0 and not rig.bus_lock.exists()
    held = diagnostics.diagnose(
        SERIAL, options_for(rig, passive=True), seams_for(rig, bus, holders=["640623 tview"])
    )
    # /proc is passive: still shown
    assert keys_of(status_named(held, ": usb"))["port_holders"] == "640623 tview"


def test_an_expected_board_outside_the_scan_range_is_asked_by_name(rig, contract):
    bus = FakeBus([FakeBoard(1), FakeBoard(40)])
    records = diagnostics.diagnose(
        SERIAL, options_for(rig, inventory=None, expect_ids=(1, 40)), seams_for(rig, bus)
    )
    conform(contract, records)
    servo = status_named(records, "CAN 40: servo")
    assert servo["level"] == "ok" and keys_of(servo)["queries"] == diagnostics.SILENT_BOARD_QUERIES
    assert status_named(records, "CAN 40: config")["level"] == "ok"
    assert max(frame.destination for frame in bus.frames) == 40, (
        "the periodic scan itself stays at 1-32"
    )


def test_an_adapter_that_is_not_attached_is_reported_not_raised(rig, contract):
    records = diagnostics.diagnose(
        "usb:0483:5740:DEADBEEF", options_for(rig), seams_for(rig, healthy_bus())
    )
    conform(contract, records)
    assert [record["record"] for record in records] == ["entity", "status"]
    assert records[1]["code"] == "AdapterNotFound" and records[1]["path"] == "fdcanusb-DEADBEEF"


def test_the_device_can_be_named_by_serial_by_id_usb_id_or_usb_port(rig):
    for device in (SERIAL, SERIAL.lower(), rig.by_id, f"usb:0483:5740:{SERIAL}", "1-3", "usb-1-3"):
        adapter = diagnostics.resolve_adapter(
            device, by_id_glob=rig.by_id_glob, sysfs_root=rig.sysfs_root
        )
        assert (adapter.serial, adapter.by_id, adapter.tty, adapter.usb_port) == (
            SERIAL,
            rig.by_id,
            "/dev/ttyACM0",
            "1-3",
        ), device
        assert adapter.usb["speed"] == "12" and adapter.usb["bcdDevice"] == "0100"


def test_an_unfamiliar_device_id_is_resolved_through_the_hosts_skeleton_dict(rig):
    seams = seams_for(
        rig, healthy_bus(), skeleton={"bus": "usb", "id": "host-chose-this", "serial": SERIAL}
    )
    assert diagnostics.resolve("host-chose-this", seams).by_id == rig.by_id
    seams = seams_for(
        rig, healthy_bus(), skeleton={"id": "x", "functions": [{"attrs": {"by_id": [rig.by_id]}}]}
    )
    assert diagnostics.resolve("x", seams).by_id == rig.by_id


def test_the_host_path_roots_the_children(rig, contract):
    records = diagnostics.diagnose(
        SERIAL, options_for(rig, path_root="host/usb-1-3"), seams_for(rig, healthy_bus())
    )
    conform(contract, records)
    paths = {record["path"] for record in by_kind(records, "entity")}
    assert paths == {
        "host/usb-1-3",
        "host/usb-1-3/can",
        "host/usb-1-3/can/1",
        "host/usb-1-3/can/14",
        "host/usb-1-3/can/15",
    }


def test_the_two_real_can_status_lines_parse():
    assert diagnostics.parse_can_status(NO_ACK_CAN_STATUS) == {
        "lec": 2,
        "dlec": 7,
        "err": 1,
        "warn": 1,
        "busoff": 0,
        "pexc": 0,
        "tdc": 0,
    }
    assert diagnostics.parse_can_status(HEALTHY_CAN_STATUS)["tdc"] == 25
    assert diagnostics.parse_can_status("rcv 100 2100002F01 e B F") is None


def test_an_adapter_that_does_not_answer_can_status_is_a_warning_on_the_adapter(rig, contract):
    bus = healthy_bus()
    bus.can_status_line = None
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    conform(contract, records)
    adapter = status_named(records, ": usb")
    assert (adapter["level"], adapter["code"]) == ("warn", "AdapterNoStatusReply")
    assert keys_of(status_named(records, ": CAN bus"))["can_status"].startswith("unread")


def test_the_cli_prints_contract_json_lines(rig, contract, monkeypatch, capsys):
    bus = healthy_bus()
    seams = seams_for(rig, bus)
    # the CLI builds its own Seams(); hand it the fakes
    monkeypatch.setattr(diagnostics, "Seams", lambda: seams)
    # what the io-diagnostics runner passes
    monkeypatch.setenv("IO_DIAGNOSTICS_DEVICE_PATH", "host/usb-1-3")
    # the host appends `diagnose --device <id>` to a fixed command, so installation options come
    # first
    assert (
        diagnostics.main(
            [
                "--bus-lock",
                str(rig.bus_lock),
                "--firmware-cache",
                str(rig.firmware_cache),
                "--inventory",
                str(rig.inventory),
                "--expected-period",
                "300",
                "diagnose",
                "--device",
                SERIAL,
                "--queries",
                "5",
            ]
        )
        == 0
    )
    lines = capsys.readouterr().out.splitlines()
    records = [json.loads(line) for line in lines]
    # 5 entities; adapter usb + setup + bus; servo, id, config, firmware per board; one servo reading per board (the contract
    # page, tests/test_diagnostics_contract_page.py) and the adapter's can_bus reading (tests/test_diagnostics_joint_and_bus.py)
    assert len(records) == 5 + 3 + 3 * 4 + 3 + 1
    conform(contract, records)
    assert {record["path"] for record in by_kind(records, "entity")} == {
        "host/usb-1-3",
        "host/usb-1-3/can",
        "host/usb-1-3/can/1",
        "host/usb-1-3/can/14",
        "host/usb-1-3/can/15",
    }
    assert all(record["expected_period_s"] == 300.0 for record in by_kind(records, "status"))


def test_expect_ids_parse_ranges_and_lists():
    assert diagnostics._ids("1,14-15") == (1, 14, 15)
    with pytest.raises(argparse.ArgumentTypeError):
        diagnostics._ids("0,200")


# =========================================================================== the real moteus
# transport, on a pseudo-terminal


PTY_SERIAL = "FEEDF00D"
PTY_RATIO = {1: "0.1", 14: "0.1", 15: "1"}


def _pty_conf(can_id):
    """``conf`` for the firmware oracle's console: this board's id and config, read-only."""

    def handle(arguments, stream, done):
        word, _, key = arguments.partition(b" ")
        if word != b"get":
            pty_console.async_write(stream, b"ERR unknown subcommand\r\n", done)
            return
        values = dict(HEALTHY_CONFIG, **{"motor_position.rotor_to_output_ratio": PTY_RATIO[can_id]})
        values["id.id"] = str(can_id)
        answer = values.get(key.strip().decode(), "ERR unknown key")
        pty_console.async_write(stream, answer.encode() + b"\r\n", done)

    return handle


class StoppedBoard(pty_console.ConsoleBoard):
    """The oracle answers a register read with the register's own number ("any value would do"),
    so FAULT (0x00f) would read 15. This one is stopped with no fault, like the rack at rest."""

    def _server_read(self, register, kind, log):
        result = super()._server_read(register, kind, log)
        if result is not None and register in (0x000, 0x00F):  # MODE, FAULT
            return bytes(len(result))
        return result


class PtyFdcanusb:
    """A pseudo-terminal that answers the way an fdcanusb does: ``OK`` to every ``can send``, then
    the addressed board's reply as an ``rcv`` line (nothing at all for an absent id), and one
    status line to ``can status``. Each board is the repo's firmware oracle (mjlib's MicroServer
    and console, tests/h3_w6r3_console.py), so the plugin's own frames are answered as a moteus
    answers them. A checksum is echoed only when the request carried one (a UART's habit)."""

    def __init__(self, can_ids):
        self.boards = {}
        for can_id in can_ids:
            board = StoppedBoard()
            board.console.handlers[b"conf"] = _pty_conf(can_id)
            self.boards[can_id] = board
        self.master, self.slave = os.openpty()
        tty_settings.setraw(self.slave)  # no echo before pyserial sets its own raw mode
        self.path = os.ttyname(self.slave)
        self.frames = Counter()  # can send, per destination
        self.replies = Counter()  # rcv lines written, per board
        self.can_status_reads = 0
        threading.Thread(target=self._serve, daemon=True).start()

    def _serve(self):
        buffer = b""
        while True:
            try:
                chunk = os.read(self.master, 4096)
            except OSError:
                return
            if not chunk:
                return
            buffer += chunk
            while b"\n" in buffer:
                raw, buffer = buffer.split(b"\n", 1)
                if raw.strip():
                    self._answer(raw.strip())

    def _write(self, line, checksum):
        os.write(self.master, (append_checksum(line) if checksum else line) + b"\r\n")

    def _answer(self, raw):
        line, had_checksum, _valid = strip_checksum(raw)
        words = line.split()
        if words[:2] == [b"can", b"status"]:
            self.can_status_reads += 1
            self._write(HEALTHY_CAN_STATUS.encode(), False)
            self._write(b"OK", False)
            return
        if words[:2] != [b"can", b"send"]:
            self._write(b"ERR unknown command", had_checksum)
            return
        arbitration, data = int(words[2], 16), bytes.fromhex(words[3].decode())
        destination, source = arbitration & 0x7F, (arbitration >> 8) & 0x7F
        self._write(b"OK", had_checksum)
        self.frames[destination] += 1
        board = self.boards.get(destination)
        if board is None:
            return
        replay = board.frame(data, reply_requested=bool(arbitration & 0x8000))
        if replay.reply is not None:
            self.replies[destination] += 1
            reply = f"rcv {(destination << 8) | source:x} {replay.reply.hex().upper()} E B F"
            self._write(reply.encode(), had_checksum)

    def close(self):
        os.close(self.slave)  # the last slave fd: the server's read ends with EIO
        os.close(self.master)


@pytest.fixture
def pty_rig(tmp_path, monkeypatch):
    adapter = PtyFdcanusb((1, 14, 15))
    by_id = tmp_path / "by-id"
    by_id.mkdir()
    link = by_id / f"usb-mjbots_fdcanusb_{PTY_SERIAL}-if00"
    link.symlink_to(adapter.path)
    opened = []

    def pty_only(path):
        assert os.path.realpath(path) == adapter.path, f"{path} is not the test's pty"
        return path

    def fdcanusb(path=None, **kwargs):
        opened.append(path)
        return REAL_FDCANUSB(path=pty_only(path), **kwargs)

    module = SimpleNamespace(
        **{name: getattr(moteus, name) for name in dir(moteus) if not name.startswith("__")}
    )
    module.Fdcanusb = fdcanusb
    module.Stream = REAL_STREAM
    seams = diagnostics.Seams(
        moteus=module,
        port_holders=lambda port: [],  # this test process itself holds the pty's slave
        open_serial=lambda path: REAL_SERIAL(
            pty_only(path), baudrate=921600, timeout=0.05, exclusive=True
        ),
        by_id_glob=str(by_id / "*fdcanusb*"),
        sysfs_root=tmp_path / "sys",
        udev_rules_dirs=(),
        udev_data_dir=tmp_path / "udev",
        access=lambda path: True,
        moteus_version=lambda: "1.0.0",
    )
    # WHY wider bounds than the rack's: the oracle answers from a Python thread under pytest, and
    # a late reply here would be a flaky test, not a finding. Absent ids still cost one bound each.
    monkeypatch.setattr(diagnostics, "SCAN_REPLY_BOUND_S", 0.2)
    monkeypatch.setattr(diagnostics, "QUERY_REPLY_BOUND_S", 0.5)
    yield SimpleNamespace(
        adapter=adapter, seams=seams, opened=opened, link=str(link), bus_lock=tmp_path / "lock"
    )
    adapter.close()


@pytest.mark.parametrize("seen_as", ["fdcanusb", "uart"])
def test_the_real_moteus_transport_reads_every_stage_on_one_port(
    pty_rig, contract, monkeypatch, seen_as
):
    """Regression (verifier, 2026-10-22): three moteus.Fdcanusb in one event loop left stages 2 and
    3 deaf, and 8-id scan chunks found none of the sparse ids on a real fdcanusb. Here the real
    moteus 1.0.0 transport, reader and Stream drive the plugin end to end; ``fdcanusb`` is how
    moteus treats the rack's adapter (no bound on any reply), ``uart`` how it treats a bare tty."""

    if seen_as == "fdcanusb":
        monkeypatch.setattr(
            moteus.fdcanusb_device,
            "_get_fdcanusb_properties",
            lambda path: {"is_fdcanusb": True, "serial_number": PTY_SERIAL},
        )
    options = diagnostics.DiagnoseOptions(
        scan_range=(1, 16),  # 14 and 15 share the old 9-16 chunk with six absent ids
        queries=5,
        expect_ids=(1, 14, 15),
        inventory=None,
        firmware_cache=None,
        read_identity=False,  # the oracle's console has no telemetry channels
        bus_lock=pty_rig.bus_lock,
        timeout_s=25.0,
    )
    records = diagnostics.diagnose(PTY_SERIAL, options, pty_rig.seams)
    conform(contract, records)

    bus_status = status_named(records, ": CAN bus")
    assert bus_status["level"] == "ok", bus_status["message"]
    assert keys_of(bus_status)["answering_ids"] == "1, 14, 15"
    assert keys_of(bus_status)["clean_cycles"] == 5
    assert keys_of(bus_status)["can_state"] == "error-active"
    for can_id in (1, 14, 15):
        servo = status_named(records, f"CAN {can_id}: servo")
        assert servo["level"] == "ok", servo["message"]
        assert (keys_of(servo)["replies"], keys_of(servo)["queries"]) == (5, 5)  # stage 2 read
        config = status_named(records, f"CAN {can_id}: config")
        assert config["level"] == "ok", config["message"]  # stage 3 read, id.id-bracketed
        assert keys_of(config)["rotor_to_output_ratio"] == float(PTY_RATIO[can_id])
    adapter = pty_rig.adapter
    assert pty_rig.opened == [pty_rig.link], "one transport for the whole check"
    assert adapter.can_status_reads == 1
    # the scan asked every absent id once; each board then had 5 queries and its console's frames
    assert all(adapter.frames[can_id] == 1 for can_id in (*range(2, 14), 16)), adapter.frames
    assert all(adapter.replies[can_id] > 1 + 5 for can_id in (1, 14, 15)), adapter.replies


# =========================================================================== act


def test_an_action_sends_nothing_without_the_token_and_runs_only_with_it_through_the_gate(
    rig, contract
):
    bus = healthy_bus()
    executed = []

    def recorder(action_name, adapter, node, seams, request):  # actions never execute in tests
        executed.append((action_name, adapter.serial, node))
        return {"done": True, "message": "recorded", "args": {"fault_after": 0}}

    seams = seams_for(rig, bus, execute_action=recorder)
    asked = diagnostics.act(SERIAL, "clear_faults", node=15, options=options_for(rig), seams=seams)
    (event,) = conform(contract, asked)
    assert event.code == "ConfirmationRequired" and "CAN 15" in event.message
    token = event.args["token"]

    wrong = diagnostics.act(
        SERIAL, "clear_faults", node=15, confirm="0" * 12, options=options_for(rig), seams=seams
    )
    assert wrong[0]["code"] == "ConfirmationRequired" and wrong[0]["args"]["wrong_token"] is True
    other_board = diagnostics.act(
        SERIAL, "clear_faults", node=14, confirm=token, options=options_for(rig), seams=seams
    )
    assert other_board[0]["code"] == "ConfirmationRequired", (
        "a token for CAN 15 must not act on CAN 14"
    )
    assert executed == []

    blocked = diagnostics.act(
        SERIAL,
        "clear_faults",
        node=15,
        confirm=token,
        options=options_for(rig),
        seams=seams_for(rig, bus, holders=["640623 tview"], execute_action=recorder),
    )
    conform(contract, blocked)
    assert blocked[0]["code"] == "ActionBlocked" and "640623 tview" in blocked[0]["message"]
    assert executed == []

    done = diagnostics.act(
        SERIAL, "clear_faults", node=15, confirm=token, options=options_for(rig), seams=seams
    )
    conform(contract, done)
    assert done[0]["code"] == "ActionCompleted" and done[0]["path"] == f"fdcanusb-{SERIAL}/can/15"
    assert executed == [("clear_faults", SERIAL, 15)]
    assert bus.opens == [] and bus.frames == [], (
        "the recorder stood in for the action: nothing reached the bus"
    )
    assert lock_is_free(rig.bus_lock)


def test_act_refuses_what_it_cannot_do_as_records(rig, contract):
    seams = seams_for(rig, healthy_bus())
    unknown = diagnostics.act(
        SERIAL, "flash_everything", node=15, options=options_for(rig), seams=seams
    )
    missing_node = diagnostics.act(SERIAL, "reboot", options=options_for(rig), seams=seams)
    absent = diagnostics.act("DEADBEEF", "reboot", node=1, options=options_for(rig), seams=seams)
    no_new_id = diagnostics.act(SERIAL, "set_id", node=1, options=options_for(rig), seams=seams)
    same_id = diagnostics.act(
        SERIAL, "set_id", node=1, new_id=1, options=options_for(rig), seams=seams
    )
    old_name = diagnostics.act(
        SERIAL, "reboot_board", node=1, options=options_for(rig), seams=seams
    )
    for records in (unknown, missing_node, absent, no_new_id, same_id, old_name):
        conform(contract, records)
        assert records[0]["code"] == "ActionRefused"


def test_the_comms_check_action_is_the_gated_query_only_diagnose(rig, contract):
    bus = healthy_bus()
    seams = seams_for(rig, bus)
    token = diagnostics.confirm_token("check_comms", SERIAL, None, NOW)
    records = diagnostics.act(
        SERIAL, "check_comms", confirm=token, options=options_for(rig), seams=seams
    )
    conform(contract, records)
    assert records[-1]["code"] == "ActionCompleted"
    assert status_named(records, ": CAN bus")["level"] == "ok"
    # the button sweeps all ids
    assert keys_of(status_named(records, ": CAN bus"))["scanned_ids"].startswith("1-126")
    assert_read_only(bus)


def test_a_confirm_token_names_one_action_one_board_one_adapter_and_expires():
    token = diagnostics.confirm_token("reboot", SERIAL, 15, NOW)
    assert (
        len(
            {
                token,
                diagnostics.confirm_token("clear_faults", SERIAL, 15, NOW),
                diagnostics.confirm_token("reboot", SERIAL, 14, NOW),
                diagnostics.confirm_token("reboot", "28B3A25D", 15, NOW),
                # set_id's token names the new id too: a "1 -> 3" click cannot do "1 -> 7"
                diagnostics.confirm_token("set_id", SERIAL, 15, NOW, "3"),
                diagnostics.confirm_token("set_id", SERIAL, 15, NOW, "7"),
            }
        )
        == 6
    )
    window = diagnostics.CONFIRM_WINDOW_S
    # the next window still takes it
    assert diagnostics._token_ok(token, "reboot", SERIAL, 15, NOW + window)
    assert not diagnostics._token_ok(token, "reboot", SERIAL, 15, NOW + 2 * window)


# =========================================================================== the standard actions:
# dry runs, the exact argv, the gates


class FakeRunner:
    """Stands in for every subprocess step: records the argv, writes the log (and a dump to the
    step's stdout file), returns ``returncode``. Nothing is ever run."""

    def __init__(self, returncode=0, dump="", log_text=""):
        self.returncode, self.dump, self.log_text = returncode, dump, log_text
        self.calls: list[list[str]] = []
        self.stdout_paths: list = []

    def __call__(self, argv, timeout_s, stdout_path, log_path):
        self.calls.append(list(argv))
        self.stdout_paths.append(stdout_path)
        log_path.parent.mkdir(parents=True, exist_ok=True)
        with open(log_path, "a") as log:
            log.write(self.log_text)
        if stdout_path is not None:
            stdout_path.parent.mkdir(parents=True, exist_ok=True)
            stdout_path.write_text(self.dump)
        return self.returncode


def act_seams(rig, bus, runner=None, spawn=None, **overrides):
    return seams_for(
        rig,
        bus,
        execute_action=REAL_EXECUTE,
        run_command=runner if runner is not None else FakeRunner(),
        spawn_detached=spawn,
        **overrides,
    )


def token_for(action, node=None, extra=""):
    return diagnostics.confirm_token(action, SERIAL, node, NOW, extra)


WRAPPER = str(diagnostics.UTILS_DIR / "moteus_with_targets.py")
REASSIGN = str(diagnostics.UTILS_DIR / "moteus_reassign_id.py")


def expected_commands(rig):
    """The argv each button runs for CAN 1 on adapter 272813EF (the rack inventory expects 1, 14
    and 15), every one naming the adapter's by-id path."""

    tool, by_id, python = rig.moteus_tool, rig.by_id, sys.executable
    cache = str(rig.firmware_cache)
    return {
        "update_firmware": [python, str(rig.firmware_updater), "--target", "1", "--port", by_id]
        + ["--cache-dir", cache, "--tool", tool],
        "calibrate": [tool, "--target", "1", "--calibrate", "--fdcanusb", by_id],
        "update_config": [tool, "--target", "1", "--restore-config"]
        + [str(rig.config_dir / "can-1.cfg"), "--fdcanusb", by_id],
        "stop_all": [python, WRAPPER, tool, "-t", "1,14,15", "--stop", "--fdcanusb", by_id],
        "set_id": [python, REASSIGN, "--target", "1", "--new", "7", "--fdcanusb", by_id],
        "open_console": [python, WRAPPER, rig.tview, "-t", "1,14,15", "--fdcanusb", by_id],
    }


def dry_run(rig, bus, name, **kwargs):
    action = diagnostics.ACTIONS[name]
    node = kwargs.pop("node", 1 if action.scope == "node" else None)
    new_id = kwargs.pop("new_id", 7 if name == "set_id" else None)
    runner = FakeRunner()
    (record,) = diagnostics.act(
        SERIAL,
        name,
        node=node,
        new_id=new_id,
        dry_run=True,
        options=options_for(rig),
        seams=act_seams(rig, bus, runner),
        **kwargs,
    )
    assert runner.calls == [], f"{name}: a dry run ran a command"
    return record


def test_every_action_dry_runs_one_line_with_the_exact_argv_and_touches_nothing(rig):
    bus = healthy_bus()
    commands = expected_commands(rig)
    for name, action in diagnostics.ACTIONS.items():
        record = dry_run(rig, bus, name)
        assert record["record"] == "action-result" and record["dry_run"] is True, name
        assert (record["action"], record["title"], record["danger"]) == (
            name,
            action.title,
            action.danger,
        )
        if name in commands:
            assert record["command"] == commands[name], name
        assert record["command"], f"{name}: no command"
        for step in record["steps"]:
            if step["runs"] != "in-process" and step["argv"]:
                assert rig.by_id in step["argv"] or "--download-only" in step["argv"], (
                    f"{name}: a command without the adapter's by-id path would autodetect"
                )
                assert "/dev/fdcanusb" not in step["argv"]
        checks = {item["check"]: item for item in record["preconditions"]}
        assert checks["port_free"]["state"] == "free now"
        assert checks["bus_lock_free"]["state"] == "free now"
        assert record["token_state"] == "missing" and record["token"] == token_for(
            name, 1 if action.scope == "node" else None, "7" if name == "set_id" else ""
        )
    assert bus.opens == [] and bus.serial_opens == 0 and bus.frames == []
    assert not rig.bus_lock.exists(), "a dry run never takes the rack bus lock"

    comms = dry_run(rig, bus, "check_comms")
    assert comms["command"][-6:] == ["diagnose", "--device", rig.by_id, "--range", "1", "126"]
    assert comms["steps"][0]["runs"] == "in-process"
    reboot = dry_run(rig, bus, "reboot")
    assert reboot["steps"][0]["sends"] == ["query CAN 1", "d reset to CAN 1"]
    config = dry_run(rig, bus, "update_config")
    assert config["steps"][0]["argv"] == [
        rig.moteus_tool,
        "--target",
        "1",
        "--dump-config",
        "--fdcanusb",
        rig.by_id,
    ]
    assert config["steps"][0]["stdout_to"] == str(
        rig.config_dir / "backups" / "can-1-20261014T174640Z.cfg"
    )
    checks = {item["check"]: item["state"] for item in config["preconditions"]}
    assert checks["config_recorded"] == f"missing: {rig.config_dir / 'can-1.cfg'}"
    firmware = dry_run(rig, bus, "check_firmware")
    assert firmware["steps"][0]["argv"] == [
        sys.executable,
        str(rig.firmware_updater),
        "--download-only",
        "--cache-dir",
        str(rig.firmware_cache),
    ]
    stop = dry_run(rig, bus, "stop_all", only_if_stopped=True)
    assert "all_boards_stopped" in [item["check"] for item in stop["preconditions"]]
    assert "-t lists the expected ids" in stop["note"]
    valid = dry_run(rig, bus, "calibrate", confirm=token_for("calibrate", 1))
    wrong = dry_run(rig, bus, "calibrate", confirm="0" * 12)
    assert (valid["token_state"], wrong["token_state"]) == ("valid", "wrong")


def test_the_cli_dry_run_prints_one_action_result_line(rig, monkeypatch, capsys):
    seams = act_seams(rig, healthy_bus())
    monkeypatch.setattr(diagnostics, "Seams", lambda: seams)
    assert (
        diagnostics.main(
            [
                "--bus-lock",
                str(rig.bus_lock),
                "--firmware-cache",
                str(rig.firmware_cache),
                "--inventory",
                str(rig.inventory),
                "--moteus-tool",
                rig.moteus_tool,
                "--loaded-ids",
                "1",
                "act",
                "--device",
                SERIAL,
                "--action",
                "calibrate",
                "--node",
                "1",
                "--dry-run",
            ]
        )
        == 0
    )
    (line,) = capsys.readouterr().out.splitlines()
    record = json.loads(line)
    assert record["command"] == expected_commands(rig)["calibrate"]
    assert "hard stop and a gravity load" in record["confirm"]


@pytest.mark.parametrize("name", ["calibrate", "update_firmware"])
def test_a_tool_action_runs_exactly_its_dry_run_argv_inside_the_gate(rig, contract, name):
    bus = healthy_bus()
    runner = FakeRunner(log_text="tool output\n")
    seams = act_seams(rig, bus, runner)
    asked = diagnostics.act(SERIAL, name, node=1, options=options_for(rig), seams=seams)
    (event,) = conform(contract, asked)
    assert event.code == "ConfirmationRequired" and runner.calls == []
    done = diagnostics.act(
        SERIAL, name, node=1, confirm=event.args["token"], options=options_for(rig), seams=seams
    )
    (event,) = conform(contract, done)
    assert event.code == "ActionCompleted", event.message
    assert runner.calls == [expected_commands(rig)[name]] == [dry_run(rig, bus, name)["command"]]
    assert event.args["output_tail"] == "tool output"
    assert event.args["log"].startswith(str(rig.bus_lock.parent / "actions"))
    assert lock_is_free(rig.bus_lock) and bus.frames == [], "the tool, not the plugin, talks"

    failing = FakeRunner(returncode=1, log_text="ERR something\n")
    failed = diagnostics.act(
        SERIAL,
        name,
        node=1,
        confirm=token_for(name, 1),
        options=options_for(rig),
        seams=act_seams(rig, bus, failing),
    )
    (event,) = conform(contract, failed)
    assert (event.code, event.severity) == ("ActionFailed", "error")
    assert "exited 1" in event.message and event.args["output_tail"] == "ERR something"

    blocked = diagnostics.act(
        SERIAL,
        name,
        node=1,
        confirm=token_for(name, 1),
        options=options_for(rig),
        seams=act_seams(rig, bus, failing, port_holders=lambda port: ["640623 tview"]),
    )
    (event,) = conform(contract, blocked)
    assert event.code == "ActionBlocked"
    assert event.args["what_to_check"] == "1. tview (pid 640623) has the port: close tview"
    assert len(failing.calls) == 1, "a blocked gate runs nothing"


def test_calibrate_names_a_loaded_joint_in_its_confirm_text(rig, contract):
    seams = act_seams(rig, healthy_bus())
    options = options_for(rig, loaded_ids=(1,))
    (one,) = conform(
        contract, diagnostics.act(SERIAL, "calibrate", node=1, options=options, seams=seams)
    )
    (fourteen,) = diagnostics.act(SERIAL, "calibrate", node=14, options=options, seams=seams)
    assert "free to spin" in one.message
    assert "CAN 1's joint has a hard stop and a gravity load" in one.message
    assert "hard stop and a gravity load" not in fourteen["message"]
    (stop,) = diagnostics.act(SERIAL, "stop_all", options=options, seams=seams)
    assert "Joints under gravity fall" in stop["message"] and "CAN 1." in stop["message"]


def test_a_missing_tool_is_refused_before_anyone_is_asked(rig, contract):
    seams = act_seams(rig, healthy_bus())
    options = options_for(rig, moteus_tool=str(rig.tmp / "nowhere" / "moteus_tool"))
    (event,) = conform(
        contract, diagnostics.act(SERIAL, "calibrate", node=1, options=options, seams=seams)
    )
    assert (event.code, event.args["reason"]) == ("ActionRefused", "ToolMissing")
    assert "pipx install moteus" in event.message


def test_stop_all_stops_every_board_its_scan_finds(rig, contract):
    bus = healthy_bus()
    runner = FakeRunner()
    done = diagnostics.act(
        SERIAL,
        "stop_all",
        confirm=token_for("stop_all"),
        options=options_for(rig, inventory=None),
        seams=act_seams(rig, bus, runner),
    )
    (event,) = conform(contract, done)
    assert event.code == "ActionCompleted" and event.message == "stop sent to CAN 1, 14, 15"
    assert runner.calls == [
        [sys.executable, WRAPPER, rig.moteus_tool, "-t", "1,14,15", "--stop"]
        + ["--fdcanusb", rig.by_id]
    ]
    assert event.args["found_ids"] == [1, 14, 15]
    assert_read_only(bus)  # the plugin itself only asked who is there
    assert len(bus.opens) == bus.closes == 1 and lock_is_free(rig.bus_lock)


def test_stop_all_only_if_stopped_refuses_while_a_board_is_not_in_mode_0(rig, contract):
    runner = FakeRunner()
    moving = healthy_bus({14: {"mode": 10}})
    refused = diagnostics.act(
        SERIAL,
        "stop_all",
        confirm=token_for("stop_all"),
        only_if_stopped=True,
        options=options_for(rig),
        seams=act_seams(rig, moving, runner),
    )
    (event,) = conform(contract, refused)
    assert (event.code, event.args["reason"]) == ("ActionRefused", "BoardsNotStopped")
    assert event.args["precondition"] == "all_boards_stopped"
    assert "CAN 14 reports mode 10" in event.message and runner.calls == []
    stopped = diagnostics.act(
        SERIAL,
        "stop_all",
        confirm=token_for("stop_all"),
        only_if_stopped=True,
        options=options_for(rig),
        seams=act_seams(rig, healthy_bus(), runner),
    )
    (event,) = conform(contract, stopped)
    assert event.code == "ActionCompleted" and event.args["precondition"] == "all_boards_stopped"
    assert event.args["modes_before"] == {"1": 0, "14": 0, "15": 0} and len(runner.calls) == 1
    dead = diagnostics.act(
        SERIAL,
        "stop_all",
        confirm=token_for("stop_all"),
        options=options_for(rig),
        seams=act_seams(rig, FakeBus([], can_status_line=NO_ACK_CAN_STATUS), runner),
    )
    assert dead[0]["args"]["reason"] == "NoBoardAnswered" and len(runner.calls) == 1


def test_open_console_starts_tview_detached_on_the_boards_found(rig, contract):
    started = []

    def spawn(argv, log_path):
        started.append(list(argv))
        return 4242

    done = diagnostics.act(
        SERIAL,
        "open_console",
        confirm=token_for("open_console"),
        options=options_for(rig, inventory=None),
        seams=act_seams(rig, healthy_bus(), spawn=spawn),
    )
    (event,) = conform(contract, done)
    assert event.code == "ActionCompleted" and "pid 4242" in event.message
    assert started == [
        [sys.executable, WRAPPER, rig.tview, "-t", "1,14,15", "--fdcanusb", rig.by_id]
    ]
    assert lock_is_free(rig.bus_lock)


UUID_A = bytes(range(16))
UUID_B = bytes(range(100, 116))


def test_set_id_needs_one_board_on_the_source_id_and_a_free_new_id(rig, contract):
    runner = FakeRunner()

    def set_id(bus, node, new_id):
        return diagnostics.act(
            SERIAL,
            "set_id",
            node=node,
            new_id=new_id,
            confirm=token_for("set_id", node, str(new_id)),
            options=options_for(rig),
            seams=act_seams(rig, bus, runner),
        )

    # a new board ships as CAN 1, plugged onto a bus that has a CAN 1
    shared = FakeBus([FakeBoard(1, uuid=UUID_A), FakeBoard(1, uuid=UUID_B), FakeBoard(14)])
    (event,) = conform(contract, set_id(shared, 1, 7))
    assert (event.code, event.args["reason"]) == ("ActionRefused", "SourceIdShared")
    assert "two boards answer CAN 1" in event.message and "alone" in event.message
    (event,) = conform(contract, set_id(healthy_bus(), 14, 1))
    assert (event.code, event.args["reason"]) == ("ActionRefused", "NewIdTaken")
    assert runner.calls == []
    wrong_new_id = diagnostics.act(
        SERIAL,
        "set_id",
        node=1,
        new_id=8,
        confirm=token_for("set_id", 1, "7"),
        options=options_for(rig),
        seams=act_seams(rig, FakeBus([FakeBoard(1)]), runner),
    )
    assert wrong_new_id[0]["code"] == "ConfirmationRequired", "a 1 -> 7 token cannot do 1 -> 8"
    (event,) = conform(contract, set_id(FakeBus([FakeBoard(1)]), 1, 7))
    assert event.code == "ActionCompleted" and event.message == "CAN 1 is now CAN 7 (saved)"
    assert runner.calls == [expected_commands(rig)["set_id"]]
    assert event.args["uuid_reads"] == "00010203 x5"


def config_dump(uuid_bytes, can_id=1):
    lines = [f"uuid.uuid.{index} {octet}" for index, octet in enumerate(uuid_bytes)]
    return "\n".join([*lines, f"id.id {can_id}", "servo.pid_position.kp 4"]) + "\n"


def test_update_config_backs_up_then_writes_only_the_board_it_was_recorded_from(rig, contract):
    bus = healthy_bus()
    recorded = rig.config_dir / "can-1.cfg"

    def update(runner, confirm=True):
        return diagnostics.act(
            SERIAL,
            "update_config",
            node=1,
            confirm=token_for("update_config", 1) if confirm else None,
            options=options_for(rig),
            seams=act_seams(rig, bus, runner),
        )

    (event,) = conform(contract, update(FakeRunner(), confirm=False))
    assert (event.code, event.args["reason"]) == ("ActionRefused", "NoRecordedConfig")
    assert "--dump-config" in event.message and str(recorded) in event.message

    rig.config_dir.mkdir()
    recorded.write_text(config_dump(UUID_A, can_id=14))
    (event,) = conform(contract, update(FakeRunner()))
    assert event.args["reason"] == "RecordedConfigIdMismatch"

    recorded.write_text(config_dump(UUID_B))
    other = FakeRunner(dump=config_dump(UUID_A))
    (event,) = conform(contract, update(other))
    assert (event.code, event.args["reason"]) == ("ActionRefused", "RecordedConfigOtherBoard")
    assert len(other.calls) == 1, "only the backup ran"
    assert Path(event.args["backup"]).read_text() == config_dump(UUID_A)

    recorded.write_text(config_dump(UUID_A))
    log = "Some config could not be set:\n uuid.uuid.0 0\n\nSaving to persistent storage\n"
    runner = FakeRunner(dump=config_dump(UUID_A), log_text=log)
    (event,) = conform(contract, update(runner))
    assert event.code == "ActionCompleted", event.message
    dump = [rig.moteus_tool, "--target", "1", "--dump-config", "--fdcanusb", rig.by_id]
    assert runner.calls == [dump, expected_commands(rig)["update_config"]]
    assert runner.stdout_paths[0] == Path(event.args["backup"]) and runner.stdout_paths[1] is None
    assert event.args["not_set"] == ["uuid.uuid.0 0"] and "1 line(s) could not be set" in (
        event.message
    )
    assert lock_is_free(rig.bus_lock) and bus.frames == []


def test_check_firmware_fetches_the_latest_release_then_reads_each_board(rig, contract):
    bus = healthy_bus()
    runner = FakeRunner()
    records = diagnostics.act(
        SERIAL,
        "check_firmware",
        confirm=token_for("check_firmware"),
        options=options_for(rig),
        seams=act_seams(rig, bus, runner),
    )
    conform(contract, records)
    assert runner.calls == [dry_run(rig, bus, "check_firmware")["steps"][0]["argv"]]
    assert status_named(records, "CAN 15: firmware")["message"] == "firmware 1.1.2 (latest)"
    assert not [r for r in by_kind(records, "status") if r["name"].endswith(": config")]
    assert (
        records[-1]["code"] == "ActionCompleted" and records[-1].get("severity", "info") == "info"
    )
    assert_read_only(bus)
    offline = diagnostics.act(
        SERIAL,
        "check_firmware",
        confirm=token_for("check_firmware"),
        options=options_for(rig),
        seams=act_seams(rig, healthy_bus(), FakeRunner(returncode=1)),
    )
    assert offline[-1]["severity"] == "warn" and "compared with the cache" in offline[-1]["message"]


# =========================================================================== plain-words reasons


def checklist(record):
    return keys_of(record)["what_to_check"].splitlines()


def test_no_ack_lists_the_power_and_cable_checks_in_order(rig, contract):
    bus = FakeBus(
        [FakeBoard(1, answers=False), FakeBoard(14, answers=False)],
        can_status_line=NO_ACK_CAN_STATUS,
    )
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    conform(contract, records)
    lines = checklist(status_named(records, ": CAN bus"))
    assert [line[:3] for line in lines] == ["1. ", "2. ", "3. ", "4. "]
    assert "Motor supply on" in lines[0] and "XT30" in lines[1]
    assert "CAN cable from the fdcanusb into the JST splitter" in lines[2]
    assert "CAN ground" in lines[3]
    assert checklist(status_named(records, "CAN 1: servo")) == [
        "1. No board answers on this bus: fix the CAN bus first (see its row)"
    ]


def test_signal_errors_while_boards_answer_point_at_termination_and_wiring(rig, contract):
    bus = healthy_bus()
    bus.can_status_line = "lec=1 dlec=0 err=1 warn=1 busoff=0 pexc=0 tdc=25"
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    conform(contract, records)
    status = status_named(records, ": CAN bus")
    assert (status["level"], status["code"]) == ("warn", "CanSignalErrors")
    assert "stuff error (lec 1)" in status["message"]
    assert checklist(status)[0].startswith("1. Termination: 120 ohm")


def test_an_expected_board_missing_while_others_answer_names_its_power_cable_and_id(rig, contract):
    bus = FakeBus([FakeBoard(1), FakeBoard(7), FakeBoard(14), FakeBoard(15, answers=False)])
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    conform(contract, records)
    assert status_named(records, ": CAN bus")["level"] == "ok"
    servo = status_named(records, "CAN 15: servo")
    assert servo["code"] == "BoardNotAnswering"
    assert checklist(servo) == [
        "1. CAN 15's power: its XT30 lead on the power splitter (is its LED lit?)",
        "2. CAN 15's CAN lead into the JST splitter",
        "3. Its id may have changed: 7 answered and is not expected",
    ]


def test_frames_acked_but_no_id_answering_points_outside_the_scan(rig, contract):
    bus = FakeBus([], can_status_line=HEALTHY_CAN_STATUS)  # error-active: someone ACKs
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    conform(contract, records)
    status = status_named(records, ": CAN bus")
    assert (status["level"], status["code"]) == ("error", "NoReplyButAcked")
    assert "frames are ACKed" in status["message"]
    lines = checklist(status)
    assert "outside 1-32" in lines[0] and "bitrate" in lines[1] and "can_prefix" in lines[2]


def test_a_held_port_names_the_process_and_what_to_do(rig, contract):
    records = diagnostics.diagnose(
        SERIAL,
        options_for(rig),
        seams_for(rig, healthy_bus(), holders=["640623 tview", "7001 python3"]),
    )
    conform(contract, records)
    assert checklist(status_named(records, ": CAN bus")) == [
        "1. tview (pid 640623) has the port: close tview",
        "2. python3 (pid 7001) has the port: let it finish, or stop it if it hangs (it may be "
        "mid-command)",
    ]


def test_permission_denied_on_open_names_the_udev_rule_and_its_fix(rig, contract):
    bus = healthy_bus()
    bus.open_error = PermissionError(13, "Permission denied", "/dev/ttyACM0")
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    conform(contract, records)
    for suffix in (": CAN bus", ": usb"):
        status = status_named(records, suffix)
        assert (status["level"], status["code"]) == ("error", "PortPermissionDenied"), suffix
        assert diagnostics.UDEV_RULE_FIX in keys_of(status)["what_to_check"]


def test_an_adapter_on_usb_without_a_tty_says_cdc_acm(rig, contract):
    Path(rig.by_id).unlink()
    tty_dir = rig.sysfs_root / "devices" / "pci0000:00" / "usb1" / "1-3" / "1-3:1.0" / "tty"
    (tty_dir / "ttyACM0").rmdir()
    tty_dir.rmdir()
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, healthy_bus()))
    conform(contract, records)
    status = status_named(records, ": usb")
    assert (status["level"], status["code"]) == ("error", "AdapterNoTty")
    assert "cdc_acm" in checklist(status)[0] and keys_of(status)["usb_port"] == "1-3"
    assert status_named(records, ": setup")["level"] == "ok"
    unplugged = diagnostics.diagnose(
        "usb:0483:5740:DEADBEEF", options_for(rig), seams_for(rig, healthy_bus())
    )
    assert status_named(unplugged, ": usb")["code"] == "AdapterNotFound"


def test_a_reflashed_adapter_without_a_tty_is_still_recognised(rig, contract):
    # fdcanusb / mjcanfd-usb-1x firmware 0.1-20260108+ enumerates as 1209:2323 (gs_usb + CDC), not 0483:5740.
    Path(rig.by_id).unlink()
    device_dir = rig.sysfs_root / "devices" / "pci0000:00" / "usb1" / "1-3"
    (device_dir / "idVendor").write_text("1209\n")
    (device_dir / "idProduct").write_text("2323\n")
    tty_dir = device_dir / "1-3:1.0" / "tty"
    (tty_dir / "ttyACM0").rmdir()
    tty_dir.rmdir()
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, healthy_bus()))
    conform(contract, records)
    status = status_named(records, ": usb")
    assert (status["level"], status["code"]) == ("error", "AdapterNoTty")
    assert keys_of(status)["usb_port"] == "1-3"


def test_the_setup_status_names_each_missing_piece_and_its_fix(rig, contract):
    empty = rig.tmp / "no-rules"
    empty.mkdir()
    (rig.udev_data / "c166:0").write_text("E:ID_SERIAL_SHORT=272813EF\n")
    seams = seams_for(
        rig,
        healthy_bus(),
        udev_rules_dirs=(empty,),
        access=lambda path: False,
        moteus_version=lambda: None,
    )
    records = diagnostics.diagnose(SERIAL, options_for(rig, passive=True), seams)
    conform(contract, records)
    setup = status_named(records, ": setup")
    assert (setup["level"], setup["code"]) == ("warn", "SetupIncomplete")
    values = keys_of(setup)
    assert values["udev_rule"] == "missing"
    assert values["fix_udev_rule"] == diagnostics.UDEV_RULE_FIX
    assert values["fix_modemmanager"] == diagnostics.UDEV_RULE_FIX
    assert values["fix_moteus"].startswith("uv sync --project ")
    lines = checklist(setup)
    assert len(lines) == 4 and lines[0].startswith("1. no udev rule names the fdcanusb")


def test_model_ids_come_from_the_boards_own_family_and_hardware_revision(rig, contract):
    assert diagnostics.board_model_id(2, 0) == "mjbots-moteus-c1"
    assert diagnostics.board_model_id(0, 8) == "mjbots-moteus-r4-11"
    assert diagnostics.board_model_id(0, 7) == ""  # r4.5b-r4.8: not a part the rack has
    assert diagnostics.board_model_id(None, None) == ""
    assert diagnostics.board_model_id(1, 0) == ""  # moteus-n1
    bus = healthy_bus({1: {"family": 0, "hwrev": 8}, 14: {"family": 0, "hwrev": 5}})
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    conform(contract, records)
    entities = {record["path"]: record for record in by_kind(records, "entity")}
    can = f"fdcanusb-{SERIAL}/can"
    assert entities[f"{can}/1"]["identity"]["model_id"] == "mjbots-moteus-r4-11"
    assert "model_id" not in entities[f"{can}/14"]["identity"], "never guessed"
    assert entities[f"{can}/15"]["identity"]["model_id"] == "mjbots-moteus-c1"
    # the row label Zach reads: the board's name, not the firmware's `model` number ("moteus (model 0)", live 10-22)
    assert entities[f"{can}/15"]["identity"]["model"] == "moteus-c1"
    assert entities[f"{can}/1"]["identity"]["model"] == "moteus-r4.11"
    assert not entities[f"{can}/14"]["identity"].get("model", "").startswith(("moteus-c1", "moteus-r4"))


# =========================================================================== the id check


def test_two_boards_sharing_an_id_are_an_id_collision(rig, contract):
    bus = FakeBus([FakeBoard(1, uuid=UUID_A), FakeBoard(1, uuid=UUID_B), FakeBoard(14)])
    records = diagnostics.diagnose(
        SERIAL, options_for(rig, inventory=None, expect_ids=(1, 14)), seams_for(rig, bus)
    )
    conform(contract, records)
    collision = status_named(records, "CAN 1: id")
    assert (collision["level"], collision["code"]) == ("error", "IdCollision")
    assert (
        "two boards answer CAN 1" in collision["message"]
        and "2 different UUIDs" in (collision["message"])
    )
    assert checklist(collision)[0].startswith("1. A new moteus ships as CAN 1")
    assert status_named(records, "CAN 14: id")["level"] == "ok"
    assert_read_only(bus)


def test_lost_uuid_reads_on_one_id_with_bit_errors_are_a_possible_collision(rig, contract):
    bus = healthy_bus({1: {"drop_every": 2}})
    bus.can_status_line = "lec=4 dlec=0 err=0 warn=0 busoff=0 pexc=0 tdc=25"  # bit1 errors
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    conform(contract, records)
    status = status_named(records, "CAN 1: id")
    assert (status["level"], status["code"]) == ("warn", "PossibleIdCollision")
    assert "bit1 error (lec 4)" in status["message"]
    assert status_named(records, "CAN 14: id")["level"] == "ok"


def test_a_board_without_uuid_registers_cannot_be_checked_and_says_so(rig, contract):
    bus = healthy_bus({14: {"uuid_registers": False}})
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    conform(contract, records)
    status = status_named(records, "CAN 14: id")
    assert (status["level"], status["code"]) == ("unknown", "IdCheckUnavailable")
    assert "without readable UUID registers" in status["message"]


FW_UNOFFICIAL = bytes.fromhex("2af62ba720e0b04ae736a4bc1c8a28d65383d919")  # 0607623A's CAN 1, 2026-10-23


def test_an_unofficial_build_is_one_actionable_warning_and_its_id_check_a_note(rig, contract):
    """0607623A CAN 1, 2026-10-23: build g2af62ba720, not in the release cache, no UUID registers. It showed as two
    UNKNOWNs (firmware: no update check; id: cannot tell two boards apart); now the firmware says what to do."""

    bus = healthy_bus({1: {"git_hash": FW_UNOFFICIAL, "uuid_registers": False}})
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    conform(contract, records)
    firmware = status_named(records, "CAN 1: firmware")
    assert (firmware["level"], firmware["code"]) == ("warn", "UpdateAvailable")
    assert firmware["message"] == (
        "installed build g2af62ba is not an official release; 1.1.2 is the latest official: Update firmware… "
        "also enables the duplicate-id check"
    )
    assert keys_of(firmware)["latest_version"] == "1.1.2"
    assert checklist(firmware)[0].startswith("1. Update firmware… installs 1.1.2")
    identity = status_named(records, "CAN 1: id")
    assert (identity["level"], identity["code"]) == ("ok", "IdCheckUnavailable")
    assert identity["message"].startswith("not checked: build g2af62ba has no UUID registers")
    assert status_named(records, "CAN 1: servo")["level"] == "ok"
    levels = [record["level"] for record in records if record["record"] == "status" and record["path"].endswith("/1")]
    assert "unknown" not in levels


def test_nothing_else_changes_level(rig, contract):
    """Only the unofficial build moved: an official build without UUID registers stays unknown, a cached old
    release stays UpdateAvailable with its own words, an unofficial build WITH UUID registers checks ids as before."""

    bus = healthy_bus(
        {
            1: {"git_hash": FW_1_0_0},
            14: {"uuid_registers": False},
            15: {"git_hash": FW_UNOFFICIAL},
        }
    )
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    conform(contract, records)
    assert status_named(records, "CAN 1: firmware")["message"] == "firmware 1.0.0 installed, 1.1.2 available"
    assert status_named(records, "CAN 14: id")["level"] == "unknown"
    assert status_named(records, "CAN 15: id")["level"] == "ok"
    unofficial = status_named(records, "CAN 15: firmware")
    assert unofficial["message"].endswith("Update firmware… installs it")
    no_cache = diagnostics.diagnose(
        SERIAL, options_for(rig, firmware_cache=rig.tmp / "no-cache"), seams_for(rig, healthy_bus({15: {"git_hash": FW_UNOFFICIAL}}))
    )
    assert status_named(no_cache, "CAN 15: firmware")["code"] == "UpdateCheckUnavailable"  # no releases: no claim


def test_frames_not_sent_lists_the_swap_between_the_quick_checks_and_the_meter(rig, contract):
    bus = FakeBus([], can_status_line="lec=7 dlec=7 err=0 warn=0 busoff=0 pexc=0 tdc=0")
    records = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, bus))
    conform(contract, records)
    lines = checklist(status_named(records, ": CAN bus"))
    assert [line[:3] for line in lines] == ["1. ", "2. ", "3. ", "4. "]
    assert lines[0].startswith("1. Unplug the CAN cable at the board end")
    assert lines[1].startswith("2. If it still sends nothing with the cable unplugged")
    assert lines[2] == (
        "3. Swap in another fdcanusb on this bus: if it sees boards, this adapter is dead (its transmitter never "
        "puts a frame on the wire)"
    )
    assert lines[3].startswith("4. Power off, meter across CAN_H and CAN_L")


# =========================================================================== the host's expected setup


def test_the_hosts_expected_setup_is_read_from_its_env():
    environment = {
        "IO_DIAGNOSTICS_EXPECTED": json.dumps(
            {"nodes": ["can/1", "can/14", "can/15", "camera", "can/x", "can/200"], "rig": "1-DOF test rack"}
        )
    }
    options = diagnostics._options(argparse.Namespace(), environment)
    assert options.expected_nodes == (1, 14, 15)
    assert options.expected_by == "1-DOF test rack (io-diagnostics expected setup)"
    for absent in ({}, {"IO_DIAGNOSTICS_EXPECTED": ""}, {"IO_DIAGNOSTICS_EXPECTED": "{not json"}):
        assert diagnostics._options(argparse.Namespace(), absent).expected_nodes is None
    empty = diagnostics._options(argparse.Namespace(), {"IO_DIAGNOSTICS_EXPECTED": '{"nodes": []}'})
    assert empty.expected_nodes == ()  # an expected setup with no boards: the inventory is NOT consulted


def test_the_expected_setup_wins_over_the_inventory_and_names_a_silent_board(rig, contract):
    """The inventory says 1, 14, 15; the expected setup says 1, 14, 16 (CAN 15 being replaced, a new 16)."""

    bus = FakeBus([FakeBoard(1), FakeBoard(14)])
    options = options_for(rig, expected_nodes=(1, 14, 16), expected_by="1-DOF test rack (io-diagnostics expected setup)")
    records = diagnostics.diagnose(SERIAL, options, seams_for(rig, bus))
    conform(contract, records)
    bus_status = status_named(records, ": CAN bus")
    assert keys_of(bus_status)["expected_ids"] == "1, 14, 16"
    assert keys_of(bus_status)["expected_by"] == "1-DOF test rack (io-diagnostics expected setup)"
    assert not [record for record in records if record.get("path", "").endswith("/can/15")]
    silent = status_named(records, "CAN 16: servo")
    assert (silent["level"], silent["code"]) == ("error", "BoardNotAnswering")
    assert silent["message"].endswith("; expected by 1-DOF test rack (io-diagnostics expected setup)")
    assert checklist(silent)[0] == "1. CAN 16's power: its XT30 lead on the power splitter (is its LED lit?)"
    # without it, the inventory is the fallback, as before
    fallback = diagnostics.diagnose(SERIAL, options_for(rig), seams_for(rig, FakeBus([FakeBoard(1), FakeBoard(14)])))
    assert keys_of(status_named(fallback, ": CAN bus"))["expected_by"] == "rack inventory"
    assert status_named(fallback, "CAN 15: servo")["code"] == "BoardNotAnswering"
    assert "expected by" not in status_named(fallback, "CAN 15: servo")["message"]


def test_the_actions_target_the_expected_setups_boards_too(rig):
    options = options_for(rig, expected_nodes=(1, 16))
    assert diagnostics._expected_ids(options, diagnostics.resolve(SERIAL, seams_for(rig, healthy_bus()))) == [1, 16]


# =========================================================================== the repository's
# sender rules


def test_the_plugin_opens_transports_and_streams_only_the_guarded_paced_way():
    import h3_w6r2_sender_lint as sender_lint
    import h3_w6r3_stream_lint as stream_lint

    source = Path(diagnostics.__file__).read_text(encoding="utf-8")
    assert sender_lint.could_name_a_sender(source)
    assert sender_lint.unguarded_senders(source, "diagnostics.py") == []
    assert stream_lint.unpaced_streams(source, "diagnostics.py") == []


# ===================================================== driver_moteus additions (not in bam_ws)
# "Open the vendor tool": tview is the RobotDx action open_console, behind the port-free gate.
# The holder check and the launcher are stubs: no test opens a port or starts a window.


def test_open_console_is_a_described_action_gated_on_port_free(rig, contract):
    described = diagnostics.describe()
    (open_console,) = [
        action
        for action in conform(contract, described["actions"])
        if action.name == "open_console"
    ]
    assert "tview" in open_console.description
    assert "port_free" in [check for check, _text in open_console.preconditions]

    held = dry_run(rig, healthy_bus(), "open_console")
    held_port = dict(
        (row["check"], row["state"])
        for row in diagnostics.act(
            SERIAL,
            "open_console",
            dry_run=True,
            options=options_for(rig),
            seams=act_seams(rig, healthy_bus(), port_holders=lambda port: ["640623 tview"]),
        )[0]["preconditions"]
    )
    assert {row["check"]: row["state"] for row in held["preconditions"]}["port_free"] == "free now"
    assert held_port["port_free"] == "held by 640623 tview"
    assert held["command"] == [
        sys.executable, WRAPPER, rig.tview, "-t", "1,14,15", "--fdcanusb", rig.by_id
    ]


def test_open_console_refuses_and_never_launches_while_another_process_holds_the_port(
    rig, contract
):
    launched = []
    bus = healthy_bus()

    def launcher(argv, log_path):
        launched.append(list(argv))
        return 4242

    refused = diagnostics.act(
        SERIAL,
        "open_console",
        confirm=token_for("open_console"),
        options=options_for(rig, inventory=None),
        seams=act_seams(
            rig, bus, spawn=launcher, port_holders=lambda port: ["640623 moteus_tool"]
        ),
    )
    (event,) = conform(contract, refused)
    assert event.code == "ActionBlocked" and event.args["reason"] == "PortBusy"
    assert launched == [], "a held port never launches tview"
    assert bus.opens == [] and bus.frames == [], "a held port is never scanned"
    assert not rig.bus_lock.exists() or lock_is_free(rig.bus_lock), "the bus lock is not left held"


def test_open_console_with_the_port_free_launches_tview_and_returns_its_pid(rig, contract):
    launched = []

    def launcher(argv, log_path):
        launched.append((list(argv), log_path))
        return 4242

    done = diagnostics.act(
        SERIAL,
        "open_console",
        confirm=token_for("open_console"),
        options=options_for(rig, inventory=None),
        seams=act_seams(rig, healthy_bus(), spawn=launcher, port_holders=lambda port: []),
    )
    (event,) = conform(contract, done)
    tview_argv = [sys.executable, WRAPPER, rig.tview, "-t", "1,14,15", "--fdcanusb", rig.by_id]
    assert [argv for argv, _log in launched] == [tview_argv]
    assert event.code == "ActionCompleted" and "pid 4242" in event.message
    assert event.args["pid"] == 4242 and event.args["command"] == tview_argv
    assert event.args["log"] == str(launched[0][1])
    assert lock_is_free(rig.bus_lock)
