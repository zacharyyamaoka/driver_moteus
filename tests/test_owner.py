"""``driver_moteus_owner``: one fdcanusb's parts as ONE like_keras deployment (io-diagnostics PEP 0014), on fakes only.

The rulers: the sheet lists ``self`` (the adapter's own row) as robot_components' CanBusComponent and ``can<id>`` as
ServoComponent, flat under the adapter's system, and exposes current_state / current_config / diagnostics of each; the adapter is opened ONCE for all of them, the bus's text
lines included; a port another process holds gets a system that opens nothing at all.
"""

from __future__ import annotations

import asyncio
import inspect
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

moteus = pytest.importorskip("moteus")
pytest.importorskip("like_keras")
pytest.importorskip("robot_components")
pytest.importorskip("robot_drivers.component")

from robot_msgs.control import CanBusStatus, ServoState
from test_part_real_backend import FakeBoardTransport

import driver_moteus_owner as owner
from driver_moteus.fdcanusb_part import FdcanusbTwin
from driver_moteus.layout import Seams, layout
from driver_moteus_owner import PORTS, PortRefused, adapter_deployment, adapter_system

SERIAL = "272813EF"
PREFIX = f"fdcanusb_{SERIAL}"


# ------------------------------------------------------------------------------------------- a fake fdcanusb device


class FakeSerial:
    """The device's AioSerial: a text line written is answered by an FdcanusbTwin through moteus's own handlers."""

    def __init__(self, device: FakeDevice) -> None:
        self.device, self.written = device, []

    def write(self, data: bytes) -> None:
        self.written.append(data)
        asyncio.get_running_loop().create_task(self.device.answer(data.decode().strip()))

    async def drain(self) -> None:
        pass


class FakeDevice:
    def __init__(self, twin: FdcanusbTwin) -> None:
        self.twin = twin
        self._command_lock = asyncio.Lock()
        self._ok_waiters: list = []
        self._serial = FakeSerial(self)

    async def _handle_other_response(self, line: bytes) -> None:
        raise RuntimeError(f"moteus's reader dies on {line!r}")  # what moteus 1.0.0 does; the owner replaces it

    async def answer(self, command: str) -> None:
        answered = False
        for line in self.twin.answer(command):
            await asyncio.sleep(0.0004)  # the real adapter's answer latency (272813EF, 2026-12-11)
            waiter = next((w for w in self._ok_waiters if not w.done()), None)
            if line.startswith("rcv"):
                continue
            if line.startswith("OK") and answered:
                continue  # WHY: the real adapter sends no OK behind an answer line (measured: none in 150 ms)
            answered = True
            if line.startswith("OK"):
                if waiter is not None:
                    waiter.set_result(None)
            elif line.startswith("ERR"):
                if waiter is not None:
                    waiter.set_exception(RuntimeError(f"Error: {line}"))
            else:
                await self._handle_other_response(line.encode())


class Boards:
    """Several FakeBoardTransport boards on one bus, each answering its own id (frames routed by destination)."""

    def __init__(self, ids) -> None:
        import test_part_real_backend as real

        self.boards = {i: FakeBoardTransport(conf={**real.CONF, "id.id": i}) for i in ids}
        self.frames: list[bytes] = []
        self.closed = False

    async def cycle(self, commands, *args, **kwargs):
        results = []
        for command in commands:
            self.frames.append(bytes(command.data))
            board = self.boards.get(command.destination)
            if board is None:
                continue
            board.frames.append(bytes(command.data))
            results += [SimpleNamespace(**{**vars(r), "id": command.destination})
                        for r in board._reply(bytes(command.data))]
        return results

    async def write(self, command, *args, **kwargs):
        await self.cycle([command])

    async def read(self, *args, **kwargs):
        await asyncio.Event().wait()

    def close(self) -> None:
        self.closed = True


class FakeMoteus:
    """moteus whose Fdcanusb is one fake adapter: CAN 11 answers (FakeBoardTransport), the line is an FdcanusbTwin."""

    def __init__(self, ids=(11, 12)) -> None:
        self.opens: list[str] = []
        self.board = Boards(ids)
        self.twin = FdcanusbTwin(SERIAL)
        self.devices: list[FakeDevice] = []
        self.module = SimpleNamespace(**{n: getattr(moteus, n) for n in dir(moteus) if not n.startswith("__")})
        self.module.Fdcanusb = self.fdcanusb

    def fdcanusb(self, path=None, **kwargs):
        asyncio.get_running_loop()  # WHY: like moteus's AioSerial, it must be built inside a running loop
        self.opens.append(path)
        device = FakeDevice(self.twin)
        self.devices.append(device)
        transport = self.board
        # moteus 1.0.0's shape: Fdcanusb is a TransportWrapper (no devices()) over Transport([FdcanusbDevice])
        transport._transport = SimpleNamespace(devices=lambda: [device])
        return transport


def _by_id_dir(tmp_path: Path) -> Path:
    directory = tmp_path / "by-id"
    directory.mkdir(exist_ok=True)
    (directory / f"usb-mjbots_fdcanusb_{SERIAL}-if01").write_text("")
    return directory


@pytest.fixture
def no_tty(monkeypatch):
    """Any real open of a serial port fails the test."""
    import serial

    def refuse(*args, **kwargs):
        raise AssertionError("opened a real serial port")

    monkeypatch.setattr(serial, "Serial", refuse)
    monkeypatch.setattr(moteus, "Fdcanusb", refuse)


def _seams(tmp_path: Path, fake: FakeMoteus | None = None, holders=()) -> Seams:
    return Seams(port_holders=lambda port: list(holders), bus_lock=tmp_path / "bus.lock", by_id_dir=_by_id_dir(tmp_path),
                 moteus=fake.module if fake is not None else None)


def _scanned(tmp_path: Path, ids=(11, 12)):
    return layout(SERIAL, seams=Seams(port_holders=lambda port: [], bus_lock=tmp_path / "bus.lock",
                                      by_id_dir=_by_id_dir(tmp_path), scan=lambda *a: {i: "" for i in ids}))


# ------------------------------------------------------------------------------------------------------------ tests


def test_the_sheet_lists_the_bus_and_each_board_and_exposes_three_ports_each(tmp_path, no_tty):
    fake = FakeMoteus()
    deployment = adapter_deployment(SERIAL, layout_result=_scanned(tmp_path), seams=_seams(tmp_path, fake))
    sheet = deployment.describe()
    impls = {name: entry["impl"] for name, entry in sheet["components"].items()}
    assert impls == {f"{PREFIX}.self": "robot_components.can_bus:CanBusComponent",
                     f"{PREFIX}.can11": "robot_components.servo:ServoComponent",
                     f"{PREFIX}.can12": "robot_components.servo:ServoComponent"}
    exposed = sheet["exposed"]
    assert exposed == {f"{component}__{port}": f"{PREFIX}.{component}.{port}"
                       for component in ("self", "can11", "can12") for port in PORTS}
    assert len(fake.opens) <= 1  # describing may read settings, through the one shared open


def test_one_open_serves_every_board_and_the_bus_lines(tmp_path, no_tty):
    fake = FakeMoteus(ids=(11,))
    system = adapter_system(SERIAL, layout_result=_scanned(tmp_path, ids=(11,)), seams=_seams(tmp_path, fake))
    parts = system.__dict__["parts"]
    try:
        state = parts["can11"].read()
        status = parts["self"].read()
        settings = parts["self"].settings()
    finally:
        system.__dict__["adapter"].shutdown()
    assert isinstance(state, ServoState) and state.name == ("CAN 11",)
    assert isinstance(status, CanBusStatus) and status.state == "active" and status.header.frame_id == f"fdcanusb {SERIAL}"
    assert (settings.nominal_bitrate, settings.data_bitrate) == (1e6, 5e6)
    assert len(fake.opens) == 1 and system.__dict__["adapter"].opens == 1
    assert "can status" in fake.twin.written and "conf get can.bitrate" in fake.twin.written
    assert fake.board.closed  # shutdown closed the one transport
    import test_part_real_backend as real

    for board in fake.board.boards.values():
        real.assert_only_reads(board)


def test_a_running_deployment_reads_through_one_open_and_stop_closes_it(tmp_path, no_tty):
    fake = FakeMoteus()
    deployment = adapter_deployment(SERIAL, hz=20.0, layout_result=_scanned(tmp_path, ids=(11,)),
                                    seams=_seams(tmp_path, fake))
    deployment.start()
    try:
        time.sleep(1.5)
    finally:
        deployment.stop()
    assert len(fake.opens) == 1 and fake.board.closed
    assert fake.twin.written.count("can status") >= 2


def test_a_held_port_builds_one_component_that_opens_nothing(tmp_path, no_tty):
    held = layout(SERIAL, seams=_seams(tmp_path, holders=["3212 python3"]))
    assert "3212 python3" in held.note
    deployment = adapter_deployment(SERIAL, layout_result=held, seams=_seams(tmp_path, holders=["3212 python3"]))
    sheet = deployment.describe()
    assert list(sheet["components"]) == [f"{PREFIX}.self"]
    deployment.start()
    try:
        time.sleep(0.3)  # every step's read is refused inside the part; no_tty fails the test on any real open
    finally:
        deployment.stop()
    system = adapter_system(SERIAL, layout_result=held, seams=_seams(tmp_path))
    assert system.__dict__["adapter"] is None  # no shared opener exists at all
    with pytest.raises(RuntimeError, match="3212 python3"):
        system.__dict__["parts"]["self"].read()


def test_the_shared_adapter_refuses_a_port_taken_after_the_scan(tmp_path, no_tty):
    holders: list[str] = []
    fake = FakeMoteus()
    seams = Seams(port_holders=lambda port: list(holders), bus_lock=tmp_path / "bus.lock",
                  by_id_dir=_by_id_dir(tmp_path), moteus=fake.module)
    system = adapter_system(SERIAL, layout_result=_scanned(tmp_path, ids=(11,)), seams=seams)
    holders.append("4242 tview")
    with pytest.raises(PortRefused, match="4242 tview"):
        system.__dict__["adapter"].open_line(system.__dict__["adapter"].port)
    assert fake.opens == []


def test_adapter_deployment_needs_only_the_serial():
    signature = inspect.signature(adapter_deployment)
    required = [p for p in signature.parameters.values()
                if p.default is inspect.Parameter.empty and p.kind not in (p.VAR_KEYWORD, p.VAR_POSITIONAL)]
    assert [p.name for p in required] == ["serial"]
    assert {"adapter_deployment", "adapter_system"} <= set(owner.__all__)


# ---------------------------------------------------------------------------------------- the owner process (CLI)


def _short_runtime(monkeypatch) -> Path:
    import tempfile

    runtime = Path(tempfile.mkdtemp(prefix="lk", dir="/tmp"))  # WHY short: a unix socket path is at most 107 bytes
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(runtime))
    return runtime


def test_the_device_key_is_usb_vid_pid_serial_at_port():
    from robot_msgs.control import Can, Usb

    found = [Can(SERIAL), Usb(0x1209, 0x2323, serial=SERIAL, port_path="1-3")]
    assert owner.device_key(SERIAL, discover=lambda: found) == f"usb:1209:2323:{SERIAL}@1-3"
    with pytest.raises(PortRefused):
        owner.device_key("DEADBEEF", discover=lambda: found)


def test_serve_links_the_key_to_the_deployment_socket_and_removes_it_on_stop(tmp_path, monkeypatch, no_tty):
    import os
    import threading

    runtime = _short_runtime(monkeypatch)
    key = f"usb:1209:2323:{SERIAL}@1-3"
    monkeypatch.setattr(owner, "device_key", lambda serial: key)
    fake, stop, said = FakeMoteus(ids=(11,)), threading.Event(), []
    outcome = {}
    thread = threading.Thread(target=lambda: outcome.update(code=owner.serve(
        SERIAL, stop=stop, ready=said.append, layout_result=_scanned(tmp_path, ids=(11,)), seams=_seams(tmp_path, fake))))
    thread.start()
    link = runtime / "like_keras" / f"{key}.sock"
    deadline = time.monotonic() + 10
    while not said and time.monotonic() < deadline:
        time.sleep(0.05)
    try:
        assert said == [f"ready {key}"]
        assert link.is_symlink() and owner._answers(str(link))
        assert os.readlink(link).endswith(f"fdcanusb_{SERIAL}.sock")
    finally:
        stop.set()
        thread.join(10)
    assert outcome["code"] == 0 and not os.path.lexists(link) and fake.board.closed


def test_serve_refuses_when_another_owner_answers(tmp_path, monkeypatch, no_tty):
    import socket

    runtime = _short_runtime(monkeypatch)
    key = f"usb:1209:2323:{SERIAL}@1-3"
    monkeypatch.setattr(owner, "device_key", lambda serial: key)
    monkeypatch.setattr(owner, "adapter_deployment", lambda *a, **k: pytest.fail("built a second owner"))
    (runtime / "like_keras").mkdir()
    live = socket.socket(socket.AF_UNIX)
    live.bind(str(runtime / "like_keras" / f"{key}.sock"))
    live.listen(1)
    try:
        assert owner.serve(SERIAL) == 2
    finally:
        live.close()


def test_serve_refuses_a_held_port_and_opens_nothing(tmp_path, monkeypatch, no_tty):
    _short_runtime(monkeypatch)
    monkeypatch.setattr(owner, "device_key", lambda serial: f"usb:1209:2323:{SERIAL}@1-3")
    held = layout(SERIAL, seams=_seams(tmp_path, holders=["3212 python3"]))
    assert owner.serve(SERIAL, layout_result=held, seams=_seams(tmp_path, holders=["3212 python3"])) == 2


# ------------------------------------------------------------------------------------------------ the read rate


def test_boards_run_at_the_servo_rate_on_their_own_thread_and_the_adapter_apart(tmp_path, no_tty):
    """WHY (measured on 272813EF, 2026-12-11): the adapter's ``can status`` line costs ~31 ms; on the boards' thread it
    held six boards at ~23 Hz, under ServoDiagnostics' 45 Hz floor."""
    deployment = adapter_deployment(SERIAL, layout_result=_scanned(tmp_path), seams=_seams(tmp_path, FakeMoteus()))
    groups = {tuple(group["order"]): group["hz"] for group in deployment.describe()["groups"]}
    assert groups == {(f"{PREFIX}.self",): owner.ADAPTER_HZ, (f"{PREFIX}.can11", f"{PREFIX}.can12"): owner.BOARD_HZ}
    assert owner.BOARD_HZ >= 45.0  # ServoDiagnostics' rate warn floor


def test_a_slow_adapter_line_does_not_slow_the_boards(tmp_path, no_tty, monkeypatch):
    fake = FakeMoteus(ids=(11, 12))
    real_answer = FakeDevice.answer

    async def slow_answer(self, command):  # the real adapter's ``can status``: ~31 ms before its line ends
        await asyncio.sleep(0.03)
        await real_answer(self, command)

    monkeypatch.setattr(FakeDevice, "answer", slow_answer)
    deployment = adapter_deployment(SERIAL, layout_result=_scanned(tmp_path), seams=_seams(tmp_path, fake))
    deployment.start()
    try:
        time.sleep(0.5)  # settle: the first reads also read each part's settings
        before = {can_id: len(board.frames) for can_id, board in fake.board.boards.items()}
        time.sleep(1.0)
        after = {can_id: len(board.frames) for can_id, board in fake.board.boards.items()}
    finally:
        deployment.stop()
    rates = {can_id: after[can_id] - before[can_id] for can_id in before}
    assert all(rate >= 45 for rate in rates.values()), rates


# ------------------------------------------------------------------- utilities over the served socket (RobotDx, lane D)


def test_owner_exposes_request_response_per_component(tmp_path, no_tty):
    """Each child's ``request`` (In) and ``response`` (Out) are on the boundary as ``<child>__request`` /
    ``<child>__response``, beside the three read ports, so ``lk call <addr> can11__request ...`` reaches a utility."""
    fake = FakeMoteus()
    deployment = adapter_deployment(SERIAL, layout_result=_scanned(tmp_path), seams=_seams(tmp_path, fake))
    exposed = deployment.describe()["exposed"]
    for component in ("self", "can11", "can12"):
        assert exposed[f"{component}__request"] == f"{PREFIX}.{component}.request"
        assert exposed[f"{component}__response"] == f"{PREFIX}.{component}.response"
        for port in ("current_state", "current_config", "diagnostics"):
            assert exposed[f"{component}__{port}"] == f"{PREFIX}.{component}.{port}"
    from like_keras.attach import exposed_ports

    directions = {name: port["dir"] for name, port in exposed_ports(deployment.describe()).items()}
    assert directions["can11__request"] == "in" and directions["can11__response"] == "out"


def test_lk_call_dry_run_reset_on_twin_board_answers_done(tmp_path, monkeypatch, no_tty):
    """``lk call <addr> can11__request '{verb: reset, args: [1.0]}'`` dry-runs the board's reset through the served
    socket: status done, dry_run true. The board is the firmware twin (no metal); the scan and the adapter are faked."""
    import json
    import subprocess
    import sys

    from driver_moteus.part import MoteusServoPart

    _short_runtime(monkeypatch)
    monkeypatch.setattr(owner, "_shared_board", lambda can_id, serial, shared: MoteusServoPart(f"CAN {can_id}",
                                                                                                can_id=can_id))
    fake = FakeMoteus(ids=(11,))
    deployment = adapter_deployment(SERIAL, layout_result=_scanned(tmp_path, ids=(11,)), seams=_seams(tmp_path, fake))
    address = deployment.describe()["attach"]["socket"]
    deployment.start()
    try:
        ran = subprocess.run([sys.executable, "-m", "like_keras.cli", "call", address, "can11__request",
                              "{verb: reboot, args: [1.0]}", "--timeout", "10"],
                             capture_output=True, text=True, timeout=60, stdin=subprocess.DEVNULL)
    finally:
        deployment.stop()
    assert ran.returncode == 0, ran.stdout + ran.stderr
    answer = json.loads(ran.stdout.strip().splitlines()[-1])
    assert answer["ok"] is True and answer["reply_port"] == "can11__response", answer
    reply = answer["reply"]
    assert reply["status"] == "done", reply
    meta = reply["header"]["meta"]
    # WHY "reboot": robot_models PEP 0016 renamed the part utility run('reset') to run('reboot') (robot_components main).
    assert meta["utility"] == "reboot" and json.loads(meta["dry_run"]) is True and json.loads(meta["ok"]) is True


def test_a_console_line_holds_the_wire_only_until_its_one_answer(tmp_path, no_tty):
    """Measured on 272813EF (2026-12-11): ``can status`` and ``conf get`` answer ONE line ~0.4 ms after the write and
    never an OK behind it; an unknown key answers ``ERR`` alone. A line exchange that then waited for silence held the
    command lock 5.7 ms twice a second, and six board reads (~5.4 ms) plus that wait overran the 10 ms board tick:
    "2 ticks skipped" on every board. So the exchange ends at its first answer line, OK or ERR."""
    fake = FakeMoteus(ids=(11,))
    system = adapter_system(SERIAL, layout_result=_scanned(tmp_path, ids=(11,)), seams=_seams(tmp_path, fake))
    shared = system.__dict__["adapter"]
    try:
        line = shared.open_line(shared.port)
        line.write(b"can status\n")  # warm up: the owner loop and the fake's first answer
        held = []
        for _ in range(20):
            started = time.perf_counter()
            line.write(b"can status\n")
            held.append(time.perf_counter() - started)
        assert line.readline().startswith(b"lec=")
        assert sorted(held)[len(held) // 2] < 0.004, f"median {sorted(held)[len(held) // 2] * 1000:.1f} ms"
        line.reset_input_buffer()
        line.write(b"conf get no.such.key\n")
        assert line.readline().startswith(b"ERR")
    finally:
        shared.shutdown()
