"""``MoteusServoPart(backend="real")``: the robot_models part over a real board's transport, read-only, on a fake board.

Pendulum Milestone 1 (2026-12-10): the CAN 11 pendulum is READ through the like_keras part interface on the metal, with
zero motion. These tests run the same code path with the fdcanusb swapped for ``FakeBoardTransport``: the real
``moteus.Controller`` / ``moteus.Stream`` build the frames, the frame budget guard judges them, and the fake answers
as a board would (query registers, the console's ``conf get``). No hardware, no serial port.

The rulers (written before the backend existed, red until it did):

- ``read()`` is a ``ServoState`` in SI (the board's revolutions as radians);
- ``settings()`` is a ``ServoSettings`` from the board's ``conf get`` values;
- read-only refuses ``command()`` / ``configure()`` / ``identify`` and NO frame it ever sends writes a register or a
  console line other than a read (``conf get``, ``conf enumerate``, ``tel stop/schema/fmt/get``);
- every await on the transport is bounded: a board that never answers is an error within the bound, never a hang;
- ``check_comms`` reads the board's identity (uuid, firmware git hash -> release);
- ``robot_components.hardware.part_component`` serves it on its ports.
"""

from __future__ import annotations

import asyncio
import math
import struct
import time
import uuid as uuid_module
from types import SimpleNamespace

import numpy as np
import pytest

moteus = pytest.importorskip("moteus")

from robot_msgs.control import ServoCommand, ServoSettings, ServoState  # noqa: E402

from driver_moteus import MoteusConfig  # noqa: E402
from driver_moteus import frame_budget  # noqa: E402
from driver_moteus import part as part_module  # noqa: E402
from driver_moteus.part import MoteusServoPart, QueryOnlyTransport, ReadOnlyRefusal  # noqa: E402

CAN_ID = 11
BOARD_UUID = uuid_module.UUID("e68d08fb-1234-4abc-8def-0123456789ab")
POSITION_REV = 0.25
VELOCITY_REV_S = -0.5
TORQUE_NM = 0.125
GIT_HASH = "657b5c5d1f" + "0" * 30
# The board's config values the settings read (CAN 11's schedule: max_current 20 A, Kv 0 -> the firmware's default Kt)
CONF = {"id.id": 11, "servo.max_current_A": 20.0, "servo.max_velocity": 2.5, "servo.default_timeout_s": 0.1,
        "motor.Kv": 0.0, "motor_position.rotor_to_output_ratio": 0.1}
READ_LINES = (b"conf get ", b"conf enumerate ", b"tel stop", b"tel schema ", b"tel fmt ", b"tel get ")


class FakeBoardTransport:
    """One moteus board on a fake fdcanusb: answers query frames with registers and its console with ``conf get``.

    Records every frame's payload (``frames``) and every console line (``console_lines``) so a test can prove what was
    sent. ``hang=True``: nothing ever answers (an unpowered board on moteus 1.0.0's unbounded fdcanusb transaction).
    """

    def __init__(self, *, hang: bool = False, conf: dict | None = None) -> None:
        self.hang = hang
        self.conf = dict(CONF if conf is None else conf)
        self.frames: list[bytes] = []
        self.console_lines: list[bytes] = []
        self._console_in = b""
        self._console_out = b""
        self.closed = False

    def _console(self, data: bytes) -> None:
        self._console_in += data
        while b"\n" in self._console_in:
            line, self._console_in = self._console_in.split(b"\n", 1)
            line = line.strip()
            self.console_lines.append(line)
            if line.startswith(b"conf get "):
                key = line[len(b"conf get "):].decode()
                answer = (f"{self.conf[key]}" if key in self.conf else "ERR unknown group").encode()
                self._console_out += answer + b"\r\n"
            elif line.startswith(b"tel stop"):
                self._console_out += b"OK\r\n"
            elif line:
                self._console_out += b"ERR unknown command\r\n"

    def _reply(self, data: bytes) -> list:
        subframes = frame_budget._parse_request(data)
        kinds = {subframe.kind for subframe in subframes}
        if "diagnostic write" in kinds:
            for subframe in subframes:
                if subframe.kind == "diagnostic write":
                    self._console(subframe.data)
            return []
        poll = next((subframe for subframe in subframes if subframe.kind == "poll"), None)
        if poll is not None:
            chunk, self._console_out = self._console_out[:poll.ask], self._console_out[poll.ask:]
            return [SimpleNamespace(id=CAN_ID, data=chunk)]
        if "flow poll" in kinds:
            return []  # firmware without flow control: moteus.Stream's probe falls back to plain polls
        registers = {subframe.register for subframe in subframes if subframe.kind == "read"}
        if int(moteus.Register.UUID1) in registers:
            words = struct.unpack("<4i", BOARD_UUID.bytes)
            values = {moteus.Register.UUID1: words[0], moteus.Register.UUID2: words[1],
                      moteus.Register.UUID3: words[2], moteus.Register.UUID4: words[3],
                      moteus.Register.UUID_MASK_CAPABLE: 1}
            return [SimpleNamespace(id=CAN_ID, values=values)]
        values = {moteus.Register.MODE: 0, moteus.Register.POSITION: POSITION_REV,
                  moteus.Register.VELOCITY: VELOCITY_REV_S, moteus.Register.TORQUE: TORQUE_NM,
                  moteus.Register.VOLTAGE: 24.0, moteus.Register.TEMPERATURE: 31.0, moteus.Register.FAULT: 0}
        return [SimpleNamespace(id=CAN_ID, values=values)]

    async def cycle(self, commands, *args, **kwargs):
        commands = list(commands)
        for command in commands:
            self.frames.append(bytes(command.data))
        if self.hang:
            await asyncio.Event().wait()
        results = []
        for command in commands:
            results += self._reply(bytes(command.data))
        return results

    async def write(self, command, *args, **kwargs):
        await self.cycle([command])

    async def read(self):
        await asyncio.Event().wait()

    def close(self) -> None:
        self.closed = True


def make_part(transport, **options) -> MoteusServoPart:
    return MoteusServoPart("can11_hinge", MoteusConfig(), backend="real", can_id=CAN_ID, transport=transport,
                           **options)


def assert_only_reads(transport: FakeBoardTransport) -> None:
    """The safety ruler: no register write in any frame, and every console line a read."""

    for payload in transport.frames:
        kinds = [subframe.kind for subframe in frame_budget._parse_request(payload)]
        assert "write" not in kinds, f"a register write went out: {payload.hex()}"
    for line in transport.console_lines:
        assert line.startswith(READ_LINES), f"a console line that is not a read went out: {line!r}"


@pytest.fixture
def board():
    return FakeBoardTransport()


def test_backend_real_builds_the_real_part_and_the_twin_stays_the_default(board):
    servo = make_part(board)
    assert isinstance(servo, MoteusServoPart) and servo.simulated is False and servo.read_only is True
    twin = MoteusServoPart("hinge")
    assert type(twin) is MoteusServoPart and twin.simulated is True
    servo.close()
    twin.close()


def test_real_backend_needs_a_named_adapter():
    """WHY: with no adapter named, moteus autodetect takes whichever fdcanusb sorts first (skill moteus-fdcanusb)."""

    with pytest.raises(ValueError, match="adapter"):
        MoteusServoPart("can11_hinge", MoteusConfig(), backend="real", can_id=CAN_ID)


def test_read_is_a_servo_state_in_si(board):
    servo = make_part(board)
    state = servo.read()
    assert isinstance(state, ServoState) and state.name == ("can11_hinge",)
    assert state.position[0] == pytest.approx(POSITION_REV * 2 * math.pi)
    assert state.velocity[0] == pytest.approx(VELOCITY_REV_S * 2 * math.pi)
    assert state.effort[0] == pytest.approx(TORQUE_NM)
    assert state.voltage[0] == pytest.approx(24.0) and state.fault[0] == 0
    assert servo.read().seq == state.seq + 1
    assert_only_reads(board)
    servo.close()
    assert board.closed is False  # an injected transport is the caller's to close


def test_settings_is_servo_settings_from_the_boards_conf(board):
    servo = make_part(board)
    settings = servo.settings()
    assert isinstance(settings, ServoSettings)
    # max_effort = max_current_A x Kt / rotor_to_output_ratio; Kv 0 -> the firmware's default Kt (0.1 N.m/A)
    assert settings.max_effort == pytest.approx(20.0 * 0.1 / 0.1)
    assert settings.max_velocity == pytest.approx(2.5 * 2 * math.pi)
    assert settings.watchdog_timeout == pytest.approx(0.1)
    # the id.id bracket: read before the first key and after the last
    keys = [line for line in board.console_lines if line.startswith(b"conf get ")]
    assert keys[0] == keys[-1] == b"conf get id.id"
    assert_only_reads(board)
    servo.close()


def test_settings_refuses_answers_from_another_board(board):
    """A console out of step (or another id answering) must never be shown as this board's settings."""

    board.conf["id.id"] = 12
    servo = make_part(board)
    with pytest.raises(Exception, match="id.id"):
        servo.settings()
    servo.close()


def test_read_only_refuses_command_configure_and_identify_sending_nothing(board):
    servo = make_part(board)
    servo.read()
    sent = len(board.frames)
    with pytest.raises(ValueError, match="read-only"):
        servo.command(ServoCommand(name=("can11_hinge",), position=np.array([0.1]), velocity=np.zeros(1)))
    with pytest.raises(ValueError, match="read-only"):
        servo.command(ServoCommand(name=("can11_hinge",), position=np.array([0.0]), mode=("stop",)))
    assert len(board.frames) == sent
    with pytest.raises(ValueError, match="read-only"):
        servo.configure(ServoSettings(max_effort=1.0))
    assert "identify" not in {utility.name for utility in servo.utilities()}
    with pytest.raises(KeyError):
        servo.run("identify")  # not offered: identify is a wiggle (motion)
    with pytest.raises(ValueError, match="read-only"):
        servo._identify()  # and refused even when reached directly
    assert_only_reads(board)
    servo.close()


def test_a_commanding_part_needs_its_caps_named():
    """read_only=False (the commanding half, tests/test_part_real_command.py) is refused without its caps."""

    with pytest.raises(ValueError, match="max_effort_nm"):
        make_part(FakeBoardTransport(), read_only=False)


@pytest.mark.parametrize("frame", ["position", "stop", "conf set", "conf write"])
def test_the_query_only_transport_refuses_every_frame_that_is_not_a_read(frame):
    """The structural guarantee under the part: even code that bypasses the part's refusals cannot move the board."""

    board = FakeBoardTransport()
    wire = QueryOnlyTransport(board)
    controller = moteus.Controller(id=CAN_ID, transport=board)
    command = {
        "position": lambda: controller.make_position(position=0.1, query=True),
        "stop": lambda: controller.make_stop(query=True),
        "conf set": lambda: controller.make_diagnostic_write(b"conf set servo.max_current_A 1\n"),
        "conf write": lambda: controller.make_diagnostic_write(b"conf write\n"),
    }[frame]()
    with pytest.raises(ReadOnlyRefusal):
        asyncio.run(wire.cycle([command]))
    assert board.frames == []


def test_the_query_only_transport_refuses_a_write_line_split_across_frames():
    board = FakeBoardTransport()
    wire = QueryOnlyTransport(board)
    controller = moteus.Controller(id=CAN_ID, transport=board)
    with pytest.raises(ReadOnlyRefusal):
        asyncio.run(wire.cycle([controller.make_diagnostic_write(b"conf s")]))
    assert board.frames == []


def test_the_query_only_transport_passes_reads():
    board = FakeBoardTransport()
    wire = QueryOnlyTransport(board)
    controller = moteus.Controller(id=CAN_ID, transport=board)
    replies = asyncio.run(wire.cycle([controller.make_query()]))
    assert replies and board.frames
    asyncio.run(wire.cycle([controller.make_diagnostic_write(b"conf get id.id\n")]))
    assert board.console_lines == [b"conf get id.id"]


def test_every_transport_await_is_bounded():
    """moteus 1.0.0 never bounds a reply from a real fdcanusb: a silent board must be an error within the bound."""

    board = FakeBoardTransport(hang=True)
    servo = make_part(board, reply_timeout_s=0.05, console_timeout_s=0.05)
    started = time.monotonic()
    with pytest.raises(Exception):
        servo.read()
    with pytest.raises(Exception):
        servo.settings()
    result = servo.run("check_comms")
    assert result.ok is False
    assert time.monotonic() - started < 3.0
    assert servo.diagnostics().level == "error"
    servo.close()


def test_a_dropped_first_reply_is_retried_once(board):
    """fdcanusb firmware 0.1-20260216+: the first reply after 1 s of quiet is dropped (skill moteus-fdcanusb)."""

    real_cycle, dropped = board.cycle, []

    async def drop_first(commands, *args, **kwargs):
        if not dropped:
            dropped.append(True)
            await asyncio.Event().wait()
        return await real_cycle(commands, *args, **kwargs)

    board.cycle = drop_first
    servo = make_part(board, reply_timeout_s=0.05)
    assert servo.read().position[0] == pytest.approx(POSITION_REV * 2 * math.pi)
    servo.close()


def test_check_comms_reads_the_boards_identity(board, monkeypatch, tmp_path):
    release = tmp_path / "releases" / "firmware_v1.1.2"
    release.mkdir(parents=True)
    (release / "moteus-fw-1.1.2+g657b5c5d1f.elf").write_bytes(b"")

    async def git_hash(stream, moteus_module):
        return GIT_HASH

    monkeypatch.setattr(part_module, "read_firmware_git_hash", git_hash)
    servo = make_part(board, firmware_cache=tmp_path)
    result = servo.run("check_comms")
    assert result.ok, result.message
    assert result.values["can_id"] == CAN_ID
    assert result.values["uuid"] == str(BOARD_UUID)
    assert result.values["git_hash"] == GIT_HASH and result.values["firmware"] == "1.1.2"
    assert result.values["read_ms"] >= 0.0
    assert_only_reads(board)
    servo.close()


def test_like_keras_part_component_serves_the_real_part(board, monkeypatch, tmp_path):
    lk = pytest.importorskip("like_keras")
    from like_keras.data_recorder import DataRecorder
    from robot_components.hardware import part_component, utility_result
    from robot_msgs.interaction import CommandRequest
    from robot_msgs.std import Header

    async def git_hash(stream, moteus_module):
        return GIT_HASH

    monkeypatch.setattr(part_module, "read_firmware_git_hash", git_hash)

    class Rows:
        def __init__(self):
            self.rows = []

        def open(self, *arguments, **keywords):
            pass

        def write(self, topic, value, time_s, *arguments, **keywords):
            self.rows.append((topic, value, time_s))

        def frame(self, *arguments, **keywords):
            pass

        def close(self):
            pass

    class AskOnce(lk.Component):
        request = lk.Out(CommandRequest)

        def forward(self):
            return CommandRequest(header=Header(stamp=0.0), request_id="comms-1", source="test", text="",
                                  verb="check_comms")

    servo = make_part(board)
    joint = part_component(servo)
    assert "identify" not in [name for name, *_ in joint.params.utilities]
    rows = Rows()
    with lk.System("bench") as cell:
        asker = AskOnce()
        joint(utility_request=asker.request)
    deployment = lk.Deployment(cell, realtime=False, recorder=DataRecorder(rows))
    deployment.place(asker, hz=10.0)
    deployment.place(joint, hz=joint.params.hz)
    try:
        deployment.start(until=0.05)
    finally:
        deployment.stop()
        servo.close()
    reads = [value for topic, value, _ in rows.rows if topic.endswith(".read")]
    settings = [value for topic, value, _ in rows.rows if topic.endswith(".settings")]
    responses = [value for topic, value, _ in rows.rows if topic.endswith(".utility_response")]
    assert len(reads) >= 3 and all(isinstance(state, ServoState) for state in reads)
    assert reads[0].position[0] == pytest.approx(POSITION_REV * 2 * math.pi)
    assert settings and isinstance(settings[0], ServoSettings)
    comms = utility_result(responses[0])
    assert comms.ok and comms.values["uuid"] == str(BOARD_UUID)
    assert_only_reads(board)
