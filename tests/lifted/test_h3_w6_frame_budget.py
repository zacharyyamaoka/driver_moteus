"""H3 wave 6 (item 58) acceptance, driver_moteus: one frame budget for every moteus sender.

What is pinned (``src/dev/bam_rig_loop/briefs/H3.md`` "H3 wave 6" and "Wave 6 results"):

- **The request.** A frame's data is at most 64 B, one CAN-FD frame: the fdcanusb firmware copies
  the hex into ``char data[64]`` with no bound (``can_manager.cc`` l.630-639) and sends a
  zero-length frame past 64 (``RoundUpDlc``, ``fdcan.cc`` l.41).
- **The reply**, when the frame asks for one, comes back whole. moteus 1.0.0's mjlib
  (``micro_server.cc`` at 0dacef30) caps the reply at the transport's 64 B (l.229-235), stops the
  frame once fewer than ``kResponseTailReserve`` = 5 + 2 + 16 = 23 B of it remain (l.289-296;
  ``format.h`` l.155-157), dropping every later subframe without an error, and answers a register
  read that no longer fits with a READ_ERROR (l.741-751). So every subframe starts within the
  reply's first 41 B and every register read ends within 64 B. That is stricter than "the reply is
  at most 64 B", and it is what the rigs measured: L0's 57 B query lost VOLTAGE, TEMPERATURE and
  FAULT in 500 of 500 replies (``reports/media/live-backends-2026-10-03/hw/README.md``), the
  dog-leg's 51 B all-F32 snapshot lost FAULT (``dog_leg_hardware.py``), and both 42 B queries came
  back whole.
- **A diagnostic poll** is sized by the firmware itself (at most 41 B copied, l.428-500), so
  moteus's own ``Stream`` poll of 61 B passes although moteus counts the flow poll as a 65 B reply.
  [H3 wave 6 round 2] Every other branch mjlib has (the length byte after the copy, zero-length
  polls, held flow packets, diagnostic writes, WRITE_ERROR, READ_ERROR, unknown channels, a read
  without a reply) is pinned in ``test_h3_w6r2_frame_budget.py``.
- **Before any transport.** ``check_frame_budget`` raises ``FrameBudgetError`` (a ``ValueError``)
  naming the size and the limit; ``guard_transport(...)`` and ``open_fdcanusb(...)`` judge every
  frame of a ``cycle`` (the whole batch, before any of it is handed on) and of a ``write``;
  everything else is the wrapped transport's. An object without bytes ``data`` is no moteus frame (a
  test double) and is not judged.
- **This package's senders**: ``MoteusHardware`` (by CAN id its 62 B frame goes out whole; an
  injected UUID-addressed controller's 69 B frame raises before its transport; with no transport,
  moteus's default one is resolved at first use, as before, and guarded);
  ``utils/can_bus_triage.py``
  (scan and load pass), ``utils/moteus_swap_ids.py`` and ``utils/moteus_reassign_id.py`` (their
  queries and the transport their ``Stream`` uses). ``utils/list_fdcanusb.py`` and the triage's
  discovery probe send only ``Transport.discover``'s broadcast, which moteus hands straight to the
  devices and never to ``cycle``, so its frame (7 B, reply 24 B) is checked here by value.
- **Structural**: no source file under ``src/core/mdp`` or ``src/deployments`` (tests, ``.venv`` and
  ``docs/ref`` aside; [H3 wave 6 round 2] now every live tree: ``src/core``, ``src/deployments``,
  ``src/dev``, read through aliases by ``h3_w6r2_sender_lint.py``) makes a moteus transport
  except as the argument of ``guard_transport(...)``
  (``open_fdcanusb`` is that), and none makes a moteus ``Controller`` without a transport (moteus
  would open its default one, unguarded). A new sender that forgets the guard is named here.
  [H3 wave 8] No exemption: bam_homing's shoulder rig, exempt while bam_homing did not depend on
  driver_moteus, opens its fdcanusb guarded since wave 8 (bam_homing's
  ``test_h3_w8_shoulder_frame_budget.py``), and the scan holds it to the same rule as every other
  sender: it must judge the rig's file, and a planted copy of its old opener must be named.

The oracle (``firmware_reply``) is written from the firmware source, pinned to both rigs'
measurements and to moteus's own reply arithmetic, and never imports the guard. [H3 wave 6 round 2]
It is now ``h3_w6r2_mjlib_replay.answered_whole`` (a port of mjlib's frame processing, checked
against the C++ compiled unmodified): wave 6's own arithmetic sized a poll's reply wrong and
counted error replies as nothing, and the guard was built to it. No test opens a port: moteus's
Fdcanusb and default transport are tripwires unless a test records them.

Run::

    cd ~/bam_ws/src/core/mdp/agent/actuators/driver_moteus
    env -u VIRTUAL_ENV uv run --extra test pytest -q tests/test_h3_w6_frame_budget.py
"""

from __future__ import annotations

import ast
import asyncio
import importlib.util
import struct
import sys
from dataclasses import dataclass  # [H3 wave 6 round 2] `field` went with `Replay.starts`
from importlib.metadata import version
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest

moteus = pytest.importorskip("moteus")
# [H3 wave 6 round 2] the oracle and the lint are shared with round 2's acceptance
import h3_w6r2_mjlib_replay as mjlib  # noqa: E402
import h3_w6r2_sender_lint as sender_lint  # noqa: E402
from moteus import multiplex as mp  # noqa: E402
from moteus.moteus import make_parser  # noqa: E402
from moteus.transport_device import Frame  # noqa: E402

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
UTILS = PACKAGE_ROOT / "utils"
SOURCE_ROOT = Path("/home/bam/bam_ws/src")  # driver_moteus: the bam_ws workspace lints stay in bam_ws (tests/lifted/conftest.py)
CAN_FD_BYTES = 64
TAIL_RESERVE_BYTES = 5 + 2 + 16  # mjlib kResponseTailReserve (format.h kMaxVaruintSize, kCrcSize)
LATEST_SUBFRAME_START = CAN_FD_BYTES - TAIL_RESERVE_BYTES  # 41
UUID_PREFIX = bytes.fromhex("192551cb")  # CAN 12's UUID, its first 4 bytes (L0 identity registers)
FAKE_PORT = "/dev/serial/by-id/usb-mjbots_fdcanusb_FAKE0000-if00"


def test_the_encoder_is_moteus_1_0_0():
    assert version("moteus") == "1.0.0", "every frame here is moteus 1.0.0's (the rig's library)"


@pytest.fixture(autouse=True)
def no_real_adapter(monkeypatch):
    """No test here may open a port: a real Fdcanusb or moteus's default transport raises."""

    def tripwire(what):
        def refuse(*args, **kwargs):
            raise AssertionError(f"{what} would open a real adapter in a test")

        return refuse

    monkeypatch.setattr(moteus, "Fdcanusb", tripwire("moteus.Fdcanusb"))
    monkeypatch.setattr(moteus.fdcanusb, "Fdcanusb", tripwire("moteus.fdcanusb.Fdcanusb"))
    for owner in (moteus, sys.modules["moteus.moteus"], sys.modules["moteus.transport_factory"]):
        monkeypatch.setattr(owner, "get_singleton_transport",
                            tripwire("moteus.get_singleton_transport"), raising=False)


# =========================================================================== the oracle


def _varuint(data: bytes, offset: int) -> tuple[int, int]:
    value = shift = 0
    while True:
        byte = data[offset]
        offset += 1
        value |= (byte & 0x7F) << shift
        shift += 7
        if not byte & 0x80:
            return value, offset


@dataclass
class Replay:
    """What the firmware does with one request: the reply its reads plan (moteus's
    ``expected_reply_size``), and whether it is processed and answered whole (``fits``) or what
    it loses (``lost``: "read 0x00d" for the first register read it loses)."""

    request_bytes: int
    planned_reply_bytes: int = 0
    lost: str | None = None
    why: str = ""

    @property
    def fits(self) -> bool:
        return self.request_bytes <= CAN_FD_BYTES and self.lost is None


def firmware_reply(data: bytes, reply_required: bool = True) -> Replay:
    """[H3 wave 6 round 2] An adapter over ``h3_w6r2_mjlib_replay.answered_whole``.

    WHY it changed: wave 6's own arithmetic here took a poll's reply as 4 B plus a copy sized
    after it (mjlib sizes the copy after 2 or 3 header bytes and then writes the length byte, so a
    61 B poll answers 42 B, not 41), took a zero-length poll as nothing, and took every write
    and diagnostic write as answering nothing; the guard was built to it (Codex, round 2)."""

    data = bytes(data)
    replay = Replay(len(data))
    subframes, _ = mjlib.client_subframes(data)
    for sub in subframes:
        if sub.kind != "read":
            continue
        count = sub.code & 0x3
        header = 1
        if count == 0:
            count, after = _varuint(data, sub.offset + 1)
            header += after - sub.offset - 1
        header += mjlib.varuint_size(sub.register)
        replay.planned_reply_bytes += header + count * (1, 2, 4, 4)[(sub.code >> 2) & 0x3]
    verdict = mjlib.answered_whole(data, reply_requested=reply_required)
    if not verdict.whole:
        lost = verdict.lost
        replay.lost = (f"{lost.kind} 0x{lost.register:03x}" if lost is not None
                       and lost.register is not None else verdict.why)
        replay.why = verdict.why
    return replay


def resolution(**fields: int) -> Any:
    query = moteus.QueryResolution()
    for name, value in fields.items():
        setattr(query, name, value)
    return query


# The rigs' measured queries (L0: bam_runtime's tests, L0_QUERY_GROUPS / L0_WIDE_QUERY_GROUPS; the
# dog-leg: dog_leg_hardware.py's snapshot with and without its INT16 / INT8 trims).
L0_WIDE = resolution(mode=mp.INT8, position=mp.F32, velocity=mp.F32, torque=mp.F32,
                     q_current=mp.F32, d_current=mp.F32, abs_position=mp.F32, power=mp.F32,
                     motor_temperature=mp.F32, trajectory_complete=mp.INT8, home_state=mp.INT8,
                     voltage=mp.F32, temperature=mp.F32, fault=mp.INT8)
L0_REDUCED = resolution(mode=mp.INT8, position=mp.F32, velocity=mp.F32, torque=mp.F32,
                        q_current=mp.F32, d_current=mp.F32, home_state=mp.INT8, voltage=mp.F32,
                        temperature=mp.F32, fault=mp.INT8)
DOG_LEG_ALL_F32 = resolution(mode=mp.INT8, position=mp.F32, velocity=mp.F32, torque=mp.F32,
                             fault=mp.INT8, q_current=mp.F32, d_current=mp.F32, voltage=mp.F32,
                             power=mp.F32, temperature=mp.F32, motor_temperature=mp.F32)
DOG_LEG_AS_BUILT = resolution(mode=mp.INT8, position=mp.F32, velocity=mp.F32, torque=mp.F32,
                              fault=mp.INT8, q_current=mp.F32, d_current=mp.F32,
                              voltage=mp.INT16, power=mp.INT16, temperature=mp.INT16,
                              motor_temperature=mp.INT8)
RIG_MEASURED = [  # (name, query, moteus's planned reply, what the rig lost)
    ("L0 wide", L0_WIDE, 57, "read 0x00d"),  # VOLTAGE + TEMPERATURE, then FAULT
    ("L0 reduced", L0_REDUCED, 42, None),
    ("dog-leg all F32", DOG_LEG_ALL_F32, 51, "read 0x00f"),  # FAULT alone
    ("dog-leg as built", DOG_LEG_AS_BUILT, 42, None),
]


@pytest.mark.parametrize(("name", "query", "planned", "first_lost"), RIG_MEASURED)
def test_the_oracle_is_moteus_reply_arithmetic_and_both_rigs_measurements(name, query, planned,
                                                                           first_lost):
    frame = moteus.Controller(id=12, query_resolution=query).make_query()
    replay = firmware_reply(frame.data)
    assert frame.expected_reply_size == planned == replay.planned_reply_bytes, name
    if first_lost is None:
        assert replay.fits, (name, replay)
    else:
        assert replay.lost and replay.lost.startswith(first_lost), (name, replay)


# =========================================================================== frames and doubles


def command(data: bytes, *, reply_required: bool, destination: Any = 12) -> Any:
    built = moteus.Command()
    built.destination = destination
    built.data = bytes(data)
    built.reply_required = reply_required
    built.parse = make_parser(destination)
    return built


def uuid_controller(**kwargs: Any) -> Any:
    return moteus.Controller(id=moteus.DeviceAddress(uuid=UUID_PREFIX), **kwargs)


def hardware_command() -> Any:
    from driver_moteus import MoteusCommand

    return MoteusCommand.combined(
        position_rad=0.5, velocity_rad_s=0.2, feedforward_torque_nm=0.03, kp_scale=0.7,
        kd_scale=0.8, ilimit_scale=0.9, maximum_torque_nm=0.5, watchdog_timeout_s=0.08)


def hardware_kwargs() -> dict[str, Any]:
    from driver_moteus import command_to_python_kwargs

    return command_to_python_kwargs(hardware_command())


def reply_frame(request: Any, values: dict[int, float]) -> Frame:
    """The board's answer to a register frame: every register it reads, at its resolution."""

    data = bytes(request.data)
    reply = bytearray()
    offset = 0
    while offset < len(data):
        code = data[offset]
        offset += 1
        if code == mp.NOP:
            continue
        if code >= 0x20:
            raise AssertionError(f"reply_frame answers register frames only: 0x{code:02x}")
        count = code & 0x3
        if count == 0:
            count, offset = _varuint(data, offset)
        register, offset = _varuint(data, offset)
        kind = (code >> 2) & 0x3
        if code < mp.READ_BASE:
            offset += count * (1, 2, 4, 4)[kind]
            continue
        for number in range(register, register + count):
            reply += bytes([mp.REPLY_BASE | (kind << 2) | 1])
            reply += (bytes([number]) if number < 0x80
                      else bytes([(number & 0x7F) | 0x80, number >> 7]))
            value = values.get(number, 0)
            reply += (struct.pack("<f", value) if kind == 3
                      else int(value).to_bytes((1, 2, 4)[kind], "little", signed=True))
    destination = request.destination if isinstance(request.destination, int) else 0x7F
    return Frame(arbitration_id=destination << 8, data=bytes(reply), is_fd=True)


class RecordingTransport:
    """A moteus transport that records every frame handed to it and answers register queries from
    the ``present`` boards (all of them when ``present`` is None)."""

    def __init__(self, *args: Any, present: set[int] | None = None,
                 values: dict[int, float] | None = None, **kwargs: Any):
        self.opened_with = (args, kwargs)
        self.present = present
        self.values = {0x000: 10, 0x00F: 0} if values is None else values
        self.cycles: list[list[Any]] = []
        self.cycle_kwargs: list[dict[str, Any]] = []
        self.writes: list[Any] = []
        self.calls: list[str] = []
        self.closed = False

    def answers(self, frame: Any) -> bool:
        destination = frame.destination if isinstance(frame.destination, int) else None
        return getattr(frame, "reply_required", False) and (
            self.present is None or destination in self.present)

    async def cycle(self, commands, **kwargs):
        commands = list(commands)
        self.cycles.append(commands)
        self.cycle_kwargs.append(kwargs)
        return [frame.parse(reply_frame(frame, self.values)) for frame in commands
                if self.answers(frame)]

    async def write(self, frame):
        self.writes.append(frame)

    async def read(self, channel=None):
        self.calls.append("read")
        return "read result"

    async def flush_read_queue(self, timeout=0.1, channel=None):
        self.calls.append("flush_read_queue")

    async def discover(self, can_prefix=0, source=0, timeout=0.2):
        self.calls.append("discover")
        return []

    def devices(self):
        return ["device"]

    def close(self):
        self.closed = True

    def frames(self) -> list[Any]:
        return [frame for batch in self.cycles for frame in batch] + list(self.writes)


def run(coroutine):
    return asyncio.run(coroutine)


def budget_api():
    """The wave's API, imported per test so HEAD fails each test for its own reason."""

    import driver_moteus

    missing = [name for name in ("FrameBudgetError", "check_frame_budget", "guard_transport",
                                 "open_fdcanusb", "CAN_FD_MAX_DATA_BYTES")
               if not hasattr(driver_moteus, name)]
    if missing:
        pytest.fail(f"driver_moteus has no frame budget guard (missing {missing})")
    assert driver_moteus.CAN_FD_MAX_DATA_BYTES == CAN_FD_BYTES
    return driver_moteus


def assert_refused(action, *, names: tuple[str, ...]) -> str:
    """``action()`` raises the guard's error, a ValueError naming every string in ``names``.

    WHY the action runs before the API is looked up: on a build without the guard a sender's frame
    simply goes out, and that, not a missing name, is the failure to report."""

    try:
        action()
    except Exception as raised:  # noqa: BLE001 - its type is the next assertion
        refusal = raised
    else:
        pytest.fail("nothing refused the frame: it was handed on to the transport")
    api = budget_api()
    assert isinstance(refusal, api.FrameBudgetError), f"refused by something else: {refusal!r}"
    assert isinstance(refusal, ValueError)
    message = str(refusal)
    for name in names:
        assert name in message, f"the refusal does not name {name!r}: {message}"
    return message


# =========================================================================== the rule


def test_a_request_of_64_bytes_passes_and_one_of_65_bytes_is_refused():
    controller = moteus.Controller(id=12)
    sixty_four = controller.make_diagnostic_write(data=b"x" * controller.max_diagnostic_write)
    assert len(sixty_four.data) == 64 and firmware_reply(sixty_four.data, False).fits
    budget_api().check_frame_budget(sixty_four)
    # one NOP of padding (the byte fdcanusb pads with) makes it 65: one byte over is refused
    sixty_five = command(bytes(sixty_four.data) + bytes([mp.NOP]), reply_required=False)
    assert not firmware_reply(sixty_five.data, False).fits
    assert_refused(lambda: budget_api().check_frame_budget(sixty_five), names=("65 B", "64 B"))


def test_moteus_hardwares_frame_is_62_bytes_by_can_id_and_69_bytes_uuid_addressed():
    """The integrator's measurement: the same kwargs fit by CAN id and break the budget by UUID."""

    by_id = moteus.Controller(id=12).make_position(**hardware_kwargs())
    by_uuid = uuid_controller().make_position(**hardware_kwargs())
    assert (len(by_id.data), len(by_uuid.data)) == (62, 69)
    assert firmware_reply(by_id.data).fits and not firmware_reply(by_uuid.data).fits
    budget_api().check_frame_budget(by_id)
    assert_refused(lambda: budget_api().check_frame_budget(by_uuid), names=("69 B", "64 B"))


def reads_then_25_bytes(first_reply_bytes: int) -> Any:
    """[H3 wave 6 round 2] Reads whose reply is ``first_reply_bytes`` (39 or 40), then 11 INT16
    commands read back from 0x020 (25 B). WHY not wave 6's 60 INT8 reads from 0x150: the UUID
    registers answer only INT32 (moteus_controller.cc Read() l.1228-1239), so the board answered
    that frame with one READ_ERROR, not 64 B."""

    first = {39: "1c0920", 40: "1c0820100270"}[first_reply_bytes]
    built = command(bytes.fromhex(first + "140b20"), reply_required=True)
    built.expected_reply_size = first_reply_bytes + 25
    return built


def test_a_reply_of_64_bytes_passes_and_one_of_65_bytes_is_refused():
    sixty_four, sixty_five = reads_then_25_bytes(39), reads_then_25_bytes(40)
    assert (sixty_four.expected_reply_size, sixty_five.expected_reply_size) == (64, 65)
    assert firmware_reply(sixty_four.data).fits and not firmware_reply(sixty_five.data).fits
    assert (firmware_reply(sixty_four.data).planned_reply_bytes,
            firmware_reply(sixty_five.data).planned_reply_bytes) == (64, 65)
    budget_api().check_frame_budget(sixty_four)
    assert_refused(lambda: budget_api().check_frame_budget(sixty_five), names=("65 B", "64 B"))


def two_reads(first_reply_bytes: int) -> Any:
    """A read whose reply is ``first_reply_bytes``, then a one-register read of MODE.

    [H3 wave 6 round 2] The first reads are of registers the board answers (F32 commands from
    0x020, INT8 from 0x070); wave 6 read INT8 from 0x150, which the board answers READ_ERROR."""

    first = {41: "1c0820100370", 42: "1c0820100470"}[first_reply_bytes]
    return command(bytes.fromhex(first) + bytes([mp.READ_BASE | mp.INT8 | 1, 0x00]),
                   reply_required=True)


def test_every_reply_subframe_must_start_within_the_first_41_bytes():
    """mjlib keeps 23 of the reply's 64 B in reserve: a subframe starting at byte 41 is answered;
    one starting at byte 42 is dropped with everything after it, and nothing says so."""

    at_41, at_42 = two_reads(41), two_reads(42)
    assert firmware_reply(at_42.data).lost == "read 0x000"  # [H3 wave 6 round 2] MODE itself
    assert firmware_reply(at_41.data).fits and not firmware_reply(at_42.data).fits
    budget_api().check_frame_budget(at_41)
    assert_refused(lambda: budget_api().check_frame_budget(at_42), names=("45 B", "41 B"))


@pytest.mark.parametrize(("name", "query", "planned", "first_lost"), RIG_MEASURED)
def test_the_queries_the_rigs_measured_are_judged_as_the_rigs_answered(name, query, planned,
                                                                      first_lost):
    """Under 64 B is not enough: the 57 B and 51 B queries lost registers on the rigs."""

    frame = moteus.Controller(id=12, query_resolution=query).make_query()
    if first_lost is None:
        budget_api().check_frame_budget(frame)
    else:
        assert_refused(lambda: budget_api().check_frame_budget(frame),
                       names=(f"{planned} B", "41 B"))


@pytest.mark.parametrize("addressed", ["can id", "uuid"])
def test_moteus_own_diagnostic_stream_passes(addressed):
    """``Stream`` writes up to ``max_diagnostic_write`` and polls 61 B (moteus counts the flow poll
    as a 65 B reply); the firmware copies at most 41 B a poll, so all of it fits."""

    controller = moteus.Controller(id=12) if addressed == "can id" else uuid_controller()
    frames = [
        controller.make_diagnostic_write(data=b"c" * controller.max_diagnostic_write),
        controller.make_diagnostic_read(max_length=61),
        controller.make_diagnostic_read_flow(packet_number=0, max_length=61),
        controller.make_diagnostic_read_flow(packet_number=200, max_length=61),
    ]
    assert frames[2].expected_reply_size == 65  # the count a reply-size rule would refuse
    for frame in frames:
        assert firmware_reply(frame.data, frame.reply_required).fits, bytes(frame.data).hex()
        budget_api().check_frame_budget(frame)


def test_every_frame_moteus_hardware_and_discovery_send_fits():
    """MoteusHardware's query and STOP, by CAN id and by UUID, and ``Transport.discover``'s
    broadcast
    (it goes straight to the devices, never through ``cycle``, so it is checked here by value)."""

    from moteus.transport import _make_uuid_query

    query_data, reply_bytes = _make_uuid_query()
    discovery = command(query_data, reply_required=True, destination=0x7F)
    assert (len(query_data), reply_bytes) == (7, 24)
    frames = [discovery]
    for controller in (moteus.Controller(id=12), uuid_controller()):
        frames += [controller.make_query(), controller.make_stop(query=True),
                   controller.make_stop(query=False), controller.make_brake(query=True)]
    for frame in frames:
        assert firmware_reply(frame.data, frame.reply_required).fits, bytes(frame.data).hex()
        budget_api().check_frame_budget(frame)


def test_a_frame_without_a_reply_is_judged_on_its_request_alone():
    """With no reply asked for, the board writes nothing, so no reply subframe can be dropped.

    [H3 wave 6 round 2] But a read in such a frame is refused: mjlib returns from a read before
    consuming its count and register when no reply is asked for (micro_server.cc l.703), so they
    are parsed as subframes (a write, as often as not). So the frame judged on its request alone is
    two 61 B polls (with a reply, the second starts at reply byte 42 and is dropped); L0's query
    without a reply is refused."""

    polls = bytes.fromhex("42013d" "42013d")
    assert firmware_reply(polls, False).fits and not firmware_reply(polls).fits
    budget_api().check_frame_budget(command(polls, reply_required=False))
    assert_refused(lambda: budget_api().check_frame_budget(command(polls, reply_required=True)),
                   names=("41 B",))
    wide = moteus.Controller(id=12, query_resolution=L0_WIDE).make_query()
    assert not firmware_reply(wide.data, False).fits
    assert_refused(lambda: budget_api().check_frame_budget(command(wide.data,
                                                                   reply_required=False)),
                   names=())
    assert_refused(lambda: budget_api().check_frame_budget(command(wide.data, reply_required=True)),
                   names=("57 B",))


@pytest.mark.parametrize("data", [
    bytes([0x60, 0x01]),  # a subframe type moteus does not process
    bytes([mp.READ_BASE | mp.F32]),  # a read cut short before its count
    bytes([mp.WRITE_BASE | mp.F32 | 1, 0x20, 0x00]),  # a write cut short inside its value
])
def test_a_frame_whose_reply_cannot_be_accounted_for_is_refused(data):
    assert_refused(lambda: budget_api().check_frame_budget(command(data, reply_required=True)),
                   names=())


@pytest.mark.parametrize("double", [("position", {}), 12, None, SimpleNamespace(kind="query")])
def test_a_test_double_without_frame_bytes_is_not_judged(double):
    """WHY: every frame a moteus transport can put on the wire carries bytes ``data``; test doubles
    (tuples, ids, namespaces) never reach one, and the packages' existing fakes pass them
    through."""

    budget_api().check_frame_budget(double)


# =========================================================================== the transport


def test_a_refused_frame_never_reaches_the_transport():
    api = budget_api()
    inner = RecordingTransport()
    guarded = api.guard_transport(inner)
    too_long = uuid_controller().make_position(**hardware_kwargs())
    assert_refused(lambda: run(guarded.cycle([too_long])), names=("69 B",))
    assert_refused(lambda: run(guarded.write(too_long)), names=("69 B",))
    assert inner.frames() == []


def test_one_refused_frame_refuses_its_whole_batch():
    """A batch is one bus round (every joint of a tick): half a tick is worse than none."""

    api = budget_api()
    inner = RecordingTransport()
    fitting = [moteus.Controller(id=can_id).make_query() for can_id in (11, 13)]
    lossy = moteus.Controller(id=12, query_resolution=L0_WIDE).make_query()
    guarded = api.guard_transport(inner)
    assert_refused(lambda: run(guarded.cycle([*fitting, lossy])), names=("57 B",))
    assert inner.cycles == []


def test_frames_that_fit_reach_the_transport_as_they_were_handed_over():
    api = budget_api()
    inner = RecordingTransport()
    guarded = api.guard_transport(inner)
    frames = [moteus.Controller(id=12).make_position(**hardware_kwargs()),
              moteus.Controller(id=13).make_query(), moteus.Controller(id=11).make_stop()]
    data_before = [bytes(frame.data) for frame in frames]
    replies = run(guarded.cycle(iter(frames), request_attitude=True, force_can_check=6))
    assert len(inner.cycles) == 1
    # [H3 wave 6 round 3] W6R3.3: the guard sends a private copy holding the bytes it judged, so
    # "as handed over" is every attribute equal (the payload as bytes), not the same object:
    # forwarding the caller's object let its bytearray change after the check (Codex).
    assert all(_same_frame(sent, handed)
               for sent, handed in zip(inner.cycles[0], frames, strict=True))
    assert [bytes(frame.data) for frame in inner.cycles[0]] == data_before
    assert inner.cycle_kwargs == [{"request_attitude": True, "force_can_check": 6}]
    assert [reply.id for reply in replies] == [12, 13]
    run(guarded.write(frames[2]))
    assert len(inner.writes) == 1 and _same_frame(inner.writes[0], frames[2])  # [H3 w6 r3]


def _same_frame(sent: Any, handed: Any) -> bool:
    """[H3 wave 6 round 3] The frame the caller handed over, as sent: its class and every
    attribute equal, its payload compared as bytes."""

    if type(sent) is not type(handed):
        return False
    mine, theirs = dict(vars(sent)), dict(vars(handed))
    return (bytes(mine.pop("data", b"")) == bytes(theirs.pop("data", b""))
            and mine == theirs)


def test_everything_but_sending_is_the_wrapped_transports():
    api = budget_api()
    inner = RecordingTransport()
    guarded = api.guard_transport(inner)
    assert api.guard_transport(guarded) is guarded, "a guarded transport is not wrapped twice"
    assert run(guarded.read()) == "read result"
    run(guarded.flush_read_queue())
    assert run(guarded.discover(can_prefix=0, timeout=0.01)) == []
    assert guarded.devices() == ["device"]
    guarded.close()
    assert inner.closed and inner.calls == ["read", "flush_read_queue", "discover"]


def test_open_fdcanusb_opens_moteus_fdcanusb_once_behind_the_guard(monkeypatch):
    api = budget_api()
    opened: list[RecordingTransport] = []

    def fdcanusb(*args, **kwargs):
        opened.append(RecordingTransport(*args, **kwargs))
        return opened[-1]

    monkeypatch.setattr(moteus, "Fdcanusb", fdcanusb)
    guarded = api.open_fdcanusb(path=FAKE_PORT, debug_log=None)
    assert [transport.opened_with for transport in opened] == [
        ((), {"path": FAKE_PORT, "debug_log": None})]
    too_long = uuid_controller().make_position(**hardware_kwargs())
    assert_refused(lambda: run(guarded.cycle([too_long])), names=("69 B",))
    assert opened[0].frames() == []


# =========================================================================== MoteusHardware


def test_moteus_hardware_by_can_id_sends_its_62_byte_frame_whole():
    from driver_moteus import MoteusHardware

    inner = RecordingTransport()
    hardware = MoteusHardware(can_id=12, transport=inner)
    feedback = run(hardware.cycle(hardware_command()))
    run(hardware.query())
    run(hardware.stop(query=True))
    expected = moteus.Controller(id=12).make_position(**hardware_kwargs())
    sent = inner.frames()
    assert [len(frame.data) for frame in sent] == [62, 6, 9]
    assert bytes(sent[0].data) == bytes(expected.data)
    assert (feedback.mode, feedback.fault) == (10, 0)


def test_moteus_hardware_refuses_an_injected_uuid_controllers_69_byte_frame_before_its_transport():
    """The controller seam brings its own transport (SafeServo injects a UUID-addressed one)."""

    from driver_moteus import MoteusHardware

    inner = RecordingTransport()
    hardware = MoteusHardware(can_id=12, controller=uuid_controller(transport=inner))
    assert_refused(lambda: run(hardware.cycle(hardware_command())), names=("69 B", "64 B"))
    assert inner.frames() == []


def wide_default_query(monkeypatch) -> None:
    """Every Controller's default query becomes L0's 57 B one (as one more register would)."""

    original = moteus.Controller.make_query

    def make_query(self, query_override=None):
        return original(self, query_override=L0_WIDE)

    monkeypatch.setattr(moteus.Controller, "make_query", make_query)


def test_moteus_hardware_sends_every_frame_through_the_guard_of_its_transport(monkeypatch):
    from driver_moteus import MoteusHardware

    inner = RecordingTransport()
    hardware = MoteusHardware(can_id=12, transport=inner)
    wide_default_query(monkeypatch)
    assert_refused(lambda: run(hardware.query()), names=("57 B", "41 B"))
    assert inner.frames() == []


def test_moteus_hardware_without_a_transport_guards_moteus_default_one_from_first_use(monkeypatch):
    from driver_moteus import MoteusHardware

    resolved: list[RecordingTransport] = []

    def default_transport(*args, **kwargs):
        resolved.append(RecordingTransport())
        return resolved[-1]

    for owner in (moteus, sys.modules["moteus.moteus"], sys.modules["moteus.transport_factory"]):
        monkeypatch.setattr(owner, "get_singleton_transport", default_transport, raising=False)
    hardware = MoteusHardware(can_id=12)
    assert resolved == [], "a transport was resolved at construction"
    run(hardware.cycle(hardware_command()))
    assert len(resolved) == 1 and len(resolved[0].frames()) == 1
    wide_default_query(monkeypatch)
    assert_refused(lambda: run(hardware.query()), names=("57 B",))
    assert len(resolved) == 1 and len(resolved[0].frames()) == 1


# =========================================================================== the utils senders


def load_util(name: str):
    spec = importlib.util.spec_from_file_location(f"h3w6_{name}", UTILS / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module  # dataclasses with postponed annotations look the module up
    spec.loader.exec_module(module)
    return module


class ProbeStream:
    """A moteus.Stream stand-in whose every call first tries a 69 B frame on its controller's own
    transport: that transport is the one the sender opened, so it must refuse it."""

    def __init__(self, controller, *args, **kwargs):
        self.controller = controller

    async def _probe(self):
        too_long = uuid_controller().make_position(**hardware_kwargs())
        await self.controller.transport.cycle([too_long])

    async def write_message(self, data):
        await self._probe()

    async def flush_read(self, timeout=0.2):
        await self._probe()

    async def command(self, data, allow_any_response=False):
        await self._probe()
        return b""


class WideController(moteus.Controller):
    """A real moteus Controller whose default query is L0's 57 B one (one register too many)."""

    def __init__(self, *args, **kwargs):
        kwargs["query_resolution"] = L0_WIDE
        super().__init__(*args, **kwargs)


def moteus_with(monkeypatch, transport: RecordingTransport, *, controller: Any = None) -> Any:
    """The real moteus (Controller, QueryResolution, Register...) whose Fdcanusb is ``transport``
    and whose Stream is ``ProbeStream``; moteus itself opens the same transport
    (``open_fdcanusb``)."""

    def fdcanusb(*args, **kwargs):
        transport.opened_with = (args, kwargs)
        return transport

    monkeypatch.setattr(moteus, "Fdcanusb", fdcanusb)
    module = SimpleNamespace(**{name: getattr(moteus, name) for name in dir(moteus)
                                if not name.startswith("__")})
    module.Stream = ProbeStream
    if controller is not None:
        module.Controller = controller
    return module


def test_can_bus_triage_scan_sends_its_real_queries_whole_and_refuses_a_lossy_one(monkeypatch):
    triage = load_util("can_bus_triage")
    inner = RecordingTransport(values={0x000: 0, 0x00F: 0})
    found = run(triage.scan_bus(moteus_with(monkeypatch, inner), FAKE_PORT, 11, 13, 8, 0.01))
    assert sorted(found) == [11, 12, 13]
    assert [len(frame.data) for frame in inner.frames()] == [6, 6, 6]
    lossy = RecordingTransport()
    assert_refused(lambda: run(triage.scan_bus(
        moteus_with(monkeypatch, lossy, controller=WideController), FAKE_PORT, 11, 13, 8, 0.01)),
        names=("57 B",))
    assert lossy.frames() == [] and lossy.closed


def test_can_bus_triage_load_pass_never_sends_a_lossy_query_and_reports_why(monkeypatch):
    """The load pass records a transport failure as a datapoint, so the refusal is an event."""

    triage = load_util("can_bus_triage")
    inner = RecordingTransport()
    args = SimpleNamespace(response_timeout=0.02, window=200, refresh=1000.0, give_up_after=0.0,
                           period=0.0)
    result = run(triage.run_load(moteus_with(monkeypatch, inner, controller=WideController),
                                 FAKE_PORT, [11, 12], args, False, 0.05, "pass"))
    assert inner.frames() == []
    assert any("57 B" in event for event in result.events), list(result.events)


def test_moteus_swap_ids_refuses_a_lossy_query_and_changes_nothing(monkeypatch, capsys):
    swap_ids = load_util("moteus_swap_ids")
    inner = RecordingTransport(present={11, 12})
    module = moteus_with(monkeypatch, inner, controller=WideController)
    monkeypatch.setattr(swap_ids, "_load_moteus", lambda: module)
    args = SimpleNamespace(swap=(11, 12), scratch_id=120, yes=True, fdcanusb=FAKE_PORT,
                           timeout=0.05)
    assert run(swap_ids.swap(args)) == 1
    assert inner.frames() == [] and inner.closed
    assert "57 B" in capsys.readouterr().err


def test_moteus_swap_ids_gives_its_stream_a_guarded_transport(monkeypatch, capsys):
    swap_ids = load_util("moteus_swap_ids")
    inner = RecordingTransport(present={11, 12})
    module = moteus_with(monkeypatch, inner)
    monkeypatch.setattr(swap_ids, "_load_moteus", lambda: module)
    args = SimpleNamespace(swap=(11, 12), scratch_id=120, yes=True, fdcanusb=FAKE_PORT,
                           timeout=0.05)
    assert run(swap_ids.swap(args)) == 1, "the stream's 69 B frame went out"
    assert [len(frame.data) for frame in inner.frames()] == [6, 6, 6]  # 11, 12, the scratch id
    assert "69 B" in capsys.readouterr().err


def test_moteus_reassign_id_gives_its_stream_a_guarded_transport(monkeypatch):
    reassign = load_util("moteus_reassign_id")
    inner = RecordingTransport()
    monkeypatch.setattr(reassign, "moteus", moteus_with(monkeypatch, inner))
    assert_refused(lambda: run(reassign.reassign_id(11, 12, FAKE_PORT)), names=("69 B",))
    assert inner.frames() == [] and inner.closed


# =========================================================================== the structural lint


TRANSPORT_CONSTRUCTORS = frozenset({
    "Fdcanusb", "PythonCan", "Transport", "TransportWrapper", "get_singleton_transport",
    "Pi3HatRouter", "FdcanusbDevice", "PythonCanDevice", "Pi3HatDevice", "Pi3HatChildDevice",
})
GUARD_CALL = "guard_transport"
EXEMPT_FILE = ("core", "mdp", "agent", "actuators", "driver_moteus", "src", "driver_moteus",
               "frame_budget.py")
SKIPPED_PARTS = frozenset({".venv", "tests", "__pycache__", ".pytest_cache", "node_modules",
                           "archive"})  # [H3 wave 6 round 2] retired copies, as docs/ref
# [H3 wave 8] No sender is exempt. The query-only exemption (``QUERY_ONLY_EXEMPTIONS``, with the
# ``COMMAND_BUILDERS`` / ``builds_commands`` rule that voided it) is gone with its one entry:
# bam_homing's shoulder rig, exempt because bam_homing did not depend on driver_moteus, has
# depended on it since 5cb7179b and opens its transport guarded since wave 8. The scan must judge
# that file like every other sender's (the wrist and full-arm rigs inherit its opener).
SHOULDER_RIG = ("core", "mdp", "setup", "bam_homing", "src", "bam_homing", "shoulder_rig.py")


# [H3 wave 6 round 2] The lint resolves aliases now (``import moteus as m``,
# ``from moteus import Fdcanusb as Adapter``, a constructor assigned to a name, a plain
# ``Controller(...)`` imported from moteus): wave 6's matched the text "moteus" in the owner and
# missed them all (Codex). The spellings are pinned in test_h3_w6r2_frame_budget.py.
unguarded_senders = sender_lint.unguarded_senders


@pytest.mark.parametrize("source", [
    "import moteus\nt = moteus.Fdcanusb(path=p)\n",
    "t = self._moteus.Fdcanusb(path=self.config.transport_path)\n",
    "from moteus import Fdcanusb\nt = Fdcanusb(p)\n",
    "t = moteus.fdcanusb.Fdcanusb(path=p)\n",
    "t = moteus.get_singleton_transport()\n",
    "t = moteus.PythonCan(interface='socketcan')\n",
    "c = moteus.Controller(id=12)\n",
    "c = moteus.Controller(id=12, transport=None)\n",
    "t = LockedTransport(moteus.Fdcanusb(path=p), fd)\n",
    "t = guard_transport(LockedTransport(moteus.Fdcanusb(path=p), fd))\n",
])
def test_the_lint_names_every_unguarded_spelling(source):
    assert unguarded_senders(source), source


# [H3 wave 8] The shoulder rig's opener as it stood before wave 8: query-only, the very file the
# exemption admitted. Planted at the rig's own path, the scan must name it; guarded, pass it.
SHOULDER_RIG_OPENER = """
import importlib


class MoteusShoulderRigBackend:
    def __init__(self, config, *, moteus_module=None):
        self.config = config
        self._moteus = importlib.import_module("moteus") if moteus_module is None else moteus_module

    async def _open_transport(self):
        return {opened}

    def _make_controllers(self):
        resolution = self._moteus.QueryResolution()
        return {{can_id: self._moteus.Controller(id=can_id, transport=self._transport,
                                                query_resolution=resolution)
                for can_id in self.config.can_ids}}

    async def _query_all(self):
        return await self._transport.cycle([c.make_query() for c in self._controllers.values()])
"""
UNGUARDED_OPENER = "self._moteus.Fdcanusb(path=self.config.transport_path)"
GUARDED_OPENER = "guard_transport(self._moteus.Fdcanusb(path=self.config.transport_path))"


@pytest.mark.parametrize("guarded", [False, True], ids=["old_opener", "guarded_opener"])
def test_the_scan_holds_the_shoulder_rig_to_the_rule(tmp_path, guarded):
    """[H3 wave 8] A planted tree with only the shoulder rig's file, scanned by the repository
    scan itself: the old query-only opener is named, the guarded one passes."""

    for root in ("core", "deployments", "dev"):
        (tmp_path / root).mkdir()
    rig = tmp_path.joinpath(*SHOULDER_RIG)
    rig.parent.mkdir(parents=True)
    source = SHOULDER_RIG_OPENER.format(opened=GUARDED_OPENER if guarded else UNGUARDED_OPENER)
    if guarded:
        source = "from driver_moteus import guard_transport\n" + source
    rig.write_text(source, encoding="utf-8")
    unguarded, unparsable, judged, scanned = scan_live_trees(tmp_path)
    assert (scanned, unparsable, judged) == (1, [], [SHOULDER_RIG]), (
        "the scan did not judge the planted shoulder rig", scanned, unparsable, judged)
    if guarded:
        assert unguarded == [], unguarded
    else:
        assert len(unguarded) == 1 and unguarded[0].startswith(
            "core/mdp/setup/bam_homing/src/bam_homing/shoulder_rig.py:"), (
            f"the shoulder rig's old opener was judged but not named: {unguarded}")
        assert "Fdcanusb made outside guard_transport" in unguarded[0], unguarded


@pytest.mark.parametrize("source", [
    "t = guard_transport(moteus.Fdcanusb(path=p))\n",
    "t = driver_moteus.guard_transport(self._moteus.Fdcanusb(path=p, debug_log=None))\n",
    "t = LockedTransport(guard_transport(moteus.Fdcanusb(path=p)), fd)\n",
    "t = open_fdcanusb(path=p)\n",
    "c = moteus.Controller(id=12, transport=guard_transport(transport))\n",
    "c = moteus.Controller(id=address, transport=transport)\n",
    "c = WeightlessController(model, settings)\n",
])
def test_the_lint_passes_every_guarded_spelling(source):
    assert unguarded_senders(source) == [], source


def scan_live_trees(source_root: Path) -> tuple[list[str], list[str], list[tuple[str, ...]], int]:
    """Every unguarded sender under ``source_root``'s live trees: (findings, unparsable files, the
    files judged (their parts), files read). [H3 wave 8] A function, so that a planted tree is
    scanned by the very code that scans the repository."""

    roots = [source_root / "core", source_root / "deployments", source_root / "dev"]
    unguarded, unparsable, judged, scanned = [], [], [], 0
    for root in roots:
        for path in sorted(root.rglob("*.py")):
            relative = path.relative_to(source_root)
            if (SKIPPED_PARTS & set(relative.parts) or "docs/ref" in relative.as_posix()
                    or any(part.startswith(".venv") for part in relative.parts)):
                continue
            if relative.parts == EXEMPT_FILE:
                continue
            try:
                source = path.read_text(encoding="utf-8")
            except UnicodeDecodeError:
                unparsable.append(str(relative))
                continue
            scanned += 1
            if not sender_lint.could_name_a_sender(source):
                continue
            try:
                ast.parse(source)
            except SyntaxError:
                unparsable.append(str(relative))  # a file that cannot parse cannot run either
                continue
            judged.append(relative.parts)
            unguarded += unguarded_senders(source, str(relative))
    return unguarded, unparsable, judged, scanned


def test_no_moteus_transport_in_the_hardware_trees_is_opened_outside_the_guard():
    """WHY a repository lint and not a per-package one: the next sender may be in a new package.

    [H3 wave 6 round 2] Every live tree (``src/core``, ``src/deployments``, ``src/dev``), not just
    ``src/core/mdp`` and ``src/deployments``: a new package may live anywhere under them. A file
    without a moteus word is read but not parsed (it cannot name a sender under any rule).
    [H3 wave 8] No file is exempt, and the shoulder rig's must be among those judged."""

    roots = [SOURCE_ROOT / "core", SOURCE_ROOT / "deployments", SOURCE_ROOT / "dev"]
    assert all(root.is_dir() for root in roots), roots
    unguarded, unparsable, judged, scanned = scan_live_trees(SOURCE_ROOT)
    assert scanned > 1500, f"the lint scanned only {scanned} files: are the roots right? {roots}"
    assert SHOULDER_RIG in judged, (
        "bam_homing's shoulder rig was not judged (gone, moved or skipped?): "
        + "/".join(SHOULDER_RIG))
    assert unguarded == [], (
        "open moteus transports only through driver_moteus.guard_transport(...) or "
        "driver_moteus.open_fdcanusb(...):\n" + "\n".join(unguarded)
        + f"\n(skipped as unparsable: {unparsable})")
