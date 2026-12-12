"""``MoteusBusPart``: every moteus board on one CAN-FD adapter, driven in ONE bounded exchange per tick.

    from driver_moteus.bus_part import MoteusBusPart
    bus = MoteusBusPart("arm_bus", {"j1": 11, "j2": 12, "j3": 13}, transport=transport, period_s=0.01)
    state = bus.exchange(ServoCommand(name=("j1", "j2"), position=np.array([0.1, 0.2])))   # one exchange, every board
    state.name, state.position, state.header.stamp        # ("j1", "j2", "j3"), one sample, ONE stamp for all of them

Zach, 2026-12-12: "we basically never communciate directly to each servo." "the simplest would be for us to just know
ahead of time which servos are on what bus. that is important hardware information." "You have a bus. you can always
send a message toa single servo on the bus by address by id basically.." "the happy path is basically like control of
all of the servos as well." So the channels (joint name -> CAN id) are given when the part is built, from the hardware
description, never discovered; the happy path is joint-named and multi-joint.

One ``exchange`` is: build every channel's frame (a position frame for a commanded joint, the board's stop for a
stopped one, else a query) -> judge them all on the wire guard -> ONE bounded exchange (``bounded_cycle``) -> decode each
reply by the CAN id it came from (``hardware.feedback_from_result``). A channel whose reply did not arrive before the
deadline reads NaN and is named in ``header.meta["not_heard"]``; it costs no other channel its reply.

WHY bounded (driver_moteus_owner's WHY on BOARD_HZ): moteus 1.0.0 waits for every reply of a cycle with no bound, so
one silent board would stall every board's read. ``bounded_cycle`` collects replies until the period's deadline:
a transport that offers ``cycle_until`` (``twin_bus.SharedTwinBus``) answers it itself; moteus's own ``Transport``
(``moteus.Transport(devices, routing_table)``, installed ``moteus/transport.py``) is driven one level down, through its
``TransportDevice.transaction``, which keeps every reply that arrived when it is cancelled at the deadline; any other
transport is ``cycle`` under ``asyncio.wait_for`` and loses the whole exchange on a timeout (said in its docstring).

Safety, the same rules as ``RealMoteusServoPart``'s commanding half, per channel: commanding needs finite
``max_effort_nm`` / ``max_velocity_rad_s`` (``read_only=True`` is the default and sends queries only); a target is
clamped into ``position_window_rad`` and slew-limited from the last MEASURED position (a joint never heard is only
queried, never commanded); velocity, torque cap and feed-forward are clamped; every position frame carries
``ilimit_scale`` 0 and ``watchdog_timeout``; a non-finite position, a ``max_effort`` of 0 or mode ``stop`` is the
board's stop; a reply in fault or timeout mode stops that board on the next exchange. Under the part the frames pass
``QueryOnlyTransport`` / ``CommandGuardTransport``'s judgement before any of them is sent (one refused frame refuses
the exchange, nothing sent). NOT in this slice: the board-ceiling check against ``conf get`` (``_check_caps``), the
gain scales from stiffness / damping (refused), utilities. Twin only so far; the metal is a later slice.
"""

from __future__ import annotations

import asyncio
import collections
import math
import time
from collections.abc import Mapping
from typing import Any

import numpy as np
from robot_msgs.control import ServoCommand, ServoConfig, ServoState
from robot_msgs.std import Header

from . import messages
from .frame_budget import _address_of, check_frame_budget
from .hardware import _load_moteus, command_to_python_kwargs, feedback_from_result
from .part import (DEFAULT_WATCHDOG_TIMEOUT_S, MODE_FAULT, MODE_TIMEOUT, CommandGuardTransport, QueryOnlyTransport,
                   _check_watchdog)
from .types import MoteusCommand

NOT_HEARD_FAULT = -1
"""``ServoState.fault`` of a channel whose reply missed its exchange's deadline (no moteus code is negative)."""

DEADLINE_FRACTION = 0.8
"""The share of one period an exchange may take before the replies still missing are given up (the rest of the period is
the decode and the component's own work)."""


# ------------------------------------------------------------------------------------------------- the bounded exchange


async def bounded_cycle(transport: Any, commands: list[Any], timeout_s: float) -> list[Any]:
    """Every reply to ``commands`` that arrives within ``timeout_s`` (wall seconds), in one exchange on ``transport``
    (module docstring: ``cycle_until``, moteus's own Transport, else ``cycle`` under ``wait_for``)."""
    cycle_until = getattr(transport, "cycle_until", None)
    if callable(cycle_until):
        return list(await cycle_until(commands, timeout_s))
    moteus = _load_moteus()
    if isinstance(transport, moteus.Transport):
        return await _moteus_cycle_until(transport, commands, timeout_s, moteus)
    try:
        return list(await asyncio.wait_for(transport.cycle(commands), timeout_s))
    except (asyncio.TimeoutError, TimeoutError):
        return []  # WHY empty: a plain transport hands back nothing of a cycle it did not finish


async def _moteus_cycle_until(transport: Any, commands: list[Any], timeout_s: float, moteus: Any) -> list[Any]:
    """moteus 1.0.0's ``Transport._cycle_batch`` with a deadline: the same frames, filters and routing (its own
    ``_command_to_frame``, ``_make_response_filter``, ``_get_devices_for_command``), one ``TransportDevice.transaction``
    per adapter, cancelled at the deadline. WHY one level down: ``Transport.cycle`` returns nothing until every reply
    is in, while a cancelled ``transaction`` keeps the frames that did arrive in each ``Request.responses`` (moteus
    ``transport_device.py``: "If cancelled or interrupted with an asyncio timeout, any already received frames will be
    stored in the Request structures"). Built on moteus==1.0.0 internals, the exact pin in pyproject.toml."""
    loop = asyncio.get_running_loop()
    deadline = loop.time() + float(timeout_s)
    by_device: dict[Any, list[Any]] = collections.defaultdict(list)
    for command in commands:
        if _address_of(command)[1] == 0x7F and command.reply_required:
            raise ValueError("bounded_cycle: a broadcast that asks for replies is not a bus exchange; nothing sent")
        devices = await transport._get_devices_for_command(command)
        for device in devices:
            parent = device.parent()
            request = moteus.TransportDevice.Request(
                frame=transport._command_to_frame(command), child_device=device if parent else None,
                frame_filter=transport._make_response_filter(command) if command.reply_required else None,
                expected_reply_size=command.expected_reply_size)
            request.command = command
            by_device[parent or device].append(request)
    tasks = [asyncio.ensure_future(device.transaction(requests)) for device, requests in by_device.items()]
    if tasks:
        _done, pending = await asyncio.wait(tasks, timeout=max(0.0, deadline - loop.time()))
        for task in pending:
            task.cancel()
        results = await asyncio.gather(*tasks, return_exceptions=True)
        for result in results:
            if isinstance(result, BaseException) and not isinstance(result, asyncio.CancelledError):
                raise result
    replies: list[Any] = []
    for request in (request for requests in by_device.values() for request in requests):
        for frame in request.responses:
            parse = getattr(request.command, "parse", None)
            replies.append(transport._fix_result_frame(parse(frame) if parse is not None else frame))
    return replies


# ------------------------------------------------------------------------------------------------- the part


class MoteusBusPart:
    """Every board on one adapter, ONE exchange per ``exchange()`` (module docstring). The ``ServoBusDriver`` protocol
    of robot_components (``channels``, ``exchange``, ``read``, and every part's calls), which it names nowhere."""

    settings_type = ServoConfig
    command_type = ServoCommand
    simulated = False

    def __init__(self, name: str, channels: Mapping[str, int], *, transport: Any, period_s: float = 0.01,
                 clock: Any = time.monotonic, read_only: bool = True, max_effort_nm: float | None = None,
                 max_velocity_rad_s: float | None = None, watchdog_timeout_s: float = DEFAULT_WATCHDOG_TIMEOUT_S,
                 position_window_rad: tuple[float, float] | None = None,
                 deadline_fraction: float = DEADLINE_FRACTION) -> None:
        self.name = str(name)
        self.channels = {str(joint): int(can_id) for joint, can_id in dict(channels).items()}
        if not self.channels:
            raise ValueError(f"{self.name!r}: a bus part needs at least one channel (joint name -> CAN id)")
        ids = list(self.channels.values())
        if len(set(ids)) != len(ids) or not all(1 <= can_id <= 126 for can_id in ids):
            raise ValueError(f"{self.name!r}: CAN ids must be distinct, in [1, 126]; got {self.channels}")
        if transport is None:
            raise ValueError(f"{self.name!r}: the bus part needs its transport (the adapter, or the twin bus)")
        self.period_s = float(period_s)
        if not 0.0 < float(deadline_fraction) <= 1.0:
            raise ValueError(f"deadline_fraction must be in (0, 1], got {deadline_fraction!r}")
        self.deadline_s = self.period_s * float(deadline_fraction)
        self.read_only = bool(read_only)
        if not self.read_only:
            # WHY required, never defaulted (RealMoteusServoPart's rule): a part that moves the metal says in the
            # caller's code how hard and how fast it may
            for what, value in (("max_effort_nm", max_effort_nm), ("max_velocity_rad_s", max_velocity_rad_s)):
                if value is None or not math.isfinite(float(value)) or float(value) <= 0.0:
                    raise ValueError(f"a commanding bus part (read_only=False) needs a finite {what} > 0, got {value!r}")
            _check_watchdog(watchdog_timeout_s, self.period_s)
        self.max_effort = None if self.read_only else float(max_effort_nm)
        self.max_velocity = None if self.read_only else float(max_velocity_rad_s)
        self.watchdog_timeout = None if self.read_only else float(watchdog_timeout_s)
        self.position_window = None if position_window_rad is None else tuple(float(v) for v in position_window_rad)
        self._transport = transport
        self._clock = clock
        self._guard = (QueryOnlyTransport(transport) if self.read_only
                       else CommandGuardTransport(transport, self._wire_limits))
        self._moteus = _load_moteus()
        self._controllers = {joint: self._moteus.Controller(id=can_id) for joint, can_id in self.channels.items()}
        self._loop = asyncio.new_event_loop()
        self._seq = 0
        self._targets: dict[str, MoteusCommand | str] = {}  # joint -> the command latched for it, or "stop"
        self._last_target: dict[str, float] = {}
        self._measured: dict[str, float] = {}  # joint -> the last position its board reported (seeds the slew limit)
        self._stop_next: set[str] = set()  # boards that answered in fault / timeout mode: stopped on the next exchange
        self.commanded = False  # True once a position frame went out
        self.lost_replies = collections.Counter()  # joint -> replies that missed their exchange's deadline
        self.clamps = collections.Counter()
        # (perf_counter start, end, frames sent, replies heard) per exchange; a caller times its ticks with it
        self.exchange_log: list[tuple[float, float, int, int]] = []

    # ---------------------------------------------------------------------------------------------- the happy path

    def exchange(self, command: ServoCommand | None = None) -> ServoState:
        """Latch ``command`` (joint-named, any subset of the channels), then ONE bounded exchange with every board.
        Returns one ServoState naming every channel, one stamp; a channel not heard reads NaN and is named in
        ``header.meta["not_heard"]`` (comma-separated). A refused command raises and sends nothing."""
        if command is not None:
            self._latch(command)
        frames, sent = self._frames()
        self._guard._judge(frames)  # WHY first: one refused frame refuses the whole exchange; nothing on the wire
        for frame in frames:
            check_frame_budget(frame)
        began = time.perf_counter()
        replies = self._loop.run_until_complete(bounded_cycle(self._transport, frames, self.deadline_s))
        ended = time.perf_counter()
        stamp = float(self._clock())
        if any(kind == "position" for kind in sent.values()):
            self.commanded = True
        by_id = {}
        for reply in replies:
            can_id = int(getattr(reply, "id", -1)) & 0x7F
            if can_id in self.channels.values() and getattr(reply, "values", None) is not None:
                by_id[can_id] = reply
        self.exchange_log.append((began, ended, len(frames), len(by_id)))
        return self._state(by_id, stamp)

    def read(self) -> ServoState:
        """One exchange that commands nothing new (queries, or the commands still latched)."""
        return self.exchange(None)

    def command(self, command: ServoCommand) -> None:
        """Latch ``command`` for the next exchange (no frame is sent here: the exchange carries it)."""
        self._latch(command)

    # ---------------------------------------------------------------------------------------------- frames

    def _latch(self, command: ServoCommand) -> None:
        names = tuple(command.name)
        unknown = [name for name in names if name not in self.channels]
        if unknown:
            raise ValueError(f"{self.name!r}: {unknown} are not channels of this bus ({list(self.channels)})")
        if self.read_only:
            raise ValueError(f"{self.name!r} is read-only: command refused, nothing sent")
        for field in ("stiffness", "damping"):
            values = getattr(command, field)
            if values is not None and not np.all(np.isnan(np.asarray(values, dtype=float))):
                raise ValueError(f"{self.name!r}: {field} is not in this slice of the bus part (the board's gains apply)")
        modes = command.mode or ("position",) * len(names)
        latched: dict[str, MoteusCommand | str] = {}
        for index, joint in enumerate(names):
            position = _at(command.position, index)
            asked_effort = _at(command.max_effort, index)
            if modes[index] == "brake":
                raise ValueError(f"{self.name!r}: brake is not in this driver's command set ({joint})")
            if modes[index] == "stop" or not math.isfinite(position) or asked_effort == 0.0:
                latched[joint] = "stop"  # WHY fail closed (RealMoteusServoPart): never a target clamped to an edge
                continue
            cap = self.max_effort
            if math.isfinite(asked_effort) and asked_effort > 0.0:
                if asked_effort > cap:
                    self.clamps["effort"] += 1
                cap = min(cap, asked_effort)
            velocity = _at(command.velocity, index, 0.0)
            if abs(velocity) > self.max_velocity:
                velocity = math.copysign(self.max_velocity, velocity)
                self.clamps["velocity"] += 1
            feedforward = _at(command.feedforward_effort, index, 0.0)
            if abs(feedforward) > cap:
                feedforward = math.copysign(cap, feedforward)
                self.clamps["feedforward"] += 1
            latched[joint] = MoteusCommand(position_rad=position, velocity_rad_s=velocity,
                                           feedforward_torque_nm=feedforward, ilimit_scale=0.0, maximum_torque_nm=cap,
                                           watchdog_timeout_s=self.watchdog_timeout)
        self._targets.update(latched)

    def _frames(self) -> tuple[list[Any], dict[str, str]]:
        """This exchange's frame for every channel, in channel order, and what each one is (query/position/stop)."""
        frames, sent = [], {}
        for joint, controller in self._controllers.items():
            target = self._targets.get(joint)
            if joint in self._stop_next or target == "stop":
                frames.append(controller.make_stop(query=True))
                sent[joint] = "stop"
                self._stop_next.discard(joint)
                if target == "stop":
                    self._targets.pop(joint, None)
                self._last_target.pop(joint, None)
            elif target is not None and joint in self._measured:
                frames.append(controller.make_position(**command_to_python_kwargs(self._clamped(joint, target))))
                sent[joint] = "position"
            else:  # WHY query a joint never heard: the slew limit starts from where the joint IS, never from 0
                frames.append(controller.make_query())
                sent[joint] = "query"
        return frames, sent

    def _clamped(self, joint: str, target: MoteusCommand) -> MoteusCommand:
        position = float(target.position_rad)
        if self.position_window is not None:
            low, high = self.position_window
            if not low <= position <= high:
                position = min(high, max(low, position))
                self.clamps["window"] += 1
        # WHY a slew limit on the target, on the host (RealMoteusServoPart): the board's PD jumps to any target
        last = self._last_target.get(joint, self._measured[joint])
        step = self.max_velocity * self.period_s
        if abs(position - last) > step:
            position = last + math.copysign(step, position - last)
            self.clamps["slew"] += 1
        self._last_target[joint] = position
        return MoteusCommand(position_rad=position, velocity_rad_s=target.velocity_rad_s,
                             feedforward_torque_nm=target.feedforward_torque_nm, kp_scale=1.0, kd_scale=1.0,
                             ilimit_scale=0.0, maximum_torque_nm=target.maximum_torque_nm,
                             watchdog_timeout_s=target.watchdog_timeout_s)

    def _wire_limits(self) -> dict[str, Any]:
        return {"max_effort": self.max_effort, "max_velocity": self.max_velocity,
                "watchdog_timeout": self.watchdog_timeout, "position_window": self.position_window}

    # ---------------------------------------------------------------------------------------------- decode

    def _state(self, by_id: dict[int, Any], stamp: float) -> ServoState:
        joints = tuple(self.channels)
        columns = {name: np.full(len(joints), np.nan) for name in ("position", "velocity", "effort", "temperature",
                                                                   "voltage", "fault")}
        # WHY -1 for a channel not heard: ServoState.fault is an integer column (NaN cannot be stored), and 0 would say
        # "no fault" about a board that said nothing; -1 is no moteus code, so a reader that treats any non-zero as bad
        # fails safe. NOT_HEARD_FAULT and header.meta["not_heard"] say it in words.
        columns["fault"][:] = NOT_HEARD_FAULT
        not_heard, meta = [], {}
        for index, joint in enumerate(joints):
            reply = by_id.get(self.channels[joint])
            if reply is None:
                not_heard.append(joint)
                self.lost_replies[joint] += 1
                continue
            feedback = feedback_from_result(reply, can_id=self.channels[joint])
            code = int(feedback.fault or 0)
            limited = code in messages.LIMIT_NAMES
            if limited:
                meta[f"limit.{joint}"] = messages.LIMIT_NAMES[code]
            columns["position"][index] = feedback.position_rad
            columns["velocity"][index] = feedback.velocity_rad_s
            columns["effort"][index] = feedback.torque_nm
            columns["temperature"][index] = math.nan if feedback.temperature_c is None else feedback.temperature_c
            columns["voltage"][index] = math.nan if feedback.voltage_v is None else feedback.voltage_v
            columns["fault"][index] = 0 if limited else code
            self._measured[joint] = feedback.position_rad
            if (code and not limited) or feedback.mode in (MODE_FAULT, MODE_TIMEOUT):
                # WHY stop it (RealMoteusServoPart): a faulted board, or one whose watchdog expired, is not following;
                # the board's stop clears it, and its target is dropped so it is not driven again unasked
                self._stop_next.add(joint)
                self._targets.pop(joint, None)
        if not_heard:
            meta["not_heard"] = ",".join(not_heard)
        self._seq += 1
        return ServoState(name=joints, seq=self._seq, header=Header(stamp=stamp, frame_id=self.name, meta=meta),
                          **columns)

    # ---------------------------------------------------------------------------------------------- every part's calls

    def status(self) -> str:
        return "operational"

    def settings(self) -> ServoConfig:
        """The bus's own caps, the same for every channel (None while read-only): what this part lets through."""
        return ServoConfig(max_effort=self.max_effort, max_velocity=self.max_velocity,
                           watchdog_timeout=self.watchdog_timeout, header=Header(frame_id=self.name))

    def configure(self, changes: ServoConfig) -> ServoConfig:
        """Lower or raise the bus's caps (a commanding part only); never ``conf set`` on a board."""
        if self.read_only:
            raise ValueError(f"{self.name!r} is read-only: configure refused")
        effort = self.max_effort if changes.max_effort is None else float(changes.max_effort)
        velocity = self.max_velocity if changes.max_velocity is None else float(changes.max_velocity)
        watchdog = self.watchdog_timeout if changes.watchdog_timeout is None else float(changes.watchdog_timeout)
        _check_watchdog(watchdog, self.period_s)
        self.max_effort, self.max_velocity, self.watchdog_timeout = effort, velocity, watchdog
        return self.settings()

    def utilities(self) -> tuple[Any, ...]:
        return ()

    def run(self, name: str, *, dry_run: bool = False) -> Any:
        raise KeyError(f"{self.name!r} has no utility {name!r} (none in this slice)")

    def close(self) -> None:
        """Send every commanded board its stop (one exchange), then release the loop. The transport is the caller's."""
        if self.commanded and not self.read_only:
            self._targets = {joint: "stop" for joint in self.channels}
            try:
                self.exchange(None)
            finally:
                self.commanded = False
        if not self._loop.is_closed():
            self._loop.close()

    def __repr__(self) -> str:
        return f"MoteusBusPart({self.name!r}, {self.channels})"


def _at(values: Any, index: int, default: float = math.nan) -> float:
    """Entry ``index`` of an optional robot_msgs array; ``default`` when absent or NaN (robot_msgs: NaN = unset)."""
    if values is None:
        return default
    value = float(np.asarray(values, dtype=float)[index])
    return default if math.isnan(value) else value


__all__ = ["DEADLINE_FRACTION", "NOT_HEARD_FAULT", "MoteusBusPart", "bounded_cycle"]
