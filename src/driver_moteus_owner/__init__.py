"""The owner of one fdcanusb: a like_keras deployment holding every part under the adapter, so RobotDx reads them all
through like_keras (io-diagnostics PEP 0014: the owner deployment IS the layout).

    python -m driver_moteus_owner 272813EF      # what the per-device unit runs: "ready usb:1209:2323:272813EF@1-3"

WHY a package of its own beside driver_moteus (in the same wheel, as bam_pilot_cell_acceptance, docs/peps/0004): the
owner is a like_keras application ABOVE the driver, and no driver_moteus module may import like_keras or
robot_components, even inside a function (tests/test_d3_like_keras.py, tests/test_pilot_application_boundary.py; Zach,
2026-12-10: like_keras sits above the driver). It needs like_keras, robot_components and robot_drivers installed (the
robot_components environment); driver_moteus itself still imports none of them.

    from driver_moteus_owner import adapter_deployment
    deployment = adapter_deployment("272813EF")      # layout() scans, then one System:
    deployment.describe()["components"]               #   fdcanusb_272813EF.self  -> CanBusComponent (the adapter)
    deployment.start()                                 #   fdcanusb_272813EF.can11 -> ServoComponent (CAN 11) ...

The tree is ``layout()``'s, built into components, flat: ``self`` is the adapter device's own row (FdcanusbPart, which
reports the CAN-FD bus it drives; ``self`` = "stands for my enclosing system") and one ``can<id>`` per board that
answered the scan. WHY flat (Zach, 2026-12-11): "the bus doesn't really exist as a device. the only devices are the
canfd adapter and the FOC things ... just having them grouped under the canfd adapter device is sufficient". Each
component's ``current_state``, ``current_config``, ``diagnostics``, ``request`` and ``response`` are exposed as
``self__<port>`` / ``can11__<port>`` (a utility is ``lk call <addr> can11__request '{verb: reset, args: [1.0]}'``);
RobotDx maps them back through the sheet's ``exposed`` map. Part names are the display labels:
``fdcanusb 272813EF`` (CanBusStatus.header.frame_id, as layout()'s adapter child) and ``CAN 11`` (ServoState.name).

Each board part holds a ``MoteusConfig`` filled from its robotparts parts (``board_parts``): the board model id and the
motor / gearbox a hardware folder wires to that CAN id (``hardware_folders=``, else ``$DRIVER_MOTEUS_HARDWARE_FOLDERS``,
else the newest export of each hardware in ``~/.local/share/io-diagnostics/hardware``) -> ``MoteusConfig.from_part(...)``,
with this adapter's serial applied. A board whose parts cannot fill it keeps the bus-only config, and the deployment
says why (``system.board_configs``, a log warning). Each board's ``current_config`` publishes it as ``part.*`` in
``header.meta`` (``part.ids``, ``part.max_current_a`` ..., or ``part.error``). Holding and publishing are all: nothing
is written to a board.

Every part is read-only and the adapter is opened ONCE (``SharedAdapter``):

- WHY one opener: a second reader of an fdcanusb silently steals the first one's bytes, and moteus 1.0.0's transport
  reads on the event loop it was built in (``diagnostics._active_checks``' WHY: one Fdcanusb per process, built inside
  the running loop). So the one ``moteus.Fdcanusb`` lives on one long-running loop thread of its own, and every board
  part's frames are handed to that loop (``SharedAdapter.cycle``), whatever thread or loop the part steps on.
- WHY the adapter's text lines go through that same transport (``SharedAdapter.open_line``), not pyserial: FdcanusbPart
  asks the adapter ``can status`` / ``conf get`` on a raw line, which would open the tty a second time while the
  transport holds it. The adapter's answer to such a line is not rcv / OK / ERR, which moteus's reader treats as fatal
  (``FdcanusbDevice._handle_other_response`` raises), so the owner replaces that one handler on its own device instance
  with a collector, and sends the line under the device's own command lock (no frame transaction interleaves). Built on
  moteus==1.0.0 internals (the exact pin in pyproject.toml; tests/lifted pins the encoder to that version).

SAFETY (RobotDx builds this for EVERY plugged fdcanusb, including adapters other processes own, some without a lock):
when ``layout()`` did not scan (the port is held by another process, the rack bus lock is held, the adapter is absent,
the port-holder check is unavailable), the system holds ONE component: ``self`` over an FdcanusbPart whose line opener
refuses (``_refuse``), so its read fails and its diagnostics say why ("held by 3212 python3"), and nothing in it can
open the tty. ``SharedAdapter`` re-checks the port's holders before its one open as well.
"""

from __future__ import annotations

import asyncio
import collections
import concurrent.futures
import re
import sys
import threading
from collections.abc import Callable
from typing import Any

from driver_moteus.fdcanusb_path import by_id_path
from driver_moteus.layout import Layout, Seams, adapter_name, layout

PORTS = ("current_state", "current_config", "diagnostics", "request", "response")
# WHY request/response exposed too (RobotDx contract v1, lane D, 2026-12-11): a utility reaches a child over the served
# socket as `lk call <addr> <child>__request '{verb: reset, args: [1.0]}'` (args (1.0,) = a dry run), answered on
# <child>__response; `request` is the one input among them.
INPUT_PORTS = ("request",)
# WHY 100 Hz: robot_components' ServoDiagnostics judges a servo's read rate (warn below 45 Hz or a gap over 60 ms, error
# below 25 Hz). At 50 Hz six boards on 272813EF measured ~46 Hz with 33-46 ms gaps (a late tick is skipped, not
# caught up); at 100 Hz, 95-97 Hz (2026-12-11). Six query frames per tick is a light load on CAN-FD.
# WHY one query per board, not one batched cycle for all: moteus 1.0.0 waits for every reply of a cycle on a real
# fdcanusb with no bound (diagnostics._ask's WHY), so one silent board would stall every board's read each tick.
BOARD_HZ = 100.0
# WHY 2 Hz: the adapter's heartbeat warns past 1 s (CanBusDiagnostics); its line exchange holds the wire meanwhile
ADAPTER_HZ = 2.0
OPEN_TIMEOUT_S = 3.0
LINE_DEADLINE_S = 1.0


class PortRefused(RuntimeError):
    """The owner will not open this adapter (another process holds it, or the scan never ran); nothing was opened."""


# ------------------------------------------------------------------------------------------------- the one opener


class SharedAdapter:
    """One fdcanusb, opened once (lazily, at the first frame or line) on a loop thread of its own, shared by every part
    under it. A moteus transport to the board parts (``cycle`` / ``write`` / ``read``); a raw-line opener to the adapter
    part (``open_line``). ``close()`` from a part is a no-op: the owner calls ``shutdown()``."""

    def __init__(self, port: str, *, port_holders: Callable[[str], list[str]] | None = None, moteus: Any = None,
                 open_timeout_s: float = OPEN_TIMEOUT_S) -> None:
        self.port = port
        self.opens = 0
        self._port_holders, self._moteus, self._open_timeout_s = port_holders, moteus, open_timeout_s
        self._lock = threading.Lock()
        self._loop: asyncio.AbstractEventLoop | None = None
        self._thread: threading.Thread | None = None
        self._transport: Any = None
        self._device: Any = None
        self._line: list[bytes] | None = None  # the text answer being collected, None between exchanges
        self._answered: asyncio.Future | None = None  # set by the exchange's first answer line
        self._shut = False  # shutdown() ran: never open again

    # ---- opening
    def _open(self) -> None:
        with self._lock:
            if self._transport is not None:
                return
            if self._shut:
                raise PortRefused(f"{self.port}: the owner shut this adapter down")
            port_holders = self._port_holders
            if port_holders is None:
                from driver_moteus.diagnostics import _driver_tools

                port_holders = _driver_tools().config_probe.find_port_holders
            holders = port_holders(self.port)
            if holders:  # WHY again here: the owner's scan saw it free, but a process may have opened it since
                raise PortRefused(f"{self.port}: held by {', '.join(holders)}")
            moteus = self._moteus
            if moteus is None:
                from driver_moteus.hardware import _load_moteus

                moteus = _load_moteus()
            self._loop = asyncio.new_event_loop()
            self._thread = threading.Thread(target=self._loop.run_forever, name=f"owner {self.port}", daemon=True)
            self._thread.start()

            async def build() -> Any:  # WHY inside the loop: moteus's reader registers on the RUNNING loop
                transport = moteus.Fdcanusb(path=self.port)
                try:
                    # moteus 1.0.0: Fdcanusb is a TransportWrapper over Transport([FdcanusbDevice])
                    inner = getattr(transport, "_transport", transport)
                    device = inner.devices()[0]
                    device._handle_other_response = self._other_line  # WHY: see the module docstring
                except BaseException:
                    transport.close()  # WHY: a half-built owner must not leave the tty open (it would read as held)
                    raise
                return transport, device

            try:
                self._transport, self._device = self._run(build(), self._open_timeout_s)
            except BaseException:
                self._stop_loop()
                raise
            self.opens += 1

    def _stop_loop(self) -> None:
        loop, self._loop = self._loop, None
        if loop is None or loop.is_closed():
            return
        loop.call_soon_threadsafe(loop.stop)
        if self._thread is not None:
            self._thread.join(self._open_timeout_s)
        loop.close()

    def _run(self, coroutine: Any, timeout_s: float) -> Any:
        future = asyncio.run_coroutine_threadsafe(coroutine, self._loop)
        try:
            return future.result(timeout_s)
        except concurrent.futures.TimeoutError:
            future.cancel()
            raise TimeoutError(f"{self.port}: no answer within {timeout_s:g} s") from None

    async def _forward(self, name: str, *args: Any, **kwargs: Any) -> Any:
        self._open()
        future = asyncio.run_coroutine_threadsafe(getattr(self._transport, name)(*args, **kwargs), self._loop)
        return await asyncio.wrap_future(future)  # a caller's timeout cancels the owner loop's task with it

    # ---- the moteus transport the board parts see
    async def cycle(self, *args: Any, **kwargs: Any) -> Any:
        return await self._forward("cycle", *args, **kwargs)

    async def write(self, *args: Any, **kwargs: Any) -> Any:
        return await self._forward("write", *args, **kwargs)

    async def read(self, *args: Any, **kwargs: Any) -> Any:
        return await self._forward("read", *args, **kwargs)

    def close(self) -> None:
        """A part's close: the adapter stays open for the others (``shutdown()`` closes it)."""

    # ---- the raw line the adapter part (self) sees
    async def _other_line(self, line: bytes) -> None:
        if self._line is not None:
            self._line.append(bytes(line))
            if self._answered is not None and not self._answered.done():
                self._answered.set_result(None)
        # else: a late answer with no exchange waiting; dropped, never fatal to the reader

    async def _exchange(self, data: bytes, deadline_s: float) -> list[bytes]:
        device = self._device
        async with device._command_lock:  # WHY: no frame transaction interleaves with the line
            loop = asyncio.get_running_loop()
            ended = loop.create_future()  # the adapter's OK / ERR, as moteus hands them to its waiters
            # WHY the first answer ends it (measured on 272813EF, 2026-12-11): ``can status`` and ``conf get`` answer
            # ONE line ~0.4 ms after the write and never an OK behind it (none in 150 ms); an unknown key answers ERR
            # alone. Waiting for silence after it held the command lock 5.7 ms twice a second, which pushed the
            # boards' 10 ms tick over: "2 ticks skipped" on every board. Woken by the line itself, never polled.
            self._line, self._answered = [], loop.create_future()
            device._ok_waiters.append(ended)
            try:
                device._serial.write(data if data.endswith(b"\n") else data + b"\n")
                await device._serial.drain()
                await asyncio.wait({ended, self._answered}, timeout=deadline_s, return_when=asyncio.FIRST_COMPLETED)
                lines = list(self._line)
                if ended.done():
                    error = ended.exception()
                    lines.append(str(error).removeprefix("Error: ").encode() if error is not None else b"OK")
                return lines
            finally:
                self._line, self._answered = None, None
                device._ok_waiters = [waiter for waiter in device._ok_waiters if waiter is not ended]

    def open_line(self, port: str) -> _Line:
        """FdcanusbPart's ``open_serial`` seam: a line object over the shared transport (never a second open)."""
        if port != self.port:
            raise PortRefused(f"{port}: this owner holds {self.port} only")
        self._open()
        return _Line(self)

    def shutdown(self) -> None:
        """Close the transport and stop its loop thread. Idempotent."""
        with self._lock:
            self._shut = True
            loop, transport, self._transport, self._device = self._loop, self._transport, None, None
            if loop is None or loop.is_closed():
                return
            if transport is not None:
                async def close() -> None:
                    transport.close()
                    for _ in range(3):  # let the reader task see its cancellation before the loop stops
                        await asyncio.sleep(0)

                try:
                    self._run(close(), self._open_timeout_s)
                except Exception:  # noqa: BLE001, S110 - closing what is gone
                    pass
            self._stop_loop()


class _Line:
    """``reset_input_buffer`` / ``write`` / ``readline`` / ``close``: what diagnostics.read_can_status and
    fdcanusb_part.exchange use, answered through the shared transport."""

    def __init__(self, adapter: SharedAdapter) -> None:
        self.adapter, self.lines = adapter, collections.deque()

    def reset_input_buffer(self) -> None:
        self.lines.clear()

    def write(self, data: bytes) -> None:
        adapter = self.adapter
        self.lines.extend(adapter._run(adapter._exchange(bytes(data), LINE_DEADLINE_S), LINE_DEADLINE_S + 1.0))

    def readline(self) -> bytes:
        return self.lines.popleft() + b"\n" if self.lines else b""

    def close(self) -> None:
        self.lines.clear()


def _refuse(why: str) -> Callable[[str], Any]:
    def opener(port: str) -> Any:
        raise PortRefused(f"not opened: {why}")

    return opener


# ------------------------------------------------------------------------------------------------- the system


def scan_ran(result: Layout) -> bool:
    """False when ``layout()`` refused or never reached the adapter (its note then starts with "not scanned")."""
    return not result.note.startswith("not scanned")


def _system_name(serial: str) -> str:
    name = re.sub(r"\W", "_", f"fdcanusb_{serial}")
    return name if name[0].isalpha() else f"fdcanusb_{name}"


def adapter_system(serial: str, *, name: str | None = None, scan_range: range = range(1, 128), timeout_s: float = 8.0,
                   seams: Seams | None = None, layout_result: Layout | None = None,
                   adapter: SharedAdapter | None = None, hardware_folders: Any = None,
                   wired: Any = None, get_part: Any = None, strict_parts: bool = False) -> Any:
    """One like_keras System for the adapter (see the module docstring). ``adapter`` replaces the shared opener (a
    test's fake); the system keeps it at ``system.adapter`` for ``shutdown()``.

    Each board's ``MoteusConfig`` comes from its robotparts parts (``board_parts.board_configs``: the board model id and
    the motor / gearbox a hardware folder wires to that CAN id, default ``board_parts.folders_from_env()``; ``wired``
    = {CAN id: part ids} replaces the folders, ``get_part`` replaces ``robotparts.v2.get``). A board whose parts cannot
    fill it keeps the bus-only config and its reason, at ``system.board_configs[<child>].error``, in the log and as
    ``part.error`` on its ``current_config`` (``publishes_part_config``: a filled one publishes ``part.*`` there);
    ``strict_parts`` raises ``PartConfigError`` instead. WHY (Zach, 2026-12-11): "the part should fill both the model
    and the driver"."""

    import like_keras as lk
    from robot_drivers import CONTRACTS
    from robot_drivers.component import component as wrap

    def component(part: Any) -> Any:
        # WHY the contract named, never read: robot_drivers' contract_of asks the part's settings(), which opens the
        # adapter at build time (and raises for a silent board or a refused port)
        return wrap(part, CONTRACTS["can_bus" if part is adapter_part else "servo"])

    from driver_moteus.fdcanusb_part import FdcanusbPart

    result = layout_result if layout_result is not None else layout(serial, scan_range=scan_range,
                                                                     timeout_s=timeout_s, seams=seams)
    seams = seams if seams is not None else Seams()
    port = by_id_path(serial, seams.by_id_dir)
    if scan_ran(result):
        shared = adapter if adapter is not None else SharedAdapter(port, port_holders=seams.port_holders,
                                                                   moteus=seams.moteus)
        adapter_part = FdcanusbPart(adapter_name(serial), serial=serial, port=port, open_serial=shared.open_line)
        parts = {"self": component(adapter_part)}
        boards = [child for child in result.children if child.kind == "board"]
        configs = _board_configs(serial, boards, hardware_folders=hardware_folders, wired=wired, get_part=get_part,
                                 strict=strict_parts)
        for child in boards:
            filled = configs[child.path]
            parts[child.path] = answers_get_conf(component(publishes_part_config(
                _shared_board(child.args["can_id"], serial, shared, filled.config), filled)))
    else:
        # SAFETY: the scan never ran (held, locked, absent): one component that cannot open anything
        shared = None
        adapter_part = FdcanusbPart(adapter_name(serial), serial=serial, port=port, open_serial=_refuse(result.note))
        parts = {"self": component(adapter_part)}
        configs = {}

    system = lk.System(name or _system_name(serial))
    for child_name, part in parts.items():
        system.add(part, child_name)
    system.expose(**{f"{child_name}__{port_name}": getattr(part.i if port_name in INPUT_PORTS else part.o, port_name)
                     for child_name, part in parts.items() for port_name in PORTS})
    system.__dict__["adapter"] = shared
    system.__dict__["layout"] = result
    system.__dict__["parts"] = {child_name: part.driver for child_name, part in parts.items()}
    system.__dict__["board_configs"] = configs
    return system


def _board_configs(serial: str, boards: list, *, hardware_folders: Any, wired: Any, get_part: Any,
                   strict: bool) -> dict:
    """``{child path: BoardConfig}`` for the scanned boards (``board_parts.board_configs``), each failure logged."""
    import logging

    from driver_moteus_owner.board_parts import board_configs, robotparts_get

    by_id = board_configs(serial, [child.args["can_id"] for child in boards], hardware_folders=hardware_folders,
                          wired=wired, uuids={child.args["can_id"]: child.hardware_id for child in boards},
                          get_part=get_part or robotparts_get, strict=strict)
    log = logging.getLogger("driver_moteus_owner")
    for can_id, filled in by_id.items():
        if filled.error:
            # WHY a warning, never silent (Zach: never hide failures): the board still reads, on the bus-only config
            log.warning("deployment fdcanusb %s: %s; CAN %d keeps the bus-only config", serial, filled.error, can_id)
    return {child.path: by_id[child.args["can_id"]] for child in boards}


def _shared_board(can_id: int, serial: str, shared: SharedAdapter, config: Any = None) -> Any:
    """``layout.board_part``'s read-only real part, on the shared adapter instead of an opener of its own, holding
    ``config`` (from its parts, ``_board_configs``); the adapter's serial is always the bus's own."""
    import dataclasses

    from driver_moteus.config import MoteusConfig
    from driver_moteus.part import MoteusServoPart

    # WHY replace fdcanusb even on a filled config: the bus this deployment holds names the adapter, never a part
    config = dataclasses.replace(config, fdcanusb=serial) if config is not None else MoteusConfig(fdcanusb=serial)
    return MoteusServoPart(f"CAN {can_id}", config, can_id=can_id, backend="real", read_only=True, transport=shared)


def publishes_part_config(part: Any, filled: Any) -> Any:
    """``part`` (a board's read-only servo part) whose ``settings()``, and so its component's ``current_config``, also
    carries ``filled`` (its ``BoardConfig``) as ``part.*`` in ``header.meta``: the part ids, the part-derived
    ``MoteusConfig`` limits, or ``part.error`` saying why the parts could not fill it.

    WHY (2026-12-12 goal): the deployment held the part-derived config (CAN 11-13: 20 A, 44 V, ratio 0.1) but nothing
    published it, so RobotDx and Foxglove could not show it. WHY in the retained current_config's header and not a new
    port: the D405's deployment already says its part limits there (driver_realsense ``part.id`` /
    ``part.frame_rate_max``), and a reader of the servo contract needs no new topic. WHY on the instance, as
    ``answers_get_conf``: the part stays ``RealMoteusServoPart``, built by ``MoteusServoPart(backend="real")``."""

    import dataclasses

    read = part._settings
    meta = filled.meta()

    def _settings() -> Any:
        settings = read()
        return dataclasses.replace(settings, header=dataclasses.replace(
            settings.header, meta={**settings.header.meta, **meta}))

    part.__dict__["_settings"] = _settings
    return part


def answers_get_conf(component: Any) -> Any:
    """``component`` (a board's ServoComponent) also answering ``get_conf`` on its ``request`` port: a raw ``conf get`` of
    the keys named in the request's ``text`` (comma-separated), plus the board's uuid::

        lk call <addr> can11__request '{verb: get_conf, text: "servopos.position_min,motor.Kv"}'

    answered on ``can11__response``: "done" with ``header.meta`` ``uuid``, ``can_id`` and ``values`` (JSON ``{key: raw
    string, or null for a key the board does not have}``; ``text`` is the same as one JSON object), or "refused" with the
    reason (a key that is not a plain dotted conf key, nothing sent; a board that did not answer).

    WHY here, before RobotComponent's own answer: robot_components answers only its four gets while ``control`` is
    disabled and refuses every other verb as a utility (and a utility takes no arguments), but get_conf is a read with
    arguments, like get_config, and must answer while disabled. WHY on the instance, not a subclass: the sheet's impl
    stays ``robot_components.servo:ServoComponent``, the class name RobotDx maps to the servo contract
    (io-monitor component_subscriber.owner_rows). WHY not in robot_components: a moteus conf key is this driver's word.
    SAFETY: the driver's ``get_conf`` checks every key before it sends anything, and the board part's wire
    (QueryOnlyTransport) refuses any console line that is not a read and any register write."""

    from driver_moteus.part import GET_CONF  # WHY lazily: as _shared_board, the part module is heavy

    answer = component._answer

    def _answer(request: Any, publish: set[str]) -> Any:
        if getattr(request, "verb", None) == GET_CONF:
            return _get_conf_response(component, request)
        return answer(request, publish)

    component.__dict__["_answer"] = _answer
    return component


# WHY "get" in the answer's meta: RobotComponent.forward reads a response WITHOUT it as a utility that ran and re-reads the
# config (``conf get`` of the settings keys) the same step; get_conf changed nothing, so it must read as a get, whose
# answer is published on ``response`` itself.
GET_META = {"get": "response", "get_conf": "true"}


def _get_conf_response(component: Any, request: Any) -> Any:
    import json

    from driver_moteus.part import parse_conf_keys
    from robot_msgs.interaction import UserResponse
    from robot_msgs.std import Header

    header = {"stamp": component.now(), "frame_id": component.diagnostic_path()}

    def refused(reason: str) -> Any:
        component.log.warning(reason)  # WHY warning: a bad request is the sender's mistake, not this board's fault
        return UserResponse(header=Header(**header, meta={**GET_META, "ok": "false"}),
                            request_id=request.request_id, status="refused", text=reason)

    try:
        keys = parse_conf_keys(request.text)  # WHY first: a bad key is refused before the driver is even asked
    except ValueError as error:
        return refused(str(error))
    get_conf = getattr(component.driver, "get_conf", None)
    if get_conf is None:
        return refused(f"get_conf refused: {type(component.driver).__name__} offers no get_conf; nothing sent")
    try:
        result = get_conf(keys)
    except Exception as error:  # noqa: BLE001  WHY: one failed read must not stop the boards' group
        return refused(f"get_conf failed: {type(error).__name__}: {error}")
    meta = {**GET_META, "ok": "true", "can_id": str(result["can_id"]), "uuid": result["uuid"],
            "values": json.dumps(result["values"])}
    return UserResponse(header=Header(**header, meta=meta), request_id=request.request_id, status="done",
                        text=json.dumps(result))


def adapter_deployment(serial: str, *, hz: float = BOARD_HZ, adapter_hz: float = ADAPTER_HZ, **options: Any) -> Any:
    """``adapter_system(serial, **options)`` placed on two threads: the boards at ``hz``, the adapter's own row
    (``self``) at ``adapter_hz``. Its ``stop()`` also shuts the adapter.

    WHY two threads (measured on 272813EF, 2026-12-11): a board's read is one query, ~0.9 ms through the shared
    adapter, but the adapter's ``can status`` line, which then ended on 30 ms of silence, took ~31 ms. On one thread
    every tick paid both, so six boards ran at ~23 Hz with hz=50, under ServoDiagnostics' rate floor (warn 45 Hz,
    error 25 Hz). Apart, and ending at its one answer line (~0.4 ms), the line barely holds the wire and the boards
    keep their rate."""

    import like_keras as lk

    system = adapter_system(serial, **options)
    deployment = lk.Deployment(system)
    children = system._children
    deployment.place(children["self"], thread="adapter", hz=adapter_hz)
    boards = [component for name, component in children.items() if name != "self"]
    if boards:
        deployment.place(*boards, thread="boards", hz=hz)
    shared = system.__dict__["adapter"]
    if shared is not None:
        stop = deployment.stop

        def stop_and_close() -> None:
            try:
                stop()
            finally:
                shared.shutdown()

        deployment.__dict__["stop"] = stop_and_close
    return deployment


# ------------------------------------------------------------------------------------------------- the owner process


def device_key(serial: str, *, discover: Callable[[], list] | None = None) -> str:
    """``usb:<vid>:<pid>:<serial>@<port>`` (lowercase 4-hex ids, the sysfs USB port such as ``1-3``), as RobotDx keys the
    adapter's device; raises PortRefused when no adapter with this serial is plugged in. Reads sysfs only."""
    if discover is None:
        from driver_moteus.discovery import discover
    from robot_msgs.control import Usb

    for address in discover():
        if isinstance(address, Usb) and (address.serial or "").lower() == serial.lower():
            return f"usb:{address.vendor_id:04x}:{address.product_id:04x}:{address.serial}@{address.port_path}"
    raise PortRefused(f"no fdcanusb {serial} is plugged in")


def _answers(path: str) -> bool:
    import socket

    probe = socket.socket(socket.AF_UNIX)
    probe.settimeout(0.5)
    try:
        probe.connect(path)
        return True
    except OSError:
        return False
    finally:
        probe.close()


def serve(serial: str, *, runtime_dir: str | None = None, stop: threading.Event | None = None,
          ready: Callable[[str], None] = print, **options: Any) -> int:
    """Own one adapter until ``stop`` is set (the CLI sets it on SIGINT / SIGTERM / SIGHUP): build and start
    ``adapter_deployment(serial)``, link ``<runtime>/like_keras/<device key>.sock`` to its attach socket (a System's
    name cannot hold the key's ``:`` and ``@``), say ``ready <key>``, and on stop remove the link and stop cleanly.

    Returns 2, having opened nothing, when another live owner already answers at the key's socket or when the scan
    refused (the port is held by another process, the rack bus lock is held, the adapter is gone)."""

    import os

    from like_keras.attach import socket_path

    key = device_key(serial)
    directory = os.path.join(runtime_dir or os.environ.get("XDG_RUNTIME_DIR") or "/tmp", "like_keras")
    link = os.path.join(directory, f"{key}.sock")
    if _answers(link):
        print(f"refused: {link} already answers (one owner per adapter)", file=sys.stderr)
        return 2
    deployment = adapter_deployment(serial, **options)
    result = deployment._system.__dict__["layout"]
    if not scan_ran(result):
        print(f"refused: {result.note}", file=sys.stderr)
        return 2
    target = socket_path(deployment.describe()["attach"]["socket"])
    stop = stop if stop is not None else threading.Event()
    deployment.start()
    try:
        os.makedirs(directory, exist_ok=True)
        if os.path.lexists(link):
            os.unlink(link)  # a dead owner's link (it did not answer above)
        os.symlink(target, link)
        ready(f"ready {key}")
        sys.stdout.flush()
        stop.wait()
    finally:
        try:
            if os.path.islink(link) and os.readlink(link) == target:
                os.unlink(link)
        finally:
            deployment.stop()
    return 0


def main(argv: list[str] | None = None) -> int:
    import argparse
    import signal

    parser = argparse.ArgumentParser(prog="python -m driver_moteus_owner",
                                     description="Own one fdcanusb: its parts as one like_keras deployment, attachable "
                                                 "at $XDG_RUNTIME_DIR/like_keras/<device key>.sock.")
    parser.add_argument("serial", help="the fdcanusb's serial, e.g. 272813EF")
    parser.add_argument("--hz", type=float, default=BOARD_HZ, help=f"the boards' read rate (default {BOARD_HZ:g})")
    options = parser.parse_args(argv)
    stop = threading.Event()
    # WHY our own handlers, installed before start(): like_keras installs its ending only over SIG_DFL, so the owner
    # removes its link and stops its deployment itself, then exits 0 (a clean stop for systemd)
    for number in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(number, lambda *_: stop.set())
    try:
        return serve(options.serial, stop=stop, hz=options.hz)
    except PortRefused as refused:
        print(f"refused: {refused}", file=sys.stderr)
        return 2


__all__ = ["PORTS", "PortRefused", "SharedAdapter", "adapter_deployment", "adapter_system", "answers_get_conf",
           "device_key", "main", "scan_ran", "serve"]

