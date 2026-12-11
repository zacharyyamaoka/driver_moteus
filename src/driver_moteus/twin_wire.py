"""``FirmwareTwinWire``: an fdcanusb-shaped transport whose one board is the firmware twin.

    twin = MoteusServoTwin(config, 11, clock=VirtualClock(), model=RigidJointModel(...))
    wire = FirmwareTwinWire(twin, period_s=0.01)
    servo = MoteusServoPart("can11_hinge", backend="real", read_only=False, transport=wire, clock=wire.clock.monotonic,
                            max_effort_nm=1.0, max_velocity_rad_s=0.17)

WHY: the commanding real part's clamps, its ``CommandGuardTransport`` and the moteus frames it builds are the code that
runs on the metal; this lets that exact code run end to end against the board's own position loop and a joint model,
with no adapter. Every frame is read the way the board reads it (``frame_budget._parse_request``): a position-mode
write becomes the ``MoteusCommand`` the board would run, a stop is the twin's stop, a query answers its registers, and
the console answers ``conf get`` from the twin's conf table (reads only: anything else answers ``ERR``).

Time: a position or stop frame runs the twin one ``period_s`` on its clock (the twin part's rule: a simulated servo
advances one period per command, never on a read).
"""

from __future__ import annotations

import math
import struct
from types import SimpleNamespace
from typing import Any
from uuid import UUID

from .firmware_twin import MoteusServoTwin
from .frame_budget import _BROADCAST_CAN_ID, _address_of, _parse_request
from .types import MoteusCommand

TAU = 2.0 * math.pi
_REGISTER_NAMES = {0x020: "position", 0x021: "velocity", 0x022: "feedforward", 0x023: "kp_scale", 0x024: "kd_scale",
                   0x025: "maximum_torque", 0x027: "watchdog_timeout", 0x028: "velocity_limit", 0x029: "accel_limit",
                   0x02B: "ilimit_scale"}


# fw/git_info.h at the revision ported in firmware.py. The wire reports the twin's
# source revision so a simulation can verify its image independently of a physical board.
PORTED_FIRMWARE_REVISION = "e158ce7e84b9e514611bdaa63b5e59a3aa8da01e"
# mjlib binary schema for GitInfo: object, hash (uint8[20]), dirty (bool), timestamp (uint64).
_GIT_SCHEMA = (
    b"\x10\x00"
    b"\x00\x04hash\x00\x13\x14\x04\x01\x00"
    b"\x00\x05dirty\x00\x02\x00"
    b"\x00\x09timestamp\x00\x04\x08\x00"
    b"\x00\x00\x00\x00\x00"
)


def _telemetry_blob(announcement: bytes, payload: bytes) -> bytes:
    return announcement + b"\r\n" + struct.pack("<I", len(payload)) + payload


class FirmwareTwinWire:
    """One firmware-twin board behind a moteus transport's ``cycle`` / ``write`` (module docstring)."""

    def __init__(self, twin: MoteusServoTwin, *, period_s: float = 0.01,
                 firmware_git_hash: str = PORTED_FIRMWARE_REVISION, board_uuid: UUID = UUID(int=0)) -> None:
        self._uuid_words = struct.unpack("<4i", board_uuid.bytes)
        self._firmware_hash = bytes.fromhex(firmware_git_hash)
        if len(self._firmware_hash) != 20:
            raise ValueError("firmware_git_hash must encode a 20-byte Git revision")
        self.twin = twin
        self.period_s = float(period_s)
        self.clock = twin.clock
        self.frames: list[bytes] = []
        self.console_lines: list[bytes] = []
        self._console_in = b""
        self._console_out = b""
        self.closed = False

    # ------------------------------------------------------------------ the console (reads only)
    def _console(self, data: bytes) -> None:
        self._console_in += data
        while b"\n" in self._console_in:
            line, self._console_in = self._console_in.split(b"\n", 1)
            line = line.strip()
            self.console_lines.append(line)
            if line.startswith(b"conf get "):
                key = line[len(b"conf get "):].decode()
                try:
                    answer = f"{float(self.twin.board.conf_get(key)):.9g}".encode()
                except Exception:  # noqa: BLE001
                    answer = b"ERR unknown group"
                self._console_out += answer + b"\r\n"
            elif line == b"tel schema git":
                self._console_out += _telemetry_blob(b"schema git", _GIT_SCHEMA)
            elif line == b"tel get git":
                self._console_out += _telemetry_blob(b"emit git", self._firmware_hash + struct.pack("<?Q", False, 0))
            elif line == b"tel fmt git 0" or line.startswith(b"tel stop"):
                self._console_out += b"OK\r\n"
            elif line:
                self._console_out += b"ERR unknown command\r\n"

    # ------------------------------------------------------------------ frames
    async def _frame(self, data: bytes, moteus: Any) -> list[Any]:
        subframes = _parse_request(data)
        if any(subframe.kind == "diagnostic write" for subframe in subframes):
            for subframe in subframes:
                if subframe.kind == "diagnostic write":
                    self._console(subframe.data)
            return []
        poll = next((subframe for subframe in subframes if subframe.kind == "poll"), None)
        if poll is not None:
            chunk, self._console_out = self._console_out[:poll.ask], self._console_out[poll.ask:]
            return [SimpleNamespace(id=self.twin.can_id, data=chunk)]
        if any(subframe.kind == "flow poll" for subframe in subframes):
            return []
        written: dict[int, float] = {}
        for subframe in subframes:
            if subframe.kind == "write":
                for index, raw in enumerate(subframe.values):
                    register = subframe.register + index
                    written[register] = (struct.unpack("<f", raw)[0] if subframe.value_kind == 3
                                         else int.from_bytes(raw, "little", signed=True))
        reads = {subframe.register + index for subframe in subframes if subframe.kind == "read"
                 for index in range(subframe.count)}
        mode = written.get(0x000)
        if mode == 10:
            feedback = await self.twin.cycle(self._command(written))
            self.clock.advance(self.period_s)
        elif mode == 0:
            await self.twin.stop()
            feedback = await self.twin.query()
            self.clock.advance(self.period_s)
        elif mode is None and not written:
            feedback = await self.twin.query()
        else:
            raise ValueError(f"FirmwareTwinWire: mode {mode} / registers {sorted(written)} are not modelled")
        if not reads:
            return []
        register = moteus.Register
        values = {register.MODE: feedback.mode or 0, register.POSITION: feedback.position_rad / TAU,
                  register.VELOCITY: feedback.velocity_rad_s / TAU, register.TORQUE: feedback.torque_nm,
                  register.VOLTAGE: feedback.voltage_v, register.TEMPERATURE: feedback.temperature_c,
                  register.FAULT: feedback.fault or 0}
        # A boot stamp asks for uptime and UUID together. The clock belongs to the
        # firmware instance, so reconnecting a transport cannot reset its counter.
        counter = int(self.twin.state.time_s * 1000) & 0xffffffff
        values[register.MILLISECOND_COUNTER] = struct.unpack("<i", struct.pack("<I", counter))[0]
        values.update({register.UUID1 + index: word for index, word in enumerate(self._uuid_words)})
        values[register.UUID_MASK_CAPABLE] = 1
        return [SimpleNamespace(id=self.twin.can_id, values={key: value for key, value in values.items() if key in reads})]

    @staticmethod
    def _command(written: dict[int, float]) -> MoteusCommand:
        named = {name: written[register] for register, name in _REGISTER_NAMES.items() if register in written}

        def finite(name: str, default: float | None) -> float | None:
            value = named.get(name)
            return default if value is None or not math.isfinite(value) else float(value)

        position = finite("position", None)
        maximum_torque = finite("maximum_torque", None)
        watchdog = finite("watchdog_timeout", None)
        # WHY the board's trajectory limiter too (2026-12-10, the conveyor part): a velocity-mode frame (NaN position)
        # carries velocity_limit / accel_limit, and the board ramps to the velocity at that accel; a frame without them
        # is sent as before (limits off).
        velocity_limit = finite("velocity_limit", None)
        accel_limit = finite("accel_limit", None)
        return MoteusCommand(
            position_rad=None if position is None else position * TAU,
            velocity_rad_s=finite("velocity", 0.0) * TAU, feedforward_torque_nm=finite("feedforward", 0.0),
            kp_scale=finite("kp_scale", 1.0), kd_scale=finite("kd_scale", 1.0), ilimit_scale=finite("ilimit_scale", 1.0),
            maximum_torque_nm=maximum_torque if maximum_torque is not None and maximum_torque > 0 else None,
            watchdog_timeout_s=watchdog if watchdog is not None and watchdog > 0 else None,
            velocity_limit_rad_s=None if velocity_limit is None or velocity_limit <= 0 else velocity_limit * TAU,
            accel_limit_rad_s2=None if accel_limit is None or accel_limit <= 0 else accel_limit * TAU)

    async def cycle(self, commands: Any, *args: Any, **kwargs: Any) -> list[Any]:
        from .hardware import _load_moteus  # noqa: PLC0415

        moteus = _load_moteus()
        results: list[Any] = []
        for command in list(commands):
            data = bytes(command.data)
            self.frames.append(data)
            # The trace sees every frame on the bus. Only addressed frames reach this board.
            prefix, can_id = _address_of(command)
            if prefix == 0 and can_id in (self.twin.can_id, _BROADCAST_CAN_ID):
                results += await self._frame(data, moteus)
        return results

    async def write(self, command: Any, *args: Any, **kwargs: Any) -> None:
        await self.cycle([command])

    async def read(self) -> None:
        """Unsolicited frames: the twin sends none (moteus ``flush_transport`` waits on this with its own bound)."""

        import asyncio  # noqa: PLC0415

        await asyncio.Event().wait()

    def close(self) -> None:
        self.closed = True


__all__ = ["FirmwareTwinWire"]
