"""Optional async Python backend for a real Moteus controller."""

from __future__ import annotations

import copy
import importlib
import math
from collections.abc import Callable, Mapping
from typing import Any

from .frame_budget import check_frame_budget, guard_transport, paced_stream
from .types import TAU, MoteusCommand, MoteusFeedback, MoteusPidConfig


class MoteusDependencyError(ImportError):
    """Raised when the optional mjbots Python package is unavailable."""


class MoteusCommunicationError(RuntimeError):
    """Raised when a command that requested feedback receives none."""


class MoteusConfigError(ValueError):
    """The board refused a ``conf`` command: ``reply`` is its own ``ERR ...`` line (driver_moteus)."""

    def __init__(self, key: str, reply: str):
        super().__init__(f"conf {key}: {reply}")
        self.key = key
        self.reply = reply


def render_config_value(value: float | int | bool | str) -> str:
    """A value as the console line carries it (driver_moteus): bools 1/0, NaN ``nan``, floats to 9 digits."""

    if isinstance(value, bool):
        return "1" if value else "0"
    if isinstance(value, float):
        return "nan" if math.isnan(value) else format(value, ".9g")
    return str(value)


def command_to_python_kwargs(command: MoteusCommand) -> dict[str, Any]:
    """Convert an SI command to ``moteus.Controller.make_position`` kwargs.

    Negative velocity/acceleration overrides are intentional.  Current
    firmware converts them to NaN *after* applying configuration defaults,
    which robustly disables the internal trajectory follower even when
    ``servo.default_accel_limit`` is non-NaN.
    """

    kwargs = {
        "position": (math.nan if command.position_rad is None else command.position_rad / TAU),
        "velocity": command.velocity_rad_s / TAU,
        "feedforward_torque": command.feedforward_torque_nm,
        "kp_scale": command.kp_scale,
        "kd_scale": command.kd_scale,
        "ilimit_scale": command.ilimit_scale,
        "maximum_torque": command.maximum_torque_nm,
        "watchdog_timeout": command.watchdog_timeout_s,
        "velocity_limit": -1.0,
        "accel_limit": -1.0,
        "ignore_position_bounds": True,
        "query": True,
    }
    # driver_moteus addition: the board's limiter, only when the command asks for it (the default above is
    # unchanged). An omitted register (None is not sent) lets the board's servo.default_* apply.
    if command.uses_firmware_trajectory:
        for key, value in (
            ("velocity_limit", command.velocity_limit_rad_s),
            ("accel_limit", command.accel_limit_rad_s2),
        ):
            if value is not None:
                kwargs[key] = value / TAU
            elif command.firmware_limits:
                del kwargs[key]
        kwargs["ignore_position_bounds"] = not command.firmware_limits
    return kwargs


def feedback_from_result(result: Any, *, can_id: int | None = None) -> MoteusFeedback:
    """Convert one mjbots query reply into the SI feedback contract.

    Split out of :meth:`MoteusHardware._feedback` so a caller that batches
    several controllers into a single ``transport.cycle(...)`` round trip can
    parse the replies without reaching into a private method.  Register
    numbers and the revolution-to-radian conversion are subtle enough that a
    second implementation of them is a second place to get them wrong.
    """

    if result is None:
        raise MoteusCommunicationError(
            f"Moteus CAN ID {can_id} returned no queried feedback"
            if can_id is not None
            else "Moteus returned no queried feedback"
        )
    values = getattr(result, "values", None)
    if not isinstance(values, Mapping):
        raise MoteusCommunicationError("Moteus result has no register mapping")

    position_rev = _register_value(values, "POSITION")
    velocity_rev_s = _register_value(values, "VELOCITY")
    torque_nm = _register_value(values, "TORQUE", default=0.0)
    mode = _register_value(values, "MODE", default=None)
    fault = _register_value(values, "FAULT", default=None)
    voltage_v = _register_value(values, "VOLTAGE", default=None)
    temperature_c = _register_value(values, "TEMPERATURE", default=None)
    return MoteusFeedback(
        position_rad=float(position_rev) * TAU,
        velocity_rad_s=float(velocity_rev_s) * TAU,
        torque_nm=float(torque_nm),
        mode=None if mode is None else int(mode),
        fault=None if fault is None else int(fault),
        voltage_v=None if voltage_v is None else float(voltage_v),
        temperature_c=None if temperature_c is None else float(temperature_c),
    )


class MoteusHardware:
    """Real Moteus component using the official asynchronous Python API.

    The optional ``controller`` and ``stream_factory`` seams keep command
    conversion/configuration fully testable without a CAN adapter.
    """

    _PID_KEYS = {
        "kp": "servo.pid_position.kp",
        "ki": "servo.pid_position.ki",
        "kd": "servo.pid_position.kd",
        "iratelimit": "servo.pid_position.iratelimit",
        "ilimit": "servo.pid_position.ilimit",
        "velocity_threshold_rev_s": "servo.velocity_threshold",
        "velocity_zero_capture_threshold_rev_s": ("servo.velocity_zero_capture_threshold"),
    }
    _ROTOR_TO_OUTPUT_RATIO_KEY = "motor_position.rotor_to_output_ratio"

    def __init__(
        self,
        can_id: int = 1,
        *,
        transport: Any | None = None,
        controller: Any | None = None,
        stream_factory: Callable[[Any], Any] | None = None,
    ):
        if not isinstance(can_id, int) or not 1 <= can_id <= 126:
            raise ValueError("can_id must be an integer in [1, 126]")
        self.can_id = can_id
        self._moteus: Any | None = None
        if controller is None:
            self._moteus = _load_moteus()
            # WHY (H3 wave 6, item 58): the controller is built on a guarded transport, moteus's
            # default one included (resolved at first use, as moteus itself would), so no frame of
            # this class reaches a transport unjudged.
            transport = (
                _MoteusDefaultTransport(self._moteus)
                if transport is None
                else guard_transport(transport)
            )
            controller = self._moteus.Controller(id=can_id, transport=transport)
        self._controller = controller
        self._stream_factory = stream_factory

    async def cycle(self, command: MoteusCommand) -> MoteusFeedback:
        """Send one command and return the queried real actuator feedback."""

        controller = self._guarded_controller()
        native_command = controller.make_position(**command_to_python_kwargs(command))
        # WHY checked here as well (H3 wave 6, item 58): an injected controller brings its own
        # transport, and SafeServo's UUID-addressed one makes this very frame 69 B.  And a
        # controller double has no transport to guard, so this is the only check it gets.
        check_frame_budget(native_command)
        result = await controller.execute(native_command)
        return self._feedback(result)

    async def query(self) -> MoteusFeedback:
        result = await self._guarded_controller().query()
        return self._feedback(result)

    async def stop(self, *, query: bool = False) -> MoteusFeedback | None:
        result = await self._guarded_controller().set_stop(query=query)
        return self._feedback(result) if query else None

    async def read_pid_config(self) -> MoteusPidConfig:
        """Read the parameters modeled by :class:`MoteusDigitalTwin`."""

        stream = await self._configuration_stream()
        values: dict[str, float] = {}
        for field_name, config_key in self._PID_KEYS.items():
            raw = await stream.command(
                f"conf get {config_key}".encode("ascii"),
                allow_any_response=True,
            )
            values[field_name] = _parse_config_float(raw, config_key)
        return MoteusPidConfig(**values)

    async def read_control_rate_hz(self) -> float:
        """Read the firmware PWM/control-loop rate used for model integration."""

        key = "servo.pwm_rate_hz"
        stream = await self._configuration_stream()
        raw = await stream.command(
            f"conf get {key}".encode("ascii"),
            allow_any_response=True,
        )
        value = _parse_config_float(raw, key)
        if not math.isfinite(value) or value <= 0.0:
            raise MoteusCommunicationError(f"Moteus returned invalid control rate {value!r}")
        return value

    async def read_rotor_to_output_ratio(self) -> float:
        """Read the output-revolutions-per-rotor-revolution transmission scale."""

        key = self._ROTOR_TO_OUTPUT_RATIO_KEY
        stream = await self._configuration_stream()
        raw = await stream.command(
            f"conf get {key}".encode("ascii"),
            allow_any_response=True,
        )
        value = _parse_config_float(raw, key)
        if not math.isfinite(value) or value <= 0.0:
            raise MoteusCommunicationError(
                f"Moteus returned invalid rotor-to-output ratio {value!r}"
            )
        return value

    async def configure_rotor_to_output_ratio(
        self,
        ratio: float,
        *,
        persist: bool = False,
        stop_first: bool = True,
    ) -> None:
        """Set output revolutions per rotor revolution.

        A 10:1 reduction uses ``ratio=0.1``.  The setting remains in RAM
        unless ``persist=True`` is explicitly requested.
        """

        ratio = float(ratio)
        if not math.isfinite(ratio) or ratio <= 0.0:
            raise ValueError("ratio must be finite and > 0")
        if stop_first:
            await self.stop()
        stream = await self._configuration_stream()
        await _set_config_float(stream, self._ROTOR_TO_OUTPUT_RATIO_KEY, ratio)
        if persist:
            await stream.command(b"conf write")

    async def configure_pid(
        self,
        config: MoteusPidConfig,
        *,
        persist: bool = False,
        stop_first: bool = True,
    ) -> None:
        """Set the modeled PID parameters and disable PID desired-rate limiting.

        Changes remain in RAM unless ``persist=True`` is explicitly requested.
        This method does not silently disable electrical, thermal, current, or
        other hardware safety limits.
        """

        if stop_first:
            await self.stop()
        stream = await self._configuration_stream()
        for field_name, config_key in self._PID_KEYS.items():
            await _set_config_float(stream, config_key, float(getattr(config, field_name)))
        await _set_config_float(stream, "servo.pid_position.max_desired_rate", 0.0)
        if persist:
            await stream.command(b"conf write")

    async def configure_external_trajectory_mode(
        self,
        *,
        persist: bool = False,
        stop_first: bool = True,
    ) -> None:
        """Disable firmware trajectory/slip policy that belongs higher in BAM.

        Commands already override velocity/acceleration limits and position
        bounds.  This explicit configuration helper also removes persistent
        defaults and position/velocity slip clamps.  It is never called
        implicitly because it changes controller configuration.
        """

        if stop_first:
            await self.stop()
        stream = await self._configuration_stream()
        for key, value in (
            ("servo.default_velocity_limit", math.nan),
            ("servo.default_accel_limit", math.nan),
            ("servo.max_position_slip", math.nan),
            ("servo.max_velocity_slip", math.nan),
            ("servo.pid_position.max_desired_rate", 0.0),
        ):
            await _set_config_float(stream, key, value)
        if persist:
            await stream.command(b"conf write")

    # ------------------------------------------------------------------ generic config (driver_moteus)

    async def conf_get(self, key: str) -> float:
        """``conf get <key>``: the board's value; MoteusConfigError with the board's ERR line if it has no such key."""

        stream = await self._configuration_stream()
        raw = await stream.command(f"conf get {key}".encode("ascii"), allow_any_response=True)
        text = (raw.decode("ascii", "replace") if isinstance(raw, bytes) else str(raw)).strip()
        if text.startswith("ERR"):
            raise MoteusConfigError(key, text)
        return _parse_config_float(raw, key)

    async def conf_set(self, key: str, value: float | int | bool | str, *, persist: bool = False) -> None:
        """``conf set <key> <value>`` (RAM), then ``conf write`` only when ``persist``. MoteusConfigError with the
        board's ERR line if the board refuses the key; a value the board parses differently is the board's business
        (it never refuses a value: read it back with ``conf_get``)."""

        stream = await self._configuration_stream()
        line = f"conf set {key} {render_config_value(value)}".encode("ascii")
        try:
            await stream.command(line)
        except Exception as exc:  # moteus.CommandError on an ERR line
            message = getattr(exc, "message", None) or str(exc)
            if "ERR" in str(message) or type(exc).__name__ == "CommandError":
                raise MoteusConfigError(key, str(message).strip()) from exc
            raise
        if persist:
            await stream.command(b"conf write")

    async def conf_write(self) -> None:
        """``conf write``: save the board's RAM config to flash."""

        stream = await self._configuration_stream()
        await stream.command(b"conf write")

    def _feedback(self, result: Any) -> MoteusFeedback:
        return feedback_from_result(result, can_id=self.can_id)

    def _guarded_controller(self) -> Any:
        """The controller to send through: a shallow copy of ``self._controller`` whose transport
        is behind the frame budget, made per send.

        WHY (H3 wave 6 round 2, W6R2.5 / item 65): an injected controller brings its own
        transport, which no one guarded, so ``query()``, ``stop()`` and every ``Stream`` path sent
        frames the budget never saw (the 51 B snapshot loses FAULT).  WHY a copy and never the
        caller's controller: SafeServo checks that its controller's transport is the very object
        it opened, and a guard bolted onto the caller's object would replace it.  WHY per send:
        the caller keeps setting attributes on its controller (SafeServo sets
        ``position_resolution``), and the settings at the time of a send are the ones that go out.
        A controller double with no ``transport`` attribute has nothing to guard; ``cycle``'s own
        check is all it gets.
        """

        controller = self._controller
        if not hasattr(controller, "transport"):
            return controller
        view = copy.copy(controller)
        transport = controller.transport
        if not transport:  # moteus resolves its default transport at first use; so does the view
            view.transport = _MoteusDefaultTransport(self._moteus)
        elif not isinstance(transport, _MoteusDefaultTransport):
            view.transport = guard_transport(transport)
        return view

    def _stream(self) -> Any:
        controller = self._guarded_controller()
        if self._stream_factory is not None:
            return self._stream_factory(controller)
        if self._moteus is None:
            self._moteus = _load_moteus()
        # WHY (H3 wave 6 round 3, W6R3.1): a paced stream is the one thing that frees the guard's
        # count of the board's console input; a plain Stream is refused after 128 B of lines.
        return paced_stream(controller, stream_class=self._moteus.Stream, verbose=False)

    async def _configuration_stream(self) -> Any:
        """Return a diagnostic stream with periodic telemetry stopped.

        Firmware may have schema or telemetry lines queued on the diagnostic
        channel.  Since ``conf get`` accepts the first response line, stale
        telemetry can otherwise be mistaken for a configuration value.  This
        is the same stop-and-flush sequence used by ``moteus_tool``.
        """

        stream = self._stream()
        await stream.write_message(b"tel stop")
        await stream.flush_read()
        return stream


class _MoteusDefaultTransport:
    """moteus's own default transport, resolved at first use and guarded, as ``moteus.Controller``
    would resolve it.

    WHY lazy (H3 wave 6, item 58): ``MoteusHardware(transport=None)`` has always opened nothing at
    construction; the guard must wrap the transport without moving that to the constructor.
    """

    def __init__(self, moteus_module: Any | None) -> None:
        self._moteus = moteus_module
        self._resolved: Any | None = None

    def _transport(self) -> Any:
        if self._resolved is None:
            moteus_module = self._moteus if self._moteus is not None else _load_moteus()
            self._resolved = guard_transport(moteus_module.get_singleton_transport())
        return self._resolved

    async def cycle(self, *args: Any, **kwargs: Any) -> Any:
        return await self._transport().cycle(*args, **kwargs)

    async def write(self, *args: Any, **kwargs: Any) -> Any:
        return await self._transport().write(*args, **kwargs)

    def __getattr__(self, name: str) -> Any:
        if name.startswith("__") or name in ("_moteus", "_resolved"):
            raise AttributeError(name)
        return getattr(self._transport(), name)


def _load_moteus() -> Any:
    try:
        return importlib.import_module("moteus")
    except ImportError as exc:
        raise MoteusDependencyError(
            "The real backend needs the optional `moteus` package; "
            "install `driver-moteus`."
        ) from exc


def _register_value(
    values: Mapping[Any, Any],
    register_name: str,
    *,
    default: Any = ...,
) -> Any:
    register_number = {
        "MODE": 0,
        "POSITION": 1,
        "VELOCITY": 2,
        "TORQUE": 3,
        # 0x00d / 0x00e, both in the firmware's default query resolution.
        "VOLTAGE": 13,
        "TEMPERATURE": 14,
        "FAULT": 15,
    }[register_name]
    for key, value in values.items():
        name = getattr(key, "name", None)
        if (
            key == register_number
            or name == register_name
            or str(key).upper()
            in {
                register_name,
                f"REGISTER.{register_name}",
            }
        ):
            return value
    if default is not ...:
        return default
    raise MoteusCommunicationError(
        f"Moteus query did not include required register {register_name}"
    )


def _parse_config_float(raw: bytes | str, key: str) -> float:
    text = raw.decode("ascii") if isinstance(raw, bytes) else str(raw)
    lines = [line.strip() for line in text.splitlines() if line.strip()]
    if not lines:
        raise MoteusCommunicationError(f"empty response for `conf get {key}`")
    try:
        return float(lines[-1])
    except ValueError as exc:
        raise MoteusCommunicationError(
            f"could not parse `conf get {key}` response: {text!r}"
        ) from exc


async def _set_config_float(stream: Any, key: str, value: float) -> None:
    rendered = "nan" if math.isnan(value) else format(value, ".9g")
    await stream.command(f"conf set {key} {rendered}".encode("ascii"))
