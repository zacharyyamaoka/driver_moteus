"""The base driver: ``MoteusServo`` (a real board) and ``FirmwareTwin`` (its firmware twin) behind one API, and ``Servo``.

    servo = Servo(config, can_id=11, backend="firmware_twin")   # or backend="real"
    feedback = await servo.cycle(MoteusCommand.position(0.1))
    await servo.conf_set("servo.pid_position.kp", 40.0)   # RAM; the twin's board answers as the real one
    kp = await servo.conf_get("servo.pid_position.kp")

Both take ``(config: MoteusConfig, can_id)`` and have the same coroutines: ``cycle``, ``query``, ``stop``,
``conf_get``, ``conf_set``, ``conf_write``, ``apply_config``, ``read_pid_config``, ``read_control_rate_hz``,
``read_rotor_to_output_ratio``, ``configure_pid``, ``configure_rotor_to_output_ratio``,
``configure_external_trajectory_mode``, plus ``close()``, ``environment`` ("real" / "sim") and ``simulated``.
Backend-only keywords (a transport for the real one; a clock, a plant, a board image for the twin) are keywords after
those two.

WHY one API with two classes (docs/drivers.md, "the twin uses the real driver's interface and configuration"):
everything above the driver (the dora node, robot_models' Servo, sim2real's hardware interface) is tested against the
twin and runs unchanged on the board.

Building a ``MoteusServo`` opens nothing: the transport opens at the first command, as the lifted ``MoteusHardware``
always did, and the config is written only by ``apply_config``.
"""

from __future__ import annotations

from typing import Any

from .config import MoteusConfig
from .fdcanusb_path import by_id_path
from .hardware import MoteusHardware, _load_moteus
from .firmware_twin import FirmwareTwin, MoteusServoTwin

BACKENDS = ("real", "firmware_twin")
# WHY "twin" still accepted: the backend's name before the firmware-twin rename (2026-12-10).
BACKEND_ALIASES = {"twin": "firmware_twin"}


class _LazyFdcanusb:
    """An fdcanusb on one adapter, opened at first use (never at construction).

    WHY unguarded here: ``MoteusHardware`` puts every transport it is given behind ``guard_transport`` (the frame
    budget); guarding it here as well would count the board's console input twice.
    """

    def __init__(self, path: str):
        self.path = path
        self._transport: Any | None = None

    def _open(self) -> Any:
        if self._transport is None:
            self._transport = _load_moteus().Fdcanusb(path=self.path)
        return self._transport

    async def cycle(self, *args: Any, **kwargs: Any) -> Any:
        return await self._open().cycle(*args, **kwargs)

    async def write(self, *args: Any, **kwargs: Any) -> Any:
        return await self._open().write(*args, **kwargs)

    def close(self) -> None:
        if self._transport is not None:
            close = getattr(self._transport, "close", None)
            if callable(close):
                close()
            self._transport = None

    def __getattr__(self, name: str) -> Any:
        if name.startswith("__") or name in ("path", "_transport"):
            raise AttributeError(name)
        return getattr(self._open(), name)


def adapter_path(fdcanusb: str) -> str:
    """A ``/dev/...`` path as given; a bare adapter serial as its ``/dev/serial/by-id`` link."""

    return fdcanusb if fdcanusb.startswith("/") else by_id_path(fdcanusb)


class MoteusServo(MoteusHardware):
    """A real moteus board through mjbots' ``moteus`` SDK (the lifted ``MoteusHardware``) with this driver's config."""

    environment = "real"
    edge = "real"
    simulated = False

    def __init__(self, config: MoteusConfig | None = None, can_id: int = 1, *, transport: Any | None = None,
                 controller: Any | None = None, stream_factory: Any | None = None):
        self.config = config or MoteusConfig()
        self._lazy_transport: _LazyFdcanusb | None = None
        if transport is None and controller is None and self.config.fdcanusb:
            # WHY by path, never moteus's autodetect, when the config names the adapter: this machine has several
            # fdcanusbs, and autodetect can grab the wrong bus (skill moteus-fdcanusb).
            transport = self._lazy_transport = _LazyFdcanusb(adapter_path(self.config.fdcanusb))
        super().__init__(can_id, transport=transport, controller=controller, stream_factory=stream_factory)

    async def apply_config(self, *, persist: bool = False) -> None:
        """Write this driver's ``MoteusConfig`` to the board (RAM; flash only with ``persist``)."""

        items = self.config.conf_items()
        for key, value in items.items():
            await self.conf_set(key, value)
        if persist and items:
            await self.conf_write()

    def close(self) -> None:
        if self._lazy_transport is not None:
            self._lazy_transport.close()


def Servo(config: MoteusConfig | None, can_id: int = 1, *, backend: str, **backend_options: Any):  # noqa: N802
    """The driver for one board: ``backend="real"`` (``MoteusServo``) or ``"firmware_twin"`` (``FirmwareTwin``;
    ``"twin"`` is accepted as its old name).

    WHY ``backend`` has no default: picking real hardware must be a word in the caller's code, and so must picking
    the twin where a real board was meant (robotparts PEP 0008 §4's example names it).
    """

    backend = BACKEND_ALIASES.get(backend, backend)
    if backend == "real":
        return MoteusServo(config, can_id, **backend_options)
    if backend == "firmware_twin":
        return FirmwareTwin(config, can_id, **backend_options)
    raise ValueError(f"backend must be one of {BACKENDS}, got {backend!r}")


__all__ = ["BACKENDS", "BACKEND_ALIASES", "FirmwareTwin", "MoteusServo", "MoteusServoTwin", "Servo", "adapter_path"]
