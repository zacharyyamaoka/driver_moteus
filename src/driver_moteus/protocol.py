"""The moteus node's wire format, defined once (moteus-net/1). Standard library only.

Every node, gateway and CLI imports this file (robotparts docs/drivers.md, "Protocol"). A dora event carries one JSON
string. Outputs of moteus_node: ``state`` (the board's feedback, every tick), ``health`` (1 Hz), ``reply`` (per
command). Input: ``command``.

Commanding: a LEASE (docs/drivers.md, "Lease or last writer wins?"). The node is the board's only way in (it holds the
CAN adapter) and a wrong command moves a joint, so both tests hold: ``cycle`` and ``conf_set`` need a live lease held
by the sender; ``stop`` is allowed for anyone; reads (``query``, ``conf_get``, ``ping``) need none.

WHY no freshness rule in the node (the belt has one): the board has its own, ``servo.default_timeout_s`` (or a
command's ``watchdog_s``), after which it enters its timeout mode by itself. The node adds nothing on top of it.
"""

from __future__ import annotations

import json
import os
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

PROTOCOL = "moteus-net/1"
STATUS_MAX_AGE_S = 2.0
DEFAULT_LEASE_TTL_S = 60.0
OPS = ("cycle", "query", "stop", "conf_get", "conf_set", "acquire", "release", "ping")
LEASED_OPS = ("cycle", "conf_set", "release")


@dataclass(frozen=True)
class Command:
    op: str
    sender: str
    seq: int = 0
    # cycle: a MoteusCommand in SI units (None = the MoteusCommand default)
    position_rad: float | None = None
    velocity_rad_s: float | None = None
    feedforward_nm: float | None = None
    kp_scale: float | None = None
    kd_scale: float | None = None
    ilimit_scale: float | None = None
    max_torque_nm: float | None = None
    watchdog_s: float | None = None
    velocity_limit_rad_s: float | None = None
    accel_limit_rad_s2: float | None = None
    firmware_limits: bool | None = None
    # conf_get / conf_set
    key: str | None = None
    value: float | int | str | None = None
    # acquire
    ttl_s: float | None = None
    sent_wall: float = field(default_factory=time.time)
    version: int = 1

    def __post_init__(self) -> None:
        if self.op not in OPS:
            raise ValueError(f"unknown op {self.op!r}; one of {OPS}")
        if not self.sender:
            raise ValueError("a command names its sender")
        if self.op in ("conf_get", "conf_set") and not self.key:
            raise ValueError(f"{self.op} needs a key")
        if self.op == "conf_set" and self.value is None:
            raise ValueError("conf_set needs a value")

    def to_json(self) -> str:
        return json.dumps({k: v for k, v in asdict(self).items() if v is not None})

    @staticmethod
    def from_json(text: str) -> Command:
        return Command(**json.loads(text))

    def moteus_kwargs(self) -> dict[str, Any]:
        """The ``MoteusCommand.combined`` keywords this ``cycle`` names (unnamed ones keep MoteusCommand's defaults)."""

        names = {"position_rad": "position_rad", "velocity_rad_s": "velocity_rad_s",
                 "feedforward_nm": "feedforward_torque_nm", "kp_scale": "kp_scale", "kd_scale": "kd_scale",
                 "ilimit_scale": "ilimit_scale", "max_torque_nm": "maximum_torque_nm",
                 "watchdog_s": "watchdog_timeout_s", "velocity_limit_rad_s": "velocity_limit_rad_s",
                 "accel_limit_rad_s2": "accel_limit_rad_s2", "firmware_limits": "firmware_limits"}
        kwargs = {target: getattr(self, source) for source, target in names.items() if getattr(self, source) is not None}
        kwargs.setdefault("position_rad", None)
        return kwargs


@dataclass(frozen=True)
class Reply:
    seq: int
    sender: str
    op: str
    accepted: bool
    reason: str = ""
    result: dict[str, Any] | None = None
    version: int = 1

    def to_json(self) -> str:
        return json.dumps(asdict(self))


def lease_allows(command: Command, holder: str | None, expires: float | None, now: float) -> tuple[bool, str]:
    """The lease rule, one definition for the node and the tests."""

    if command.op not in LEASED_OPS + ("acquire",):
        return True, ""
    live = holder is not None and expires is not None and now < expires
    if command.op == "acquire":
        if live and holder != command.sender:
            return False, f"lease held by {holder} for {expires - now:.0f} s more"
        return True, ""
    if not live:
        return False, "no live lease: send acquire first"
    if holder != command.sender:
        return False, f"lease held by {holder}"
    return True, ""


def socket_path(env: dict[str, str] | None = None) -> Path:
    env = os.environ if env is None else env
    return Path(env.get("MOTEUS_NET_SOCKET") or Path.home() / ".local/share/moteus-net/run/moteus.sock")


__all__ = ["Command", "DEFAULT_LEASE_TTL_S", "LEASED_OPS", "OPS", "PROTOCOL", "Reply", "STATUS_MAX_AGE_S",
           "lease_allows", "socket_path"]
