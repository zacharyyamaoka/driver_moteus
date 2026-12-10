"""moteus_node: the dora wrapper around the base driver (robotparts docs/drivers.md, skeleton templates/dora_driver).

Inputs: ``tick`` (dora/timer/millis/100), ``command`` (protocol.Command JSON).
Outputs: ``state`` (every tick: the board's feedback), ``health`` (1 Hz), ``reply`` (per command).

All the behaviour is in :class:`Service`, which has no dora in it, so the tests drive it on the twin; the dora loop at
the bottom is the only code that calls dora, and only from one thread. The Service owns one asyncio loop and runs the
driver's coroutines on it, one at a time.

WHY a start changes nothing (docs/drivers.md): ``restart_policy: always`` restarts this node at any moment, so a tick
only queries the board: it never stops, homes, configures or commands it. The config is written by an explicit
``conf_set`` (or ``apply_config`` in code), never by starting.
"""

from __future__ import annotations

import asyncio
import json
import os
import time
from typing import Any

from .hardware import MoteusConfigError
from .protocol import DEFAULT_LEASE_TTL_S, PROTOCOL, Command, Reply, lease_allows
from .types import MoteusCommand

HEALTH_PERIOD_S = 1.0
MODE_NAMES = {0: "stopped", 1: "fault", 10: "position", 11: "position_timeout", 12: "zero_velocity", 15: "brake"}


class Service:
    def __init__(self, servo: Any, log=print, clock=time.time, monotonic=time.monotonic) -> None:
        self.servo = servo
        self.log, self.clock, self.monotonic = log, clock, monotonic
        self.error = ""
        self.last: dict[str, Any] | None = None
        self.holder: str | None = None
        self.expires: float | None = None
        self.last_command: dict[str, Any] | None = None
        self._next_health = 0.0
        self._loop = asyncio.new_event_loop()

    def _run(self, coroutine: Any) -> Any:
        return self._loop.run_until_complete(coroutine)

    @staticmethod
    def _feedback(feedback: Any) -> dict[str, Any] | None:
        if feedback is None:
            return None
        return {"position_rad": feedback.position_rad, "velocity_rad_s": feedback.velocity_rad_s,
                "torque_nm": feedback.torque_nm, "mode": feedback.mode,
                "mode_name": MODE_NAMES.get(feedback.mode, str(feedback.mode)), "fault": feedback.fault,
                "voltage_v": feedback.voltage_v, "temperature_c": feedback.temperature_c}

    def _reply(self, command: Command, accepted: bool, reason: str = "", result: dict | None = None):
        return [("reply", Reply(command.seq, command.sender, command.op, accepted, reason, result).to_json())]

    def handle(self, command: Command) -> list[tuple[str, str]]:
        now = self.clock()
        ok, why = lease_allows(command, self.holder, self.expires, now)
        if not ok:
            return self._reply(command, False, why)
        result: dict[str, Any] | None = None
        try:
            if command.op == "acquire":
                self.holder, self.expires = command.sender, now + (command.ttl_s or DEFAULT_LEASE_TTL_S)
            elif command.op == "release":
                self.holder = self.expires = None
            elif command.op == "cycle":
                result = self._feedback(self._run(self.servo.cycle(MoteusCommand.combined(**command.moteus_kwargs()))))
            elif command.op == "stop":
                result = self._feedback(self._run(self.servo.stop(query=True)))
            elif command.op == "query":
                result = self._feedback(self._run(self.servo.query()))
            elif command.op == "conf_get":
                result = {"key": command.key, "value": self._run(self.servo.conf_get(command.key))}
            elif command.op == "conf_set":
                self._run(self.servo.conf_set(command.key, command.value))
                result = {"key": command.key, "value": self._run(self.servo.conf_get(command.key))}
        except (MoteusConfigError, ValueError, TypeError) as exc:
            return self._reply(command, False, str(exc))
        except Exception as exc:  # noqa: BLE001 - the node keeps running; health says why
            self.error = f"{type(exc).__name__}: {exc}"
            return self._reply(command, False, self.error)
        if command.op not in ("query", "conf_get", "ping"):
            self.last_command = {"op": command.op, "by": command.sender, "wall": round(now, 3)}
            self.log(f"moteus_node: {json.dumps(self.last_command)}")
        return self._reply(command, True, result=result)

    def tick(self) -> list[tuple[str, str]]:
        outputs: list[tuple[str, str]] = []
        now = self.clock()
        if self.expires is not None and now >= self.expires:
            self.holder = self.expires = None  # the lease lapsed: say so in state
        try:
            self.last = self._feedback(self._run(self.servo.query()))
            self.error = ""
        except Exception as exc:  # noqa: BLE001 - failure is data: health carries it
            self.error = f"{type(exc).__name__}: {exc}"
        outputs.append(("state", json.dumps({
            "protocol": PROTOCOL, "wall": round(now, 3), "environment": getattr(self.servo, "environment", "?"),
            **(self.last or {}), "lease_holder": self.holder, "lease_expires_wall": self.expires,
            "last_command": self.last_command})))
        if self.monotonic() >= self._next_health:
            self._next_health = self.monotonic() + HEALTH_PERIOD_S
            if self.error:
                level, code, message = "error", "NoBoard", self.error
            elif self.last and self.last["mode"] == 1:
                level, code, message = "warn", f"Fault{self.last['fault']}", f"board in fault {self.last['fault']}"
            else:
                level, code, message = "ok", "", "board answering"
            outputs.append(("health", json.dumps({
                "protocol": PROTOCOL, "wall": round(now, 3), "level": level, "code": code, "message": message,
                "pid": os.getpid()})))
        return outputs

    def close(self) -> None:
        close = getattr(self.servo, "close", None)
        if callable(close):
            close()
        self._loop.close()


def run(node: Any, service: Service) -> None:
    import pyarrow as pa

    for event in node:
        kind = event.get("type")
        if kind == "INPUT" and event["id"] == "tick":
            outputs = service.tick()
        elif kind == "INPUT" and event["id"] == "command":
            try:
                outputs = service.handle(Command.from_json(str(event["value"][0].as_py())))
            except Exception as exc:  # noqa: BLE001 - never die on input
                service.log(f"moteus_node: bad command dropped: {exc}")
                continue
        elif kind == "STOP":
            break
        else:
            continue  # ERROR "timed out" and the rest: keep going
        for output_id, text in outputs:
            node.send_output(output_id, pa.array([text]))


def servo_from_env(env: dict[str, str] | None = None) -> Any:
    """``MOTEUS_TWIN=1`` -> the twin on the wall clock; else the real board ``MOTEUS_CAN_ID`` on ``MOTEUS_FDCANUSB``."""

    from .config import MoteusConfig
    from .driver import Servo

    env = os.environ if env is None else env
    can_id = int(env.get("MOTEUS_CAN_ID", "1"))
    config = MoteusConfig(fdcanusb=env.get("MOTEUS_FDCANUSB") or None)
    return Servo(config, can_id, backend="firmware_twin" if env.get("MOTEUS_TWIN") == "1" else "real")


def main() -> int:
    from dora import Node

    service = Service(servo_from_env(), log=lambda text: print(text, flush=True))
    try:
        run(Node(), service)
    finally:
        service.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
