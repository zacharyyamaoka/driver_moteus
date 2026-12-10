"""The dora wrapper's Service on the twin, without dora (robotparts docs/drivers.md): lease, replies, state/health, and
the CLI through the real gateway on a real unix socket (the dora hop between node and gateway is a direct call here).
"""

from __future__ import annotations

import contextlib
import io
import json
import threading
import time
from pathlib import Path

from driver_moteus import MoteusConfig, MoteusPidConfig, MoteusServo, RigidJointModel, Servo, WallClock, cli
from driver_moteus.dora_node import Service, servo_from_env
from driver_moteus.gateway import Gateway
from driver_moteus.protocol import Command

PID = MoteusPidConfig(kp=200.0, ki=0.0, kd=4.0, ilimit=0.0)


def twin_service() -> Service:
    servo = Servo(MoteusConfig(pid=PID), 11, backend="twin", clock=WallClock(),
                  model=RigidJointModel(inertia_kg_m2=0.01, damping_nm_s_rad=0.05))
    return Service(servo, log=lambda _text: None)


def reply(outputs) -> dict:
    return json.loads(dict(outputs)["reply"])


def test_a_start_only_reads_the_board():
    service = twin_service()
    outputs = dict(service.tick())
    state, health = json.loads(outputs["state"]), json.loads(outputs["health"])
    assert (state["mode"], state["mode_name"], state["environment"]) == (0, "stopped", "sim")
    assert health["level"] == "ok"
    assert service.servo.board._pending == type(service.servo.board._pending)()  # nothing commanded


def test_cycle_and_conf_set_need_the_lease_and_stop_does_not():
    service = twin_service()
    assert not reply(service.handle(Command("cycle", "a", 1, position_rad=0.0)))["accepted"]
    assert not reply(service.handle(Command("conf_set", "a", 2, key="servo.pid_position.kp", value=10)))["accepted"]
    assert reply(service.handle(Command("acquire", "a", 3, ttl_s=30)))["accepted"]
    other = reply(service.handle(Command("cycle", "b", 4, position_rad=0.0)))
    assert not other["accepted"] and "lease held by a" in other["reason"]
    moved = reply(service.handle(Command("cycle", "a", 5, position_rad=0.0)))
    assert moved["accepted"] and moved["result"]["mode"] == 0  # the reply is the state at receipt
    stopped = reply(service.handle(Command("stop", "b", 6)))  # anyone may stop
    assert stopped["accepted"]


def test_conf_get_and_set_answer_with_the_boards_values_and_refusals():
    service = twin_service()
    service.handle(Command("acquire", "a", 1))
    got = reply(service.handle(Command("conf_get", "x", 2, key="servo.pid_position.kp")))
    assert got["accepted"] and got["result"]["value"] == 200.0
    refused = reply(service.handle(Command("conf_set", "a", 3, key="servo.nope", value=1)))
    assert not refused["accepted"] and "ERR error setting" in refused["reason"]
    clamped = reply(service.handle(Command("conf_set", "a", 4, key="servo.pwm_rate_hz", value=70000)))
    assert clamped["accepted"] and clamped["result"]["value"] == 15000  # the board's own clamp, read back


def test_a_real_board_that_is_not_there_is_health_error_not_a_crash():
    servo = MoteusServo(MoteusConfig(), 11, controller=_AbsentController())
    service = Service(servo, log=lambda _text: None)
    health = json.loads(dict(service.tick())["health"])
    assert (health["level"], health["code"]) == ("error", "NoBoard")


class _AbsentController:
    async def query(self):
        raise OSError("no fdcanusb")


def test_servo_from_env_picks_the_backend():
    assert servo_from_env({"MOTEUS_TWIN": "1", "MOTEUS_CAN_ID": "11"}).environment == "sim"


class Graph:
    """Service on the twin + the real Gateway on a socket, relayed in a thread every 50 ms."""

    def __init__(self, directory: Path) -> None:
        self.service = twin_service()
        self.socket = directory / "moteus.sock"
        self.gateway = Gateway(self.socket)
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._loop, daemon=True)

    def _loop(self) -> None:
        while not self.stop.is_set():
            for text in self.gateway.pending():
                for kind, payload in self.service.handle(Command.from_json(text)):
                    self.gateway.relay(kind, payload)
            for kind, payload in self.service.tick():
                self.gateway.relay(kind, payload)
            time.sleep(0.05)

    def __enter__(self) -> Graph:
        self.gateway.listen()
        self.thread.start()
        time.sleep(0.2)
        return self

    def __exit__(self, *_exc) -> None:
        self.stop.set()
        self.thread.join(timeout=2)
        self.gateway.close()

    def cli(self, *argv: str) -> tuple[int, dict]:
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            code = cli.main(["--socket", str(self.socket), "--sender", "test", *argv])
        return code, json.loads(out.getvalue())


def test_end_to_end_through_the_gateway(tmp_path):
    with Graph(tmp_path) as graph:
        code, status = graph.cli("status", "--json")
        assert code == cli.EXIT_OK and status["age_s"] < 2.0 and status["state"]["mode"] == 0
        assert graph.cli("send", "cycle", "--position", "0.2", "--watchdog", "1")[0] == cli.EXIT_REFUSED
        assert graph.cli("send", "acquire", "--ttl", "30")[0] == cli.EXIT_OK
        assert graph.cli("send", "cycle", "--position", "0.2", "--watchdog", "1")[0] == cli.EXIT_OK
        time.sleep(0.4)
        _code, status = graph.cli("status", "--json")
        assert status["state"]["mode"] == 10 and abs(status["state"]["position_rad"] - 0.2) < 0.01
        code, got = graph.cli("send", "conf_get", "--key", "servo.pid_position.kd")
        assert code == cli.EXIT_OK and got["result"]["value"] == 4.0
        assert graph.cli("send", "stop")[0] == cli.EXIT_OK


def test_no_gateway_is_exit_three(tmp_path):
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        code = cli.main(["--socket", str(tmp_path / "none.sock"), "status", "--json"])
    assert code == cli.EXIT_NO_LINK


def test_the_cli_watchdog_is_gone_once_main_returns(tmp_path):
    """The CLI's watchdog (os._exit after timeout x 2 + 5 s, so an agent's shell never hangs) must end with ``main``.

    Found 2026-12-10: left running, the timer of every in-process ``cli.main`` call (this file's end-to-end test makes
    six) killed the whole pytest process 11 s later with exit code 3, mid-way through whichever tests were running then,
    with no summary printed."""

    def watchdogs():
        return [thread for thread in threading.enumerate() if isinstance(thread, threading.Timer) and thread.is_alive()]

    before = set(watchdogs())
    with contextlib.redirect_stdout(io.StringIO()):
        assert cli.main(["--socket", str(tmp_path / "none.sock"), "status", "--json"]) == cli.EXIT_NO_LINK
    started = set(watchdogs()) - before
    for watchdog in started:
        watchdog.join(timeout=1.0)  # a cancelled timer ends at once; a live one waits its 11 s
    assert [watchdog for watchdog in started if watchdog.is_alive()] == []
