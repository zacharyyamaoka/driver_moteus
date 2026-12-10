"""moteus-net: a moteus board through its gateway. Socket only, no dora; hard deadlines.

    moteus-net status [--json] [--max-age 2]
    moteus-net send acquire|release|ping|query|stop [--ttl S]
    moteus-net send cycle --position RAD [--velocity RAD_S] [--max-torque NM] [--watchdog S]
    moteus-net send conf_get --key servo.pid_position.kp
    moteus-net send conf_set --key servo.pid_position.kp --value 40

Copied from robotparts templates/dora_driver/example_driver/cli.py (the format's CLI), with the moteus verbs.

``status --json`` is the format's health contract (docs/drivers.md, "Status"): ONE JSON object with
``age_s`` (since the gateway last heard the node, this host's clock). Exit codes: 0 ok / accepted,
2 refused, 3 no gateway or no reply, 5 status older than --max-age.
"""

from __future__ import annotations

import argparse
import json
import os
import select
import socket
import sys
import threading
import time

from .protocol import STATUS_MAX_AGE_S, Command, socket_path

EXIT_OK, EXIT_REFUSED, EXIT_NO_LINK, EXIT_STALE = 0, 2, 3, 5


def _lines(sock: socket.socket, seconds: float):
    buf, deadline = b"", time.monotonic() + seconds
    while time.monotonic() < deadline:
        ready, _, _ = select.select([sock], [], [], max(0.0, deadline - time.monotonic()))
        if not ready:
            break
        chunk = sock.recv(65536)
        if not chunk:
            break
        buf += chunk
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            yield json.loads(line)


def _number(text: str | None) -> float | str | None:
    """A ``--value`` as a number when it is one; else the text, sent as is (the board parses it its own way)."""

    if text is None:
        return None
    try:
        return float(text)
    except ValueError:
        return text


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="moteus-net")
    parser.add_argument("--socket", default=None)
    parser.add_argument("--sender", default=os.environ.get("MOTEUS_SENDER") or os.environ.get("USER", "someone"))
    parser.add_argument("--timeout", type=float, default=3.0)
    sub = parser.add_subparsers(dest="command", required=True)
    status = sub.add_parser("status")
    status.add_argument("--json", action="store_true")
    status.add_argument("--max-age", type=float, default=STATUS_MAX_AGE_S)
    send = sub.add_parser("send")
    send.add_argument("op")
    send.add_argument("--ttl", type=float, default=None)
    send.add_argument("--position", type=float, default=None, help="rad; omit for NaN (velocity mode)")
    send.add_argument("--velocity", type=float, default=None, help="rad/s")
    send.add_argument("--max-torque", type=float, default=None, help="N.m")
    send.add_argument("--watchdog", type=float, default=None, help="s")
    send.add_argument("--key", default=None)
    send.add_argument("--value", default=None)
    arguments = parser.parse_args(argv)
    timer = threading.Timer(arguments.timeout * 2 + 5, lambda: os._exit(EXIT_NO_LINK))
    timer.daemon = True
    timer.start()  # WHY a watchdog: an agent's shell never hangs on this command

    try:
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            sock.connect(str(arguments.socket or socket_path()))
        except OSError as exc:
            sock.close()
            print(json.dumps({"ok": False, "error": f"no gateway: {exc}"}))
            return EXIT_NO_LINK
        try:
            if arguments.command == "status":
                seen: dict = {}
                for message in _lines(sock, min(arguments.timeout, 1.0)):
                    for kind in ("state", "health"):
                        if kind in message:
                            seen[kind] = (message[kind], message["rx_wall"])
                    if len(seen) == 2:
                        break
                if len(seen) < 2:
                    print(json.dumps({"ok": False, "error": "no status from the node yet", "age_s": None}))
                    return EXIT_NO_LINK
                age = round(time.time() - min(rx for _, rx in seen.values()), 3)
                result = {"ok": age <= arguments.max_age, "age_s": age, "level": seen["health"][0].get("level"),
                          "state": seen["state"][0], "health": seen["health"][0]}
                print(json.dumps(result) if arguments.json else
                      f"level {result['level']}  age {age} s  {seen['health'][0].get('message')}")
                return EXIT_OK if result["ok"] else EXIT_STALE
            seq = int(time.time() * 1000) % 2_000_000_000
            command = Command(op=arguments.op, sender=arguments.sender, seq=seq, ttl_s=arguments.ttl,
                              position_rad=arguments.position, velocity_rad_s=arguments.velocity,
                              max_torque_nm=arguments.max_torque, watchdog_s=arguments.watchdog, key=arguments.key,
                              value=_number(arguments.value))
            sock.sendall(command.to_json().encode() + b"\n")
            for message in _lines(sock, arguments.timeout):
                reply = message.get("reply")
                if reply and reply.get("seq") in (seq, -1):
                    print(json.dumps({"ok": reply["accepted"], **reply}))
                    return EXIT_OK if reply["accepted"] else EXIT_REFUSED
            print(json.dumps({"ok": False, "error": "no reply"}))
            return EXIT_NO_LINK
        finally:
            sock.close()
    finally:
        # WHY cancel: the watchdog guards this call only. main() also runs in-process (tests/test_service.py), and a
        # timer left running os._exit(3)s its host 11 s later (it killed the test run mid-way, 2026-12-10).
        timer.cancel()


if __name__ == "__main__":
    sys.exit(main())
