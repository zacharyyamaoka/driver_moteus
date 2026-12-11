"""Five-bar M1 gates read-only through the cell service (driver_moteus.fivebar_service_path): the twin harness's record and judge,
readings from the service's ``/api/boards`` document instead of a bus.

The recorded answer (tests/fixtures/cell_api_boards_20261210T170233Z.json) is what bam-cell-provisioning's board_facts.py
(claude/robot-boards-endpoint) builds from the head of the REAL box session log pick_loop_full_arm_repick_real_20261210T165233Z.log
and the arm's last real joints.json (2026-12-04, restamped to the read time). No test opens a bus or contacts the box.

Two real findings in that answer, pinned below: J2/C1's firmware is the reverse of the records', and W1-W3 run
servo.max_current_A 4 (the arm's own pinned record agrees; bam_dev_pkgs origin/main's says 2).

Must-fail controls run on a SYNTHETIC "nominal" answer: the recorded one (its boards, health and timing) with every identity and
config value set to the record's (the uuid filled in as the service will once it reads it): wrong uuid, wrong firmware, a missing
board, stale data, an old open-time read, config off record or unread, a board fault, a fault mode, an unreachable service.
"""

from __future__ import annotations

import copy
import http.server
import json
import subprocess
import threading
from pathlib import Path

import pytest

pytest.importorskip("robot_msgs.control.hardware_folder")

from driver_moteus.fivebar_acceptance import BAM_DEV_PKGS, REV  # noqa: E402
from driver_moteus.fivebar_service_path import FiveBarServiceAcceptance, fetch_json  # noqa: E402

RECORDED = Path(__file__).parent / "fixtures" / "cell_api_boards_20261210T170233Z.json"
GATES = ("servo.S1", "servo.S2", "A1", "servo.S5")


def _has_rev() -> bool:
    try:
        subprocess.run(["git", "-C", str(BAM_DEV_PKGS), "rev-parse", "--verify", REV], check=True, capture_output=True)
        return True
    except (OSError, subprocess.CalledProcessError):
        return False


pytestmark = pytest.mark.skipif(not _has_rev(), reason=f"bam_dev_pkgs {REV} not on this machine")


def recorded() -> dict:
    return json.loads(RECORDED.read_text())


def driver(document: dict, **kwargs) -> FiveBarServiceAcceptance:
    return FiveBarServiceAcceptance("bam-fb-arm", fetch=lambda _url: copy.deepcopy(document), now=lambda: document["time"],
                                    sleep=lambda _s: None, **kwargs)


def nominal() -> dict:
    """SYNTHETIC: the recorded answer with every identity and config value set to the record's (uuid read)."""
    document = recorded()
    probe = driver(document)
    for joint, board in probe.boards.items():
        for name, want in board.config_of_record.items():
            document["boards"][str(board.can_id)]["config"]["keys"][name]["live"] = "nan" if want != want else want
        identity = document["boards"][str(board.can_id)]["identity"]
        identity["uuid"] = board.uuid
        identity["not_read"] = [field for field in identity["not_read"] if field != "uuid"]
        identity["firmware_git_prefix"] = probe.firmware_of_record[joint][:7]
    return document


def red(answer: dict) -> list[str]:
    return [m["name"] for m in answer.get("measurements", []) if m["outcome"] == "fail"]


def test_the_recorded_real_answer_shows_j2_and_c1_firmware_off_record():
    """The real finding: on 2026-12-10 16:52Z the arm read 657b5c5 on CAN 12 and 6f063a9 on CAN 13; the records say the reverse."""
    arm = driver(recorded())
    assert arm.firmware_of_record["j2"] == "6f063a9" and arm.firmware_of_record["c1"] == "657b5c5"
    s1 = arm.run_gate("servo.S1")
    assert s1["status"] == "fail"
    assert red(s1) == ["j2: firmware vs record 6f063a9", "c1: firmware vs record 657b5c5"]
    outcomes = {m["name"]: m["outcome"] for m in s1["measurements"]}
    assert all(outcome == "not_run" for name, outcome in outcomes.items() if "uuid" in name or "free CAN id" in name)
    assert outcomes["w1: CAN 14 reported by the service"] == "pass"


def test_the_recorded_real_answer_config_and_health():
    """The second real finding: W1-W3 run servo.max_current_A 4 A (BAM_PICK_WRIST_CURRENT_A's config-write; the arm's pinned record
    agrees) while bam_dev_pkgs origin/main's record says 2 A. Every other key of every board is on record."""
    arm = driver(recorded())
    s2 = arm.run_gate("servo.S2")
    assert s2["status"] == "fail" and red(s2) == [f"{w}: servo.max_current_A" for w in ("w1", "w2", "w3")]
    assert s2["evidence"]["diff"]["w1"] == {"servo.max_current_A": {"record": 2.0, "live": 4.0, "tolerance": "rel 1e-3"}}
    s5 = arm.run_gate("servo.S5")
    assert s5["status"] == "partial" and not red(s5), red(s5)  # J2/W1 fault 104 is a limiter flag, not a fault
    assert "lost replies" in s5["evidence"]["reason"]
    assert arm.run_gate("servo.S3")["status"] == "not_run"


@pytest.mark.parametrize("gate", GATES)
def test_nominal_never_fails_and_never_overclaims(gate):
    answer = driver(nominal()).run_gate(gate)
    assert answer["status"] in ("pass", "partial") and not red(answer), red(answer)
    if gate in ("servo.S1", "servo.S5"):
        assert answer["status"] == "partial" and answer["evidence"]["reason"]  # what only a bus owner sees is never a pass


def test_without_a_uuid_the_uuid_rows_are_not_run_never_pass():
    answer = driver(recorded()).run_gate("A1")
    uuid_rows = [m for m in answer["measurements"] if "answers uuid" in m["name"]]
    assert len(uuid_rows) == 7 and all(m["outcome"] == "not_run" for m in uuid_rows)


def _wrong_uuid(document):
    document["boards"]["12"]["identity"]["uuid"] = "00000000-0000-0000-0000-000000000000"


def _wrong_firmware(document):
    document["boards"]["11"]["identity"]["firmware_git_prefix"] = "e158ce7"


def _missing_board(document):
    del document["boards"]["13"]
    document["boards_live"] -= 1


def _stale(document):
    document["stale"] = True
    document["boards_live"] = 0
    for board in document["boards"].values():
        board["health"].update(stale=True, age_s=600.0)


def _old_open_read(document):
    for board in document["boards"].values():
        for part in ("identity", "config"):
            board[part]["sample_time"] -= 3 * 24 * 3600


def _config_off_record(document):
    document["boards"]["12"]["config"]["keys"]["kp"]["live"] = 216.0


def _config_unread(document):
    document["boards"]["16"]["config"]["keys"]["output_sign"]["live"] = "ERR not read"


def _board_fault(document):
    document["boards"]["13"]["health"]["fault"] = 39  # a real fault code (not a 96-105 limiter flag)


def _fault_mode(document):
    document["boards"]["17"]["health"]["mode"] = 11


CONTROLS = {
    "wrong uuid": (_wrong_uuid, ("servo.S1", "A1")),
    "wrong firmware": (_wrong_firmware, ("servo.S1",)),
    "missing board": (_missing_board, ("servo.S1", "servo.S2", "A1", "servo.S5")),
    "stale data": (_stale, ("servo.S1", "servo.S2", "A1", "servo.S5")),
    "old open-time read": (_old_open_read, ("servo.S1", "servo.S2", "A1")),
    "config off record": (_config_off_record, ("servo.S2", "A1")),
    "config unread": (_config_unread, ("servo.S2", "A1")),
    "board fault": (_board_fault, ("servo.S5",)),
    "fault mode": (_fault_mode, ("servo.S5",)),
}


@pytest.mark.parametrize("control", sorted(CONTROLS))
def test_every_control_turns_its_gates_red(control):
    mutate, gates = CONTROLS[control]
    document = nominal()
    mutate(document)
    for gate in gates:
        answer = driver(document).run_gate(gate)
        assert answer["status"] == "fail", (control, gate, answer["status"])
        assert red(answer), (control, gate)


def test_an_unreachable_or_foreign_service_fails():
    def unreachable(_url):
        raise OSError("connection refused")

    arm = FiveBarServiceAcceptance("bam-fb-arm", fetch=unreachable)
    assert arm.run_gate("servo.S1")["status"] == "fail"
    foreign = dict(recorded(), schema="bam-joint-state/1")
    assert driver(foreign).run_gate("servo.S2")["status"] == "fail"


def test_s5_reads_the_service_several_times_and_judges_each():
    reads, documents = [], [nominal(), nominal()]
    documents[1]["boards"]["11"]["health"]["fault"] = 33

    def fetch(_url):
        reads.append(1)
        return copy.deepcopy(documents[min(len(reads), 2) - 1])

    arm = FiveBarServiceAcceptance("bam-fb-arm", fetch=fetch, samples=2, now=lambda: documents[0]["time"], sleep=lambda _s: None)
    answer = arm.run_gate("servo.S5")
    assert len(reads) == 2 and answer["status"] == "fail" and red(answer) == ["[1] j1: board fault"]


def test_fetch_is_one_get_and_a_recorded_file_needs_no_network(tmp_path):
    methods = []
    body = RECORDED.read_bytes()

    class Service(http.server.BaseHTTPRequestHandler):
        def do_GET(self):  # noqa: N802
            methods.append(("GET", self.path))
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass

    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Service)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        assert fetch_json(f"http://127.0.0.1:{server.server_port}/api/boards")["schema"] == "bam-cell/boards/1"
    finally:
        server.shutdown()
    assert methods == [("GET", "/api/boards")]
    copy_path = tmp_path / "answer.json"
    copy_path.write_bytes(body)
    arm = FiveBarServiceAcceptance("bam-fb-arm", response=copy_path, now=lambda: json.loads(body)["time"])
    assert arm.url.startswith("file://") and arm.run_gate("servo.S1")["status"] == "fail"  # the real J2/C1 firmware finding
