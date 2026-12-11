"""S2 on the installed rack's GENUINE release images (rack_acceptance backend="release", measured_config).

Fast rows: the measured-config selection rule on a scratch archive (base dump picked by the board's UUID, not its CAN
id; logged writes on the same adapter between dump and readback; readback overlay; the stale control is the dump
alone; no dump of the board -> ReleaseUnavailable, never a record value). Slow rows (Renode, both platforms, the
archive): nominal S2 of both slots on one bus, and each S2 control red on exactly its rows.
Run: uv run --project /home/bam/driver_moteus --with pyelftools --with pytest pytest -q tests/test_rack_release_s2.py
"""

import importlib.util
import json
import os
import uuid
from pathlib import Path

import pytest

from driver_moteus import rack_release_image as rri

SLOW = pytest.mark.skipif(not (rri.READBACK.exists() and importlib.util.find_spec("elftools")
                               and Path("/archive/datasets/bam_rig/pendulum_m1_sim/renode").is_dir()),
                          reason="needs the readback, the archive's config dumps, Renode and pyelftools")
BOARD = "3d5b7053-3d4b-4ec5-82a6-5e78b8e27973"
OTHER = "d28a8925-3400-494f-a931-5627e12d9ee4"
KEYS = {"kp": "servo.pid_position.kp", "kd": "servo.pid_position.kd", "Kv": "motor.Kv"}


def _dump(path: Path, board: str, kp: str, kd: str, kv: str, mtime: float | None = None) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = [f"uuid.uuid.{i} {b}" for i, b in enumerate(uuid.UUID(board).bytes)]
    path.write_text("\n".join(lines + [f"servo.pid_position.kp {kp}", f"servo.pid_position.kd {kd}",
                                       f"motor.Kv {kv}"]) + "\n")
    if mtime is not None:
        os.utime(path, (mtime, mtime))


@pytest.fixture
def archive(tmp_path):
    root = tmp_path / "archive"
    _dump(root / "rack_2026-11-13/config_backups/can15-20261113T160259Z-before.cfg", BOARD, "4", "0.05", "98")
    _dump(root / "rack_2026-11-20/config_backups/can15-20261120T000000Z-before.cfg", BOARD, "75", "1", "99")
    # newer, but ANOTHER board that sat on id 15: must never be the base
    _dump(root / "rack_2026-12-01/config_backups/can15-20261201T000000Z-before.cfg", OTHER, "9", "9", "163")
    # after the readback: never used
    _dump(root / "rack_2026-12-12/config_backups/can15-20261212T000000Z-before.cfg", BOARD, "7", "7", "7")
    writes = root / "rack_2026-12-05/session/config_writes"
    writes.mkdir(parents=True)
    for stamp, port, after in [("20261205T000000Z", "fdcanusb_272813EF-if01", {"servo.pid_position.kd": 1.5}),
                               ("20261206T000000Z", "fdcanusb_0607623A-if00", {"servo.pid_position.kd": 99.0})]:
        (writes / f"can15-{stamp}-write.json").write_text(json.dumps({
            "schema": "bam-rack-twin/config-write-1", "can_id": 15, "port": f"/dev/serial/by-id/usb-mjbots_{port}",
            "utc": stamp, "changed": {k: {"before": 0, "requested": v, "after": v} for k, v in after.items()},
            "flashed": False}))
    readback = tmp_path / "20261211T022652Z-diagnose-identity.jsonl"
    readback.write_text(json.dumps({"record": "status", "path": "fdcanusb-272813EF/can/15", "name": "CAN 15: config",
                                    "measurements": [{"key": "kp", "value": 150.0},
                                                     {"key": "temperature_margin", "value": 25.0}]}) + "\n")
    return root, readback


def test_base_is_the_newest_dump_of_this_board_then_writes_then_readback(archive):
    root, readback = archive
    config = rri.measured_config("272813EF", 15, BOARD, KEYS, readback=readback, archive=root)
    assert config.base.endswith("can15-20261120T000000Z-before.cfg")  # not OTHER's newer dump, not the later one
    assert config.stale == {"servo.pid_position.kp": "75", "servo.pid_position.kd": "1", "motor.Kv": "99"}
    # kd: the same adapter's write (1.5), not the other adapter's (99); kp: the readback wins; Kv: the dump
    assert config.values == {"servo.pid_position.kp": "150", "servo.pid_position.kd": "1.5", "motor.Kv": "99"}
    assert [w["utc"] for w in config.writes] == ["20261205T000000Z"]
    assert config.sources["motor.Kv"].startswith("dump ") and config.sources["servo.pid_position.kp"].startswith(
        "readback ") and config.sources["servo.pid_position.kd"].startswith("write ")


def test_no_dump_of_the_board_is_unavailable_never_a_record_value(archive):
    root, readback = archive
    with pytest.raises(rri.ReleaseUnavailable, match="no whole config dump"):
        rri.measured_config("272813EF", 15, "00000000-0000-0000-0000-000000000001", KEYS, readback=readback,
                            archive=root)
    with pytest.raises(rri.ReleaseUnavailable, match="lacks"):
        rri.measured_config("272813EF", 15, BOARD, {**KEYS, "ilimit": "servo.pid_position.ilimit"},
                            readback=readback, archive=root)


@pytest.fixture(scope="module")
def acceptance():
    from driver_moteus import rack_acceptance

    return rack_acceptance


@SLOW
@pytest.mark.parametrize("slot", ["shoulder_pendulum", "wrist_pendulum"])
def test_nominal_s2_passes_on_both_release_images_on_one_bus(acceptance, slot):
    answer = acceptance.RackTwinAcceptance(backend="release").run_gate(f"{slot}.servo.S2")
    assert answer["status"] == "pass", answer["evidence"].get("diff")
    assert len(answer["measurements"]) == 16 and all(m["outcome"] == "pass" for m in answer["measurements"])
    assert set(answer["evidence"]["boards"]) == {"shoulder_pendulum", "wrist_pendulum"}
    # the record never feeds the image: every provisioned value names a measured source
    sources = answer["evidence"]["value_sources"]
    assert all(s.startswith(("dump ", "write ", "readback ")) for s in sources.values())


@SLOW
@pytest.mark.parametrize("slot,kind,red", [
    ("wrist_pendulum", "S2", {"servo.pid_position.kp"}),
    ("shoulder_pendulum", "S2", {"servo.pid_position.kp"}),
    # the measured negative driver-moteus-f2 asked for: CAN 11's 022558Z dump fails exactly kp and kd
    ("shoulder_pendulum", "S2.stale", {"servo.pid_position.kp", "servo.pid_position.kd"}),
    ("wrist_pendulum", "S2.stale", {"servo.pid_position.kp", "servo.pid_position.kd", "servo.default_timeout_s"}),
    ("wrist_pendulum", "S2.erased", {"config_read_on_can_15"}),
])
def test_each_s2_control_fails_exactly_its_rows(acceptance, slot, kind, red):
    answer = acceptance.RackTwinAcceptance(faults=(f"{slot}.servo.{kind}",), backend="release").run_gate(
        f"{slot}.servo.S2")
    assert answer["status"] == "fail"
    assert {m["name"] for m in answer["measurements"] if m["outcome"] == "fail"} == red


@SLOW
def test_address_only_page_fails_on_image_defaults(acceptance):
    """The wrist-coldboot page (only id.id): the image's defaults, which differ from the record on most rows."""
    answer = acceptance.RackTwinAcceptance(faults=("wrist_pendulum.servo.S2.address_only",),
                                           backend="release").run_gate("wrist_pendulum.servo.S2")
    red = {m["name"] for m in answer["measurements"] if m["outcome"] == "fail"}
    assert answer["status"] == "fail" and {"servo.pid_position.kp", "motor.Kv", "motor.poles"} <= red
