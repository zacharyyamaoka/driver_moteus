"""The genuine 1.1.2 image on the simulated CAN-FD bus (emulator/can_bridge.py, stage 9): it answers moteus's own
query and identity reads with bytes it wrote itself, stays silent when not addressed or not asked, and replays
identically. Skips where Renode, the ELF or pyelftools are absent (run: uv run --with pyelftools pytest ...)."""

import asyncio
import importlib.util
import json
import sys
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1] / "emulator"
ELF = Path.home() / ".cache/moteus-firmware/releases/firmware_v1.1.2/moteus-fw-1.1.2+g657b5c5d1f.elf"
RENODE = Path("/archive/datasets/bam_rig/pendulum_m1_sim/renode")

pytestmark = pytest.mark.skipif(not (ELF.exists() and RENODE.is_dir() and importlib.util.find_spec("elftools")),
                                reason="needs the 1.1.2 ELF, the Renode extract and pyelftools")


@pytest.fixture(scope="module")
def bridge():
    sys.path.insert(0, str(ROOT))
    import can_bridge

    return can_bridge


def test_query_is_answered_by_the_image_and_controls_stay_silent(bridge, tmp_path):
    import moteus

    with bridge.EmulatedC1Board(tmp_path) as board:
        transport = bridge.EmulatedImageTransport(board)
        board.run(0.02)
        assert board.transmitted() == []  # absent-frame control: nothing on the bus, nothing sent

        assert asyncio.run(transport.cycle([moteus.Controller(id=2).make_query()])) == []  # wrong address
        assert transport.frames[-1]["replies"] == []
        rejected = json.loads(board.events.read_text().splitlines()[-1])
        assert not rejected["accepted"] and rejected["why"] == "no filter matches and ANFE rejects"

        replies = asyncio.run(transport.cycle([moteus.Controller(id=1).make_query()]))
        assert [r.id for r in replies] == [1]
        frame = transport.frames[-1]["replies"][0]
        assert frame["id"] == 0x100 and frame["txbar_function"] == "HAL_FDCAN_AddMessageToTxFifoQ"
        assert replies[0].values[moteus.Register.FAULT] == 0


def test_identity_through_driver_moteus_reports_the_release_git_hash(bridge, tmp_path):
    from driver_moteus.config import MoteusConfig
    from driver_moteus.part import MoteusServoPart

    with bridge.EmulatedC1Board(tmp_path) as board:
        servo = MoteusServoPart("emulated_c1", MoteusConfig(), backend="real", can_id=1,
                                transport=bridge.EmulatedImageTransport(board), clock=time.monotonic, period_s=0.01)
        identity = servo.identity()
        servo.close()
    assert identity["git_hash"] == "657b5c5d1fdca6ceddd066752c2ba26f3d0b3629"
    assert identity["firmware"] == "1.1.2"
    # NOT the board of record: OTP (0x1FFF7000) is unmapped in the emulator, so the image reports a zero UUID.
    assert identity["uuid"] == "00000000-0000-0000-0000-000000000000"


def test_a_mutated_image_reports_the_mutated_hash(bridge, tmp_path):
    """Control: one character of moteus::kGitHash changed in a scratch copy -> exactly that byte changes."""
    from driver_moteus.config import MoteusConfig
    from driver_moteus.part import MoteusServoPart

    image = bytearray(ELF.read_bytes())
    at = image.index(b"657b5c5d1fdca6ceddd066752c2ba26f3d0b3629")
    image[at] = ord("7")
    scratch = tmp_path / "control-not-a-release.elf"
    scratch.write_bytes(bytes(image))
    with bridge.EmulatedC1Board(tmp_path / "run", control_elf=scratch) as board:
        servo = MoteusServoPart("control", MoteusConfig(), backend="real", can_id=1,
                                transport=bridge.EmulatedImageTransport(board), clock=time.monotonic, period_s=0.01)
        identity = servo.identity()
        servo.close()
    assert identity["git_hash"] == "757b5c5d1fdca6ceddd066752c2ba26f3d0b3629" and identity["firmware"] == ""


def test_the_same_bus_input_replays_to_identical_output(bridge, tmp_path):
    import moteus

    with bridge.EmulatedC1Board(tmp_path / "live") as board:
        transport = bridge.EmulatedImageTransport(board)
        asyncio.run(transport.cycle([moteus.Controller(id=1).make_query(), moteus.Controller(id=3).make_query()]))
        board.run(0.004)
        end = board.virtual_s
    again = bridge.replay(tmp_path / "live" / "inbox.jsonl", end, tmp_path / "replay")
    live = [json.loads(x) for x in (tmp_path / "live" / "outbox.jsonl").read_text().splitlines()]
    replayed = [json.loads(x) for x in (tmp_path / "replay" / "outbox.jsonl").read_text().splitlines()]
    assert live == replayed and len(live) == 1
    assert again["canonical_log_sha256"] == bridge.canonical_log_sha256(tmp_path / "live" / "renode.log")


# ---- the provenance verdict (pure: no Renode needed, but kept here beside the run it judges)
HASH = "657b5c5d1fdca6ceddd066752c2ba26f3d0b3629"
GOOD_FRAME = {"index": 27, "id": 256, "data": "00", "txbar_pc": "0x08056EAA",
              "txbar_function": "HAL_FDCAN_AddMessageToTxFifoQ"}


@pytest.fixture(scope="module")
def provenance():
    sys.path.insert(0, str(ROOT))
    import identity_provenance

    return identity_provenance


def test_provenance_passes_only_with_hal_frames_carrying_the_hash(provenance):
    writers = {"HAL_FDCAN_AddMessageToTxFifoQ": 300, "memset": 162}
    assert provenance.verdict(writers, [GOOD_FRAME], HASH, HASH, True)["pass"]


@pytest.mark.parametrize("carrying", [[], None])
def test_provenance_fails_with_no_frame_carrying_the_hash(provenance, carrying):
    result = provenance.verdict({"HAL_FDCAN_AddMessageToTxFifoQ": 300}, carrying or [], HASH, HASH, True)
    assert not result["pass"] and "no transmitted frame carries the hash bytes" in result["reasons"]


def test_provenance_fails_when_only_initialisation_wrote_the_tx_buffers(provenance):
    result = provenance.verdict({"memset": 162}, [GOOD_FRAME], HASH, HASH, True)
    assert not result["pass"] and any("only initialisation" in r for r in result["reasons"])


def test_provenance_fails_on_empty_writers_foreign_frames_wrong_hash_or_failed_control(provenance):
    writers = {"HAL_FDCAN_AddMessageToTxFifoQ": 1}
    assert not provenance.verdict({}, [GOOD_FRAME], HASH, HASH, True)["pass"]
    assert not provenance.verdict({**writers, "0x20001000": 1}, [GOOD_FRAME], HASH, HASH, True)["pass"]
    assert not provenance.verdict(writers, [{**GOOD_FRAME, "txbar_function": "memset"}], HASH, HASH, True)["pass"]
    assert not provenance.verdict(writers, [GOOD_FRAME], "757b5c5d" + HASH[8:], HASH, True)["pass"]
    assert not provenance.verdict(writers, [GOOD_FRAME], None, HASH, True)["pass"]
    assert not provenance.verdict(writers, [GOOD_FRAME], HASH, HASH, False)["pass"]
