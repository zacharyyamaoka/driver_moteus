"""Check five-bar CAN identity by cold-booting the recorded release images on one emulated bus."""

import asyncio
import tempfile
from pathlib import Path

from . import rack_release_image as release
from .acceptance import measurement
from .diagnostics import board_model_id, firmware_releases
from .fivebar_acceptance import FiveBarTwinAcceptance, RecordMissing, _status
from .hardware import _load_moteus
from .rack_acceptance import _elf_git_hash, _uuid_answers


async def _firmware(bus, address):
    # The stock host protocol reads the schema and the binary value from this address.
    moteus = _load_moteus()
    stream = moteus.Stream(moteus.Controller(id=address, transport=bus))
    await stream.write_message(b"tel stop")
    await stream.flush_read()
    git = await stream.read_data("git")
    firmware = await stream.read_data("firmware")
    return bytes(git.hash).hex(), board_model_id(firmware.family, firmware.hwrev)


def identity_gate(driver: FiveBarTwinAcceptance) -> dict:
    members = []
    evidence = {"backend": "release", "deployment_commit": driver.commit, "seen": {}}
    images = firmware_releases(release.RELEASES.parent)
    try:
        for slot, board in driver.boards.items():
            # WHY the active history row: CAN12 and CAN13 traded boards in November.
            # Their old top-level firmware_git fields still describe the previous installation.
            versions = [v for prefix, v in images.items() if board.measured_git and
                        (prefix.startswith(board.measured_git) or board.measured_git.startswith(prefix))]
            if len(versions) != 1:
                raise RecordMissing(f"{slot}: no unique release for the measured git hash")
            version = versions[0]
            image = release.release_elf(version)
            measured_hash = _elf_git_hash(image)
            if not measured_hash or not measured_hash.startswith(board.measured_git):
                raise RecordMissing(f"{slot}: release image differs from the measured git hash")
            if driver._faulted(slot, "S1.image"):
                image = release.release_elf("1.1.2" if version == "1.0.0" else "1.0.0")
            address = driver._free_can_id(board.can_id) if driver._faulted(slot, "S1") else board.can_id
            uuid = driver._next_board(slot).uuid if driver._faulted(slot, "S1.uuid") else board.uuid
            model = board.measured_driver
            if model not in release.PLATFORMS:
                raise RecordMissing(f"{slot}: unsupported recorded board model {model!r}")
            measured = release.MeasuredBoard(board.can_id, board.uuid, model, None, version,
                                             None, board.sources["record"], board.sources["record_sha256"])
            members.append(release.ReleaseMember(slot, address, measured, uuid, image))
        release.RUNS.mkdir(parents=True, exist_ok=True)
        run = Path(tempfile.mkdtemp(prefix=f"{driver.deployment}-identity-", dir=release.RUNS))
        bus, evidence["boots"] = release.release_bus(members, run)
    except (RecordMissing, release.ReleaseUnavailable) as error:
        return {"status": "not_run", "evidence": {**evidence, "reason": str(error)}}

    rows = []
    try:
        for slot, board in driver.boards.items():
            answers = _uuid_answers(bus, board.can_id)
            rows.append(measurement(f"{slot}: replies at assigned CAN id", len(answers), "", 1, 1))
            rows.append(measurement(f"{slot}: UUID", answers, outcome="pass"
                                    if answers == [(board.can_id, board.uuid)] else "fail"))
            git = model = None
            seen = evidence["seen"][slot] = {"answers": answers}
            if len(answers) == 1:
                try:
                    git, model = asyncio.run(asyncio.wait_for(_firmware(bus, board.can_id), 180))
                except Exception as error:
                    seen["error"] = f"{type(error).__name__}: {error}"
            expected = _elf_git_hash(release.release_elf(board.firmware))
            seen.update(git=git, expected_git=expected, model=model, expected_firmware=board.firmware)
            rows.append(measurement(f"{slot}: release {board.firmware}", git, outcome="pass"
                                    if expected and git == expected else "fail"))
            rows.append(measurement(f"{slot}: board model", model, outcome="pass"
                                    if model == board.driver_part else "fail"))
        free = driver._free_can_id(max(b.can_id for b in driver.boards.values()))
        answers = _uuid_answers(bus, free)
        evidence["unused_address"] = {"id": free, "answers": answers}
        rows.append(measurement("replies at unused CAN id", len(answers), "", 0, 0))
    finally:
        bus.close()
    return {"status": _status(rows), "measurements": rows, "evidence": evidence}
