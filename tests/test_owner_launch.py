"""``driver_moteus_owner.launch.deployment``: the fdcanusb's owner builder for robot_drivers' Component Launcher (its
PEP 0006), declared as ``owner =`` on both fdcanusb matches. On fakes only: no tty is opened (``no_tty``).

    uv run --project /home/bam/driver_moteus --group dev pytest /home/bam/driver_moteus/tests/test_owner_launch.py -q
"""

from __future__ import annotations

import fcntl
import tomllib
from pathlib import Path

import pytest

pytest.importorskip("moteus")
pytest.importorskip("like_keras")
pytest.importorskip("robot_components")

from robot_msgs.control import Usb
from test_owner import PREFIX, SERIAL, FakeMoteus, _scanned, _seams, no_tty  # noqa: F401  (no_tty is a fixture)

from driver_moteus.layout import layout
from driver_moteus_owner import PortRefused
from driver_moteus_owner import launch
from driver_moteus_owner.launch import deployment

ROOT = Path(__file__).resolve().parents[1]
DEVICE = Usb(0x1209, 0x2323, serial=SERIAL, port_path="1-3")


@pytest.fixture(autouse=True)
def release_held_locks():
    yield
    while launch.HELD:
        launch.HELD.pop().close()


def _free(path: Path) -> bool:
    with open(path, "a") as handle:
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return False
        fcntl.flock(handle, fcntl.LOCK_UN)
        return True


def test_the_builder_takes_the_matched_device_and_returns_the_adapters_deployment_unstarted(tmp_path, no_tty):
    built = deployment(DEVICE, layout_result=_scanned(tmp_path), seams=_seams(tmp_path, FakeMoteus()))
    assert sorted(built.describe()["components"]) == [f"{PREFIX}.can11", f"{PREFIX}.can12", f"{PREFIX}.self"]
    assert built._run is None, "the launcher starts it once it holds the name"


def test_a_scan_that_did_not_run_refuses_having_opened_nothing(tmp_path, no_tty):
    held = layout(SERIAL, seams=_seams(tmp_path, holders=["3212 python3"]))
    with pytest.raises(PortRefused, match="3212 python3"):
        deployment(DEVICE, layout_result=held, seams=_seams(tmp_path, holders=["3212 python3"]))


def test_a_device_without_a_serial_is_refused():
    with pytest.raises(PortRefused, match="serial"):
        deployment(Usb(0x1209, 0x2323, port_path="1-3"))


def test_both_fdcanusb_matches_declare_this_builder_as_their_owner():
    data = tomllib.loads((ROOT / "robot-driver.toml").read_text())
    usb = [match for match in data["driver"][0]["match"] if match["key"].startswith("usb:")]
    assert len(usb) == 2 and {match.get("owner") for match in usb} == {"driver_moteus_owner.launch:deployment"}
    assert all("part" not in match for match in usb), "the adapter has children: owner =, never part ="


def test_the_built_deployment_holds_the_rack_bus_lock_and_its_adapters_lock_for_its_life(tmp_path, no_tty):
    """WHY (2026-12-11): the scan held the rack bus lock only while it checked; the running deployment kept the tty
    open without it, under a rack session or flash that takes it."""
    deployment(DEVICE, layout_result=_scanned(tmp_path), seams=_seams(tmp_path, FakeMoteus()))
    assert not _free(tmp_path / "bus.lock")
    assert not _free(tmp_path / f"bus.{SERIAL}.lock")
    launch.HELD.pop().close()
    launch.HELD.pop().close()
    assert _free(tmp_path / "bus.lock") and _free(tmp_path / f"bus.{SERIAL}.lock")


@pytest.mark.parametrize("held", ["bus.lock", f"bus.{SERIAL}.lock"])
def test_a_held_rack_lock_refuses_and_takes_nothing(tmp_path, no_tty, held):
    """A lock taken between the scan and the hold (the scan itself refuses one held before it)."""
    scanned = _scanned(tmp_path)
    with open(tmp_path / held, "a") as other:
        fcntl.flock(other, fcntl.LOCK_EX | fcntl.LOCK_NB)
        with pytest.raises(PortRefused, match=held.replace(".", r"\.")):
            deployment(DEVICE, layout_result=scanned, seams=_seams(tmp_path, FakeMoteus()))
    assert launch.HELD == []
    assert _free(tmp_path / "bus.lock") and _free(tmp_path / f"bus.{SERIAL}.lock")
