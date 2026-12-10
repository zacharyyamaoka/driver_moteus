"""The shared by-id resolver: legacy -if00 and 0.1-20260108+ -if01, injected tmp dir only."""

from pathlib import Path

import pytest

from driver_moteus.fdcanusb_path import by_id_path, serial_of


def test_resolves_if01_when_only_if01_exists(tmp_path: Path) -> None:
    (tmp_path / "usb-mjbots_fdcanusb_272813EF-if01").symlink_to("../../ttyACM1")

    assert by_id_path("272813EF", tmp_path) == f"{tmp_path}/usb-mjbots_fdcanusb_272813EF-if01"


def test_resolves_if00_when_only_if00_exists(tmp_path: Path) -> None:
    (tmp_path / "usb-mjbots_fdcanusb_272813EF-if00").symlink_to("../../ttyACM0")

    assert by_id_path("272813EF", tmp_path) == f"{tmp_path}/usb-mjbots_fdcanusb_272813EF-if00"


def test_falls_back_to_if00_when_neither_exists(tmp_path: Path) -> None:
    assert by_id_path("272813EF", tmp_path) == f"{tmp_path}/usb-mjbots_fdcanusb_272813EF-if00"
    assert by_id_path("272813EF", tmp_path / "missing") == f"{tmp_path}/missing/usb-mjbots_fdcanusb_272813EF-if00"


def test_does_not_match_another_adapters_serial(tmp_path: Path) -> None:
    (tmp_path / "usb-mjbots_fdcanusb_272813EF0-if01").symlink_to("../../ttyACM1")

    assert by_id_path("272813EF", tmp_path).endswith("-if00")


@pytest.mark.parametrize("suffix", ["-if00", "-if01", "-if12", ""])
def test_serial_of_strips_any_interface_suffix(suffix: str) -> None:
    assert serial_of(f"/dev/serial/by-id/usb-mjbots_fdcanusb_272813EF{suffix}") == "272813EF"
