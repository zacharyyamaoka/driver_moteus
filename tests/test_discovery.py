"""Passive discovery: ``MATCHES`` names the devices this driver claims over any transport; ``discover()`` enumerates
them from sysfs (and the Pi's device tree) without opening anything.

Oracle: a fake sysfs tree laid out as the kernel lays it out (``/sys/bus/usb/devices/<port>/{idVendor,idProduct,serial}``)
and robot_msgs' own ``matches`` / ``address_key``.
"""

from __future__ import annotations

from pathlib import Path

from robot_msgs.control import Can, Usb, address_key, matches

import driver_moteus
from driver_moteus.discovery import MATCHES, discover


def usb_device(root: Path, port: str, vid: str, pid: str, serial: str | None = None) -> None:
    device = root / port
    device.mkdir(parents=True)
    (device / "idVendor").write_text(vid + "\n")
    (device / "idProduct").write_text(pid + "\n")
    if serial is not None:
        (device / "serial").write_text(serial + "\n")


def test_matches_claims_both_fdcanusb_ids_and_the_pi3hat_buses():
    assert driver_moteus.MATCHES is MATCHES and driver_moteus.discover is discover
    assert any(matches(pattern, Usb(0x0483, 0x5740, serial="272813EF")) for pattern in MATCHES)
    assert any(matches(pattern, Usb(0x1209, 0x2323)) for pattern in MATCHES)
    assert any(matches(pattern, Can("pi3hat:1", 3)) for pattern in MATCHES)
    assert not any(matches(pattern, Usb(0x3564, 0xFEF4)) for pattern in MATCHES)  # an OBSBOT is not ours


def test_discover_lists_each_fdcanusb_and_its_bus_and_nothing_else(tmp_path):
    usb = tmp_path / "usb"
    usb_device(usb, "1-2", "0483", "5740", "272813EF")
    usb_device(usb, "7-1.3", "1209", "2323", "A1B2C3D4")
    usb_device(usb, "1-4", "3564", "fef4", "OBS1")        # someone else's device
    usb_device(usb, "1-2:1.0", "0483", "5740")             # an interface dir (has a colon): not a device
    (usb / "usb1").mkdir()                                 # a root hub dir without ids
    found = discover(sysfs_usb=usb, device_tree_model=tmp_path / "missing", dev=tmp_path)
    keys = [address_key(address) for address in found]
    assert keys == sorted(keys)
    assert set(keys) == {"usb:0483:5740:272813EF@1-2", "can:272813EF", "usb:1209:2323:A1B2C3D4@7-1.3", "can:A1B2C3D4"}
    assert "usb:0483:5740:272813EF@1-2" in keys and "can:272813EF" in keys
    assert "usb:1209:2323:A1B2C3D4@7-1.3" in keys and "can:A1B2C3D4" in keys
    assert not any(key.startswith("usb:3564") for key in keys)
    assert_ours(found)


def assert_ours(found):
    """Each adapter matches a pattern; each bus is a pi3hat bus or the bus of an adapter found with it."""

    serials = {address.serial for address in found if isinstance(address, Usb)}
    for address in found:
        if isinstance(address, Usb):
            assert any(matches(pattern, address) for pattern in MATCHES), address
        else:
            assert address.bus in serials or any(matches(pattern, address) for pattern in MATCHES), address


def test_a_raspberry_pi_with_spi_reports_the_pi3hat_buses(tmp_path):
    model = tmp_path / "model"
    model.write_bytes(b"Raspberry Pi 4 Model B Rev 1.5\x00")
    (tmp_path / "dev").mkdir()
    (tmp_path / "dev" / "spidev0.0").write_text("")
    found = discover(sysfs_usb=tmp_path / "none", device_tree_model=model, dev=tmp_path / "dev")
    assert [address_key(a) for a in found] == [f"can:pi3hat:{n}" for n in range(1, 6)]


def test_discover_on_this_machine_only_reads_and_returns_our_devices():
    # Passive: sysfs attribute files only, never /dev/ttyACM* or a CAN port.
    found = discover()
    assert_ours(found)


def test_a_generic_st_or_candlelight_device_with_our_ids_is_not_claimed(tmp_path):
    usb = tmp_path / "usb"
    for port, vid, pid, serial, product in (("1-2", "0483", "5740", "272813EF", "fdcanusb"),
                                            ("1-3", "0483", "5740", "STVCP001", "STM32 Virtual ComPort"),
                                            ("1-4", "1209", "2323", "CANDLE01", "candleLight USB to CAN adapter")):
        usb_device(usb, port, vid, pid, serial)
        (usb / port / "product").write_text(product + "\n")
    found = discover(sysfs_usb=usb, device_tree_model=tmp_path / "missing", dev=tmp_path)
    assert {address_key(address) for address in found} == {"usb:0483:5740:272813EF@1-2", "can:272813EF"}


def test_match_strings_cover_every_usb_pattern():
    from driver_moteus.discovery import MATCH_STRINGS

    assert set(MATCH_STRINGS) == {pattern for pattern in MATCHES if isinstance(pattern, Usb)}
    assert all(texts == ("fdcanusb",) for texts in MATCH_STRINGS.values())
