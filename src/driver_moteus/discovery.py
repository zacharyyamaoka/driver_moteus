"""Which devices this driver claims (``MATCHES``) and which of them are plugged in now (``discover``), over any
transport, as robot_msgs ``DeviceAddress`` values.

    from driver_moteus.discovery import MATCHES, discover
    discover()   # [Usb(0x0483, 0x5740, serial="272813EF", port_path="1-2"), Can("272813EF"), ...]

moteus boards sit on a CAN-FD bus behind an adapter: an mjbots fdcanusb (USB 0483:5740, or 1209:2323 on newer units)
or a pi3hat's five buses on a Raspberry Pi (``Can("pi3hat:1")`` .. ``"pi3hat:5"``). ``discover`` reports each adapter
(its ``Usb`` address) and its bus (``Can(<adapter serial>)``, every node on it); which node ids answer is a bus scan,
an active check (RobotDx diagnose), never discovery.

Passive by construction: it reads sysfs attribute files (``/sys/bus/usb/devices/*/{idVendor,idProduct,serial}``) and
the device tree's model string, and checks that ``/dev/spidev0.0`` exists. It never opens a serial port, a CAN port or
an SPI device (skill moteus-fdcanusb: a second opener of an fdcanusb silently steals the owner's bytes).

WHY a sum type over transports (Zach, 2026-12-10: "also support ethernet, etc different types"): robot_msgs 0.28.0's
``DeviceAddress``; the keys (``address_key``) are the ones RobotDx already uses (``usb:0483:5740:272813EF@1-2``).
"""

from __future__ import annotations

from pathlib import Path

from robot_msgs.control import Can, DeviceAddress, Usb, address_key

FDCANUSB_IDS = ((0x0483, 0x5740), (0x1209, 0x2323))
PI3HAT_BUSES = tuple(f"pi3hat:{n}" for n in range(1, 6))

MATCHES: tuple[DeviceAddress, ...] = (
    *(Usb(vendor, product) for vendor, product in FDCANUSB_IDS),
    *(Can(bus) for bus in PI3HAT_BUSES),
)
"""The patterns this driver claims: every fdcanusb by USB id, and every node on a pi3hat bus. An fdcanusb's own bus is
``Can(<its serial>)``: claimed through the adapter's ``Usb`` match, since a ``Can`` pattern needs a bus name."""

FDCANUSB_PRODUCT = "fdcanusb"
MATCH_STRINGS: dict[DeviceAddress, tuple[str, ...]] = {
    Usb(vendor, product): (FDCANUSB_PRODUCT,) for vendor, product in FDCANUSB_IDS
}
"""USB strings a claim must also carry. WHY: both ids are generic (0483:5740 is ST's stock Virtual COM Port, 1209:2323
prints as "bytewerk.org candleLight"), so vid:pid alone can claim a stranger's device; mjbots' own udev rule matches
``ATTRS{product}=="fdcanusb"`` the same way. RobotDx's Developer view reads this (io-diagnostics PEP 0013)."""

SYSFS_USB = Path("/sys/bus/usb/devices")
DEVICE_TREE_MODEL = Path("/proc/device-tree/model")
DEV = Path("/dev")


def _read(path: Path) -> str | None:
    try:
        return path.read_text(errors="replace").strip("\x00\n ") or None
    except OSError:
        return None


def discover(*, sysfs_usb: Path = SYSFS_USB, device_tree_model: Path = DEVICE_TREE_MODEL,
             dev: Path = DEV) -> list[DeviceAddress]:
    """Every adapter of ours plugged in now and its bus, sorted by ``address_key``. Reads files only."""

    found: list[DeviceAddress] = []
    try:
        entries = sorted(Path(sysfs_usb).iterdir())
    except OSError:
        entries = []
    for entry in entries:
        if ":" in entry.name:  # an interface (1-2:1.0), not a device
            continue
        vendor, product = _read(entry / "idVendor"), _read(entry / "idProduct")
        if vendor is None or product is None:
            continue
        try:
            ids = (int(vendor, 16), int(product, 16))
        except ValueError:
            continue
        if ids not in FDCANUSB_IDS:
            continue
        product_string = _read(entry / "product")
        if product_string is not None and FDCANUSB_PRODUCT not in product_string.lower():
            continue  # WHY: same generic id, someone else's device (see MATCH_STRINGS); an unreadable string still counts
        serial = _read(entry / "serial")
        found.append(Usb(*ids, serial=serial, port_path=entry.name))
        if serial is not None:
            found.append(Can(serial))
    model = _read(Path(device_tree_model)) or ""
    if model.startswith("Raspberry Pi") and (Path(dev) / "spidev0.0").exists():
        # WHY only with SPI present: the pi3hat talks over spidev0.0; a Pi without it enabled has no buses to offer.
        found.extend(Can(bus) for bus in PI3HAT_BUSES)
    return sorted(found, key=address_key)


__all__ = ["DEVICE_TREE_MODEL", "FDCANUSB_IDS", "FDCANUSB_PRODUCT", "MATCHES", "MATCH_STRINGS", "PI3HAT_BUSES", "SYSFS_USB", "discover"]
