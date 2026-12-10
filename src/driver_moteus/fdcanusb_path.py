"""An fdcanusb's stable ``/dev/serial/by-id`` path, whichever USB interface number its tty got.

WHY the ``-ifNN`` suffix is looked up and not written (2026-11-09): legacy fdcanusb firmware enumerates as
0483:5740 with CDC-ACM only, so its tty is interface 0 (``...-if00``). Firmware 0.1-20260108 and later
(also every mjcanfd-usb-1x) enumerates as 1209:2323, a composite device with gs_usb on interface 0 and
CDC on interfaces 1/2, so the same adapter's tty is ``...-if01``. The manufacturer and product strings
are unchanged, so ``*fdcanusb*`` globs still match; only a hard-coded ``-if00`` goes wrong.
"""

from __future__ import annotations

import re
from pathlib import Path

BY_ID_DIR = Path("/dev/serial/by-id")
LEGACY_INTERFACE_SUFFIX = "-if00"
_INTERFACE_SUFFIX = re.compile(r"-if\d+$")


def by_id_path(serial: str, by_id_dir: Path | str | None = None) -> str:
    """The by-id path of one adapter: the ``-if<digits>`` link that exists, else the legacy ``-if00`` spelling.

    The fallback keeps offline code (no adapter plugged in) and its tests on the old, predictable path.
    """

    directory = Path(by_id_dir) if by_id_dir is not None else BY_ID_DIR
    prefix = f"usb-mjbots_fdcanusb_{serial}"
    if directory.is_dir():
        for link in sorted(directory.iterdir()):
            if link.name.startswith(prefix) and _INTERFACE_SUFFIX.fullmatch(link.name[len(prefix):]):
                return str(link)
    return str(directory / f"{prefix}{LEGACY_INTERFACE_SUFFIX}")


def serial_of(port: str) -> str:
    """The adapter serial in a by-id path, with any ``-if<digits>`` suffix removed."""

    return _INTERFACE_SUFFIX.sub("", port.split("_")[-1])
