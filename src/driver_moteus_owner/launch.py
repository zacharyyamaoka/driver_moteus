"""The fdcanusb's owner builder for robot_drivers' Component Launcher (robot_drivers docs/peps/0006), declared on both
fdcanusb matches in robot-driver.toml as ``owner = "driver_moteus_owner.launch:deployment"``:

    robot-drivers launch usb:1209:2323:272813EF     # the launcher finds this builder, names the owner
                                                    # usb:1209:2323:272813EF (no port), and serves the Deployment

The launcher calls it with the matched device (a robot_msgs ``Usb``) after it holds the device's name, so the scan
``adapter_deployment`` runs is never a second opener's. It returns the deployment unstarted; the launcher starts it,
serves it under the name (like_keras.names, CONTRACT §15 A77) and stops it on unplug, stop or hand-over.

WHY a module of its own (2026-12-11): the launcher passes a device, ``adapter_deployment`` takes a serial; the package
``__init__`` (``serve``, ``device_key`` and their ``<key>@<port>.sock`` symlink) stays as it is for the hand-started
owner until this repo's like_keras pin reaches A77 (9e4b772); then that path retires.
"""

from __future__ import annotations

import fcntl
from pathlib import Path
from typing import Any, IO

#: The rack locks this process holds for its whole life (closed, and so released, only when it exits).
HELD: list[IO[str]] = []


def hold_rack_locks(serial: str, bus_lock: Path) -> list[IO[str]]:
    """Take the rack bus lock and the adapter's own ``bus.<serial>.lock`` (LOCK_NB, beside it) and keep them until this
    process exits. Raises ``PortRefused`` naming the holder when either is held, releasing whatever it took.

    WHY (2026-12-11, BAM Roadmap): the scan's ``bus_gate`` holds the rack bus lock only while it checks; the deployment
    then kept the tty open for hours without it, so a rack session or ``flash_fdcanusb`` taking the lock would open the
    same tty under it. The locks are the rack's convention (tools/fdcanusb/flash_fdcanusb.py takes both, bam_rack_twin's
    session takes ``bus.lock``); holding them makes ``lk stop <key>`` the one step that frees the bus."""
    from driver_moteus.diagnostics import lock_holders

    from driver_moteus_owner import PortRefused

    bus_lock.parent.mkdir(parents=True, exist_ok=True)
    taken: list[IO[str]] = []
    for path in (bus_lock, bus_lock.parent / f"bus.{serial}.lock"):
        handle = open(path, "a")  # noqa: SIM115 - held until exit; "a" never truncates a file another process locks
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            handle.close()
            for other in taken:
                other.close()
            raise PortRefused(f"fdcanusb {serial}: {path} held by {', '.join(lock_holders(path)) or 'another process'}")
        taken.append(handle)
    return taken


def deployment(device: Any, **options: Any) -> Any:
    """``adapter_deployment(device.serial)``, unstarted. Raises ``PortRefused``, having opened nothing, when the device has
    no serial or the scan did not run (the port held by another process, the rack bus lock held, the adapter gone):
    the owner then exits as failed and systemd's restart policy retries, rather than serving a row that can never open.
    """
    from driver_moteus.diagnostics import DEFAULT_BUS_LOCK
    from driver_moteus_owner import PortRefused, adapter_deployment, scan_ran

    serial = getattr(device, "serial", None)
    if not serial:
        raise PortRefused(f"{device!r}: an fdcanusb owner needs the adapter's serial (its by-id path names it)")
    built = adapter_deployment(serial, **options)
    result = built._system.__dict__["layout"]
    if not scan_ran(result):
        raise PortRefused(f"fdcanusb {serial}: {result.note}")
    # WHY after the scan, not before: bus_gate flocks bus.lock on its own file description, which this process's held
    # one would block. The gap between the two is the scan's own last port-holder check to the next line.
    seams = options.get("seams")
    HELD.extend(hold_rack_locks(serial, seams.bus_lock if seams is not None else DEFAULT_BUS_LOCK))
    return built


__all__ = ["HELD", "deployment", "hold_rack_locks"]
