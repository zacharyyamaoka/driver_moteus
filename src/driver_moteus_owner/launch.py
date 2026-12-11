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

from typing import Any


def deployment(device: Any, **options: Any) -> Any:
    """``adapter_deployment(device.serial)``, unstarted. Raises ``PortRefused``, having opened nothing, when the device has
    no serial or the scan did not run (the port held by another process, the rack bus lock held, the adapter gone):
    the owner then exits as failed and systemd's restart policy retries, rather than serving a row that can never open.
    """
    from driver_moteus_owner import PortRefused, adapter_deployment, scan_ran

    serial = getattr(device, "serial", None)
    if not serial:
        raise PortRefused(f"{device!r}: an fdcanusb owner needs the adapter's serial (its by-id path names it)")
    built = adapter_deployment(serial, **options)
    result = built._system.__dict__["layout"]
    if not scan_ran(result):
        raise PortRefused(f"fdcanusb {serial}: {result.note}")
    return built


__all__ = ["deployment"]
