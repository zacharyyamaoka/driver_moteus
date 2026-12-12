"""Shared test fixtures."""

from __future__ import annotations

import pytest


@pytest.fixture(autouse=True)
def no_host_hardware_folders(tmp_path_factory, monkeypatch):
    """No test reads this machine's io-diagnostics hardware store or a ``$DRIVER_MOTEUS_HARDWARE_FOLDERS`` the shell set.

    WHY: with neither, the fdcanusb deployment's default folders are the store's exports (``board_parts.folders_from_env``),
    so a test building one for the rack's serial would otherwise load the real folders and pass or fail by host."""

    try:
        from driver_moteus_owner import board_parts
    except ImportError:
        yield
        return
    monkeypatch.delenv(board_parts.FOLDERS_ENV, raising=False)
    monkeypatch.setattr(board_parts, "IO_DIAGNOSTICS_HARDWARE", tmp_path_factory.mktemp("no-store") / "absent")
    yield
