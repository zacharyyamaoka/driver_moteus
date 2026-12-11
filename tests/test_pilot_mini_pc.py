"""Pilot C1 grades the recorder identity and the December 8 computer readback independently."""

import importlib.util
import json
import sys

import pytest

from bam_pilot_cell_acceptance import BAM_DEV_PKGS, DRIVER_REPOS, PilotCellTwinAcceptance, add_driver_sources
from bam_pilot_cell_acceptance.mini_pc import ARCHIVE, HOST_SNAPSHOT, MiniPcArchive

EXPECTED = {"hostname": "cell-3lf70284"}


@pytest.fixture
def pilot(monkeypatch):
    pytest.importorskip("robot_components")
    pytest.importorskip("like_keras")
    monkeypatch.setattr(sys, "path", sys.path.copy())
    add_driver_sources()
    missing = [name for name in DRIVER_REPOS if importlib.util.find_spec(name) is None]
    if missing or not BAM_DEV_PKGS.is_dir():
        pytest.skip(f"the full pilot environment needs its deployment and driver sources: {missing}")
    return PilotCellTwinAcceptance


def test_missing_or_invalid_status_cannot_supply_an_identity(tmp_path):
    for content in (None, b"{}", b'{"schema":"data-recorder-remote/1","host":"","time":1}'):
        if content is not None:
            (tmp_path / "remote_status.json").write_bytes(content)
        archive = MiniPcArchive.read(tmp_path, EXPECTED)
        assert archive.identity["status"] == archive.readback(None)["status"] == "not_run"


def test_identity_without_a_computer_state_is_partial(tmp_path, monkeypatch, pilot):
    (tmp_path / "remote_status.json").write_text(json.dumps({
        "schema": "data-recorder-remote/1", "host": EXPECTED["hostname"], "time": 1796979047.4}))
    # A file for another machine at the expected path still lacks the known mini PC capture's provenance.
    other = tmp_path / HOST_SNAPSHOT
    other.parent.mkdir(parents=True)
    other.write_text("== 2026-12-08T14:54:38Z host snapshot before a powered start\n"
                     " 14:54:38 up 3 days, 16:55, 0 users, load average: 5.0, 6.0, 7.0\n")
    monkeypatch.setenv("BAM_PILOT_MINIPC_ARCHIVE", str(tmp_path))
    row = pilot().run_c1()["devices"]["mini_pc"]
    assert row["verdict"] == "partial" and row["identity"]["status"] == "pass"
    assert row["readback"]["status"] == "not_run" and "differs" in row["reason"]


@pytest.mark.skipif(not (ARCHIVE / HOST_SNAPSHOT).is_file(), reason="December 8 mini PC replay is not mounted")
@pytest.mark.parametrize(("wrong_host", "verdict", "identity"), [(False, "pass", "pass"), (True, "fail", "fail"),
                                                               (None, "partial", "not_run")])
def test_recorded_load_crosses_the_typed_port_independently_of_the_host(tmp_path, monkeypatch, pilot, wrong_host, verdict, identity):
    sample = tmp_path / HOST_SNAPSHOT
    sample.parent.mkdir(parents=True)
    sample.symlink_to(ARCHIVE / HOST_SNAPSHOT)
    if wrong_host is not None:
        status_path = ARCHIVE / "remote_status.json"
        if not status_path.is_file():
            pytest.skip("the mini PC remote status is not mounted")
        status = json.loads(status_path.read_bytes())
        if wrong_host:
            status["host"] = "other-machine"
        (tmp_path / "remote_status.json").write_text(json.dumps(status))
    monkeypatch.setenv("BAM_PILOT_MINIPC_ARCHIVE", str(tmp_path))
    result = pilot().run_c1()
    row = result["devices"]["mini_pc"]
    assert (row["verdict"], row["identity"]["status"]) == (verdict, identity)
    assert result["deployment"]["components"]["mini_pc"] == "ComputePart"
    assert row["readback"]["status"] == "pass" and row["readback"]["diagnostics"]["level"] == "ok"
    assert row["readback"]["readings"] == {"load_average": [0.54, 0.57, 0.59], "uptime_s": 320100,
                                          "stamp": 1796741678.0}
    if wrong_host is not None and "recorder" in status:
        assert row["recorder_disk"]["observed_at"] == status["recorder"]["time"]
        assert row["recorder_disk"]["free_bytes"] == status["recorder"]["disk_free_bytes"]
        assert row["recorder_disk"]["observed_at"] != row["readback"]["readings"]["stamp"]
    if wrong_host:
        assert result["status"] == "fail" and row["identity"]["got"] == {"hostname": "other-machine"}
