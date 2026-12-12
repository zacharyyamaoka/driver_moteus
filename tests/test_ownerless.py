"""driver_moteus.ownerless: the owner-free utilities RobotDx runs with no owner attached (robot_drivers PEP 0007).

Frozen acceptance (RobotDx device-pages contract v1, lane B): a dry run prints exactly one UtilityResult JSON line and
exits 0; a held port refuses with exit 2. No hardware: a fake by-id link and sysfs, fake port holders, no bus.
"""

from __future__ import annotations

import io
import json
import subprocess
import sys
import tomllib
from pathlib import Path

import pytest

from driver_moteus import diagnostics, ownerless

SERIAL = "272813EF"
RESULT_KEYS = {"name", "ok", "message", "dry_run", "values"}
ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def rig(tmp_path):
    by_id = tmp_path / "dev" / "serial" / "by-id"
    by_id.mkdir(parents=True)
    tty = tmp_path / "dev" / "ttyACM0"
    tty.write_text("")
    (by_id / f"usb-mjbots_fdcanusb_{SERIAL}-if00").symlink_to(tty)
    (tmp_path / "sys").mkdir()
    tool = tmp_path / "bin" / "moteus_tool"
    tool.parent.mkdir()
    tool.write_text("#!/bin/false\n")
    tool.chmod(0o755)
    options = diagnostics.DiagnoseOptions(
        bus_lock=tmp_path / "rack" / "bus.lock",
        inventory=None,
        firmware_cache=tmp_path / "fw",
        moteus_tool=str(tool),
        firmware_updater=tmp_path / "update_moteus_firmware.py",
        config_dir=tmp_path / "moteus-config",
    )

    def seams(holders=(), **overrides):
        def never(*args, **kwargs):
            raise AssertionError("an owner-free dry run or refusal never runs a command or opens the bus")

        fields = dict(
            port_holders=lambda port: list(holders),
            by_id_glob=str(by_id / "*fdcanusb*"),
            sysfs_root=tmp_path / "sys",
            clock=lambda: 1_765_000_000.0,
            execute_action=never,
            run_command=never,
            spawn_detached=never,
            moteus=object(),
        )
        fields.update(overrides)
        return diagnostics.Seams(**fields)

    return options, seams


def _run(argv, options, seams):
    out = io.StringIO()
    code = ownerless.main(argv, options=options, seams=seams, out=out)
    lines = out.getvalue().splitlines()
    assert len(lines) == 1, f"exactly one JSON line, got {lines!r}"
    result = json.loads(lines[0])
    assert set(result) == RESULT_KEYS
    return code, result


def test_ownerless_dry_run_prints_one_result_line(rig):
    options, seams = rig
    code, result = _run(
        ["--device", f"usb:0483:5740:{SERIAL}", "--utility", "update_firmware", "--node", "can/14", "--dry-run"],
        options,
        seams(),
    )
    assert code == 0
    assert result["name"] == "update_firmware"
    assert result["ok"] is True and result["dry_run"] is True
    assert isinstance(result["message"], str) and result["message"]
    assert isinstance(result["values"], dict)
    assert "--target" in result["values"]["command"] and "14" in result["values"]["command"]


def test_ownerless_refuses_when_port_held(rig):
    options, seams = rig
    for dry_run in ([], ["--dry-run"]):
        code, result = _run(
            ["--device", f"usb:0483:5740:{SERIAL}", "--utility", "reboot", "--node", "can/1", *dry_run],
            options,
            seams(holders=("640623 tview",)),
        )
        assert code == 2
        assert result["ok"] is False and result["name"] == "reboot"
        assert "640623 tview" in result["message"]


def test_unknown_or_interactive_utility_is_refused(rig):
    options, seams = rig
    for name in ("open_console", "check_comms", "nope"):
        code, result = _run(["--device", SERIAL, "--utility", name, "--dry-run"], options, seams())
        assert code == 2 and result["ok"] is False


def test_real_run_passes_the_token_and_reports_completion(rig):
    options, seams = rig
    calls = []

    def execute(action_name, adapter, node, seams_, request):
        calls.append((action_name, node))
        return {"done": True, "message": "rebooted"}

    code, result = _run(
        ["--device", SERIAL, "--utility", "reboot", "--node", "fdcanusb-272813EF/can/3"],
        options,
        seams(execute_action=execute),
    )
    assert (code, result["ok"], result["dry_run"]) == (0, True, False)
    assert calls == [("reboot", 3)]


def test_toml_utilities_are_diagnostics_actions():
    """The registry's owner-free utilities stay equal to the ACTIONS that run them (name, title, danger)."""

    data = tomllib.loads((ROOT / "robot-driver.toml").read_text())
    (driver,) = data["driver"]
    utilities = driver["utility"]
    # reboot is a standard contract name since robot_drivers 81fab61: ownerless runs it, the TOML may not declare it
    assert {item["name"] for item in utilities} == set(ownerless.UTILITIES) - {"reboot"}
    for item in utilities:
        action = diagnostics.ACTIONS[item["name"]]
        assert (item["title"], item["side_effect"]) == (action.title, action.danger)
        assert item["module"] == "driver_moteus.ownerless" and item["exclusive"] and not item["needs_owner"]
    for match in driver["match"]:
        assert match["contract"] == "can_bus" and match["children"] == ["servo", "conveyor"]


def test_module_runs_isolated_and_prints_help():
    done = subprocess.run(
        [sys.executable, "-I", "-m", "driver_moteus.ownerless", "--help"], capture_output=True, text=True, timeout=60
    )
    assert done.returncode == 0 and "--utility" in done.stdout
