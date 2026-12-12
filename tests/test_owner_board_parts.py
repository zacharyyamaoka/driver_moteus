"""The fdcanusb's deployment fills each board's MoteusConfig from its robotparts parts (``driver_moteus_owner.board_parts``).

The rulers: a board a hardware folder (or ``wired``) names gets ``MoteusConfig.from_part(board, motor, ...)`` with the
adapter's serial applied; a board whose parts cannot fill it (no model id, an unknown id, a part that states nothing, a
uuid that is another board's) keeps the bus-only config and says why, while every board still reads; ``strict_parts``
raises instead. Fakes only: no port is opened, and robotparts is replaced by a dict.
"""

from __future__ import annotations

from types import SimpleNamespace

import pytest

pytest.importorskip("moteus")
pytest.importorskip("like_keras")
pytest.importorskip("robot_components")
pytest.importorskip("robot_drivers.component")

from test_owner import SERIAL, FakeMoteus, _scanned, _seams, no_tty  # noqa: F401 - the fixture

from driver_moteus.config import MoteusConfig
from driver_moteus_owner import adapter_deployment, adapter_system
from driver_moteus_owner.board_parts import PartConfigError, board_configs


def spec(value, unit):
    return SimpleNamespace(value=value, unit=unit)


def part(part_id, mapping=None, **specs):
    """A sourced robotparts part as from_part reads it: ``datasheet.specs`` + ``parameter_mapping``."""
    return SimpleNamespace(id=part_id, datasheet=SimpleNamespace(specs=specs), parameter_mapping=mapping or {})


CATALOG = {
    # WHY these numbers: L1's check of the real build (robotparts 2.18) read c1 20 A / 51 V and r4.11 100 A / 44 V
    "mjbots-moteus-c1": part("mjbots-moteus-c1", {"max_phase_current": "peak_phase_current", "voltage_max": "v_in_max"},
                             peak_phase_current=spec(20.0, "A"), v_in_max=spec(51.0, "V")),
    "mjbots-moteus-r4-11": part("mjbots-moteus-r4-11", {"max_phase_current": "peak_phase_current",
                                                         "voltage_max": "v_in_max"},
                                peak_phase_current=spec(100.0, "A"), v_in_max=spec(44.0, "V")),
    "steadywin-gim4305-10": part("steadywin-gim4305-10", max_phase_current=spec(5.6, "A"), voltage_max=spec(24.0, "V"),
                                 gear_ratio=spec(10.0, "")),
    "unsourced-motor": SimpleNamespace(id="unsourced-motor", datasheet=None, specs={}, parameter_mapping={}),
}


def get_part(part_id):
    return CATALOG[part_id]  # KeyError for an unknown id, as robotparts.v2.get


def _system(tmp_path, wired, ids=(11, 12), **options):
    fake = FakeMoteus(ids=ids)
    system = adapter_system(SERIAL, layout_result=_scanned(tmp_path, ids=ids), seams=_seams(tmp_path, fake),
                            wired=wired, get_part=get_part, **options)
    return system


def _config_of(system, child):
    return system.__dict__["parts"][child]._config


def test_a_board_and_its_motor_fill_the_config_and_the_bus_serial_stays(tmp_path, no_tty):
    system = _system(tmp_path, {11: ("mjbots-moteus-c1", "steadywin-gim4305-10"), 12: ("mjbots-moteus-r4-11",)})
    try:
        joint, board = _config_of(system, "can11"), _config_of(system, "can12")
        filled = system.__dict__["board_configs"]
    finally:
        system.__dict__["adapter"].shutdown()
    assert joint == MoteusConfig(fdcanusb=SERIAL, max_current_a=5.6, max_voltage_v=24.0, rotor_to_output_ratio=0.1)
    assert board == MoteusConfig(fdcanusb=SERIAL, max_current_a=100.0, max_voltage_v=44.0)
    assert filled["can11"].part_ids == ("mjbots-moteus-c1", "steadywin-gim4305-10") and filled["can11"].error == ""


@pytest.mark.parametrize(("wired", "said"), [
    ({}, "no board model id"),
    ({11: ("mjbots-moteus-c9",)}, "mjbots-moteus-c9 is not a robotparts part"),
    ({11: ("mjbots-moteus-c1", "unsourced-motor")}, "state no"),
])
def test_a_board_its_parts_cannot_fill_keeps_the_bus_config_says_why_and_still_reads(tmp_path, no_tty, wired, said,
                                                                                      caplog):
    system = _system(tmp_path, {**wired, 12: ("mjbots-moteus-r4-11",)})
    try:
        config = _config_of(system, "can11")
        state = system.__dict__["parts"]["can11"].read()
        filled = system.__dict__["board_configs"]
    finally:
        system.__dict__["adapter"].shutdown()
    # WHY bus-only even when the board's own part resolved: its 20 A is not the joint's limit
    assert config == MoteusConfig(fdcanusb=SERIAL)
    assert said in filled["can11"].error and "CAN 11 on fdcanusb 272813EF" in filled["can11"].error
    assert filled["can12"].error == ""  # one board's parts never cost another its config
    assert state.name == ("CAN 11",)
    assert said in caplog.text


# The rack's CAN 15 (one_dof_test_rack wrist_pendulum): a c1 driving a SteadyWin GIM whose model nobody knows. robotparts'
# steadywin-gim-unidentified states its 10:1 (twin estimates) and no current limit (NOT_FOUND: "no datasheet until the model
# is known"). A JMC sourced the same way, for the chain that must still fill.
RATIO_ONLY_MOTOR = part("steadywin-gim-unidentified", gear_ratio=spec(10.0, ""))
SOURCED_JMC = part("jmc-60asm200-5-1024c", max_phase_current=spec(19.8, "A"), voltage_max=spec(48.0, "V"))
REDUCER = part("stepperonline-ad60-g10-d14", gear_ratio=spec(10.0, ""))


def test_a_motor_that_states_no_current_never_gets_the_boards():
    """The board + a motor stating only its ratio must not fill the joint with the board's own 20 A."""
    catalog = {**CATALOG, "steadywin-gim-unidentified": RATIO_ONLY_MOTOR}
    filled = board_configs(SERIAL, (15,), wired={15: ("mjbots-moteus-c1", "steadywin-gim-unidentified")},
                           get_part=catalog.__getitem__)[15]
    assert filled.config == MoteusConfig(fdcanusb=SERIAL)
    assert "steadywin-gim-unidentified" in filled.error and "state no max_phase_current" in filled.error
    assert "20" in filled.error  # the board's limit it refused to pass off as the joint's
    with pytest.raises(PartConfigError, match="state no max_phase_current"):
        board_configs(SERIAL, (15,), wired={15: ("mjbots-moteus-c1", "steadywin-gim-unidentified")},
                      get_part=catalog.__getitem__, strict=True)


def test_a_reducer_stating_only_its_ratio_is_fine_when_the_motor_states_its_current():
    catalog = {**CATALOG, "jmc-60asm200-5-1024c": SOURCED_JMC, "stepperonline-ad60-g10-d14": REDUCER}
    filled = board_configs(SERIAL, (12,), wired={12: ("mjbots-moteus-r4-11", "jmc-60asm200-5-1024c",
                                                      "stepperonline-ad60-g10-d14")}, get_part=catalog.__getitem__)[12]
    assert filled.error == ""
    assert filled.config == MoteusConfig(fdcanusb=SERIAL, max_current_a=19.8, max_voltage_v=44.0,
                                         rotor_to_output_ratio=0.1)


def test_strict_parts_raises_instead(tmp_path, no_tty):
    with pytest.raises(PartConfigError, match="no board model id"):
        _system(tmp_path, {12: ("mjbots-moteus-r4-11",)}, strict_parts=True)


def test_robotparts_missing_is_a_board_error_not_a_crash(monkeypatch):
    import builtins

    real_import = builtins.__import__

    def no_robotparts(name, *args, **kwargs):
        if name == "robotparts" or name.startswith("robotparts."):
            raise ImportError("No module named 'robotparts'")
        return real_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", no_robotparts)
    filled = board_configs(SERIAL, (11,), wired={11: ("mjbots-moteus-c1",)})
    assert "robotparts is not installed" in filled[11].error and filled[11].config == MoteusConfig(fdcanusb=SERIAL)


def test_the_deployment_takes_the_same_options(tmp_path, no_tty):
    fake = FakeMoteus(ids=(11,))
    deployment = adapter_deployment(SERIAL, layout_result=_scanned(tmp_path, ids=(11,)), seams=_seams(tmp_path, fake),
                                    wired={11: ("mjbots-moteus-c1",)}, get_part=get_part)
    try:
        filled = deployment._system.__dict__["board_configs"]["can11"]
    finally:
        deployment._system.__dict__["adapter"].shutdown()
    assert filled.config.max_current_a == 20.0 and filled.config.fdcanusb == SERIAL


# ------------------------------------------------------------------------- the rack's own hardware folder (hwc/1)


def test_the_racks_hardware_folder_wires_each_can_id_to_its_parts(tmp_path, monkeypatch):
    alias = pytest.importorskip("test_diagnostics_wrong_adapter_alias")
    if not alias._has(alias.RACK_REV):
        pytest.skip("needs bam_dev_pkgs with the pinned hardware-folder commit")
    rack = alias.export(alias.RACK_REV, "one_dof_test_rack", tmp_path / "rack")
    catalog = {**CATALOG, "jmc-60asm200-5-1024c": CATALOG["unsourced-motor"],
               "stepperonline-ad60-g10-d14": part("stepperonline-ad60-g10-d14", gear_ratio=spec(10.0, ""))}
    monkeypatch.setenv("DRIVER_MOTEUS_HARDWARE_FOLDERS", str(rack))
    filled = board_configs(SERIAL, (1, 11, 12, 14), get_part=catalog.__getitem__)
    assert filled[14].part_ids == ("mjbots-moteus-c1", "steadywin-gim4305-10") and filled[14].error == ""
    assert filled[14].config.max_current_a == 5.6
    assert filled[12].part_ids == ("mjbots-moteus-r4-11", "jmc-60asm200-5-1024c", "stepperonline-ad60-g10-d14")
    assert "state no" in filled[12].error  # the JMC motor is not sourced yet: said, never guessed
    assert "no board model id" in filled[11].error  # the rack folder names no CAN 11
    # a board answering CAN 15 whose uuid is not the folder's wrist_pendulum (3d5b7053) is another board: no parts
    moved = board_configs(SERIAL, (15,), uuids={15: "d28a8925-3400-494f-a931-5627e12d9ee4"},
                          get_part=catalog.__getitem__)[15]
    assert "is not the hardware folder's 3d5b7053" in moved.error and moved.config == MoteusConfig(fdcanusb=SERIAL)
    # a folder for another adapter wires nothing here
    assert "no board model id" in board_configs("0607623A", (14,), hardware_folders=(rack,),
                                                get_part=catalog.__getitem__)[14].error
