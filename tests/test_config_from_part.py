"""MoteusConfig.from_part: the board's limits straight from parts' datasheets, through each part's parameter_mapping."""
from types import SimpleNamespace

import pytest

from driver_moteus.config import MoteusConfig


def spec(value, unit):
    return SimpleNamespace(value=value, unit=unit)


def part(part_id, mapping=None, **specs):
    return SimpleNamespace(id=part_id, datasheet=SimpleNamespace(specs=specs), parameter_mapping=mapping or {})


C1 = part("mjbots-moteus-c1", {"max_phase_current": "peak_phase_current"},
          peak_phase_current=spec(20.0, "A"), continuous_phase_current=spec(5.0, "A"), voltage_max=spec(51.0, "V"))
GIM = part("steadywin-gim4305-10", max_phase_current=spec(12.0, "A"), voltage_max=spec(48.0, "V"),
           gear_ratio=spec(10.0, ""))


def test_one_board_reads_its_own_limits_through_its_mapping():
    config = MoteusConfig.from_part(C1, fdcanusb="272813EF")
    assert (config.max_current_a, config.max_voltage_v, config.rotor_to_output_ratio) == (20.0, 51.0, None)
    assert config.fdcanusb == "272813EF"


def test_a_joint_takes_the_lowest_limit_and_the_reducer_ratio():
    config = MoteusConfig.from_part(C1, GIM)
    assert (config.max_current_a, config.max_voltage_v, config.rotor_to_output_ratio) == (12.0, 48.0, 0.1)


def test_an_explicit_mapping_overrides_and_a_bare_datasheet_refuses():
    assert MoteusConfig.from_part(C1, mapping={"max_phase_current": "continuous_phase_current"}).max_current_a == 5.0
    with pytest.raises(TypeError, match="not its datasheet"):
        MoteusConfig.from_part(type("Datasheet", (), {"specs": {}})())


def test_a_unit_it_cannot_read_and_a_limit_passed_twice_refuse():
    with pytest.raises(ValueError, match="peak_phase_current is in 'kW'"):
        MoteusConfig.from_part(part("x", {"max_phase_current": "peak_phase_current"}, peak_phase_current=spec(1, "kW")))
    with pytest.raises(TypeError, match="max_current_a"):
        MoteusConfig.from_part(C1, max_current_a=5.0)


def test_same_numbers_as_from_servo():
    servo = SimpleNamespace(max_phase_current=12.0, voltage_max=48.0, gear_ratio=10.0)
    assert MoteusConfig.from_part(C1, GIM) == MoteusConfig.from_servo(servo)
