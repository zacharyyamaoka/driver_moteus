"""robotparts PEP 0008 §3: the package registers itself under ``robotparts.drivers`` as ``moteus``."""

from importlib.metadata import entry_points


def test_robotparts_drivers_moteus_resolves_to_this_package():
    (point,) = [p for p in entry_points(group="robotparts.drivers") if p.name == "moteus"]
    module = point.load()
    assert module.__name__ == "driver_moteus"
    assert hasattr(module, "MoteusConfig") and hasattr(module, "Servo")
