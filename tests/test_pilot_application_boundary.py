"""The pilot application consumes servo runtime modules. Only its legacy entry point imports it."""

import ast
from importlib.util import resolve_name
from pathlib import Path

import pytest

SRC = Path(__file__).resolve().parents[1] / "src"
DRIVER = SRC / "driver_moteus"
LEGACY = "driver_moteus.pilot_cell_acceptance"
APPLICATIONS = (LEGACY, "bam_pilot_cell_acceptance", "like_keras", "robot_components")


def imported_names(source, package):
    """Include imports inside functions, from-imports of a submodule and literal dynamic imports."""
    for node in ast.walk(ast.parse(source)):
        if isinstance(node, ast.Import):
            yield from (alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom):
            module = resolve_name("." * node.level + (node.module or ""), package)
            yield module
            yield from (f"{module}.{alias.name}" for alias in node.names)
        elif isinstance(node, ast.Call) and node.args and isinstance(node.args[0], ast.Constant):
            function = ast.unparse(node.func)
            if function in ("importlib.import_module", "import_module", "__import__") and isinstance(node.args[0].value, str):
                yield resolve_name(node.args[0].value, package)


def application_imports(source, package):
    return {name for name in imported_names(source, package)
            if any(name == root or name.startswith(root + ".") for root in APPLICATIONS)}


def test_no_runtime_module_imports_the_pilot_app_its_entry_point_or_its_frameworks():
    # Every driver module is a root here, so a path through another driver module is checked at its final hop.
    offenders = {}
    paths = set(DRIVER.rglob("*.py"))
    assert {DRIVER / name for name in ("__init__.py", "hardware.py", "pilot_cell_acceptance.py")} <= paths
    for path in sorted(paths):
        if path == DRIVER / "pilot_cell_acceptance.py":
            continue
        package = ".".join(path.parent.relative_to(SRC).parts)
        forbidden = application_imports(path.read_text(), package)
        if forbidden:
            offenders[str(path.relative_to(SRC))] = sorted(forbidden)
    assert not offenders, offenders


@pytest.mark.parametrize(("source", "target"), [
    ("from . import pilot_cell_acceptance", LEGACY),
    ("from ..pilot_cell_acceptance import main", LEGACY),
    ("from bam_pilot_cell_acceptance import main", "bam_pilot_cell_acceptance"),
    ("def build():\n    import like_keras", "like_keras"),
    ('importlib.import_module("robot_components")', "robot_components"),
])
def test_import_boundary_detects_each_route(source, target):
    package = "driver_moteus.nested" if source.startswith("from ..") else "driver_moteus"
    assert target in application_imports(source, package)


def test_legacy_python_api_uses_the_shipped_application():
    from bam_pilot_cell_acceptance import PilotCellTwinAcceptance
    from driver_moteus import pilot_cell_acceptance

    assert pilot_cell_acceptance.PilotCellTwinAcceptance is PilotCellTwinAcceptance
