"""Acceptance for rig-loop package R3 (driver_moteus half): ``ActuatorModel``.

Written red, before the implementation (brief: ``src/dev/bam_rig_loop/briefs/R3.md``).  The
builder may not edit this file; a criterion it cannot meet is reported as FAIL.

Contract under test, ``driver_moteus.actuator_model`` (stdlib only; driver_moteus has zero
runtime dependencies):

* ``ActuatorModel``: a frozen dataclass, ``ActuatorModel(torque_scale: float | None = None)``,
  exported from ``driver_moteus``.  Every field defaults to None, and the all-None model is
  today's twin.  ``torque_scale`` is delivered N.m per commanded (moteus) N.m; when set it is
  finite and > 0, else ``ValueError``.
* ``ActuatorModel.torque_model() -> TorqueModel``: ``identity_torque_model`` itself when
  ``torque_scale`` is None, else a model returning ``torque_scale * requested``.  It plugs into
  the existing ``TorqueModel`` seam, which acts AFTER the firmware's maximum-torque clamp.
* ``MoteusDigitalTwin`` and ``step_moteus_controller`` are unchanged (stock seam).

Acceptance amendment 4 (Codex audit,
``reports/media/audits/2026-10-02-rig-tick3-r3-acceptance.md``):
"zero runtime dependencies" is also a DECLARATION.  The import probes below catch a third-party
import, but an unused dependency added to ``[project].dependencies`` still passed them; the
project metadata and the installed distribution's metadata must both declare none.

The run command is the comment below the docstring.
"""

# Run: cd ~/bam_ws/src/core/mdp/agent/actuators/driver_moteus && env -u VIRTUAL_ENV uv run --frozen --extra test pytest -q tests/test_actuator_model.py  # noqa: E501

from __future__ import annotations

import ast
import dataclasses
import importlib
import importlib.metadata
import inspect
import math
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

import driver_moteus
from driver_moteus import (
    MoteusCommand,
    MoteusControllerState,
    MoteusDigitalTwin,
    MoteusFeedback,
    MoteusPidConfig,
    identity_torque_model,
    step_moteus_controller,
)

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
SOURCE_ROOT = PACKAGE_ROOT / "src"

TORQUE_SCALE = 0.8794009658582137  # the R3 prototype's train-only fit (3.7254 / 4.236293)
DT_S = 1.0 / 30_000.0

# The stock seam, as it is before R3 (read from model.py on 2026-10-02).
STEP_PARAMETERS = (
    ("state", inspect.Parameter.POSITIONAL_OR_KEYWORD),
    ("feedback", inspect.Parameter.POSITIONAL_OR_KEYWORD),
    ("config", inspect.Parameter.POSITIONAL_OR_KEYWORD),
    ("dt_s", inspect.Parameter.POSITIONAL_OR_KEYWORD),
    ("torque_model", inspect.Parameter.KEYWORD_ONLY),
)
TWIN_INIT_PARAMETERS = (
    ("self", inspect.Parameter.POSITIONAL_OR_KEYWORD),
    ("config", inspect.Parameter.POSITIONAL_OR_KEYWORD),
    ("torque_model", inspect.Parameter.KEYWORD_ONLY),
    ("state", inspect.Parameter.KEYWORD_ONLY),
)

# The probe a fresh interpreter runs: import the package, use the model, then report every
# loaded top-level module that is neither the standard library nor driver_moteus itself.
STDLIB_ONLY_PROBE = """
import sys
sys.path.insert(0, sys.argv[1])
import driver_moteus
from driver_moteus import ActuatorModel, MoteusFeedback
from driver_moteus.actuator_model import ActuatorModel as Direct
assert ActuatorModel is Direct
model = ActuatorModel(torque_scale=0.879).torque_model()
assert model(1.0, MoteusFeedback(position_rad=0.0, velocity_rad_s=0.0), 0.001) == 0.879
allowed = set(sys.stdlib_module_names) | set(sys.builtin_module_names)
allowed |= {"__main__", "driver_moteus"}
print(sorted({name.split(".")[0] for name in sys.modules} - allowed))
"""


@pytest.fixture(scope="module")
def actuator_model_module():
    # WHY a fixture, not a module import: a missing module then fails each test by name.
    return importlib.import_module("driver_moteus.actuator_model")


@pytest.fixture(scope="module")
def ActuatorModel(actuator_model_module):  # noqa: N802  (it stands for the class)
    return actuator_model_module.ActuatorModel


# --------------------------------------------------------------------------- the type


def test_actuator_model_is_exported_from_the_package(ActuatorModel):
    assert driver_moteus.ActuatorModel is ActuatorModel
    assert "ActuatorModel" in driver_moteus.__all__


def test_actuator_model_is_a_frozen_dataclass_whose_fields_all_default_to_none(ActuatorModel):
    assert dataclasses.is_dataclass(ActuatorModel)
    fields = {field.name: field for field in dataclasses.fields(ActuatorModel)}
    assert "torque_scale" in fields
    # WHY every field: "all-None knobs give a bit-identical twin" must stay true as knobs are added.
    for name, field in fields.items():
        assert field.default is None, name
    model = ActuatorModel()
    assert model.torque_scale is None
    with pytest.raises(dataclasses.FrozenInstanceError):
        model.torque_scale = 0.9  # type: ignore[misc]
    assert ActuatorModel(torque_scale=TORQUE_SCALE) == ActuatorModel(torque_scale=TORQUE_SCALE)
    assert hash(ActuatorModel(torque_scale=TORQUE_SCALE)) == hash(
        ActuatorModel(torque_scale=TORQUE_SCALE)
    )


@pytest.mark.parametrize("bad_scale", (0.0, -0.879, math.nan, math.inf, -math.inf))
def test_torque_scale_must_be_finite_and_positive(ActuatorModel, bad_scale):
    with pytest.raises(ValueError):
        ActuatorModel(torque_scale=bad_scale)


# --------------------------------------------------------------------------- torque_model()


@pytest.mark.parametrize("model_kwargs", ({}, {"torque_scale": None}))
def test_all_none_model_is_the_identity_torque_model_itself(ActuatorModel, model_kwargs):
    assert ActuatorModel(**model_kwargs).torque_model() is identity_torque_model


@pytest.mark.parametrize(
    "requested", (0.0, 1.0, -1.0, 0.25, -6.375396550000001, 4.236292822767548, 1e-9)
)
def test_scaled_torque_model_multiplies_the_requested_torque(ActuatorModel, requested):
    torque_model = ActuatorModel(torque_scale=TORQUE_SCALE).torque_model()
    # Independent of the feedback and the tick length: a pure gain, no dynamics.
    for feedback, dt_s in (
        (MoteusFeedback(position_rad=0.0, velocity_rad_s=0.0), DT_S),
        (MoteusFeedback(position_rad=1.3, velocity_rad_s=-0.4, torque_nm=2.0), 0.01),
    ):
        assert torque_model(requested, feedback, dt_s) == TORQUE_SCALE * requested


# --------------------------------------------------------------------------- inside the twin


def _command_script():
    """A command sequence that exercises the P, D, feedforward and a binding torque clamp."""

    yield 40, MoteusCommand.combined(
        position_rad=0.5, velocity_rad_s=0.1, feedforward_torque_nm=0.2
    )
    yield 40, MoteusCommand.combined(position_rad=-1.0, maximum_torque_nm=0.3)  # clamp binds
    yield 40, MoteusCommand.torque(-0.7)


def _open_loop_feedback(tick: int) -> MoteusFeedback:
    """Feedback that does not depend on the twin's output, so two twins see the same inputs."""

    return MoteusFeedback(
        position_rad=0.3 * math.sin(0.01 * tick),
        velocity_rad_s=0.3 * math.cos(0.01 * tick),
        torque_nm=0.0,
    )


def _run_twin(twin: MoteusDigitalTwin) -> list:
    outputs = []
    tick = 0
    for ticks, command in _command_script():
        twin.set_command(command)
        for _ in range(ticks):
            outputs.append(twin.step(_open_loop_feedback(tick), DT_S))
            tick += 1
    return outputs


def _pid() -> MoteusPidConfig:
    return MoteusPidConfig(kp=43.32525949645568, ki=0.0, kd=10.83131487411392)


def test_all_none_model_leaves_the_twin_bit_identical(ActuatorModel):
    today = _run_twin(MoteusDigitalTwin(_pid()))
    candidate = _run_twin(MoteusDigitalTwin(_pid(), torque_model=ActuatorModel().torque_model()))
    assert candidate == today  # dataclass equality: every field of every output, exactly


def test_scale_acts_after_the_firmware_clamp_and_leaves_the_controller_alone(ActuatorModel):
    """Requested torque (and all controller state) is unchanged; only the applied torque scales.

    Mutants this rejects: scaling the feedforward or the gains (requested would change), or
    scaling before the clamp (applied would reach the 0.3 N.m cap instead of 0.879 x 0.3).
    """

    today = _run_twin(MoteusDigitalTwin(_pid()))
    scaled_model = ActuatorModel(torque_scale=TORQUE_SCALE).torque_model()
    scaled = _run_twin(MoteusDigitalTwin(_pid(), torque_model=scaled_model))
    clamped_ticks = 0
    for reference, output in zip(today, scaled, strict=True):
        unscaled = dataclasses.replace(output, applied_torque_nm=reference.applied_torque_nm)
        assert unscaled == reference
        assert output.applied_torque_nm == TORQUE_SCALE * reference.requested_torque_nm
        if abs(reference.requested_torque_nm) == 0.3:
            clamped_ticks += 1
            assert abs(output.applied_torque_nm) == pytest.approx(TORQUE_SCALE * 0.3, rel=1e-15)
    assert clamped_ticks > 0  # the clamp really bound, so the ordering was exercised


# --------------------------------------------------------------------------- stock seam


def test_step_moteus_controller_signature_is_unchanged():
    parameters = inspect.signature(step_moteus_controller).parameters
    kinds = tuple((name, parameter.kind) for name, parameter in parameters.items())
    assert kinds == STEP_PARAMETERS
    assert parameters["torque_model"].default is identity_torque_model


def test_moteus_digital_twin_signature_is_unchanged():
    parameters = inspect.signature(MoteusDigitalTwin.__init__).parameters
    kinds = tuple((name, parameter.kind) for name, parameter in parameters.items())
    assert kinds == TWIN_INIT_PARAMETERS
    assert parameters["config"].default is None
    assert parameters["torque_model"].default is identity_torque_model
    assert parameters["state"].default is None
    twin = MoteusDigitalTwin()
    assert twin.torque_model is identity_torque_model
    assert twin.state == MoteusControllerState()


# --------------------------------------------------------------------------- zero runtime deps


def _third_party_modules(completed: subprocess.CompletedProcess) -> list[str]:
    assert completed.returncode == 0, completed.stderr
    return ast.literal_eval(completed.stdout.strip().splitlines()[-1])  # a printed list of str


def test_package_imports_with_the_standard_library_alone(ActuatorModel):
    """A fresh interpreter with NO site-packages (``-I -S``) imports and uses the model.

    Any third-party import anywhere in ``driver_moteus`` or ``actuator_model`` fails here.
    """

    completed = subprocess.run(
        [sys.executable, "-I", "-S", "-c", STDLIB_ONLY_PROBE, str(SOURCE_ROOT)],
        capture_output=True,
        text=True,
        check=False,
        timeout=60,
    )
    assert _third_party_modules(completed) == []


def test_package_imports_in_an_isolated_uv_environment(ActuatorModel):
    """``uv run --isolated``: the package installed with only its declared (zero) dependencies."""

    uv = shutil.which("uv")
    if uv is None:
        pytest.skip("uv is not on PATH; the -I -S probe above still covers the import")
    completed = subprocess.run(
        [uv, "run", "--isolated", "--frozen", "python", "-c", STDLIB_ONLY_PROBE, str(SOURCE_ROOT)],
        cwd=PACKAGE_ROOT,
        capture_output=True,
        text=True,
        check=False,
        timeout=300,
        env={key: value for key, value in os.environ.items() if key != "VIRTUAL_ENV"},
    )
    # ``_virtualenv`` is the venv's own site shim, present in every uv environment.
    assert [name for name in _third_party_modules(completed) if name != "_virtualenv"] == []


def _runtime_requirements(requirements: list[str]) -> list[str]:
    """``Requires-Dist`` lines that are not behind an extra (``moteus; extra == "hardware"``)."""

    return [
        requirement
        for requirement in requirements
        if "extra" not in requirement.partition(";")[2].replace(" ", "")
    ]


def test_project_metadata_declares_zero_runtime_dependencies():
    """Amendment 4: an explicit, empty ``[project].dependencies``; extras may carry the rest.

    Both the source of truth (``pyproject.toml``) and what the installed distribution says.
    """

    tomllib = pytest.importorskip("tomllib")  # stdlib from Python 3.11
    project = tomllib.loads((PACKAGE_ROOT / "pyproject.toml").read_text(encoding="utf-8"))[
        "project"
    ]
    assert "dependencies" not in project.get("dynamic", []), project.get("dynamic")
    assert project.get("dependencies") == [], project.get("dependencies")

    installed = importlib.metadata.distribution("moteus-servo")
    assert installed.metadata["Name"].replace("_", "-").lower() == "moteus-servo"
    requirements = installed.requires or []
    assert _runtime_requirements(requirements) == [], requirements
    # Not vacuous: the optional extras are visible to the same parser.
    assert any(requirement.startswith("moteus") for requirement in requirements), requirements


@pytest.mark.parametrize(
    ("requirement", "runtime"),
    (
        ('moteus; extra == "hardware"', False),
        ("pytest>=8; extra=='test'", False),
        ("numpy", True),
        ('numpy>=2; python_version >= "3.10"', True),
    ),
)
def test_runtime_requirement_parser_self_check(requirement, runtime):
    assert bool(_runtime_requirements([requirement])) is runtime
