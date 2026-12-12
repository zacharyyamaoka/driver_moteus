"""The pilot cell's feeder belt on its candidate drive (driver_moteus.feeder_candidate): the twin reads like the sorting
belt, says it is a candidate, and its controls (unplugged, another CAN id) fail; the driver stub refuses a real transport;
its defaults are the deployment's record."""

from __future__ import annotations

import math
import subprocess
import sys
import types
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("moteus")
pytest.importorskip("robot_models")

from robot_msgs.control import ServoCommand  # noqa: E402

import driver_moteus  # noqa: E402
from driver_moteus.feeder_candidate import CANDIDATE, FEEDER, FeederBeltCandidate, FeederRecord  # noqa: E402

BAM_DEV_PKGS = Path("/home/bam/bam_ws/src/dev/bam_dev_pkgs")
RECORD_FILE = "src/deployments/bam_fb_pilot_nov_28_2026/description/devices_of_record.py"


def test_the_twin_reads_a_belt_at_rest_and_says_it_is_a_candidate():
    feeder = FeederBeltCandidate()
    try:
        state = feeder.read()
        assert state.name == ("feeder_belt",) and abs(float(state.velocity[0])) < 1e-6
        found = feeder.identity()
    finally:
        feeder.close()
    assert found["candidate"] == CANDIDATE == "candidate model, assumed, not bought"
    assert (found["can_id"], found["adapter"]) == (50, "12038DC8")
    assert found["serial_number"] is None and CANDIDATE in found["unknown"]["serial_number"]
    assert found["parts"] == ["steadywin-gim4305-10", "mjbots-moteus-c1"]


@pytest.mark.parametrize("control", [{"unplugged": True}, {"flashed_as": 52}])
def test_the_controls_answer_nothing_on_the_can_id_of_record(control):
    feeder = FeederBeltCandidate(**control)
    try:
        with pytest.raises(ConnectionError, match="CAN id 50"):
            feeder.identity()
    finally:
        feeder.close()


def test_read_only_by_default_like_the_sorting_belt():
    feeder = FeederBeltCandidate()
    try:
        with pytest.raises(ValueError, match="read-only: command refused, nothing sent"):
            feeder.command(ServoCommand(name=("feeder_belt",), position=np.array([math.nan]), velocity=np.array([0.01])))
    finally:
        feeder.close()


@pytest.mark.parametrize("transport", ["real", "/dev/serial/by-id/usb-mjbots_fdcanusb_12038DC8-if00"])
def test_the_driver_stub_refuses_any_real_transport(transport):
    with pytest.raises(NotImplementedError, match="assumed, not bought"):
        FeederBeltCandidate(transport=transport)


def _committed_record():
    try:
        text = subprocess.run(["git", "-C", str(BAM_DEV_PKGS), "show", f"origin/main:{RECORD_FILE}"], check=True,
                              capture_output=True, text=True).stdout
    except (OSError, subprocess.CalledProcessError):
        pytest.skip("bam_dev_pkgs origin/main has no devices_of_record.py here")
    module = types.ModuleType("pilot_devices_of_record")
    sys.modules[module.__name__] = module
    try:
        exec(compile(text, RECORD_FILE, "exec"), module.__dict__)  # noqa: S102 - BAM's own committed record
    finally:
        del sys.modules[module.__name__]
    return module


def test_the_defaults_are_the_deployments_record():
    module = _committed_record()
    assert FeederRecord.of(module.FEEDER_BELT) == FEEDER
    assert CANDIDATE in module.FEEDER_BELT.status


def test_a_twin_seeded_from_the_record_answers_on_its_can_id():
    feeder = FeederBeltCandidate(record=_committed_record().FEEDER_BELT)
    try:
        assert feeder.identity()["can_id"] == 50
    finally:
        feeder.close()


def test_runs_this_checkouts_driver():
    assert Path(driver_moteus.__file__).resolve().parents[2] == Path(__file__).resolve().parents[1]


def test_it_places_in_a_like_keras_deployment_as_a_conveyor_component():
    lk = pytest.importorskip("like_keras")
    rc = pytest.importorskip("robot_components")
    from like_keras.data_recorder import DataRecorder

    class Rows:
        def __init__(self):
            self.topics = set()

        def open(self, *args, **kwargs):
            pass

        def write(self, topic, value, stamp, *args, **kwargs):
            self.topics.add(topic)

        def frame(self, *args, **kwargs):
            pass

        def close(self):
            pass

    feeder, rows = FeederBeltCandidate(), Rows()
    try:
        with lk.System("pilot_cell") as cell:
            component = rc.ConveyorComponent(driver=feeder)
            cell.add(component, "feeder_belt")
        deployment = lk.Deployment(cell, realtime=False, recorder=DataRecorder(rows))
        deployment.place(component, hz=10.0)
        deployment.start(until=0.3)
        deployment.stop()
    finally:
        feeder.close()
    assert any(topic.endswith("feeder_belt.current_state") for topic in rows.topics), sorted(rows.topics)
