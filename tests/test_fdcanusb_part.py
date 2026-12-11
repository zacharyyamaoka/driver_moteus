"""The fdcanusb as a robot_models part (``can_bus`` contract), proved on its text-line twin; never on real hardware.

Pendulum Milestone 1 (2026-12-10): the adapter every moteus board hangs off is read through the like_keras component
interface like every other part. Ruler: robot_models' conformance suite (the same checks IdealCanBus passes), plus the
mapping from the adapter's own ``can status`` / ``conf`` answers.

Needs robot_models with ``interfaces.can_bus`` and robot_msgs >= 0.31.0; until this repo's pins move there the module
skips with that reason (run it against the local checkouts with PYTHONPATH, see the handoff).
"""

from __future__ import annotations

import pytest

pytest.importorskip("robot_models.interfaces.can_bus", reason="needs robot_models with the can_bus contract (pin bump)")

from robot_models.interfaces.can_bus import CAN_BUS  # noqa: E402
from robot_models.interfaces.conformance import Case, checks, run_case  # noqa: E402
from robot_msgs.control import CanBusSettings, CanBusStatus, Usb, address_key  # noqa: E402

from driver_moteus.fdcanusb_part import (  # noqa: E402
    FdcanusbPart,
    FdcanusbTwin,
    bus_state_from_flags,
    refusal,
)

SERIAL = "272813EF"
REFUSED = CanBusSettings(nominal_bitrate=2e6)
# What a sensor that identifies itself by address cannot do: no command, no camera_info, no zero offset.
NOT_APPLICABLE = {"command", "camera_info", "encoder_zero"}


def _case() -> Case:
    return Case("fdcanusb on its line twin", CAN_BUS, lambda: FdcanusbPart.twin(serial=SERIAL), refused=REFUSED)


@pytest.mark.parametrize("check", checks(CAN_BUS), ids=lambda c: c.name)
def test_the_fdcanusb_part_passes_the_can_bus_conformance_suite(check) -> None:
    outcome = next(o for o in run_case(_case()) if o.check == check.name)
    expected = "n/a" if check.name in NOT_APPLICABLE else "pass"
    assert outcome.result == expected, f"{check.name}: {outcome.result}: {outcome.detail}"


def test_a_read_is_the_adapters_can_status_with_its_bitrates_and_usb_address() -> None:
    twin = FdcanusbTwin(SERIAL)
    twin.flags.update(lec=3, dlec=7)
    status = FdcanusbPart.twin("can_bus", serial=SERIAL, twin=twin).read()
    assert isinstance(status, CanBusStatus) and status.state == "active"
    assert (status.nominal_bitrate, status.data_bitrate) == (1e6, 5e6)
    assert status.adapter == Usb(0x1209, 0x2323, serial=SERIAL, port_path="7-1")
    assert status.header.frame_id == "can_bus" and status.header.meta["lec"] == "3" and status.header.meta["dlec"] == "7"
    # an fdcanusb prints flags, not counters: unreported, never a made-up 0
    assert status.tx_error_count is None and status.tx_frame_count is None
    assert "can status" in twin.written


@pytest.mark.parametrize(("flags", "state"), [
    ({}, "active"), ({"warn": 1}, "warning"), ({"err": 1, "warn": 1}, "passive"), ({"busoff": 1, "err": 1}, "bus_off"),
])
def test_the_state_comes_from_the_protocol_status_flags(flags, state) -> None:
    assert bus_state_from_flags(flags) == state
    twin = FdcanusbTwin(SERIAL)
    twin.flags.update(flags)
    assert FdcanusbPart.twin(serial=SERIAL, twin=twin).read().state == state


def test_reset_is_conf_load_and_brings_a_bus_off_adapter_back() -> None:
    twin = FdcanusbTwin(SERIAL)
    twin.flags.update(busoff=1, err=1)
    part = FdcanusbPart.twin(serial=SERIAL, twin=twin)
    assert part.read().state == "bus_off"
    assert part.run("reset").ok and twin.written[-1] == "conf load"
    assert part.read().state == "active"


def test_settings_are_conf_gets_and_configure_is_conf_set() -> None:
    twin = FdcanusbTwin(SERIAL)
    part = FdcanusbPart.twin(serial=SERIAL, twin=twin)
    assert part.settings() == CanBusSettings(nominal_bitrate=1e6, data_bitrate=5e6, fd=True, termination=True)
    back = part.configure(CanBusSettings(nominal_bitrate=5e5, termination=False))
    assert back.nominal_bitrate == 5e5 and back.termination is False
    assert twin.live["can.bitrate"] == "500000" and twin.live["can.termination"] == "0"
    assert part.read().nominal_bitrate == 5e5


def test_a_key_the_firmware_lacks_reads_as_unsupported_and_is_refused() -> None:
    twin = FdcanusbTwin(SERIAL, conf={"can.bitrate": "1000000", "can.fd_bitrate": "5000000", "can.fdcan_frame": "1"})
    part = FdcanusbPart.twin(serial=SERIAL, twin=twin)
    assert part.settings().termination is None
    with pytest.raises(ValueError, match="termination"):
        part.configure(CanBusSettings(termination=True))


# The CAN keys the real fdcanusb 272813EF's firmware listed for `conf enumerate` on 2026-12-10 (read only, bam_ws
# src/core/bam_robot_descriptions/hardware/pendulum_can11_adapter_read_only_check.py; evidence
# /archive/datasets/bam_rig/rack_2026-12-10/adapter_check/run1.json). It knows `can.fd_bitrate`, not `can.data_bitrate`.
REAL_FIRMWARE_CONF = {"can.bitrate": "1000000", "can.fd_bitrate": "5000000", "can.fdcan_frame": "1", "can.bitrate_switch": "1",
                      "can.termination": "1", "can.autostart": "1", "can.autorecover": "0"}


def test_every_mapped_key_is_one_the_real_firmware_knows() -> None:
    twin = FdcanusbTwin(SERIAL, conf=REAL_FIRMWARE_CONF)
    part = FdcanusbPart.twin(serial=SERIAL, twin=twin)
    assert part.settings() == CanBusSettings(nominal_bitrate=1e6, data_bitrate=5e6, fd=True, termination=True)
    assert part.read().data_bitrate == 5e6
    back = part.configure(CanBusSettings(data_bitrate=2e6))
    assert back.data_bitrate == 2e6 and twin.live["can.fd_bitrate"] == "2000000"


def test_a_classic_bus_reports_no_data_bitrate() -> None:
    part = FdcanusbPart.twin(serial=SERIAL)
    part.configure(CanBusSettings(fd=False))
    assert part.read().data_bitrate is None


@pytest.mark.parametrize(("changes", "said"), [
    ({"nominal_bitrate": 2e6}, "1 Mbit/s"), ({"data_bitrate": 5e5}, "slower"),
])
def test_what_no_bus_can_run_is_refused_before_anything_is_sent(changes, said) -> None:
    current = CanBusSettings(nominal_bitrate=1e6, data_bitrate=5e6, fd=True, termination=True)
    assert said in refusal(current, changes)
    twin = FdcanusbTwin(SERIAL)
    part = FdcanusbPart.twin(serial=SERIAL, twin=twin)
    with pytest.raises(ValueError, match=said):
        part.configure(CanBusSettings(**changes))
    assert not any(command.startswith("conf set") for command in twin.written)


def test_identify_names_the_adapter_and_sends_nothing() -> None:
    twin = FdcanusbTwin(SERIAL)
    part = FdcanusbPart.twin(serial=SERIAL, twin=twin)
    result = part.run("identify")
    assert result.ok and result.values["serial"] == SERIAL
    assert result.values["adapter"] == address_key(Usb(0x1209, 0x2323, serial=SERIAL, port_path="7-1"))
    assert twin.written == []


def test_a_real_part_opens_nothing_until_asked_and_is_never_acted_on_by_the_suite() -> None:
    opened: list[str] = []

    def refuse_to_open(port: str):
        opened.append(port)
        raise OSError("no device in tests")

    part = FdcanusbPart(serial=SERIAL, adapter=Usb(0x0483, 0x5740, serial=SERIAL), open_serial=refuse_to_open)
    assert part.simulated is False and opened == []
    assert part.port.endswith(f"usb-mjbots_fdcanusb_{SERIAL}-if00") or SERIAL in part.port
    with pytest.raises(RuntimeError, match="can status failed"):
        part.read()
    assert part.diagnostics().level == "error" and opened == [part.port]


# ---------------------------------------------------------------------------------------------------- like_keras


def test_like_keras_reads_a_bus_status_through_the_generated_component() -> None:
    lk = pytest.importorskip("like_keras")
    from like_keras.data_recorder import DataRecorder
    from robot_components.hardware import part_component

    class Rows:
        def __init__(self):
            self.rows = []

        def open(self, *arguments, **keywords):
            pass

        def write(self, topic, value, time_s, *arguments, **keywords):
            self.rows.append((topic, value, time_s))

        def frame(self, *arguments, **keywords):
            pass

        def close(self):
            pass

    twin = FdcanusbTwin(SERIAL)
    twin.flags.update(warn=1)
    part = FdcanusbPart.twin("can_bus", serial=SERIAL, twin=twin)
    bus = part_component(part, hz=20.0)
    assert type(bus).__name__ == "CanBusPart" and bus.params.contract == "can_bus"
    rows = Rows()
    with lk.System("bench") as cell:
        bus()
    deployment = lk.Deployment(cell, realtime=False, recorder=DataRecorder(rows))
    deployment.place(bus, hz=bus.params.hz)
    try:
        deployment.start(until=0.5)
    finally:
        deployment.stop()
        part.close()
    reads = [value for topic, value, _ in rows.rows if topic.endswith(".read")]
    assert len(reads) >= 5
    assert all(isinstance(status, CanBusStatus) and status.state == "warning" for status in reads)
    assert reads[-1].adapter == Usb(0x1209, 0x2323, serial=SERIAL, port_path="7-1")
