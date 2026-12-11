"""Success ladder D3 for the fdcanusb, on the standard robot ports: FdcanusbPart inside robot_components' CanBusComponent.

The adapter every moteus board hangs off (robot_drivers' ``can_bus`` contract) in its typed component
(robot_components.CanBusComponent: read-only, so set_config in and current_state / current_config / diagnostics / status
out, no set_state). Frozen before the component landed (2026-12-10); the implementer does not edit it. Oracle: the
fdcanusb's own text-line twin (FdcanusbTwin: its ``can status`` flags and ``conf`` table), not this package's arithmetic.
What must show:

- after one update the twin's CanBusStatus is on `current_state` (active, 1 / 5 Mbit/s, the adapter's Usb address),
  its CanBusSettings on `current_config`, `diagnostics.level == "ok"`, and the twin heard only queries (read-only);
- in a Deployment the bus reads active with ok diagnostics until the twin's adapter reports ``busoff``; then
  current_state says ``bus_off`` and the diagnostics turn to error;
- robot_drivers' D3 ruler (`check_component`) puts it in CanBusComponent and passes (skips without robot_drivers; the
  registry overlays it).

Twin only (BAM_LANE_NO_DEVICES=1): never a real fdcanusb, serial port or CAN bus.

    env -u VIRTUAL_ENV /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- \
        uv run --directory /home/bam/driver_moteus pytest -q tests/test_d3_can_bus_component.py
"""

from __future__ import annotations

import os

import pytest

os.environ.setdefault("BAM_LANE_NO_DEVICES", "1")

lk = pytest.importorskip("like_keras")
rc = pytest.importorskip("robot_components")
pytest.importorskip("robot_models.interfaces.can_bus", reason="needs robot_models with the can_bus contract")

from robot_msgs.control import CanBusSettings, CanBusStatus, Usb  # noqa: E402
from robot_msgs.std import DiagnosticRecord  # noqa: E402

from driver_moteus.fdcanusb_part import FdcanusbPart, FdcanusbTwin  # noqa: E402

SERIAL = "272813EF"
HZ = 10.0
FAULT_AT_S, RUN_S = 1.2, 2.6
QUERIES = ("can status", "conf get ")


def test_one_update_puts_the_bus_status_on_current_state_with_ok_diagnostics():
    twin = FdcanusbTwin(SERIAL)
    out = rc.CanBusComponent(driver=FdcanusbPart.twin("fdcanusb", serial=SERIAL, twin=twin)).update()
    state = out.current_state
    assert isinstance(state, CanBusStatus) and state.state == "active"
    assert (state.nominal_bitrate, state.data_bitrate) == (1e6, 5e6)
    assert state.adapter == Usb(0x1209, 0x2323, serial=SERIAL, port_path="7-1")
    assert isinstance(out.current_config, CanBusSettings)
    assert (out.current_config.fd, out.current_config.termination) == (True, True)
    assert out.diagnostics is not None and out.diagnostics.level == "ok", out.diagnostics
    # read-only: the adapter was only asked, never told (no conf set, no conf load)
    assert twin.written and all(line.startswith(QUERIES) for line in twin.written), twin.written


@pytest.fixture(scope="module")
def run():
    twin = FdcanusbTwin(SERIAL)
    part = FdcanusbPart.twin("fdcanusb", serial=SERIAL, twin=twin)
    reads: list[tuple[float, str]] = []
    levels: list[tuple[float, str]] = []

    class Fault(lk.Component):
        """The adapter's controller leaves the bus at FAULT_AT_S (the twin's ``busoff`` flag, as `can status` prints it)."""

        def forward(self):
            if self.now() >= FAULT_AT_S:
                twin.flags.update(busoff=1, err=1)

    class Watch(lk.Component):
        state = lk.In(CanBusStatus, optional=True)
        diagnostics = lk.In(DiagnosticRecord, optional=True)

        def forward(self, state, diagnostics):
            if state is not None:
                reads.append((self.now(), state.state))
            if diagnostics is not None:
                levels.append((self.now(), diagnostics.level))

    bus = rc.CanBusComponent(driver=part)
    with lk.System("cell") as cell:
        fault = Fault()
        out = bus()
        watch = Watch()
        watch(state=out.current_state, diagnostics=out.diagnostics)
    deployment = lk.Deployment(cell, realtime=False)
    for component in (fault, bus, watch):
        deployment.place(component, hz=HZ)
    try:
        deployment.start(until=RUN_S)
    finally:
        deployment.stop()
    return bus, twin, reads, levels


def test_the_bus_reads_active_with_ok_diagnostics_until_the_fault(run):
    bus, _, reads, levels = run
    before = [state for time_s, state in reads if time_s < FAULT_AT_S - 0.15]
    assert len(before) >= 8 and set(before) == {"active"}
    early = [level for time_s, level in levels if time_s < FAULT_AT_S - 0.15]
    assert early and set(early) == {"ok"}
    assert bus.state.refusal == ""


def test_a_bus_off_adapter_shows_on_current_state_and_turns_the_diagnostics_to_error(run):
    _, twin, reads, levels = run
    after = [state for time_s, state in reads if time_s > FAULT_AT_S + 0.15]
    assert after and set(after) == {"bus_off"}
    late = [level for time_s, level in levels if time_s > FAULT_AT_S + 0.15]
    assert late and late[-1] == "error", levels
    assert all(line.startswith(QUERIES) for line in twin.written), "a read-only component told the adapter something"


def test_d3_ruler_puts_it_in_can_bus_component_and_passes():
    """robot_drivers' D3 ruler (the registry runs it with robot_drivers on top of this environment)."""
    ruler = pytest.importorskip("robot_drivers.component")
    from robot_drivers import CAN_BUS

    assert type(ruler.component(FdcanusbPart.twin("fdcanusb", serial=SERIAL), CAN_BUS)) is rc.CanBusComponent
    assert type(ruler.component(FdcanusbPart.twin("fdcanusb", serial=SERIAL))) is rc.CanBusComponent
    ruler.check_component(FdcanusbPart.twin("fdcanusb", serial=SERIAL), CAN_BUS)
