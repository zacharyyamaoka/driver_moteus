"""The pilot cell's buffer (feeder) belt drive as a part: a firmware twin and a driver stub for the CANDIDATE drive picked
in bam_fb_pilot_nov_28_2026's ``description/devices_of_record.py`` (FEEDER_BELT). CANDIDATE MODEL, ASSUMED, NOT BOUGHT:
nothing here talks to a real board, and every identity it gives says so.

    from driver_moteus.feeder_candidate import FeederBeltCandidate
    feeder = FeederBeltCandidate()                         # the twin: its own moteus-c1 twin board at CAN 50 on its bus
    feeder.read()                                          # JointState ("feeder_belt",): travel m, speed m/s, force N
    feeder.identity()                                      # {"manufacturer": "SteadyWin / mjbots", ..., "candidate": ...}
    FeederBeltCandidate(unplugged=True)                    # control: the board absent from its bus (nothing answers)
    FeederBeltCandidate(flashed_as=51)                     # control: the board answers on another CAN id
    FeederBeltCandidate(transport="real")                  # the driver stub: refuses (no unit exists)

WHY ``ConveyorPart`` (the sorting belt's part) and not a generic conveyor: the candidate is a moteus board, so the twin is
the real driver's code over the firmware twin (the frames it runs are the frames a bought board would get), and its
identity route is the sorting belt's: a moteus query on the CAN id of record, asked of its bus (``bus``). Read-only
unless the caller passes the caps, as ConveyorPart.

WHY the defaults are a copy of the deployment record (``FEEDER``): this repo cannot import the deployment folder; the
copy is pinned to it by tests/test_feeder_candidate.py (git show of bam_dev_pkgs origin/main), so a swap there turns this
test red until the copy follows. Once a drive is bought, its real ConveyorPart config replaces this module.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Any

from robot_models.conveyors.conveyor.models import CoulombViscousConveyor

from .config import MoteusConfig
from .conveyor import TWIN_CONFIG, ConveyorPart, reflected_joint_model
from .firmware_twin import MoteusServoTwin, VirtualClock
from .rack_acceptance import SharedTwinBus, _replies_to
from .twin_wire import FirmwareTwinWire

CANDIDATE = "candidate model, assumed, not bought"
RECORD = "bam_dev_pkgs src/deployments/bam_fb_pilot_nov_28_2026/description/devices_of_record.py FEEDER_BELT"
IDENTITY_FIELDS = ("manufacturer", "model", "serial_number", "firmware_version")


@dataclass(frozen=True)
class FeederRecord:
    """The fields of the deployment's FEEDER_BELT this part is built from (the same names)."""

    motor_part: str = "steadywin-gim4305-10"
    controller_part: str = "mjbots-moteus-c1"
    can_id: int = 50
    adapter_serial: str = "12038DC8"
    rotor_to_output_ratio: float = 0.1
    drum_radius_m: float = 0.025
    max_speed_m_s: float = 0.4
    moving_mass_kg: float = 10.0
    coulomb_friction_n: float = 29.4

    @classmethod
    def of(cls, record: Any) -> FeederRecord:
        """From the deployment's FeederBeltDrive (or anything with its field names)."""
        return cls(**{name: getattr(record, name) for name in cls.__dataclass_fields__})


FEEDER = FeederRecord()

# WHY these twin numbers: 5.6 A is the GIM4305-10 GDS34's stall current (robotparts steadywin-gim4305-10, SteadyWin's
# page), the board's cap so the twin cannot push harder than the motor; 0.1 is its 10:1; timeout_mode 12 and the gains
# are the sorting belt twin's (conveyor.py TWIN_CONFIG). Viscous friction 20 N.s/m is CELL_BELT's ASSUMED value.
VISCOUS_N_S_M = 20.0


def twin_config(record: FeederRecord = FEEDER) -> MoteusConfig:
    return replace(TWIN_CONFIG, max_current_a=5.6, rotor_to_output_ratio=record.rotor_to_output_ratio)


def belt_model(record: FeederRecord = FEEDER) -> CoulombViscousConveyor:
    return CoulombViscousConveyor(drum_radius=record.drum_radius_m, gear_ratio=1.0, moving_mass=record.moving_mass_kg,
                                  coulomb_friction=record.coulomb_friction_n, viscous_friction=VISCOUS_N_S_M,
                                  max_belt_speed=record.max_speed_m_s)


class FeederBeltCandidate(ConveyorPart):
    """The feeder belt on the candidate drive: the twin (``transport="twin"``) or the stub (anything else: refused)."""

    def __new__(cls, *args: Any, **options: Any) -> FeederBeltCandidate:
        return object.__new__(cls)

    def __init__(self, name: str = "feeder_belt", record: Any = FEEDER, *, transport: str = "twin",
                 unplugged: bool = False, flashed_as: int | None = None, period_s: float = 0.01,
                 **conveyor: Any) -> None:
        record = record if isinstance(record, FeederRecord) else FeederRecord.of(record)
        if transport != "twin":
            # WHY a refusal, not ConveyorPart(backend="real"): no unit exists, so there is no board to open
            raise NotImplementedError(f"feeder belt at {transport!r}: no real drive ({CANDIDATE}; {RECORD}); only "
                                      "transport='twin' exists")
        self.record, self.transport = record, transport
        self.unplugged, self.flashed_as = unplugged, flashed_as
        clock = VirtualClock()
        belt = belt_model(record)
        config = twin_config(record)
        wires = []
        if not unplugged:  # the must-fail control: CAN id of record absent from the bus
            board_id = record.can_id if flashed_as is None else int(flashed_as)
            board = MoteusServoTwin(replace(config, extra={**config.extra, "id.id": board_id}), board_id, clock=clock,
                                    model=reflected_joint_model(belt), joint_name=name)
            wires.append(FirmwareTwinWire(board, period_s=period_s))
        self.bus = SharedTwinBus(wires, clock)
        super().__init__(name, config, can_id=record.can_id, backend="real", belt=belt, transport=self.bus,
                         clock=clock.monotonic, period_s=period_s, **conveyor)
        self.simulated = True

    def identity(self) -> dict[str, Any]:
        """Who answers on the CAN id of record (one moteus query on the twin's bus) and what the record says it is: the
        candidate's parts, no serial or firmware (nothing is bought), ``candidate`` on every answer so a receipt cannot
        read it as a real board. No answer -> ConnectionError (the unplugged / wrong-id controls)."""
        replies = _replies_to(self.bus, self.record.can_id)
        if replies != [self.record.can_id]:
            raise ConnectionError(f"{self.name!r}: CAN id {self.record.can_id} answered {replies!r} on the feeder's bus "
                                  f"({CANDIDATE} twin)")
        unknown = f"{CANDIDATE}: no unit exists, so no serial or firmware"
        return {"manufacturer": "SteadyWin / mjbots", "model": "GIM4305-10 on moteus-c1",
                "serial_number": None, "firmware_version": None,
                "unknown": {"serial_number": unknown, "firmware_version": unknown},
                "can_id": self.record.can_id, "adapter": self.record.adapter_serial,
                "parts": [self.record.motor_part, self.record.controller_part], "candidate": CANDIDATE,
                "record": RECORD, "route": f"moteus query on CAN {self.record.can_id}, the feeder's twin bus "
                                           f"(transport {self.transport!r})"}


__all__ = ["CANDIDATE", "FEEDER", "IDENTITY_FIELDS", "FeederBeltCandidate", "FeederRecord", "belt_model", "twin_config"]
