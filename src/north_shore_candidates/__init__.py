"""North Shore's unbought machines as parts: a sim twin and a driver stub for each candidate model picked in robot_skills'
``models.NORTH_SHORE_ASSUMED`` (the deployment description). CANDIDATE MODEL, ASSUMED, NOT BOUGHT: nothing here talks to
a real machine, and every identity and receipt row they give says so.

    from north_shore_candidates import PflowMSeriesLift, HarmonyHm2r185Baler

    lift = PflowMSeriesLift("lift")                       # the twin (transport="twin", the default)
    lift.read()                                           # JointState ("lift",): carriage height m, speed m/s
    lift.identity()                                       # {"manufacturer": "PFlow", "model": "M Series", ...,
                                                          #  "candidate": "candidate model, assumed, not bought"}
    PflowMSeriesLift("lift", transport="plc://10.0.0.5")  # the driver stub: refuses, no real driver exists

WHY the conveyor's outside (robot_drivers' ConveyorDriver: a ServoCommand speed in, JointState out, ConveyorConfig
max_speed / acceleration) for both: a VRC's carriage and a baler's main ram are each one driven linear axis, and the
same robot_components ConveyorComponent then places them on a like_keras Deployment beside the real parts. The twin is
robot_drivers' GenericConveyorDriver with the candidate's published numbers (robotparts ``pflow-m-series``,
``harmony-hm-2r185``, each sourced from the maker's page, read 2026-12-11); what the maker does not publish is a
labelled parametric guess (``PARAMETRIC``).

WHY here, beside bam_pilot_cell_acceptance (2026-12-11, North Shore M1): these are the facility twin's devices, not
moteus drivers; once a machine is bought its driver gets its own repo (the driver_iot_relay / driver_computer pattern)
and this stub is deleted.
"""

from __future__ import annotations

from typing import Any

from robot_drivers.ideal import GenericConveyorDriver
from robot_models.conveyors.conveyor.models import IdealConveyor

CANDIDATE = "candidate model, assumed, not bought"
IDENTITY_FIELDS = ("manufacturer", "model", "serial_number", "firmware_version")
FT_PER_MIN = 0.00508  # m/s


class _CandidateMachine(GenericConveyorDriver):
    """One candidate machine's linear axis on the conveyor outside: the twin (``transport="twin"``) or the stub."""

    manufacturer = model = part_id = page = axis = ""
    parametric: dict[str, str] = {}
    # The controller bring-up the cell preflight reads (robot_skills PEP 0001): the supply of record (one of the page's
    # options, assumed) with its range, and the e-stop when the page prints one (None: the page prints none)
    supply_v = 0.0
    supply_note = ""
    estop: str | None = None
    SUPPLY_TOLERANCE = 0.10  # NEMA MG 1 (12.44): motors run within +/-10 % of rated voltage

    def __init__(self, name: str, *, transport: str = "twin", unplugged: bool = False,
                 answers_as: tuple[str, str] | None = None, **twin: Any) -> None:
        if transport != "twin":
            # WHY a refusal, not a guess at a protocol: the machine is not bought, so its control interface is unknown
            # (robotparts NOT_FOUND lists it); a real driver replaces this class when it is.
            raise NotImplementedError(f"{self.manufacturer} {self.model} at {transport!r}: no real driver ({CANDIDATE}; "
                                      f"robotparts {self.part_id}); only transport='twin' exists")
        super().__init__(name, **twin)
        self.transport = transport
        self.unplugged = unplugged  # the must-fail control: the twin answers nothing
        self.answers_as = answers_as  # the must-fail control: another machine answers in its place

    def _read(self):
        if self.unplugged:
            raise ConnectionError(f"{self.name!r}: no answer ({self.manufacturer} {self.model} twin unplugged)")
        return super()._read()

    def supply(self) -> dict[str, Any]:
        """The controller's supply reading (twin: the assumed supply of record) and its +/-10 % range."""
        if self.unplugged:
            raise ConnectionError(f"{self.name!r}: the controller answers nothing (twin unplugged)")
        volts = self.supply_v
        return {"supply_v": volts, "supply_min_v": round(volts * (1 - self.SUPPLY_TOLERANCE), 3),
                "supply_max_v": round(volts * (1 + self.SUPPLY_TOLERANCE), 3), "note": self.supply_note}

    def interlock(self, pressed: bool = False) -> str | None:
        """The machine's own e-stop as its page describes it: None when the page prints none, else closed / open."""
        if self.unplugged:
            raise ConnectionError(f"{self.name!r}: the controller answers nothing (twin unplugged)")
        if self.estop is None:
            return None
        return "open" if pressed else "closed"

    def identity(self) -> dict[str, Any]:
        """Who the twin says it is: the candidate's maker and model, no serial or firmware (nothing is bought), and
        ``candidate`` on every answer so a receipt cannot read it as a real machine."""
        if self.unplugged:
            raise ConnectionError(f"{self.name!r}: no answer to the identity query (twin unplugged)")
        manufacturer, model = self.answers_as or (self.manufacturer, self.model)
        unknown = f"{CANDIDATE}: no unit exists, so no serial or firmware"
        return {"manufacturer": manufacturer, "model": model, "serial_number": None, "firmware_version": None,
                "unknown": {"serial_number": unknown, "firmware_version": unknown}, "candidate": CANDIDATE,
                "part": self.part_id, "source": self.page, "axis": self.axis, "parametric": dict(self.parametric),
                "route": f"{type(self).__name__}.identity() (transport {self.transport!r})"}


class PflowMSeriesLift(_CandidateMachine):
    """PFlow M Series 2-post mechanical VRC: the carriage's height (m) and speed (m/s). Twin numbers: staircase_cell_agent
    s16's 100 ft/min (the page: 25 ft/min standard, up to 400 ft/min); its 3 m3 deck at <= 400 kg/m3 within the page's
    10,000 lb. CANDIDATE MODEL, ASSUMED, NOT BOUGHT."""

    manufacturer, model, part_id = "PFlow", "M Series", "pflow-m-series"
    page = "https://www.pflow.com/vertical-conveyors/mechanical/m-series/ (read 2026-12-11)"
    axis = "carriage height, m (a VRC's one driven axis)"
    parametric = {"moving_mass": "1,200 kg: s16's 3 m3 deck at 400 kg/m3, carriage mass not published (NOT_FOUND)",
                  "acceleration": "0.5 m/s2: not published (NOT_FOUND); a guess"}

    supply_v = 460.0
    supply_note = "the page's '230/460VAC, 3-phase' (460 V assumed); twin: reads its supply of record"
    estop = "a mushroom-head emergency stop at each push-button station (the page's controls line)"

    def __init__(self, name: str = "lift", **options: Any) -> None:
        options.setdefault("max_speed", 100 * FT_PER_MIN)
        options.setdefault("speed_limit", 400 * FT_PER_MIN)
        options.setdefault("acceleration", 0.5)
        options.setdefault("parameters", IdealConveyor(drum_radius=0.1, gear_ratio=30.0, moving_mass=1200.0))
        super().__init__(name, **options)


class HarmonyHm2r185Baler(_CandidateMachine):
    """Harmony HM-2R185 two-ram horizontal baler, automatic wire tie: its main ram's stroke (m) and speed (m/s). The page
    publishes force, motor and per-commodity t/h, not the ram's speed or stroke, so those are labelled guesses.
    CANDIDATE MODEL, ASSUMED, NOT BOUGHT."""

    manufacturer, model, part_id = "Harmony", "HM-2R185", "harmony-hm-2r185"
    page = "https://harmony1.com/harmony-products/hm-2r185-two-ram-horizontal-baler-2/ (read 2026-12-11)"
    axis = "main ram stroke, m (the baler's driven axis)"
    parametric = {"max_speed": "0.3 m/s: ram speed not published (NOT_FOUND); a guess",
                  "moving_mass": "500 kg: ram + platen mass not published; a guess",
                  "acceleration": "1.0 m/s2: not published; a guess"}

    supply_v = 575.0
    supply_note = "the page's '208/230/575 Volt, 3 Phase' (575 V assumed: Canadian three-phase); twin: reads its supply"
    estop = None  # the page prints no e-stop or interlock (controls: HMI, laser distancing, UL listed panel)

    def __init__(self, name: str = "baler", **options: Any) -> None:
        options.setdefault("max_speed", 0.3)
        options.setdefault("speed_limit", 0.5)
        options.setdefault("acceleration", 1.0)
        options.setdefault("parameters", IdealConveyor(drum_radius=0.05, gear_ratio=1.0, moving_mass=500.0))
        super().__init__(name, **options)


MACHINES = {"lift": PflowMSeriesLift, "baler": HarmonyHm2r185Baler}
"""The candidate class for each device kind of robot_skills' NORTH_SHORE_ASSUMED."""

__all__ = ["CANDIDATE", "HarmonyHm2r185Baler", "IDENTITY_FIELDS", "MACHINES", "PflowMSeriesLift"]
