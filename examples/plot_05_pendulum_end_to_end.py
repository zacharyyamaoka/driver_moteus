"""
06 · Both pendulum stations end to end: compose, switch backends, feed forward
===============================================================================

Every part on the 1-DOF rack's two station types, from its sourced datasheet to a running joint, in one recipe:

- **CAN 11** (three parts): a JMC 60ASM200 motor, a StepperOnline AD60 10:1 gearbox, a moteus r4.11 drive:
  ``compose_servo(motor, gearbox, drive)``.
- **CAN 1** (two parts): a SteadyWin GIM4305-10, which is motor + 10:1 gearbox in one SKU, on a moteus-c1:
  ``with_drive(servo, drive)``.

Then three things Zach asked to see (Daily Note 2026-12-11):

1. **Bring them together.** One ``station(...)`` builds both. An integrated servo is a tiny robot description: parts
   slotted together, so the passive parts are never simulated alone, the active drive drives them.
2. **Switch backends.** A backend is a name: ``"twin:M0.ideal"``, ``"twin:M1.datasheet"``,
   ``"twin:M2.coulomb_viscous"`` or ``"real"``. The joint model is a slot (strategy pattern), so the code above the
   part is identical on every backend. ``"real"`` is built here with a transport that refuses every use: no port
   opens.
3. **Feed forward with the same models.** The output torque a trajectory needs is
   ``output_inertia · qdd + friction(qd)``, from the SAME bound parameters the twin runs on. The phase current that
   torque costs comes from the JMC/AD60 ``Drivetrain`` (M0.ideal motor, M1.datasheet gearbox), run backwards.

Angles print in degrees; the data stays SI. The gains are each board image's own (a tuning result, never a datasheet
value).
"""

from __future__ import annotations

import math
import os
import pathlib
import sys
from dataclasses import dataclass
from typing import Any

import numpy as np

ROBOTPARTS = pathlib.Path(os.environ.get("ROBOTPARTS", "/home/bam/bam_ws/src/core/robotparts"))
BACKENDS = ("twin:M0.ideal", "twin:M1.datasheet", "twin:M2.coulomb_viscous", "real")
"""WHY names, not classes (Zach, 2026-12-11: "switching the hardware interface backend really is switching the backend
on each of these things ... you are basically just switching what you pass in"): the caller picks a word; the station
turns it into a model slot or the metal."""
SINE_AMPLITUDE_RAD = math.radians(40.0)
SINE_HZ = 1.0
LOAD = {"gravity_nm": 1.0, "gravity_bottom_rad": 0.0}
"""An example pendulum on each output: 1 N·m of gravity at horizontal, hanging at 0°. A load fact, not a part's, so it is
typed here; the twin and the feedforward read the same dict."""


def user_parts(root: pathlib.Path = ROBOTPARTS):
    """robotparts' sourced parts by id (``user.get(id)``: the part, its datasheet and its parameter_mapping)."""
    sys.path[:0] = [str(root / "python"), str(root)]
    import user

    return user


@dataclass(frozen=True)
class Station:
    """One joint as wired: its parts' bound parameters and the board it runs on."""

    name: str
    can_id: int
    image: str
    servo: Any          # robot_models IntegratedServo parameters, SI: the composed joint
    config: Any         # driver_moteus MoteusConfig, its limits read from the parts (MoteusConfig.from_part)


def can11(user) -> Station:
    """JMC 60ASM200 + AD60 10:1 + moteus r4.11: three passive/active parts composed."""
    from driver_moteus import MoteusConfig
    from robot_models.actuators.servo import BldcMotor, Gearbox
    from robot_models.actuators.servo.compose import compose_servo
    from robot_models.actuators.servo.foc_controller.foc_controller import FocController

    # WHY parts, not bare datasheets: each part carries its own parameter_mapping (the r4.11 states the standard
    # max_phase_current as peak_phase_current), so no caller writes mapping= (Zach, 2026-12-11)
    motor, gearbox, drive = (user.get(i) for i in ("jmc-60asm200-5-1024c", "stepperonline-ad60-g10-d14",
                                                   "mjbots-moteus-r4-11"))
    servo = compose_servo(BldcMotor.from_part(motor), Gearbox.from_part(gearbox), FocController.from_part(drive))
    # the parts fill the driver config directly too; the model never fills the driver
    return Station("can11_hinge", 11, "r4.11", servo, MoteusConfig.from_part(drive, motor, gearbox))


def can1(user) -> Station:
    """SteadyWin GIM4305-10 (motor + gearbox, one SKU) on a moteus-c1."""
    from driver_moteus import MoteusConfig
    from robot_models.actuators.servo import IntegratedServo
    from robot_models.actuators.servo.compose_drive import with_drive
    from robot_models.actuators.servo.foc_controller.foc_controller import FocController

    gim, drive = user.get("steadywin-gim4305-10"), user.get("mjbots-moteus-c1")
    servo = with_drive(IntegratedServo.from_part(gim), FocController.from_part(drive))
    return Station("can1_hinge", 1, "c1", servo, MoteusConfig.from_part(drive, gim))


class NoWire:
    """A transport that refuses every use: ``"real"`` is BUILT here, never opened (no serial port, no CAN)."""

    def __getattr__(self, name):
        raise RuntimeError(f"no hardware in this example (transport.{name})")


def joint_model(station: Station, rung: str):
    """The servo family's rung ``rung``, by name, bound from the station's own parameters."""
    from robot_models import IntegratedServo as ServoFamily

    return ServoFamily[rung].from_part(station.servo).joint_model(**LOAD)


def driver(station: Station, backend: str):
    """The station's driver on ``backend``. The only place a backend name is read."""
    from driver_moteus.part import MoteusServoPart

    if backend == "real":   # on the rig: drop transport= and give MoteusConfig.from_part(drive, ..., fdcanusb=<serial>)
        return MoteusServoPart(station.name, station.config, can_id=station.can_id, backend="real", transport=NoWire())
    rung = backend.removeprefix("twin:")
    return MoteusServoPart(station.name, station.config, can_id=station.can_id, image=station.image,
                           model=joint_model(station, rung))


def feedforward_torque(station: Station, rung: str, q: float, qd: float, qdd: float) -> float:
    """Output torque [N·m] the trajectory needs: inertia · qdd + gravity + the rung's own friction, read off the SAME
    bound rung the twin steps. WHY the same objects (Zach, 2026-12-11: "we can also separately use those same robot
    models, and the same datasheet parameters ... applied in a different way"): no second copy of a parameter."""
    from robot_models import IntegratedServo as ServoFamily

    bound = ServoFamily[rung].from_part(station.servo)
    joint = bound.joint_model(**LOAD).joint      # the ServoJoint data the twin steps
    gravity = joint.gravity_nm * math.sin(q - joint.gravity_bottom_rad)
    friction = float(np.asarray(bound.predict(np.array([qd]))).ravel()[0])
    return joint.inertia_kg_m2 * qdd + gravity + friction


def sine(t: float) -> tuple[float, float, float]:
    angular_rate = 2 * math.pi * SINE_HZ
    return (SINE_AMPLITUDE_RAD * math.sin(angular_rate * t), SINE_AMPLITUDE_RAD * angular_rate * math.cos(angular_rate * t),
            -SINE_AMPLITUDE_RAD * angular_rate * angular_rate * math.sin(angular_rate * t))


def track(station: Station, backend: str, *, feedforward: bool, seconds: float = 2.0):
    """(time_s, target_rad, actual_rad) tracking the sine through robot_drivers' component, the same code on every
    backend."""
    from robot_drivers.component import component
    from robot_msgs.control import ServoCommand

    part = driver(station, backend)
    joint = component(part)
    rows = []
    try:
        for tick in range(round(seconds / part.period_s)):
            t = (tick + 1) * part.period_s
            q, qd, qdd = sine(t)
            effort = feedforward_torque(station, backend.removeprefix("twin:"), q, qd, qdd) if feedforward else 0.0
            command = ServoCommand(name=(station.name,), position=np.array([q]), velocity=np.array([qd]),
                                   feedforward_effort=np.array([effort]))
            out = joint.update(set_state=command)
            rows.append((t, q, float(out.current_state.position[0])))
    finally:
        part.close()
    return rows


def rms_error_deg(rows) -> float:
    """RMS of target minus actual over the 2nd second (the 1st is the start-up transient). Each row's state is read
    after that row's command has run one period, which is the alignment with the smallest error (checked: shifting by
    one row adds ~1.3°), so the pairs are taken row by row."""
    second_half = rows[len(rows) // 2:]
    return math.degrees(math.sqrt(sum((q - actual_rad) ** 2 for _, q, actual_rad in second_half) / len(second_half)))


def run():
    user = user_parts()
    stations = (can11(user), can1(user))
    switching = {}
    for station in stations:
        for backend in BACKENDS[:-1]:
            try:
                switching[(station.name, backend)] = rms_error_deg(track(station, backend, feedforward=False))
            except TypeError as refusal:   # WHY kept, not hidden: a rung the parts cannot fill says what is missing
                switching[(station.name, backend)] = str(refusal)
    with_ff = {station.name: track(station, "twin:M1.datasheet", feedforward=True) for station in stations}
    without_ff = {station.name: track(station, "twin:M1.datasheet", feedforward=False) for station in stations}
    return user, stations, switching, with_ff, without_ff


if __name__ == "__main__":
    from robot_models.actuators.servo.drivetrain import Drivetrain

    user, stations, switching, with_ff, without_ff = run()

    print("1. bring them together")
    for station in stations:
        servo = station.servo
        print(f"   {station.name:<12} CAN {station.can_id:<2} {station.image:<5} gear {servo.gear_ratio:g}  {servo.max_phase_current} A  "
              f"{servo.voltage_min}-{servo.voltage_max} V  peak {servo.peak_torque:.2f} N·m  J_out {servo.output_inertia:.2e} kg·m²  "
              f"-> MoteusConfig max_current_a={station.config.max_current_a}")

    print("\n2. switch backends (no-feedforward sine, 40° at 1 Hz, 1 N·m pendulum load, RMS error over the 2nd second)")
    for station in stations:
        for backend in BACKENDS:
            if backend == "real":
                part = driver(station, backend)
                print(f"   {station.name:<12} {backend:<26} -> {type(part).__name__} built, never opened")
                part.close()
            else:
                result = switching[(station.name, backend)]
                shown = f"{result:.3f}° RMS" if isinstance(result, float) else f"refused: {result}"
                print(f"   {station.name:<12} {backend:<26} -> {shown}")

    print("\n3. feed forward from the same models (twin:M1.datasheet)")
    drivetrain = Drivetrain.from_parts(user.get("jmc-60asm200-5-1024c"), user.get("stepperonline-ad60-g10-d14"),
                                       motor_model="M0.ideal", gearbox_model="M1.datasheet")
    for station in stations:
        print(f"   {station.name:<12} RMS error {rms_error_deg(without_ff[station.name]):.3f}° without -> "
              f"{rms_error_deg(with_ff[station.name]):.3f}° with feedforward")
    floor = math.degrees(SINE_AMPLITUDE_RAD * 2 * math.pi * SINE_HZ * 0.01 / math.sqrt(2))
    print(f"   floor: one 10 ms driver period of lag on this sine is {floor:.2f}° RMS by itself. The r4.11'station stiff image "
          f"gains already sit on it, so feedforward has nothing left to take there; the c1'station softer gains lose 3° of "
          f"amplitude without it, and feedforward brings them back to the floor")
    peak_qdd = SINE_AMPLITUDE_RAD * (2 * math.pi * SINE_HZ) ** 2
    tau = feedforward_torque(stations[0], "M1.datasheet", math.radians(-40.0), 0.0, peak_qdd)
    print(f"   can11 peak: τ_ff {tau:.3f} N·m at the output -> {drivetrain.current_for(tau, 0.0):.2f} A phase "
          f"(JMC M0.ideal + AD60 M1.datasheet, run backwards)")

    import matplotlib.pyplot as plt

    plt.rcParams.update({"font.size": 12})
    figure, axes = plt.subplots(1, 2, figsize=(10, 3.8), constrained_layout=True, sharey=True)
    for axis, station in zip(axes, stations):
        rows = without_ff[station.name]
        axis.plot([t for t, _, _ in rows], [math.degrees(q) for _, q, _ in rows], "k--", lw=1, label="target")
        axis.plot([t for t, _, _ in rows], [math.degrees(actual_rad) for _, _, actual_rad in rows], color="tab:gray", label="no FF")
        rows = with_ff[station.name]
        axis.plot([t for t, _, _ in rows], [math.degrees(actual_rad) for _, _, actual_rad in rows], color="tab:blue", label="with FF")
        axis.set_title(f"{station.name} ({station.image})")
        axis.set_xlabel("time (s)")
        axis.grid(alpha=0.3)
    axes[0].set_ylabel("angle (deg)")
    axes[1].legend(loc="lower right")
    plt.show()  # mkdocs-gallery collects the figure; run with MPLBACKEND=Agg to skip the window
