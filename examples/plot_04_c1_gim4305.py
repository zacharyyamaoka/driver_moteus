"""
05 · One c1 station from its datasheets: GIM4305-10 on a moteus-c1
====================================================================

The whole chain for one active part, with nothing typed by hand but the target angle:

1. **robotparts**: the SteadyWin GIM4305-10 (motor + 10:1 planetary, one SKU) and the mjbots moteus-c1 (the FOC drive)
   parts, each bound into robot_models parameters (``IntegratedServo.from_part``, ``FocController.from_part``) through
   the part's own ``parameter_mapping``.
2. **robot_models**: ``with_drive(servo, drive)`` slots the two parts together: the drive narrows the current and the
   supply, and the output inertia is derived from the rotor's. An integrated servo is a tiny robot description.
3. **driver_moteus**: ``MoteusConfig.from_part`` reads the board's limits straight from the same two parts (the part
   fills the model and the driver, each directly; ``from_servo`` on the wired servo gives the same numbers).
4. **the joint model, by name**: a rung of the servo family (``ServoFamily["M0.ideal"]``, ``["M1.datasheet"]``,
   ``["M2.coulomb_viscous"]``) bound from the same parameters. The firmware twin takes whichever it is given. M1 already
   reads the friction the GIM4305 sheet states, so M1 and M2 trace the same curve; M0 drops it.
5. **the driver**: ``MoteusServoPart(..., image="c1", model=...)``: the real moteus firmware's loop on the c1's own board
   image, pushing on that joint. ``backend="real"`` is the one-word switch to the metal (built here, never opened).
6. **robot_drivers**: ``component(part)`` puts the driver inside robot_components' ServoComponent (the SERVO contract).

Then a 30 degree step, read back from the component's ``current_state`` port. Angles print in degrees; the data
stays SI. The gains are the c1 image's own (a tuning result, never a datasheet value).
"""

from __future__ import annotations

import math
import os
import pathlib
import sys

import numpy as np

STEP_RAD = math.radians(30.0)
RUNGS = ("M0.ideal", "M1.datasheet", "M2.coulomb_viscous")
"""The joint models this example runs, by the servo family's names (strategy pattern: the model is a slot)."""
ROBOTPARTS = pathlib.Path(os.environ.get("ROBOTPARTS", "/home/bam/bam_ws/src/core/robotparts"))


def parts(root: pathlib.Path = ROBOTPARTS):
    """The GIM4305-10 and moteus-c1 parts from robotparts, each with its datasheet and its own ``parameter_mapping``."""
    sys.path[:0] = [str(root / "python"), str(root)]
    import user  # robotparts' sourced parts, by id

    return user.get("steadywin-gim4305-10"), user.get("mjbots-moteus-c1")


def station(servo_part, drive_part):
    """(servo, drive, the station as wired): robot_models parameters, SI, from the two parts. WHY no ``mapping=``:
    the c1 carries its own (``peak_phase_current`` is the standard ``max_phase_current``; Zach, 2026-12-11)."""
    from robot_models.actuators.servo import IntegratedServo
    from robot_models.actuators.servo.compose_drive import with_drive
    from robot_models.actuators.servo.foc_controller.foc_controller import FocController

    servo = IntegratedServo.from_part(servo_part)
    drive = FocController.from_part(drive_part)
    return servo, drive, with_drive(servo, drive)


def joint_model(parameters, rung: str):
    """The servo family's rung ``rung`` (by name) as a steppable joint, bound from ``parameters``."""
    from robot_models import IntegratedServo as ServoFamily

    return ServoFamily[rung].from_part(parameters).joint_model()


class NoWire:
    """A transport that refuses every use: the real part below is BUILT here, never opened (no serial port, no CAN)."""

    def __getattr__(self, name):
        raise RuntimeError(f"no hardware in this example (transport.{name})")


def servo_part(config, model, *, backend: str = "firmware_twin"):
    """The c1 station's driver. WHY the backend is a word (Zach, 2026-12-11: "switching the backend on each of these
    things"): everything above the part runs unchanged on either; only the twin takes a model. On the rig, drop
    ``transport=`` and name the adapter instead: ``MoteusConfig.from_part(drive, servo, fdcanusb=<serial>)``."""
    from driver_moteus.part import MoteusServoPart

    if backend == "real":
        return MoteusServoPart("c1_station", config, can_id=1, backend="real", transport=NoWire())
    return MoteusServoPart("c1_station", config, can_id=1, image="c1", model=model)


def step_response(config, model, seconds: float = 0.5) -> list[tuple[float, float]]:
    """(time_s, position_rad) read off the component's ``current_state`` port, one row per driver period."""
    from robot_drivers.component import component
    from robot_msgs.control import ServoCommand

    part = servo_part(config, model)
    joint = component(part)
    command = ServoCommand(name=("c1_station",), position=np.array([STEP_RAD]), velocity=np.zeros(1))
    rows = []
    try:
        for tick in range(round(seconds / part.period_s)):
            out = joint.update(set_state=command)
            rows.append(((tick + 1) * part.period_s, float(out.current_state.position[0])))
    finally:
        part.close()
    return rows


def run():
    from driver_moteus import MoteusConfig

    servo_part, drive_part = parts()
    servo, drive, wired = station(servo_part, drive_part)
    config = MoteusConfig.from_part(drive_part, servo_part)  # straight from the parts; from_servo(wired) agrees
    responses = {rung: step_response(config, joint_model(wired, rung)) for rung in RUNGS}
    return servo, drive, wired, config, responses


if __name__ == "__main__":
    servo, drive, wired, config, responses = run()
    print(f"GIM4305-10: {servo.max_phase_current} A, {servo.voltage_min}-{servo.voltage_max} V, gear {servo.gear_ratio}, "
          f"output_inertia {servo.output_inertia}")
    print(f"moteus-c1:  {drive.max_phase_current} A peak, {drive.voltage_min}-{drive.voltage_max} V")
    print(f"with_drive: {wired.max_phase_current} A, {wired.voltage_min}-{wired.voltage_max} V, "
          f"output_inertia {wired.output_inertia:.2e} kg.m2, peak {wired.peak_torque} N.m")
    print(f"MoteusConfig.from_part: max_current_a={config.max_current_a}, max_voltage_v={config.max_voltage_v}, "
          f"rotor_to_output_ratio={config.rotor_to_output_ratio}")
    real = servo_part(config, None, backend="real")
    print(f"backend='real' -> {type(real).__name__} (built, never opened: read_only={real.read_only})")
    real.close()
    for rung, rows in responses.items():
        degrees = [math.degrees(position) for _, position in rows]
        peak = max(degrees)
        outside = [i for i, degree in enumerate(degrees) if abs(degree - 30.0) >= 1.0]
        settle = rows[outside[-1] + 1][0] if outside and outside[-1] + 1 < len(rows) else math.nan
        print(f"{rung:<20} step 30.0 deg: peak {peak:5.2f} deg, final {degrees[-1]:5.2f} deg, "
              f"within 1 deg from t={settle:.2f} s")

    import matplotlib.pyplot as plt

    plt.rcParams.update({"font.size": 13})
    figure, axis = plt.subplots(figsize=(6.4, 4), constrained_layout=True)
    for (rung, rows), color in zip(responses.items(), ("tab:gray", "tab:blue", "tab:orange")):
        axis.plot([t for t, _ in rows], [math.degrees(q) for _, q in rows], color=color, label=f"twin on {rung}",
                  linestyle=":" if rung.startswith("M2") else "-", linewidth=2.5 if rung.startswith("M2") else 1.5)
    axis.axhline(math.degrees(STEP_RAD), color="0.4", linestyle="--", linewidth=1, label="command: 30 deg")
    axis.set_xlabel("time (s)")
    axis.set_ylabel("angle (deg)")
    axis.set_title("GIM4305-10 on a moteus-c1, from datasheets")
    axis.legend(loc="lower right", fontsize=11)
    axis.grid(alpha=0.3)
    plt.show()
