"""
01 · The twin: move, configure, get refused
===========================================

A moteus twin with CAN 11's board config, driven through the same API as a real board: a position move under the
board's own velocity limit, a config key the board refuses, one it accepts, and the fault register reporting a limit.
"""

import asyncio
import math

import matplotlib.pyplot as plt

from driver_moteus import (MoteusCommand, MoteusConfig, MoteusConfigError, MoteusPidConfig, RigidJointModel, Servo,
                           VirtualClock)


async def main():
    clock = VirtualClock()
    config = MoteusConfig(pid=MoteusPidConfig(kp=200.0, ki=0.0, kd=4.0, ilimit=0.0))
    model = RigidJointModel(inertia_kg_m2=0.01, damping_nm_s_rad=0.05)
    servo = Servo(config, 11, backend="twin", clock=clock, model=model)

    move = MoteusCommand.position(0.5, velocity_limit_rad_s=1.0, watchdog_timeout_s=0.5)
    trace = []  # (time s, position rad, velocity rad/s) for the figure below
    for step in range(100):
        feedback = await servo.cycle(move)
        trace.append((step * 0.01, feedback.position_rad, feedback.velocity_rad_s))
        await clock.sleep(0.01)
        if step % 25 == 0:
            print(f"t={step * 0.01:4.2f} s  position {feedback.position_rad:+.3f} rad  "
                  f"velocity {feedback.velocity_rad_s:+.3f} rad/s  mode {feedback.mode}  fault {feedback.fault}")

    try:
        await servo.conf_set("servo.pid_position.kpp", 50.0)
    except MoteusConfigError as refused:
        print("refused:", refused.reply)

    await servo.conf_set("servo.pwm_rate_hz", 70000)
    print("servo.pwm_rate_hz after setting 70000:", await servo.conf_get("servo.pwm_rate_hz"))

    capped = await servo.cycle(MoteusCommand.position(1.5, maximum_torque_nm=0.2))
    await clock.sleep(0.01)
    capped = await servo.query()
    print(f"torque {capped.torque_nm:+.3f} N.m  fault {capped.fault} (102 = kLimitMaxTorque)")
    return trace


trace = asyncio.run(main())

# %%
# The move, as the board reported it: the trajectory limiter ramps the position at the 1 rad/s velocity limit (57 deg/s)
# and the position loop lands it on the 0.5 rad target (28.6 deg). Angles in degrees; the data stays SI.

plt.rcParams.update({"font.size": 13})
figure, (angle, speed) = plt.subplots(2, 1, figsize=(6.4, 4), sharex=True, constrained_layout=True)
time_s = [t for t, _, _ in trace]
angle.plot(time_s, [math.degrees(position) for _, position, _ in trace], color="tab:blue", label="position")
angle.axhline(math.degrees(0.5), color="0.4", linestyle="--", linewidth=1, label="command")
angle.set_ylabel("angle (deg)")
angle.legend(loc="lower right", fontsize=11)
angle.set_title("Twin move under the board's 1 rad/s limit")
speed.plot(time_s, [math.degrees(velocity) for _, _, velocity in trace], color="tab:orange")
speed.axhline(math.degrees(1.0), color="0.4", linestyle=":", linewidth=1)
speed.set_ylabel("velocity (deg/s)")
speed.set_xlabel("time (s)")
for axis in (angle, speed):
    axis.grid(alpha=0.3)
plt.show()
