"""
01 · The twin: move, configure, get refused
===========================================

A moteus twin with CAN 11's board config, driven through the same API as a real board: a position move under the
board's own velocity limit, a config key the board refuses, one it accepts, and the fault register reporting a limit.
"""

import asyncio

from driver_moteus import (MoteusCommand, MoteusConfig, MoteusConfigError, MoteusPidConfig, RigidJointModel, Servo,
                           VirtualClock)


async def main():
    clock = VirtualClock()
    config = MoteusConfig(pid=MoteusPidConfig(kp=200.0, ki=0.0, kd=4.0, ilimit=0.0))
    model = RigidJointModel(inertia_kg_m2=0.01, damping_nm_s_rad=0.05)
    servo = Servo(config, 11, backend="twin", clock=clock, model=model)

    move = MoteusCommand.position(0.5, velocity_limit_rad_s=1.0, watchdog_timeout_s=0.5)
    for step in range(100):
        feedback = await servo.cycle(move)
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


asyncio.run(main())
