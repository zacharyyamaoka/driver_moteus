"""
03 · Under like_keras: one servo, top to bottom
================================================

Success ladder D3. The burger, run: like_keras component (generated from robot_models' SERVO contract, no moteus code
in it) -> ``MoteusServoPart`` (the driver's robot_models outside) -> the firmware twin (the board's own position loop)
-> robot_models' ``RigidJointModel`` (the physics). Commanded to 0.5 rad, the board's PID (kp 200, kd 4) overshoots to
about 0.52 rad and settles on 0.500 in about 0.2 s: the overshoot is the firmware's loop on the model's inertia, which a
mock at the driver boundary would never show.

like_keras is a dev dependency of this package only (``--group dev``): it sits above the driver, never under it.
First run 2026-12-10 in a scratch venv (Zach's daily note, "# Robot Models", round 3); this is that script on
robot_models 0.6.0's names (``RigidJointModel``, ``model=``).
"""

import numpy as np
import like_keras as lk
from like_keras.data_recorder import DataRecorder
from robot_components.hardware import part_component
from robot_models.joint_model import RigidJointModel
from robot_msgs.control import ServoCommand

from driver_moteus import MoteusConfig, MoteusPidConfig
from driver_moteus.part import MoteusServoPart

TARGET_RAD = 0.5


class Target(lk.Component):
    """Anything upstream: a planner, a behaviour tree, a person."""

    command = lk.Out(ServoCommand)

    def forward(self):
        return ServoCommand(name=("hinge",), position=np.array([TARGET_RAD]), velocity=np.zeros(1))


class Rows:
    """A data-recorder backend that keeps every row in memory."""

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


def run(seconds: float = 1.0) -> list[tuple[float, object]]:
    """Run the bench ``seconds`` of virtual time; every ``ServoState`` the component read, as (time_s, state)."""

    # 1. physics (robot_models): a rigid joint, J qdd = tau - b qd
    model = RigidJointModel(inertia_kg_m2=0.01, damping_nm_s_rad=0.05)
    # 2. driver (driver_moteus): the firmware twin runs the board's position loop and pushes on the model
    servo = MoteusServoPart("hinge", MoteusConfig(pid=MoteusPidConfig(kp=200.0, ki=0.0, kd=4.0, ilimit=0.0)),
                            model=model)
    # 3. component (like_keras): generated from the SERVO contract
    joint = part_component(servo)

    recorder_rows = Rows()
    with lk.System("bench") as cell:
        target = Target()
        joint(command=target.command)
    deployment = lk.Deployment(cell, realtime=False, recorder=DataRecorder(recorder_rows))
    deployment.place(target, hz=50.0)
    deployment.place(joint, hz=joint.params.hz)
    try:
        deployment.start(until=seconds)
    finally:
        deployment.stop()
        servo.close()
    return [(time_s, state) for topic, state, time_s in recorder_rows.rows if topic.endswith(".read")]


if __name__ == "__main__":
    reads = run()
    for time_s, state in reads[:21:4] + reads[-1:]:
        print(f"t={time_s:4.2f}s  position={state.position[0]:+.3f} rad  velocity={state.velocity[0]:+.3f} rad/s  "
              f"effort={state.effort[0]:+.3f} N.m")
    peak = max(state.position[0] for _, state in reads)
    print(f"peak {peak:.3f} rad, final {reads[-1][1].position[0]:.3f} rad")

    # The read port over the second, in degrees (the data stays SI): the board's loop overshoots and settles.
    import math

    import matplotlib.pyplot as plt

    plt.rcParams.update({"font.size": 13})
    figure, axis = plt.subplots(figsize=(6.4, 4), constrained_layout=True)
    axis.plot([time_s for time_s, _ in reads], [math.degrees(state.position[0]) for _, state in reads],
              color="tab:blue", marker=".", markersize=4, label="read port: position")
    axis.axhline(math.degrees(TARGET_RAD), color="0.4", linestyle="--", linewidth=1,
                 label=f"command: {math.degrees(TARGET_RAD):.1f} deg")
    peak_time, peak_state = max(reads, key=lambda row: row[1].position[0])
    axis.annotate(f"overshoot {math.degrees(peak_state.position[0]):.1f} deg",
                  (peak_time, math.degrees(peak_state.position[0])), xytext=(0.22, 18),
                  arrowprops={"arrowstyle": "->", "color": "0.3"}, fontsize=12)
    axis.set_xlim(0.0, 0.6)
    axis.set_xlabel("time (s)")
    axis.set_ylabel("angle (deg)")
    axis.set_title("like_keras component over the moteus twin")
    axis.legend(loc="lower right", fontsize=11)
    axis.grid(alpha=0.3)
    plt.show()
