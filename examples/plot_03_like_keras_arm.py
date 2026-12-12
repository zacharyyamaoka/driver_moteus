"""
04 · Under like_keras: a whole arm, two servos on one world
===========================================================

Success ladder D3 for an arm. Two ``MoteusServoPart`` s (the driver's robot_models outside, each over its own firmware
twin) drive the shoulder and the elbow of ONE robot_models ``MujocoWorld``, and like_keras wraps them as the two
components of ONE part tree (``robot_components.hardware.hardware``: ``hw.shoulder``, ``hw.elbow``). A planner commands both
joints only through the components' ``command`` ports:

- for the first 0.3 s the shoulder goes to 0.5 rad and the elbow gets ``stop`` (its board puts out zero torque), yet the
  elbow swings backwards: the shoulder's torque reaches the forearm through the arm's inertia, in the shared world;
- then the planner holds the elbow at 0 and the elbow's own board brings it back.

The arm lies in a horizontal plane, so gravity does no work; only the links' inertia couples the joints. The world steps
when both joints have staged once (robot_models' tick contract, ``TickError`` otherwise), so both components sit in one
like_keras group and tick in lockstep. like_keras is a dev dependency of this package only (``--group dev``).
"""

from __future__ import annotations

import dataclasses
import logging
import math

import numpy as np
import like_keras as lk
from robot_components import hardware as lkp
from like_keras.data_recorder import DataRecorder
from robot_models.mujoco_world import MujocoWorld
from robot_msgs.control import ServoCommand, ServoState

from driver_moteus import MoteusConfig, MoteusPidConfig
from driver_moteus.part import MoteusServoPart

SHOULDER_TARGET_RAD = 0.5
ELBOW_HELD_FROM_S = 0.3  # the elbow is stopped (zero torque) until then, then held at 0 rad
# WHY kd 20, not the single hinge's 4: the arm's shoulder carries both links (~0.14 kg.m^2), and at kd 4 the two boards,
# each saturating at its 2.9 N.m limit, keep trading the swing back and forth past 2 s; kd 20 settles both inside 1 s.
PID = MoteusPidConfig(kp=200.0, ki=0.0, kd=20.0, ilimit=0.0)
# WHY 30: 30 control ticks of the board's 30 kHz loop = 1 ms, the world's timestep (one physics step per world tick).
TICKS_PER_STEP = 30

# The arm (as tests/data/two_joint_arm.xml): a shoulder on the world and an elbow on the upper arm, both about z.
ARM_XML = """
<mujoco model="two_joint_arm">
  <option timestep="0.001" integrator="implicitfast"/>
  <worldbody>
    <body name="upper_arm">
      <joint name="shoulder" type="hinge" axis="0 0 1"/>
      <geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.02" mass="1.0"/>
      <body name="forearm" pos="0.3 0 0">
        <joint name="elbow" type="hinge" axis="0 0 1"/>
        <geom type="capsule" fromto="0 0 0 0.25 0 0" size="0.02" mass="0.6"/>
      </body>
    </body>
  </worldbody>
</mujoco>
"""


# ---------------------------------------------------------------------------------------------------- the description


@dataclasses.dataclass(frozen=True)
class Component:
    """The fields of a description component that robot_components.hardware.hardware reads."""

    id: str
    type: str
    parent: str | None
    binds: dict = dataclasses.field(default_factory=dict)


@dataclasses.dataclass(frozen=True)
class Description:
    name: str
    components: tuple


ARM = Description("two_joint_arm", (
    Component("arm", "arm", None),
    Component("shoulder_servo", "integrated_servo", "arm", {"joint": "shoulder"}),
    Component("elbow_servo", "integrated_servo", "arm", {"joint": "elbow"}),
))


# ---------------------------------------------------------------------------------------------------- the script


class Planner(lk.Component):
    """Anything upstream: sends the shoulder to its target; stops the elbow, then holds it at 0."""

    shoulder_command = lk.Out(ServoCommand)
    elbow_command = lk.Out(ServoCommand)

    def forward(self):
        shoulder = ServoCommand(name=("shoulder",), position=np.array([SHOULDER_TARGET_RAD]), velocity=np.zeros(1))
        if self.now() < ELBOW_HELD_FROM_S:
            elbow = ServoCommand(name=("elbow",), position=np.array([0.0]), mode=("stop",))
        else:
            elbow = ServoCommand(name=("elbow",), position=np.array([0.0]), velocity=np.zeros(1))
        return shoulder, elbow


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


class Said(logging.Handler):
    """Every log line the components say (a part component logs a refused call, a TickError among them)."""

    def __init__(self):
        super().__init__(logging.DEBUG)
        self.lines = []

    def emit(self, record):
        self.lines.append(record.getMessage())


@dataclasses.dataclass(frozen=True)
class Sample:
    time_s: float
    position_rad: float
    velocity_rad_s: float
    effort_nm: float  # the board's output torque


@dataclasses.dataclass
class Run:
    tree: lkp.PartTree
    world: MujocoWorld
    shoulder: list[Sample]
    elbow: list[Sample]
    logs: list[str]


def sample(state: ServoState, time_s: float) -> Sample:
    return Sample(time_s, float(state.position[0]), float(state.velocity[0]), float(state.effort[0]))


def run(seconds: float = 1.0, *, realtime: bool = False) -> Run:
    """Run the arm ``seconds`` (virtual time unless ``realtime``); what both components read, and what they logged."""

    # 1. physics (robot_models): one world for the whole arm
    world = MujocoWorld.from_xml(ARM_XML)
    # 2. driver (driver_moteus): one part per joint, each running the board's loop on its joint of that world
    parts = {f"{joint}_servo": MoteusServoPart(joint, MoteusConfig(pid=PID), can_id=can_id, period_s=world.timestep_s,
                                               model=world.joint(joint), ticks_per_step=TICKS_PER_STEP)
             for can_id, joint in ((1, "shoulder"), (2, "elbow"))}
    # 3. components (like_keras): the part tree the description implies, hw.shoulder and hw.elbow
    hw = lkp.hardware(ARM, parts)

    rows, said = Rows(), Said()
    logging.getLogger().addHandler(said)
    with lk.System("arm_bench") as cell:
        planner = Planner()
        hw.shoulder(command=planner.shoulder_command)
        hw.elbow(command=planner.elbow_command)
    deployment = lk.Deployment(cell, realtime=realtime, recorder=DataRecorder(rows))
    deployment.place(planner, hz=100.0)
    # WHY one group for the whole arm, not robot_components.hardware.place_parts (a group per part): the world steps when both
    # joints have staged once and refuses a second stage in the same tick. One group steps the two parts back to back
    # on one thread; with a group per part on a realtime deployment, each on its own thread, the shoulder staged twice
    # in one world tick 10 times in 0.5 s (TickError in its log; 2026-12-10, load average ~50).
    deployment.place(hw, hz=1.0 / world.timestep_s)
    try:
        deployment.start(until=seconds)
    finally:
        deployment.stop()
        lkp.close_parts(hw)
        logging.getLogger().removeHandler(said)

    reads = {"shoulder": [], "elbow": []}
    for topic, value, time_s in rows.rows:
        for joint in reads:
            if topic.endswith(f"{joint}.read") and isinstance(value, ServoState):
                reads[joint].append(sample(value, time_s))
    return Run(hw, world, reads["shoulder"], reads["elbow"], said.lines)


if __name__ == "__main__":
    import matplotlib.pyplot as plt

    arm = run()
    print(f"{len(arm.shoulder)} arm ticks, world time {arm.world.time_s:.3f} s, log lines {len(arm.logs)}")
    for joint, samples in (("shoulder", arm.shoulder), ("elbow", arm.elbow)):
        farthest = min if joint == "elbow" else max  # the elbow swings backwards, the shoulder forwards
        swing = farthest(samples, key=lambda sample: sample.position_rad)
        print(f"{joint:8s} extreme {math.degrees(swing.position_rad):+6.1f} deg at {swing.time_s:.3f} s, "
              f"final {math.degrees(samples[-1].position_rad):+6.2f} deg")

    # WHY degrees on the plot, SI in the data (Zach, 2026-11-11): angles shown to people are in degrees.
    plt.rcParams.update({"font.size": 13})
    figure, (angles, torques) = plt.subplots(2, 1, figsize=(6.4, 4), sharex=True, constrained_layout=True)
    for joint, samples, colour in (("shoulder", arm.shoulder, "tab:blue"), ("elbow", arm.elbow, "tab:orange")):
        time_s = [sample.time_s for sample in samples]
        angles.plot(time_s, [math.degrees(sample.position_rad) for sample in samples], color=colour, label=joint)
        torques.plot(time_s, [sample.effort_nm for sample in samples], color=colour, label=joint)
    for axis in (angles, torques):
        axis.axvspan(0.0, ELBOW_HELD_FROM_S, color="0.9", zorder=0)
        axis.grid(alpha=0.3)
    angles.axhline(math.degrees(SHOULDER_TARGET_RAD), color="tab:blue", linestyle="--", linewidth=1)
    angles.text(0.01, 0.06, "elbow stopped: 0 N·m", transform=angles.transAxes, fontsize=11, color="0.35")
    angles.set_ylabel("angle (deg)")
    angles.legend(loc="center right", fontsize=11)
    torques.set_ylabel("torque (N·m)")
    torques.set_xlabel("time (s)")
    angles.set_title("Shoulder torque swings the stopped elbow")
    plt.show()
