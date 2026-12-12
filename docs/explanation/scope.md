# Scope

What this package does, and what it leaves to others. Moved here from the README (Zach, 2026-12-11: "really slim it
down... most of the stuff should be in the documentation"). The docs home includes the marked
section.

The moteus driver package (robotparts PEP 0008): the real board through mjbots' moteus SDK and a **firmware twin** that copies what runs on the board (the config key table and its answers, position loop, limits, faults) behind one API. The joint the twin pushes on is a **model** plugged in from robot_models ("a twin copies software, a model approximates physics").

<!-- --8<-- [start:scope] -->
**The burger: two contracts, one level apart** (Zach, 2026-12-10: "just like there is the contract between the outside
world and the model there is a contract between the driver and the physics model"):

```mermaid
flowchart TB
  caller([your code, like_keras, RobotDx]) -->|"SERVO: the OUTSIDE contract<br/>ServoCommand / ServoState / ServoSettings"| driver["driver_moteus: MoteusServoPart(backend=)"]
  driver -->|real| board[(the real moteus board)]
  driver -->|firmware_twin| twin["FirmwareTwin: a copy of the board's software<br/>conf table, modes, faults, position loop"]
  twin -->|"JOINT_MODEL: the INNER contract (robot_models PEP 0011)<br/>JointCommand(effort) / JointState / JointPhysics / reset"| model["the physics model (robot_models)<br/>RigidJointModel | a servo rung | a MuJoCo joint<br/>| a stepped callable | a FreeRunning model"]
```

Swap the board for the twin above the driver, swap the physics below the twin: `FirmwareTwin(model=...)` takes any
robot_models joint model and pushes it through `JOINT_MODEL` (`twin.joint`, robot_models' `joint_model_part`); the
twin's code does not change. Its hot loop takes the contract's fast path, `twin.joint.step(torque, twin.joint.period_s)`,
the same tick as one `JointCommand(mode="effort")` without the message.
A model given as robot_models' `joint_model` signature (PEP 0013) plugs in the same way: a stepped callable
(`model(JointCommand, dt_s=...) -> JointState`: a `SteppedRigidJoint`, a plain function) is called once per physics
step, and a `FreeRunning` model runs on its own clock while the twin writes the command and reads the latest state
(`joint_model.SignatureJoint`, over robot_models' `InnerModel.of`).

**In scope:**

- One moteus board (r4.11, c1, n1) behind one API: the real board through mjbots' `moteus` SDK (pinned, never
  copied), or the firmware twin (`FirmwareTwin`, backend `"firmware_twin"`; `"twin"` still accepted) that copies
  what runs on the board: its config table (`conf get/set` answered as the board does), position loop, trajectory
  limiter, position bounds, current and torque limits, watchdog and fault codes. Its core is pure functions over a
  frozen `FirmwareState` (`firmware_twin.step(state, command, dt) -> (state, reply)`); the class is a thin shell.
- The contract as data: robot_msgs `ServoCommand` / `ServoState` / `ServoSettings` <-> the board's types
  (`driver_moteus.messages`), and passive discovery (`MATCHES`, `discover()`: robot_msgs `DeviceAddress`).
- The RobotDx plugin (`python -m driver_moteus.diagnostics`), with "open tview" behind the port-free gate.
- `MoteusConfig`, this driver's config type (robotparts PEP 0008 §4).
- The dora wrapper per robotparts `docs/drivers.md`: a `Service` with no dora in it, `dora_node.py`, `protocol.py`
  (`moteus-net/1`), a gateway and the `moteus-net` CLI.
- robot_models' `Servo` outside over the twin (`driver_moteus.part`, extra `robot-models`), judged by robot_models'
  shared driver rulers (`tests/test_driver_rulers.py`, one `DriverSpec`).
- The twin over any robot_models joint model: the rigid joint, a servo ladder rung (`tests/test_steppable_rungs.py`),
  or one joint of a shared MuJoCo world driven by several twins, or several `MoteusServoPart`s, in lockstep
  (`tests/test_shared_mujoco_world.py`, extra `sim`), every one behind robot_models' inner `JOINT_MODEL` contract
  (`tests/test_inner_seam.py`). A part's reset puts back only its own joint, in place, through that contract's
  `reset` utility (`twin.joint.run("reset")`, robot_models 0.8); it never copies the model.

**Out of scope, and where to look instead:**

- Physics: the model is a plug, `FirmwareTwin(model=...)` (`position_rad`, `velocity_rad_s`, `step(torque_nm, dt_s)`:
  robot_models' `JointModel`, put behind robot_models' `JOINT_MODEL` contract); the default rigid joint is robot_models' (`robot_models.joint_model.RigidJointModel`),
  a servo ladder rung plugs in as `rung.joint_model()`, one joint of a shared MuJoCo world as `world.joint(name)` (the
  `sim` extra), and richer models (bam_ws `bam_rack_twin`'s identified
  twins) belong there too.
- Bus ownership and locks: the hardware interface that owns the CAN adapter (sim2real `hwi`, bam_ws rack tools).
- Firmware updates: the `update-moteus-firmware` skill.
- The part's datasheet and its `driver_config()`: robotparts.
<!-- --8<-- [end:scope] -->
