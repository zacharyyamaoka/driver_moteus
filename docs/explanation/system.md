# System

<!-- --8<-- [start:diagram] -->
```mermaid
flowchart TB
  caller([your code, like_keras, RobotDx]) -->|"SERVO, the OUTSIDE contract<br/>ServoCommand / ServoState / ServoSettings"| servopart["MoteusServoPart / Servo(config, can_id, backend=)"]
  part[(robotparts part.py<br/>driver_config)] -.->|MoteusConfig| servopart
  servopart -->|backend=real| real[RealMoteusServoPart / MoteusServo<br/>caps, clamp before the wire, guard transport]
  real -->|moteus SDK 1.0.0, frame budget| board_real[(moteus board on CAN-FD)]
  servopart -->|backend=firmware_twin| twin["FirmwareTwin: a copy of the board's SOFTWARE<br/>MoteusBoard (conf table, modes, faults) + firmware.py (PID, limits)"]
  twin -->|"JOINT_MODEL, the INNER contract (robot_models PEP 0011)<br/>JointCommand(mode=effort) / JointState / JointModelSettings / reset"| joint["twin.joint: joint_model_part(model)"]
  joint --> model["the physics MODEL (robot_models)<br/>RigidJointModel | a servo rung | a MuJoCo joint"]
  node[dora_node.Service] --> servopart
  gateway[gateway + moteus-net CLI] <-->|moteus-net/1 JSON| node
```

Two contracts, one level apart (Zach, 2026-12-10: "just like there is the contract between the outside world and the
model there is a contract between the driver and the physics model. That allows us to just switch in and out the model
and the driver doesn't care"). Above the driver, `SERVO` lets a caller swap the real board for the twin; below the
twin, `JOINT_MODEL` lets the twin swap its physics: `FirmwareTwin(model=...)` takes a rigid joint, a servo ladder rung
or a joint of a shared MuJoCo world and wraps it with robot_models' `joint_model_part`. The twin's hot loop pushes it
through the contract's fast path (`twin.joint.step(torque, twin.joint.period_s)`, exactly one effort command); a
recorder or viewer reads `twin.joint.read()` (a robot_msgs `JointState`).
<!-- --8<-- [end:diagram] -->

## The parts

| Part | Job | Code |
|---|---|---|
| Base driver | one API, two backends; `Servo(backend=)` | `src/driver_moteus/driver.py`, `firmware_twin.py`, `hardware.py` |
| Board twin | what runs on the board: config table, mode machine, fault register, position loop | `board.py`, `firmware.py`, `conf_table.py`, `data/` |
| Model | the joint the twin drives (physics, robot_models'), behind the `JOINT_MODEL` inner contract | `joint_model.py` (`inner_joint`) |
| Config | this driver's config type | `config.py` |
| Guarded write | backup, read back, roll back, flash rules | `configwrite.py` |
| dora wrapper | Service (no dora) + thin loop, protocol, gateway, CLI | `dora_node.py`, `protocol.py`, `gateway.py`, `cli.py` |
| robot_models outside | the Servo contract over the twin | `part.py` |
