# System

<!-- --8<-- [start:diagram] -->
```mermaid
flowchart LR
  part[(robotparts part.py<br/>driver_config)] -.->|MoteusConfig| servo
  caller([caller: hwi, dora node, robot_models Servo]) -->|MoteusCommand, conf_set| servo{{"Servo(config, can_id, backend=)"}}
  servo -->|backend=real| real[MoteusServo<br/>lifted MoteusHardware]
  real -->|moteus SDK 1.0.0, frame budget| board_real[(moteus board on CAN-FD)]
  servo -->|backend=twin| twin[MoteusServoTwin<br/>time model, reply at receipt]
  twin --> board[MoteusBoard<br/>conf table, modes, faults]
  board --> fw[firmware.py<br/>PrepareCommand, UpdateCommand,<br/>PID, torque and current limits]
  twin --> model[model: robot_models JointModel<br/>RigidJointModel, a servo rung, a MuJoCo joint]
  servo -->|MoteusFeedback| caller
  node[dora_node.Service] --> servo
  gateway[gateway + moteus-net CLI] <-->|moteus-net/1 JSON| node
```
<!-- --8<-- [end:diagram] -->

## The parts

| Part | Job | Code |
|---|---|---|
| Base driver | one API, two backends; `Servo(backend=)` | `src/driver_moteus/driver.py`, `firmware_twin.py`, `hardware.py` |
| Board twin | what runs on the board: config table, mode machine, fault register, position loop | `board.py`, `firmware.py`, `conf_table.py`, `data/` |
| Model | the joint the twin drives (physics, robot_models') | `joint_model.py` |
| Config | this driver's config type | `config.py` |
| Guarded write | backup, read back, roll back, flash rules | `configwrite.py` |
| dora wrapper | Service (no dora) + thin loop, protocol, gateway, CLI | `dora_node.py`, `protocol.py`, `gateway.py`, `cli.py` |
| robot_models outside | the Servo contract over the twin | `part.py` |
