---
type: decision
id: "0003"
title: "The twin is a firmware twin with a pure core over data, and its physics is a model plugged in from robot_models"
package: driver_moteus
status: accepted
date: 2026-12-10
decided_by: Zach
supersedes:
superseded_by:
related: ["[[0002-the-twin-s-board-answers-conf-exactly-as]]"]
tags: [decision]
---

# 0003 · The twin is a firmware twin with a pure core over data, and its physics is a model plugged in from robot_models

> **Amended 2026-12-10 (later the same day): plant -> model.** Zach: "a twin copies software, a model approximates
> physics" (robot_models PEP 0008, robot_models 0.6.0 @ `88a7931`). Every "plant" below is now a **model**:
> `driver_moteus.plant` (`Plant`, `RigidJointPlant`) became `driver_moteus.joint_model` (`JointModel`,
> `RigidJointModel`, `default_model`); `FirmwareTwin(plant=)` / `initial_state(plant=)` became `model=`;
> `FirmwareState.plant` / `plant_time_s` became `model` / `model_time_s`; `MoteusServoPart(plant=)` became `model=`.
> No alias was kept: nothing outside this repo imported the old names (grep of /home/bam, 2026-12-10). The plug now
> takes any robot_models `JointModel`: a servo ladder rung's `.joint_model()` (tests/test_steppable_rungs.py) and one
> joint of a shared `MujocoWorld`, stepped on the world's tick contract (tests/test_shared_mujoco_world.py). The
> module is `joint_model.py`, not the package template's `model.py`, because `driver_moteus.model` already holds the
> lifted firmware equations (`step_moteus_controller`). The text below is the record as accepted.

## Context

Driver pass 2 (2026-12-10). Zach, in his chat: "agreed its a firmware twin thats the precise name for this"; of the
physics behind a twin (mock / kinematic / analytical / MuJoCo): "agreed but actually it belongs to robot models not
sim2real"; and "we want to follow like functional programming so really the contract than is just like the data
types that the driver needs to accept and produce?" (yes). Until then the twin was `MoteusServoTwin`, a stateful
class that owned the board, a pure-Python `RigidJointPlant` defined in this package, and the clock.

## Options

- **Keep the stateful twin, rename only.** Lost: the contract stays hidden in a class's mutable fields; a caller (a
  replay, a like_keras component, a planner forking futures) cannot hold or branch a twin's state.
- **Pure core, frozen state, the class as shell** (chosen). Costs a board copy per call (one RAM dict of ~2100 keys;
  the key table, flash and config snapshot are shared because they never change under a board).
- **Plant physics stays in the driver** (it was ~50 lines). Lost: every driver would grow its own physics; Zach put
  models in robot_models.

## Decision

`src/driver_moteus/firmware_twin.py`: `FirmwareState` (frozen: board, plant, present time, plant time, torque, ticks
per step, torque model) and pure `initial_state`, `receive`, `advance_to` / `advance`, `step(state, command, dt) ->
(state, reply)`, `conf_set` / `conf_get` / `stop` / `with_environment`; `FirmwareTwin` (alias `MoteusServoTwin`,
backend `"firmware_twin"`, alias `"twin"`) holds one state and maps its clock and coroutines onto them. The driver
defines one plant protocol (`plant.Plant`: `position_rad`, `velocity_rad_s`, `step(torque_nm, dt_s)`) and implements
no physics: the default is robot_models' `joint_plant.RigidJointPlant` (robot_models `4754c22`), imported lazily so
`import driver_moteus` still needs the standard library alone. The board-side parts (config table, limits, faults,
loops) stay here: they are firmware.

## Consequences

- `tests/test_firmware_twin_core.py`: inputs untouched, same call same answer, and the core equals the shell reply for
  reply; the whole existing suite passed unchanged across the refactor.
- D2 (`replay.py`) runs on the pure core: seven recorded real sessions replay identically.
- A plant in a `FirmwareState` must survive `copy.copy` (a MuJoCo plant implements `__copy__`).
- New physics (MuJoCo joints, the rack twin's identified friction) is robot_models work, not driver work.
