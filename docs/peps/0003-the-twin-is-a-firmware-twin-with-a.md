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

> **Current state (2026-12-10, robot_models 0.7.0 @ `85069a7`, mujoco 4.1.0).** The plug is `model=`:
> `FirmwareTwin(model=...)`, `initial_state(model=...)`, `MoteusServoPart(name, config, model=...)`, and the state
> holds `FirmwareState.model` / `model_time_s`. (`scene=` is the camera drivers' plug; a servo has none.) The model
> is any robot_models `JointModel`: `robot_models.joint_model.RigidJointModel` (the default), a servo ladder rung's
> `.joint_model()`, or one joint of a shared `robot_models.mujoco_world.MujocoWorld` (`world.joint(name)`); the
> robot_models 0.6.0 refusal of hinges on mujoco >= 3.17 is gone, so mujoco is no longer pinned here. A part's reset
> restores its own joint in place through robot_models' reset contract (`snapshot_joint` / `restore_joint`) and keeps
> the very model object handed in (`tests/test_shared_mujoco_world.py`). Two parts on one world run as like_keras
> components of one `PartTree` in lockstep (`examples/plot_04_like_keras_arm.py`, `tests/test_d3_like_keras_arm.py`).
> Frame times on this machine (2026-12-10, 24 cores, load average 46-53 from other work, two runs each): one twin on a
> `RigidJointModel`, one 10 ms cycle (300 board ticks) per frame, 2.8-3.5 ms CPU and 2.8-6.0 ms wall; two parts on the
> MuJoCo arm, one 1 ms arm tick (2 x 30 board ticks) per frame, 3.0-4.2 ms CPU and 3.0-6.8 ms wall; the same through
> like_keras's `PartTree`, 3.0-4.1 ms CPU and 3.0-7.8 ms wall (the component layer adds no measurable CPU). The two
> amendments below are dated history.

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
