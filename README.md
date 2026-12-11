# driver-moteus

<!-- WHY this README is light (Zach, 2026-12-10): it is the repo's map of content — what it is, how to start, where
everything else lives. Its links go to the published docs pages, so they work on GitHub and on the docs home
alike. The depth lives in docs/ (single source of truth); the docs home includes the marked sections
below verbatim (pymdownx.snippets), so they are written once. Headings are the package standard: keep them. -->

<!-- --8<-- [start:overview] -->
**moteus servo commands + config in → board feedback out, on a real board or its firmware twin, one API**

The moteus driver package (robotparts PEP 0008): the real board through mjbots' moteus SDK and a **firmware twin** that copies what runs on the board (the config key table and its answers, position loop, limits, faults) behind one API. The joint the twin pushes on is a **model** plugged in from robot_models ("a twin copies software, a model approximates physics").

📖 **[Docs](https://zacharyyamaoka.github.io/driver_moteus/)** · [Gallery](https://zacharyyamaoka.github.io/driver_moteus/gallery/) · [Contract](https://zacharyyamaoka.github.io/driver_moteus/explanation/contract/) · [Decisions](https://zacharyyamaoka.github.io/driver_moteus/peps/)
<!-- --8<-- [end:overview] -->

## Install

<!-- --8<-- [start:install] -->
```bash
pip install "driver-moteus @ git+https://github.com/zacharyyamaoka/driver-moteus"
```
The same wheel includes the pilot C1 simulation application. Run `python -m bam_pilot_cell_acceptance gate C1`
in the existing pilot environment to measure all devices and exercise the five fault controls.
The historical command `python -m driver_moteus.pilot_cell_acceptance gate C1` uses the same implementation.
[Recorder and pilot environment](https://github.com/zacharyyamaoka/driver_moteus/blob/bcbe51c2b099e4b40ef719197b2d0e2d9a3c073f/tools/record_pilot_cell_acceptance.py) · [Application boundary](https://github.com/zacharyyamaoka/driver_moteus/blob/bcbe51c2b099e4b40ef719197b2d0e2d9a3c073f/docs/peps/0004-keep-the-pilot-cell-acceptance-application-above-the.md)
<!-- --8<-- [end:install] -->

## Quick start

<!-- --8<-- [start:quickstart] -->
On the firmware twin (no hardware; a virtual clock, so it runs faster than real time):

```python
import asyncio

from driver_moteus import MoteusCommand, MoteusConfig, MoteusConfigError, MoteusPidConfig, Servo, VirtualClock


async def main():
    clock = VirtualClock()
    config = MoteusConfig(pid=MoteusPidConfig(kp=200.0, ki=0.0, kd=4.0, ilimit=0.0))
    servo = Servo(config, 11, backend="firmware_twin", clock=clock)

    for _ in range(100):
        feedback = await servo.cycle(MoteusCommand.position(0.5, velocity_limit_rad_s=1.0))
        await clock.sleep(0.01)
    print(f"position {feedback.position_rad:.3f} rad, mode {feedback.mode}, fault {feedback.fault}")

    try:
        await servo.conf_set("servo.pid_position.kpp", 50.0)
    except MoteusConfigError as refused:
        print("refused:", refused.reply)

    await servo.conf_set("servo.pwm_rate_hz", 70000)
    print("servo.pwm_rate_hz:", await servo.conf_get("servo.pwm_rate_hz"))


asyncio.run(main())
```

```text
position 0.500 rad, mode 10, fault 0
refused: ERR error setting
servo.pwm_rate_hz: 15000.0
```

The same lines drive a real board with `backend="real"` and `MoteusConfig(fdcanusb="<adapter serial>")`.
A longer walk-through, with the fault register: [`examples/plot_01_twin_quickstart.py`](https://github.com/zacharyyamaoka/driver_moteus/blob/main/examples/plot_01_twin_quickstart.py).
<!-- --8<-- [end:quickstart] -->

## Scope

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

## API

Every part has the same four things (Zach, 2026-12-10: "each thing will have a state, and configuration, and logs and
utilities"). For moteus, on both backends unless marked:

### State

- `await servo.cycle(MoteusCommand)` / `query()` / `stop()` -> `MoteusFeedback` (position, velocity, torque, mode,
  fault, voltage, temperature): the board's registers at receipt.
- As robot_msgs: `messages.to_servo_state(name, feedback)`; commands in with `messages.to_moteus_command`.
- Firmware twin only, as data: `firmware_twin.initial_state(...)`, `step(state, command, dt) -> (state, reply)`.

### Configuration

- `conf_get(key)`, `conf_set(key, value)` (RAM), `conf_write()` (flash; refused on the twin), `apply_config()`
  (this driver's `MoteusConfig`), `configure_pid(...)`; the twin answers with the board's own `OK` / `ERR` lines and
  clamps (`firmware_twin.conf_set(state, key, value)` as a pure function).
- Guarded writes with backup and roll back: `driver_moteus.configwrite`. As robot_msgs: `messages.servo_settings`.

### Logs

- The fault register on every feedback (codes in `firmware.py`, `safety.py`).
- Config-write records (`configwrite`: the full dump before, what changed) and recorded `conf` sessions
  (`python -m driver_moteus.replay record`, JSONL), both replayable on the twin.
- RobotDx records (`diagnostics-record/0` JSON lines) from the plugin.

### Utilities

- `discover()` / `MATCHES`: which adapters are plugged in (passive, sysfs only).
- RobotDx plugin `python -m driver_moteus.diagnostics` (`describe | diagnose | act`): identity, firmware vs latest,
  config, CAN status, reply loss; actions incl. **open tview** (`open_console`), run only when no other process holds
  the adapter (`port_free`).
- `python -m driver_moteus.replay replay <recordings>`: the D2 check.

## Success ladder

Each rung's oracle is never this package's own code.

| Rung | What | Oracle | Status |
|---|---|---|---|
| D0 | [`examples/00_vendor_only.py`](examples/00_vendor_only.py): mjbots' `moteus` SDK alone, no wrapping | the board | written, not run on hardware |
| D1 | our driver: robot_msgs <-> the board's types and back (`messages`); real `conf_get` == the vendor tool | `moteus_tool --dump-config`; the round trip | round trip green on the twin (`tests/test_messages.py`); real half written, gated on `DRIVER_MOTEUS_REAL=1`, not run on hardware (`tests/test_d1_vendor_tool.py`) |
| D2 | firmware twin replays a recorded real `conf` session: every accept / reject / clamp identical (physics not compared) | the board's recorded replies | **green on 7 real sessions** (the rack's guarded writes, 2026-11-15/16, CAN 11/12/13/15; 33 steps, accepts only), run since 2026-12-10 through robot_models' shared `DriverRulers` (`tests/test_driver_rulers.py`: conformance on the twin, the replay, a doctored recording held red, a twin whose board ignores commands held red); refusal/clamp lines covered by the harness tests; recorder ready (`python -m driver_moteus.replay record`), no session with a refusal recorded yet; the sessions live on /archive, so off this machine the replay ruler skips |
| D3 | like_keras component over this driver (robotparts PEP 0010) | the run proved before the test (2026-12-10): overshoot to 0.521 rad at 80 ms, settled on 0.500 by 0.2 s | **green on the firmware twin**: [`examples/plot_03_like_keras_component.py`](examples/plot_03_like_keras_component.py) (`part_component(MoteusServoPart)` on `RigidJointModel`, 0.5 rad) reproduces it (`tests/test_d3_like_keras.py`); like_keras builds the component from `SERVO`, the servo runtime ships no component class and never imports like_keras (dev group only); **a whole arm green on the twin**: [`examples/plot_04_like_keras_arm.py`](examples/plot_04_like_keras_arm.py), two `MoteusServoPart`s on one shared MuJoCo arm (shoulder + elbow, robot_models 0.7.0, mujoco 4.1.0) as the two like_keras components of one `PartTree` (`robot_components.hardware.hardware`), commanded only through their ports: the elbow stopped at 0 N.m swings to -79 deg under the shoulder's torque, then is held back to 0; 1000 ticks step the world 999 times with no `TickError`, on virtual time and on a realtime deployment (`tests/test_d3_like_keras_arm.py`; a group per part on a realtime deployment does raise it); one part's reset restores only its joint, in place, the same model object, robot_models' conformance `check_reset` green on that part (`tests/test_shared_mujoco_world.py`); not run on hardware |
| D2.5 | the inner seam: the firmware twin pushes its physics model only through robot_models' `JOINT_MODEL` contract (robot_models PEP 0011), so the model swaps with one argument | robot_models' own `JOINT_MODEL` part and conformance suite: the efforts the twin read back across the seam, replayed as `JointCommand` messages on a fresh part over a fresh model, land on the twin's trajectory float for float | **green on the twin** (2026-12-10, robot_models 0.8.1 @ `934a046`): rigid, the M2 servo rung and a shared MuJoCo arm's joints behind `twin.joint` (`tests/test_inner_seam.py`); the shared rulers' inner conformance on the joint as the twin builds it, and a deaf model held red (`tests/test_driver_rulers.py`, `DriverSpec(inner=)`); hot loop on the contract's fast path; measured in `tools/bench_twin_inner_seam.py` |
| D2.6 | the twin pushes on a model given as the `joint_model` signature (robot_models PEP 0013): stepped (`model(JointCommand, dt_s=)`) or free-running (`write` / `read`) | the same twin over robot_models' float `RigidJointModel` with the same `JointPhysics` | **green on the twin** (2026-12-10, robot_models 0.9.0 @ `241e248`, robot_msgs 0.34.0 @ `c55e861`): a `SteppedRigidJoint` lands on the float model's trajectory float for float over 60 cycles; a plain function reaches 0.5 rad within 2 mrad; a `FreeRunning` model on its own clock reaches it within 5 mrad, ticking once per its own `dt_s`; a fork steps a deep copy of a stepped model; `MoteusServoPart` reset runs the model's own reset; no `DeprecationWarning` from the twin (`tests/test_signature_models.py`). Cost (2026-12-10, loaded machine, 2 runs): 34-37 us CPU per physics step stepped, 31-39 us free-running, 26-30 us on the float part's fast path (one `JointCommand` built per step) |
| D4 | RobotDx: plug it in and every tab fills (State, Config, Log, Utilities, Command) | io-diagnostics' host | plugin lifted and passing its 72 tests; a passive host run on a scratch toml matched both rack adapters; io-diagnostics plugins.d runs it live since ba04407 (a passive diagnose found adapter 12038DC8); device reads not yet through like_keras; Command tab not built |

## Run the tests

```bash
env -u VIRTUAL_ENV /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- uv run --project /home/bam/driver_moteus --group dev pytest -q /home/bam/driver_moteus/tests
```

The real-board halves (`tests/test_conformance.py`, `tests/test_d1_vendor_tool.py`) are skipped unless `DRIVER_MOTEUS_REAL=1` (see their docstrings).
Where the lifted code came from: [`docs/provenance.md`](docs/provenance.md).


## Docs

<!-- --8<-- [start:docs-map] -->
| | |
|---|---|
| [Tutorial](https://zacharyyamaoka.github.io/driver_moteus/tutorial/) | learn it by doing, simple → complex (the gallery, in order) |
| [How-to](https://zacharyyamaoka.github.io/driver_moteus/how-to/) | recipes for one goal each |
| [Reference](https://zacharyyamaoka.github.io/driver_moteus/reference/) | the API, generated from the code |
| [Explanation](https://zacharyyamaoka.github.io/driver_moteus/explanation/) | why: the [contract](https://zacharyyamaoka.github.io/driver_moteus/explanation/contract/), the [decisions](https://zacharyyamaoka.github.io/driver_moteus/peps/) |
<!-- --8<-- [end:docs-map] -->

## Decisions

One record per real decision, in [`docs/peps/`](docs/peps/) (newest first; all of them on the
[docs site](https://zacharyyamaoka.github.io/driver_moteus/peps/)).

<!-- package-graph:decisions — generated from docs/peps frontmatter by tools/package_graph.py -->
- [0004 · Keep the pilot cell acceptance application above the servo driver](docs/peps/0004-keep-the-pilot-cell-acceptance-application-above-the.md) — proposed, 2026-12-11
- [0003 · The twin is a firmware twin with a pure core over data, and its physics is a model plugged in from robot_models](docs/peps/0003-the-twin-is-a-firmware-twin-with-a.md) — accepted, 2026-12-10
- [0002 · The twin's board answers conf exactly as the firmware does, and board limits stay off unless a command asks](docs/peps/0002-the-twin-s-board-answers-conf-exactly-as.md) — accepted, 2026-12-10
<!-- /package-graph:decisions -->

## Built on

<!-- --8<-- [start:built-on] -->
<!-- package-graph:built-on — generated from package.toml by tools/package_graph.py; edit package.toml -->
| Part | Kind | Used for |
|---|---|---|
| [moteus](https://github.com/mjbots/moteus) | stock | talking to a real board (the vendor SDK, pinned at 1.0.0); the twin ports its firmware e158ce7 |
| [robot-models-lib](https://github.com/zacharyyamaoka/robot_models) | ours | the firmware twin's models (joint_model, the servo rungs, the shared MuJoCo world, a stepped or free-running joint_model signature) behind the inner JOINT_MODEL contract, the Servo outside, its conformance suite and the shared driver rulers |
| [robot-msgs](https://github.com/zacharyyamaoka/robot_msgs) | ours | the contract's data types: ServoCommand / ServoState / ServoSettings, DeviceAddress for discovery, JointPhysics for the joint model |
<!-- /package-graph:built-on -->
<!-- --8<-- [end:built-on] -->

## Used by

<!-- --8<-- [start:used-by] -->
<!-- package-graph:used-by — generated from the other packages' built_on by tools/package_graph.py; never hand-edit -->
_No package under the scanned roots lists this one in its `built_on` yet._
<!-- /package-graph:used-by -->
<!-- --8<-- [end:used-by] -->

## License

MIT
