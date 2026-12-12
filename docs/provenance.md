# Provenance

Where every lifted file came from, what changed after the lift, and which real-board data and firmware source the
twin is built on. The bam_ws originals were not edited; switching bam_ws callers to this package is a later step.

> **Current state (2026-12-10).** The twin's physics is a **model** from robot_models 0.7.0 (`85069a7`): the plug is
> `FirmwareTwin(model=)` / `initial_state(model=)` / `MoteusServoPart(model=)`, taking any robot_models `JointModel`
> (`RigidJointModel` by default, a servo rung's `.joint_model()`, or a joint of a shared `MujocoWorld`, mujoco 4.1.0,
> no longer pinned). A part's reset restores its joint in place (`snapshot_joint` / `restore_joint`). Measured frame
> times and the rest of the current picture: [PEP 0003](peps/0003-the-twin-is-a-firmware-twin-with-a.md)'s "Current
> state" note.
>
> **This page is dated history, so its names stay as they were at each lift.** Read "plant" below as "model"
> (renamed 2026-12-10, robot_models 0.6.0 @ `88a7931`, PEP 0008): `driver_moteus.plant` / `RigidJointPlant` /
> robot_models `joint_plant` are now `driver_moteus.joint_model` / `RigidJointModel` / robot_models `joint_model`, and
> `FirmwareTwin(plant=)` is `FirmwareTwin(model=)`.

bam_ws checkout: `/home/bam/bam_ws`, HEAD `0ef98e96334974af52d77eac6d4fa386dd4d5134` (2026-12-10). Every lifted file
was clean in that tree (no local changes); the sha beside each file is its last commit.

## Lifted source

| Here | From (bam_ws) | Last commit | After the lift |
|---|---|---|---|
| `src/driver_moteus/hardware.py` | `src/core/mdp/agent/actuators/moteus_servo/src/moteus_servo/hardware.py` | `dc3479ec4` | renamed module; added `MoteusConfigError`, `render_config_value`, `conf_get` / `conf_set` / `conf_write`; `command_to_python_kwargs` sends the board's limits only when a command asks (default unchanged) |
| `src/driver_moteus/types.py` | `…/moteus_servo/types.py` | `76fc593cc` | `MoteusCommand` gains `velocity_limit_rad_s`, `accel_limit_rad_s2`, `firmware_limits` (default off); the 19-value checkpoint refuses a command that uses them |
| `src/driver_moteus/model.py` | `…/moteus_servo/model.py` | `76fc593cc` | renamed only (the reference the board's port is held to) |
| `src/driver_moteus/safety.py` | `…/moteus_servo/safety.py` | `3d1c13554` | renamed only |
| `src/driver_moteus/fdcanusb_path.py` | `…/moteus_servo/fdcanusb_path.py` | `e0f519c8d` | renamed only |
| `src/driver_moteus/frame_budget.py` | `…/moteus_servo/frame_budget.py` | `dc3479ec4` | renamed only |
| `src/driver_moteus/actuator_model.py` | `…/moteus_servo/actuator_model.py` | `23c99085a` | renamed only |
| `src/driver_moteus/twin.py` | `src/core/mdp/env/bam_sim/bam_sim/twin_hardware.py` (`MoteusTwinHardware`) | `9f5697fdd` | the time model, reply-at-receipt semantics and async surface kept; its plant/controller seam (`MjcfEngine` + `MoteusMjcfAdapter`, MuJoCo) replaced by `MoteusBoard` + any plant; config through the board's table; renamed `MoteusServoTwin` |
| `src/driver_moteus/configwrite.py` | `src/dev/bam_rack_twin/bam_rack_twin/hardware/configwrite.py` | `35f05f325` | the backup → read back → roll back → flash-only-when-stopped sequence kept; runs over the driver's `conf_*` (so on the twin too) instead of the rack's paced stream; the rack's bus lock and port-holder check stay in bam_ws |
| `src/driver_moteus/plant.py` (since 2026-12-10 robot_models `joint_plant.py`, robot_models `4754c22`; see "Pass 2") | terms from `src/dev/bam_rack_twin/bam_rack_twin/twin.py` | `1185fd60c` | not a copy: the rack twin is a MuJoCo replay rig (1519 lines, cad2robot payloads). Its first identified knobs (inertia, viscous damping, Coulomb, gravity) became a pure-Python `RigidJointPlant`; its accel limit is now the board's own (`firmware.py`); its PLL, backlash, Stribeck/LuGre/rate-state friction and torque ripple were **not** lifted (see "Not done") |
| `tests/lifted/*` | `…/moteus_servo/tests/` (`test_hardware`, `test_model`, `test_fdcanusb_path`, `test_actuator_model`, the three `test_h3_w6*_frame_budget` suites and their `h3_*` oracles) | `76fc593cc`, `e0f519c8d`, `4c37414e2`, `0ca83d7a3`, `c9aad8d1c`, `5ad458e88` | renamed module; `PACKAGE_ROOT` one level deeper; four rows added to the send-path table (the new `conf_*` coroutines); the bam_ws-only tests skipped by name in `tests/lifted/conftest.py` (workspace lints, `utils/` scripts, the zero-dependency rule) |
| `tests/test_twin_time.py` | `src/core/mdp/env/bam_sim/tests/test_twin_hardware.py` | `593da8943` | ported, not copied: the same contract (state at receipt, delay under the new command, never ahead of the clock, nothing between readings, configure_pid on the next command) against a hand-stepped `MoteusBoard` + plant oracle instead of MuJoCo |
| `src/driver_moteus/{gateway,cli}.py` | robotparts `templates/dora_driver/example_driver/` | robotparts working tree, 2026-12-10 | renamed; the CLI's verbs are moteus's |

`regen.py` and `utils/` were not needed by the driver and were not lifted. `diagnostics.py` (RobotDx plugin) was
lifted later: see "RobotDx diagnostics plugin" below.

## The vendor SDK

`moteus==1.0.0`, pinned in `pyproject.toml`. WHY 1.0.0 and not 1.1.1 (what `bam_rack_twin` uses): the lifted frame
budget replays moteus 1.0.0's encoder (`tests/lifted/test_h3_w6_frame_budget.py::test_the_encoder_is_moteus_1_0_0`
fails on 1.1.1). Moving to 1.1.1 is a version bump plus re-proving the frame budget's goldens.

## The board's config table

The twin's key table is a real board's dump, never read from a device for this package:

- **File:** `/archive/datasets/bam_rig/onedof_2026-11-15/config_backups/can11-20261115T204720Z-before.cfg`
  (sha256 `df83b983648edcce8b374e1d49f4c91e9f9db6704178922ce92f3e48f88454e2`, 2116 lines) — the full backup
  `bam_rack_twin`'s guarded config write took with `moteus_tool --dump-config` before a write to CAN 11 (r4.11,
  the JMC pendulum station) on 2026-11-15. `--dump-config` prints `conf enumerate`.
- **Shipped as** `src/driver_moteus/data/r4_11_can11_2026-11-15.cfg`, identical except the 16 `uuid.uuid.N` values,
  zeroed (a board's identity, not its behaviour).
- **The c1 image** (`BOARD_IMAGES["c1"]`, `image_for_model("mjbots-moteus-c1")`, 2026-12-10): `/archive/datasets/bam_rig/rack_2026-11-22/config_backups/can14-20261122T162830Z-before.cfg`
  (sha256 `0383649259eb8e5a2eaa910a8758342390776a0fc2384c289251167a6677605e`, 2116 lines), the same guarded write's backup of the five-bar's W1
  (moteus-c1, SteadyWin GIM4305-10, CAN 14 on fdcanusb 0607623A). Shipped as `src/driver_moteus/data/c1_can14_2026-11-22.cfg`,
  the `uuid.uuid.N` values zeroed the same way. Same keys as the r4.11 dump (one firmware ABI); the values that differ are the board's
  and its motor's: `servo.current_sense_ohm` 0.002 (the r4.11's 0.0005), so the sensable-current clamp is 33.25 A, `motor.Kv`,
  `motor.poles` 28, the gate-drive currents, the calibration tables.
- **Types:** `servo.*`, `servopos.*`, `motor.*` scalars and arrays, and `motor_position`'s top level are the firmware's
  C types at moteus `e158ce7e84b9e514611bdaa63b5e59a3aa8da01e` (`fw/bldc_servo_structs.h`, `fw/pid.h`,
  `fw/motor_position.h`; the commit `types.MOTEUS_FIRMWARE_REFERENCE` pins), read from the local cache
  `~/.cache/robotparts/moteus-src/e158ce7…/fw/`. Every other key's type is inferred from the dump's literal and
  marked `inferred` in `ConfKey`. The dump's `servo` keys match e158ce7's `BldcServoConfig::Serialize` field for field.
- **How `conf` answers:** mjlib `0dacef30b190c4dc89c91eaf2f7cd8476a951018` (the commit e158ce7 pins in
  `tools/workspace/mjlib/repository.bzl`), `mjlib/micro/persistent_config.cc` and
  `mjlib/micro/serializable_handler_detail.h`, read on GitHub (raw.githubusercontent.com, read-only). Unknown group →
  `ERR unknown group`; unknown field → `ERR error setting` / `ERR error reading`; a value is parsed with
  `strtof` / `strtoll` / `strtoull` with the end pointer ignored, so no value is ever refused.
- **Ranges the board enforces:** `BldcServo::UpdateConfig` (`fw/bldc_servo.cc`: `pwm_rate_hz` to an even 15-60 kHz,
  `max_current_A` to the sensable current) and at use (`fw/bldc_servo_control.h`: `kStartOutsideLimit`,
  `kInvalidLimits`).

## Twin gaps, red first

The four gaps Zach's brief named (fault reporting, firmware velocity/accel limits, position bounds, max-current clamp)
are `tests/test_twin_gaps.py`. Before the board port, they were run on the lifted controller: `MoteusDigitalTwin`
driven per tick the way bam_sim's `MoteusTwinHardware` drives it (no limits, fault always 0), via the pytest plugin
`docs/evidence/legacy_board.py`, which keeps `conf_set` and `set_environment` so a test fails on controller behaviour
and not on a missing call. Result: **10 failed, 2 passed** (`docs/evidence/twin-gaps-red-2026-12-10.txt`; the two that
passed are the controls: a healthy board reports 0, and a default command ignores bounds). After: 12 passed.

Three test expectations changed after the first green run, each a test bug, written down here rather than hidden:

- the velocity-limit tests first capped the joint's *peak* speed at 1.1 x the limit. With no accel limit the board's
  control velocity steps to the limit at once and this PD joint overshoots a velocity step by ~22 %; the limiter's
  property is the cruise, now checked to 3 % (the peak to 1.3 x; unlimited it reaches ~28 rad/s);
- the start-outside-limit test held "position 0" after the stop, from 57.3° (1 rad) away, which correctly saturates the
  current (fault 99): it now holds where the joint is;
- an accepted-change test stepped 5.73° (0.1 rad), which the 4 A current limit clamps; it now steps 0.573° (0.01 rad).

## Not done

- **Not lifted from the rack twin:** encoder PLL (`encoder_pll_hz`), gear backlash, Stribeck / LuGre / rate-and-state
  friction, torque ripple, command delay, MuJoCo plants. The plant seam takes any object with `position_rad`,
  `velocity_rad_s` and `step(torque_nm, dt_s)`, so a MuJoCo joint can be plugged in later; the PLL belongs in the
  board (it is firmware) and is the next realism step.
- **Firmware parts not modelled:** see `firmware.py`'s docstring (d axis, field weakening, flux braking, power and
  voltage limits, current loop and slew, `motor_max_velocity`, velocity filter, the enabling ticks).

## RobotDx diagnostics plugin (lifted after the rest)

This supersedes the line above saying `diagnostics.py` was not lifted: it now is, so io-diagnostics can run it as
`python -m driver_moteus.diagnostics`. bam_ws HEAD `0ef98e963`; both files were clean there.

| Here | From (bam_ws) | Last commit | After the lift |
|---|---|---|---|
| `src/driver_moteus/diagnostics.py` | `…/moteus_servo/src/moteus_servo/diagnostics.py` (4207 lines) | `f1c767e02` | kept as lifted; renamed only where it names itself: the docstring's run commands (`cd ~/driver_moteus`, no `--extra hardware`), `argparse` `prog`, and `_plugin_argv` (`-m driver_moteus.diagnostics`). The `fix_moteus` setup hint drops `--extra hardware` (moteus is this package's base dependency). Kept: `PLUGIN_NAME = "moteus_servo"`, the host's plugin name and every record's `source`, so RobotDx history and inventory keep one key. `UTILS_DIR` now points at bam_ws's `moteus_servo/utils` by absolute path (`~/bam_ws/...`): `can_bus_triage`, `list_fdcanusb`, `config_probe`, `moteus_find_ids` (imported in-process) and `moteus_with_targets`, `moteus_reassign_id` (run as subprocesses by the actions) were not lifted, and each puts bam_ws's `moteus_servo/src` on its own `sys.path`, so the plugin still needs a bam_ws checkout for any bus check or action. Its relative imports (`.frame_budget.guard_transport` / `paced_stream`, `.safety` codes, `.hardware._load_moteus`, `__version__`) all exist here. |
| `tests/test_diagnostics_plugin.py` | `…/moteus_servo/tests/test_diagnostics_plugin.py` | `f1c767e02` | renamed module (`driver_moteus.diagnostics`, also in the `describe` subprocess test); one added `sys.path` line so `h3_w6r3_console` (the firmware oracle's console boards) is found in `tests/lifted/`; no test skipped or weakened. Added at the end, under "driver_moteus additions": three tests for tview (`open_console`) behind the port-free gate (described with `port_free`; a held port refuses, never scans and never calls the launcher; a free port calls the stubbed launcher with the tview argv and returns its pid). Mutation-checked: dropping `if not gate.free` in `act` turns the held-port test red. |

Run on 2026-12-10 behind `no_device_run.py`: the lifted file 69 passed, with the three additions 72 passed. The real
command, retargeted at this package, was also run through io-diagnostics' `passive_guard.py` and its `once --plugins`
host on a scratch copy of `tests/fixtures/plugins-live-passive/moteus_servo.toml` (passive: no port opened): both
rack adapters matched, outcome `ok`, the CAN bus hangs under each adapter, every unknown status is `PassiveOnly`.

## Pass 2 (2026-12-10): firmware twin, plant plug, contract as data, discovery, the ladder

Zach's seven decisions (dispatcher brief `driver-pass2-brief.md`, his words quoted in the code's WHY comments):

- **Renamed, old names kept:** `twin.py` -> `firmware_twin.py` (`twin.py` re-exports it), `MoteusServoTwin` ->
  `FirmwareTwin` (alias kept), backend `"twin"` -> `"firmware_twin"` (`"twin"` accepted, `driver.BACKEND_ALIASES`).
- **The twin's core is pure** (`firmware_twin.initial_state / step / receive / advance_to / conf_set / conf_get`) over
  a frozen `FirmwareState`; `FirmwareTwin` holds one state and maps its clock and coroutines onto them. The time model
  is unchanged; `FirmwareState` now separates the present (`time_s`) from the integrated plant time
  (`plant_time_s`), which the shell used to keep as its clock origin plus `_plant_time_s`. `MoteusBoard.copy()` is
  what makes the functions pure (a deep copy sharing the read-only key table, flash and config snapshot). Every
  existing test passed unchanged on the refactor (609 passed); `tests/test_firmware_twin_core.py` holds the core to
  the shell reply for reply.
- **The plant moved to robot_models** (`robot_models.joint_plant`, commit `4754c22`, pushed to its main): `RigidJoint`
  + `JointMotion` + pure `step_rigid_joint` + the `RigidJointPlant` shell (same keywords and defaults) + the
  `JointPlant` protocol, with its own closed-form tests (semi-implicit Euler, stiction band, friction stop, pendulum
  period, viscous decay). `driver_moteus.plant` keeps only the `Plant` protocol and lazily re-exports robot_models'
  names, so `import driver_moteus` still needs the standard library alone (the lifted
  `test_package_imports_with_the_standard_library_alone` is unchanged and green).
- **Contract as data:** `messages.py`, robot_msgs `ServoCommand` / `ServoState` / `ServoConfig` <-> `MoteusCommand` /
  `MoteusFeedback` as pure functions, lifted out of `part.py` (which now calls them; behaviour unchanged).
- **Discovery:** `discovery.MATCHES` / `discover()` over robot_msgs 0.28.0 `DeviceAddress`; sysfs files only.
- **D2 evidence:** the seven guarded config writes bam_rack_twin recorded on 2026-11-15/16
  (`/archive/datasets/bam_rig/onedof_2026-11-15/config_backups/*-write.json`, each with its full `--dump-config`
  `*-before.cfg`; CAN 11, 12, 13, 15) replay on the firmware twin with every reply identical: 33 steps, all accepts
  (`max_current_A` 4 -> 19.4 not clamped, kp/kd doubled). No recorded session yet holds a refusal or a clamp; the
  harness's own tests cover those against the board's documented lines.
