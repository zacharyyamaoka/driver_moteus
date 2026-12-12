# API

Moved here from the README (Zach, 2026-12-11: "really slim it
down... most of the stuff should be in the documentation"). The generated reference for every module is [Reference](index.md).

Every part has the same four things (Zach, 2026-12-10: "each thing will have a state, and configuration, and logs and
utilities"). For moteus, on both backends unless marked:

## State

- `await servo.cycle(MoteusCommand)` / `query()` / `stop()` -> `MoteusFeedback` (position, velocity, torque, mode,
  fault, voltage, temperature): the board's registers at receipt.
- As robot_msgs: `messages.to_servo_state(name, feedback)`; commands in with `messages.to_moteus_command`.
- Firmware twin only, as data: `firmware_twin.initial_state(...)`, `step(state, command, dt) -> (state, reply)`.

## Configuration

- `conf_get(key)`, `conf_set(key, value)` (RAM), `conf_write()` (flash; refused on the twin), `apply_config()`
  (this driver's `MoteusConfig`), `configure_pid(...)`; the twin answers with the board's own `OK` / `ERR` lines and
  clamps (`firmware_twin.conf_set(state, key, value)` as a pure function).
- Guarded writes with backup and roll back: `driver_moteus.configwrite`. As robot_msgs: `messages.servo_settings`.

## Logs

- The fault register on every feedback (codes in `firmware.py`, `safety.py`).
- Config-write records (`configwrite`: the full dump before, what changed) and recorded `conf` sessions
  (`python -m driver_moteus.replay record`, JSONL), both replayable on the twin.
- RobotDx records (`diagnostics-record/0` JSON lines) from the plugin.

## Utilities

- `discover()` / `MATCHES`: which adapters are plugged in (passive, sysfs only).
- RobotDx plugin `python -m driver_moteus.diagnostics` (`describe | diagnose | act`): identity, firmware vs latest,
  config, CAN status, reply loss; actions incl. **open tview** (`open_console`), run only when no other process holds
  the adapter (`port_free`).
- `python -m driver_moteus.replay replay <recordings>`: the D2 check.
