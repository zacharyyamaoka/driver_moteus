# Contract

```mermaid
flowchart LR
  given(["Servo(config, can_id, backend=)<br/>MoteusCommand, conf_get / conf_set"]) --> package[driver_moteus]
  package --> returned(["MoteusFeedback: mode, fault, state<br/>conf_get: the board's stored value"])
  package -.-> refused{{"MoteusConfigError: the board's ERR line<br/>ValueError: persist on the twin<br/>faults 34-48: the board's own refusals"}}
```

What goes in, what comes out, and what it refuses. Anything a caller may rely on is written here; anything not
written here may change.

## In

- `Servo(config: MoteusConfig, can_id, *, backend="real" | "twin", **backend_options)`. `backend` has no default.
- `MoteusConfig` (this package's own type, robotparts PEP 0008 §4): optional board settings; `conf_items()` is the
  board config it stands for. Building a driver writes nothing; `await servo.apply_config()` does.
- Commands: `MoteusCommand` (SI: rad, rad/s, N.m, s). A default command is sent exactly as the bam_ws driver sent it
  (board limits off, bounds ignored); `velocity_limit_rad_s`, `accel_limit_rad_s2` and `firmware_limits=True` hand
  the trajectory to the board.
- Config: `conf_get(key)`, `conf_set(key, value, persist=False)`, `conf_write()`, on both backends.

## Out

- `cycle(command)` → `MoteusFeedback`: the board's state when the frame arrived (before the command applies);
  `query()`, `stop(query=True)` likewise. `mode` is the board's mode (0 stopped, 1 fault, 10 position, 11 position
  timeout); `fault` is 0 when healthy, the limiter acting in a control mode (96-105), or the fault's code in mode 1.
- `conf_get` → the board's stored value (after its own parsing and clamping).

## Refuses (and says why)

- A config key the board does not have: `MoteusConfigError`, `.reply` is the board's line (`ERR unknown group` /
  `ERR error setting` / `ERR error reading`); nothing changes. **A value is never refused** (the board parses any
  text); read it back.
- `persist=True` / `conf_write()` on the twin: `ValueError` (no flash); nothing changes.
- The board's own refusals show as faults, on the twin as on a board: a start outside `servopos` bounds (39), invalid
  bounds (48), bemf feedforward without an accel limit (47), over-temperature (38), over/under voltage (34/40), a
  `motor_position.*` change while controlling (41).
- `configwrite.guarded_write`: a board that is not stopped (unless `allow_holding`), flashing a board that is not
  stopped, a key that does not read back (every key it set is restored first).
