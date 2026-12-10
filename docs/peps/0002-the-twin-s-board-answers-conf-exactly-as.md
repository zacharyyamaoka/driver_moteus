---
type: decision
id: "0002"
title: "The twin's board answers conf exactly as the firmware does, and board limits stay off unless a command asks"
package: driver_moteus
status: accepted
date: 2026-12-10
decided_by: agent (Claude Opus 5.5), on Zach's brief
supersedes:
superseded_by:
related: []
tags: [decision]
---

# 0002 · The twin's board answers conf exactly as the firmware does, and board limits stay off unless a command asks

## Context

Zach, 2026-12-10 (the driver_moteus brief): "we 100% need a way to simulate the behaviour of the actual driver ...
often that means simulating what is running on the board as well, for example in moteus case the PID controller on
the board ... we need to be able to set config, and have it reject it, update it internally etc". Two calls followed
that had real alternatives: how strictly the twin judges a `conf set`, and whether the board's own trajectory limiter
and position bounds act by default.

## Options

**How the twin answers `conf set`:**

- *Strict* (refuse non-numeric text, out-of-range values): reads as safer, but the real board accepts `kp abc` (it
  stores 0) and `pwm_rate_hz 70000` (wraps, then clamps to 15000). A strict twin passes a caller the board would
  silently zero. Lost.
- *Faithful* (mjlib 0dacef30: refuse only a key the board lacks; parse values with strtof/strtoll, end pointer
  ignored; then the group's UpdateConfig clamps): what the board does. Chosen.

**Board limits by default:**

- *On* (send nothing for velocity/accel limit, obey `servopos` bounds): the vendor's default, but every bam_ws caller
  of the lifted driver relies on it sending -1 and `ignore_position_bounds` (its `command_to_python_kwargs`,
  "robustly disables the internal trajectory follower"). Switching it would change real arm motion on the day callers
  move to this package. Lost.
- *Off unless asked* (`velocity_limit_rad_s`, `accel_limit_rad_s2`, `firmware_limits=True` on `MoteusCommand`). Chosen.

## Decision

`conf_table.py` (`ConfTable.set`, `parse_like_mjlib`) and `board.py` (`MoteusBoard.conf_set`, `_update_config`) answer
`conf` as the firmware does; `MoteusConfigError.reply` carries the board's own ERR line on both backends. A refused key
changes nothing; a value is never refused (callers read it back, as `configwrite.guarded_write` does). The default
`MoteusCommand` is sent exactly as before; the board's limiter and bounds act only when the command asks, on the twin
(`board.MoteusBoard.command`) and on the board (`hardware.command_to_python_kwargs`) alike.

## Consequences

- A twin test that passes says the same about the board: `tests/test_conf.py`, `tests/test_configwrite.py` (a write
  the board does not keep is rolled back), `tests/test_twin_gaps.py`.
- A caller wanting value validation does it above the driver, or reads back. robot_models' Servo outside
  (`part.py`) refuses an unreachable `max_effort` itself, because the contract needs a refusal the board does not give.
- Twin keys outside `servo`, `servopos`, `motor`, `motor_position` have types inferred from the dump; a wrong inference
  would parse a value differently from the board (marked `ConfKey.inferred`).
