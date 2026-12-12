# robot_models' Servo outside

```mermaid
flowchart LR
  suite["robot_drivers DriverRulers<br/>conformance, D2 replay, doctored recording"] --> part["MoteusServoPart<br/>(SERVO outside)"]
  part -->|"messages.py: stiffness/damping to kp/kd scales,<br/>limp = stop, limit codes 96-105 in header.meta"| twin["FirmwareTwin"]
  twin --> model["JOINT_MODEL physics"]
```

`driver_moteus.part.MoteusServoPart` puts the twin behind the synchronous `Servo` contract (`robot_drivers.SERVO`;
it lived in `robot_models.interfaces` until robot_models PEP 0014), and `tests/test_driver_rulers.py` runs the shared
driver rulers on it (`robot_drivers.driver_rulers.DriverRulers`, one `DriverSpec` per board image: the r4.11 and, since
2026-12-11, the c1): the conformance suite unchanged (15 checks pass, 2 are n/a for
a servo: camera_info, encoder_zero), the D2 replay of the rack's recorded sessions, a doctored recording held red, and a
twin whose board ignores command frames held red.

It fits without contortion, with two things the suite could not derive on its own, named in the spec:

| | What the suite does by default | Why that does not fit a moteus | What the case names |
|---|---|---|---|
| `change` | half of the first positive setting (`max_effort` 1.4639… N.m) | the board stores config as C floats, so the value reads back ~1e-8 off; the contract's read-back tolerance is 1e-9 | `max_velocity` = 250 rev/s x 2 pi (float32-exact on the board) |
| `refused` | set an unsupported field | every `ServoConfig` field is supported, and the board refuses **no value** (mjlib parses any text) | `max_effort` = 1e6 N.m, which this outside refuses because the board could not sense the current (it would clamp silently) |

Four mapping choices, in `messages.py` (the parts call it):

- `stiffness` / `damping` become kp/kd **scales** of the board's gains: moteus takes per-command gains only as scales.
- `mode="brake"` is refused (ValueError): this driver's command set has position and stop; the board's brake mode is
  reached only as its watchdog timeout action (`servo.timeout_mode` 15).
- A **limp** command (position mode with a non-finite position, or `max_effort` 0: robot_msgs' JointCommandController
  sends limp as position NaN, cap 0) is the board's stop on both backends: mode 0, no torque, and a twin joint coasts
  under its model. The real commanding part always did this (fail closed); the twin part now does too.
- The board's FAULT register also shows **limit codes** 96-105 (moteus `fw/error.h`: "presented while in a control
  mode if some factor is limiting the total output", e.g. 102 `kLimitMaxTorque` at the command's cap). They are not
  faults: `ServoState.fault` stays 0 and `header.meta` carries `limit_code` ("102") and `limit` ("kLimitMaxTorque");
  `messages.limit_code(state)` reads it and `from_servo_state` puts it back in the register. The real part keeps
  commanding through a limit and still stops and raises on a true fault.

Only the twin is wrapped: the suite refuses to move a part that is not `simulated`, and a real board's outside belongs
to the hardware interface (sim2real), which owns the bus.
