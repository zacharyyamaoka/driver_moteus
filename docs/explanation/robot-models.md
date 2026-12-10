# robot_models' Servo outside

`driver_moteus.part.MoteusServoPart` puts the twin behind robot_models' synchronous `Servo` contract
(`robot_models.interfaces.SERVO`), and `tests/test_driver_rulers.py` runs robot_models' shared driver rulers on it
(`DriverRulers`, one `DriverSpec`, robot_models PEP 0008): the conformance suite unchanged (15 checks pass, 2 are n/a for
a servo: camera_info, encoder_zero), the D2 replay of the rack's recorded sessions, a doctored recording held red, and a
twin whose board ignores command frames held red.

It fits without contortion, with two things the suite could not derive on its own, named in the spec:

| | What the suite does by default | Why that does not fit a moteus | What the case names |
|---|---|---|---|
| `change` | half of the first positive setting (`max_effort` 1.4639… N.m) | the board stores config as C floats, so the value reads back ~1e-8 off; the contract's read-back tolerance is 1e-9 | `max_velocity` = 250 rev/s x 2 pi (float32-exact on the board) |
| `refused` | set an unsupported field | every `ServoSettings` field is supported, and the board refuses **no value** (mjlib parses any text) | `max_effort` = 1e6 N.m, which this outside refuses because the board could not sense the current (it would clamp silently) |

Two mapping choices, both in `part.py`:

- `stiffness` / `damping` become kp/kd **scales** of the board's gains: moteus takes per-command gains only as scales.
- `mode="brake"` is refused (ValueError): this driver's command set has position and stop; the board's brake mode is
  reached only as its watchdog timeout action (`servo.timeout_mode` 15).

Only the twin is wrapped: the suite refuses to move a part that is not `simulated`, and a real board's outside belongs
to the hardware interface (sim2real), which owns the bus.
