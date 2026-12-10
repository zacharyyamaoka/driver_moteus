# driver-moteus

<!-- WHY this README is light (Zach, 2026-12-10): it is the repo's map of content — what it is, how to start, where
everything else lives. Its links go to the published docs pages, so they work on GitHub and on the docs home
alike. The depth lives in docs/ (single source of truth); the docs home includes the marked sections
below verbatim (pymdownx.snippets), so they are written once. Headings are the package standard: keep them. -->

<!-- --8<-- [start:overview] -->
**moteus servo commands + config in → board feedback out, on a real board or its firmware twin, one API**

The moteus driver package (robotparts PEP 0008): the real board through mjbots' moteus SDK and a twin that simulates what runs on the board (position PID, limits, faults, the config key table) behind one API.

📖 **[Docs](https://zacharyyamaoka.github.io/driver-moteus/)** · [Gallery](https://zacharyyamaoka.github.io/driver-moteus/gallery/) · [Contract](https://zacharyyamaoka.github.io/driver-moteus/explanation/contract/) · [Decisions](https://zacharyyamaoka.github.io/driver-moteus/peps/)
<!-- --8<-- [end:overview] -->

## Install

<!-- --8<-- [start:install] -->
```bash
pip install "driver-moteus @ git+https://github.com/zacharyyamaoka/driver-moteus"
```
<!-- --8<-- [end:install] -->

## Quick start

<!-- --8<-- [start:quickstart] -->
On the twin (no hardware; a virtual clock, so it runs faster than real time):

```python
import asyncio

from driver_moteus import MoteusCommand, MoteusConfig, MoteusConfigError, MoteusPidConfig, Servo, VirtualClock


async def main():
    clock = VirtualClock()
    config = MoteusConfig(pid=MoteusPidConfig(kp=200.0, ki=0.0, kd=4.0, ilimit=0.0))
    servo = Servo(config, 11, backend="twin", clock=clock)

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
A longer walk-through, with the fault register: [`examples/plot_01_twin_quickstart.py`](examples/plot_01_twin_quickstart.py).
<!-- --8<-- [end:quickstart] -->

## Scope

<!-- --8<-- [start:scope] -->
**In scope:**

- One moteus board (r4.11, c1, n1) behind one API: the real board through mjbots' `moteus` SDK (pinned, never
  copied), or a twin that simulates what runs on the board: its config table (`conf get/set` answered as the board
  does), position loop, trajectory limiter, position bounds, current and torque limits, watchdog and fault codes.
- `MoteusConfig`, this driver's config type (robotparts PEP 0008 §4).
- The dora wrapper per robotparts `docs/drivers.md`: a `Service` with no dora in it, `dora_node.py`, `protocol.py`
  (`moteus-net/1`), a gateway and the `moteus-net` CLI.
- robot_models' `Servo` outside over the twin (`driver_moteus.part`, extra `robot-models`).

**Out of scope, and where to look instead:**

- The joint's physics beyond a rigid inertia with friction and gravity: plug a richer plant in (bam_ws
  `bam_rack_twin` for identified MuJoCo twins).
- Bus ownership and locks: the hardware interface that owns the CAN adapter (sim2real `hwi`, bam_ws rack tools).
- Firmware updates: the `update-moteus-firmware` skill.
- The part's datasheet and its `driver_config()`: robotparts.
<!-- --8<-- [end:scope] -->

## Run the tests

```bash
env -u VIRTUAL_ENV /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- uv run --project /home/bam/driver_moteus --group dev pytest -q /home/bam/driver_moteus/tests
```

The real-board half of `tests/test_conformance.py` is skipped unless `DRIVER_MOTEUS_REAL=1` (see its docstring).
Where the lifted code came from: [`docs/provenance.md`](docs/provenance.md).


## Docs

<!-- --8<-- [start:docs-map] -->
| | |
|---|---|
| [Tutorial](https://zacharyyamaoka.github.io/driver-moteus/tutorial/) | learn it by doing, simple → complex (the gallery, in order) |
| [How-to](https://zacharyyamaoka.github.io/driver-moteus/how-to/) | recipes for one goal each |
| [Reference](https://zacharyyamaoka.github.io/driver-moteus/reference/) | the API, generated from the code |
| [Explanation](https://zacharyyamaoka.github.io/driver-moteus/explanation/) | why: the [contract](https://zacharyyamaoka.github.io/driver-moteus/explanation/contract/), the [decisions](https://zacharyyamaoka.github.io/driver-moteus/peps/) |
<!-- --8<-- [end:docs-map] -->

## Decisions

One record per real decision, in [`docs/peps/`](docs/peps/) (newest first; all of them on the
[docs site](https://zacharyyamaoka.github.io/driver-moteus/peps/)).

<!-- package-graph:decisions — generated from docs/peps frontmatter by tools/package_graph.py -->
- [0002 · The twin's board answers conf exactly as the firmware does, and board limits stay off unless a command asks](docs/peps/0002-the-twin-s-board-answers-conf-exactly-as.md) — accepted, 2026-12-10
- [0001 · driver-moteus follows the package standard (package_template)](docs/peps/0001-adopt-the-package-standard.md) — accepted, 2026-12-10
<!-- /package-graph:decisions -->

## Built on

<!-- --8<-- [start:built-on] -->
<!-- package-graph:built-on — generated from package.toml by tools/package_graph.py; edit package.toml -->
| Part | Kind | Used for |
|---|---|---|
| [moteus](https://github.com/mjbots/moteus) | stock | talking to a real board (the vendor SDK, pinned at 1.0.0); the twin ports its firmware e158ce7 |
| [robot-models-lib](https://github.com/zacharyyamaoka/robot_models) | ours | the Servo outside and its conformance suite (optional extra) |
| [robot-msgs](https://github.com/zacharyyamaoka/robot_msgs) | ours | ServoCommand / ServoState / ServoSettings for the Servo outside (optional extra) |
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
