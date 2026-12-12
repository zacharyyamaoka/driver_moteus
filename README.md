# driver-moteus

<!-- WHY a card (Zach, 2026-12-11: "really slim it down... most of the stuff should be in the documentation"; picked
proposal "A · Card"): the README is the cover page — hero, what it is, quick start, built on, used by. Everything else
(scope, API, success ladder, docs map, decisions, running the tests) lives in docs/. The hero is the first gallery
example's first figure, copied to docs/assets/hero.png on every docs build (tools/mkdocs_hooks/hero.py). The docs home
includes the marked sections verbatim (pymdownx.snippets), so they are written once. Headings are the package
standard: keep them. -->

![driver-moteus: the firmware twin moves, configures and gets refused like the board](docs/assets/hero.png)

<!-- --8<-- [start:overview] -->
**moteus servo commands + config in → board feedback out, on a real board or its firmware twin, one API**

The real board through mjbots' moteus SDK and a **firmware twin** that copies what runs on the board, behind one API; the joint the twin pushes on is a **model** plugged in from robot_models.

📖 **[Docs](https://zacharyyamaoka.github.io/driver_moteus/)** · [Gallery](https://zacharyyamaoka.github.io/driver_moteus/gallery/) · [API](https://zacharyyamaoka.github.io/driver_moteus/reference/api/) · [Decisions](https://zacharyyamaoka.github.io/driver_moteus/peps/)
<!-- --8<-- [end:overview] -->

## Quick start

<!-- --8<-- [start:quickstart] -->
```bash
pip install "driver-moteus @ git+https://github.com/zacharyyamaoka/driver_moteus"
```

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

## Built on

<!-- --8<-- [start:built-on] -->
<!-- package-graph:built-on — generated from package.toml by tools/package_graph.py; edit package.toml -->
| Part | Kind | Used for |
|---|---|---|
| [moteus](https://github.com/mjbots/moteus) | stock | talking to a real board (the vendor SDK, pinned at 1.0.0); the twin ports its firmware e158ce7 |
| [robot-models-lib](https://github.com/zacharyyamaoka/robot_models) | ours | the firmware twin's models (joint_model, the servo rungs, the shared MuJoCo world, a stepped or free-running joint_model signature) behind the inner JOINT_MODEL contract, the Servo outside, its conformance suite and the shared driver rulers |
| [robot-msgs](https://github.com/zacharyyamaoka/robot_msgs) | ours | the contract's data types: ServoCommand / ServoState / ServoSettings, DeviceAddress for discovery, JointPhysics for the joint model |
| [robot-drivers](https://github.com/zacharyyamaoka/robot_drivers) | ours | the servo outside contract, its conformance suite and the D-ladder; robot_drivers.foc, the FOC driver slot |
| [robot-components](https://github.com/zacharyyamaoka/robot_components) | ours | the D3 like_keras component over this driver (dev only: tests and gallery) |
| [like-keras](https://github.com/zacharyyamaoka/like_keras) | ours | running the D3 component and the two-joint arm (dev only: tests and gallery) |
<!-- /package-graph:built-on -->
<!-- --8<-- [end:built-on] -->

## Used by

<!-- --8<-- [start:used-by] -->
<!-- package-graph:used-by — generated from the other packages' built_on and pyproject dependencies by tools/package_graph.py; never hand-edit -->
_No package under the scanned roots depends on this one yet._
<!-- /package-graph:used-by -->
<!-- --8<-- [end:used-by] -->

MIT
