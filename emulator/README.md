# moteus 1.1.2 full-image emulation (spike)

Runs the vendor's genuine release image, `moteus-fw-1.1.2+g657b5c5d1f.elf` (sha256 `86445c72…`, github mjbots/moteus
`firmware/v1.1.2`), unmodified, on a minimal STM32G474 in Renode 1.17.1. Every peripheral access is traced with its PC,
function and source line. It is an independent module: nothing in `driver_moteus` imports it, and it never touches
hardware or the scored acceptance roots.

```bash
uv run --no-project --with pyelftools python /home/bam/driver_moteus/emulator/run_emulation.py --stage 8
```

| stage | platform | where the genuine image gets to |
|---|---|---|
| 0 | core + memories | `HAL_RCC_OscConfig` polls RCC_CR forever (the first measured block) |
| 1 | + RCC / PWR / flash-interface ready semantics, TIM15 (stock `STM32_Timer`) | `main`; `DetectMoteusFamily` reads unmapped GPIOB → `mbed_die` |
| 2 | + GPIO A–G, r4.x straps (CAN 11's board) | family 0/1 decided by the firmware; loops in `DetectGateDriver` (no DRV8323 model) |
| 3 | + GPIO A–G, c1 straps (CAN 15's board) | family 2 decided by the firmware; polls ADC2 ADRDY in `EnableAdc` (no G4 ADC model) |
| 4 | c1 + ADC1/2 (RM0440 21) | HW-revision read done → `FindHardwarePins` → `HAL_FDCAN_Init` times out on unmapped FDCAN2 → `mbed_die` |
| 5 | stage 4 with conversions that never end (**negative control**) | hangs at `fw/moteus_hw.cc:232` (EOC) |
| 6 | + FDCAN1-3 init handshake (RM0440 44) + message RAM | `HAL_FDCAN_Start` with the image's own 1 / 5 Mbit/s timing; `HAL_ADC_Init` on ADC3/4/5 fails → `mbed_die` |
| 7 | + ADC3/4/5 | `BldcServo::Start` spins on LPTIM1 ARROK (`fw/bldc_servo.cc:703`) |
| 8 | + LPTIM1 (RM0440 31) | **moteus main loop** (`MoteusController::PollMillisecond`), polling the FDCAN2 RX FIFO every pass |

Each stage's control is the stage before it.

## Stage 9: the image answers its own identity on a simulated CAN-FD bus

```bash
uv run --project /home/bam/driver_moteus --with pyelftools python /home/bam/driver_moteus/emulator/identity_query.py
uv run --project /home/bam/driver_moteus --with pyelftools python /home/bam/driver_moteus/emulator/identity_provenance.py
```

`models/stm32g4_fdcan2_bridge.py` gives FDCAN2 (the c1's CAN port) a frame bridge. A host frame goes through the
filters **the firmware wrote** (RXGFC, XIDAM, filter elements in message RAM; first match wins) into an Rx FIFO element.
On TXBAR, the Tx buffer element **the firmware wrote** is read out of message RAM. The bridge never composes a payload.
`can_bridge.py` drives Renode's monitor over stdin: frame in while paused, a fixed slice of virtual time, frames out.
`EmulatedImageTransport` is moteus's transport protocol, so moteus's own `Controller` / `Stream` and
`MoteusServoPart(backend="real")` (its `identity()` and bracketed `conf get id.id`) do the asking.

**What the unmodified release image returned:**

| read | answer |
|---|---|
| `tel get git` (driver `identity()`) | hash `657b5c5d1fdca6ceddd066752c2ba26f3d0b3629`, resolved to release **1.1.2** |
| 0x101 firmware version | `0x010100` (`fw/moteus_hw.h:208`); register map 0x102 = 5 (`kRegisterMapVersion`); model 0x100 = 0 |
| `conf get id.id` | 1 at boot. 15 after an UNPERSISTED `conf set id.id 15`: the firmware re-initialises FDCAN2 with the new filter, answers from `0x0F00`, and goes silent on 1 |
| query (mode, position, velocity, torque, voltage, temperature, fault) | 0, 0.0, 0.0, 0.0, 0.0 V, 0.0, fault 0. Analog inputs read 0: no supply or sensor model |
| UUID 0x150-0x153 | 0. OTP (`0x1FFF7000`) is unmapped, so this is **not** the board of record's UUID |
| serial 0x120-0x122 | 0. The chip UID (`0x1FFF7590`) is unmapped |
| 0x110 as int32, 0x154 | read error `0x31` (the image refuses them) |

**Controls, all silent:**
- no frame for 20 ms after boot;
- a query to id 2;
- 20 ms after the console traffic;
- a query to id 1 after the move to 15;
- 20 ms at the end.

Mutating the bridge to accept every frame turns the id-2 control red on the filter assertion. The image still did not
answer id 2, because its multiplex server checks the destination too: two layers, both the firmware's.

**Provenance** (`provenance.json`):
- Every write into FDCAN2's Tx buffers comes from firmware code (`HAL_FDCAN_AddMessageToTxFifoQ`, plus `memset` from `HAL_FDCAN_Init` clearing the RAM).
- The hash is `moteus::kGitHash` (`.data` 0x20000258, ELF offset 397912), parsed by `fw/git_info.cc:41`. Its 20 bytes leave in the `emit git` telemetry frame.
- **Mutated-image control:** a scratch copy with `kGitHash[0]` changed from '6' to '7' reports `757b5c5d…`, exactly digit 0 different, and resolves to no release.

**Reproducible:** the recorded bus input replayed at its virtual times into a fresh boot gives identical output frames,
including TXBAR PCs and virtual times. The access trace matches line for line once wall stamps and Renode's own
pause/resume lines are dropped (`canonical_log_sha256`). The live run's frame COUNT varies, because the driver's console flush
polls until a wall-clock timeout.

**Not the rack S1 backend:** S1's complete scope is not covered. See
`docs/evidence/moteus-1.1.2-emulation-2026-12-10/s1-scope.json`.

Models cite RM0440 rev 8 in their headers. Board straps come from the release source's own comments
(`make_gpio_models.py`). What full emulation through FDCAN would still take:
`docs/evidence/moteus-1.1.2-emulation-2026-12-10/summary.json` (`full_image_estimate`).

Renode lives under `/archive/datasets/bam_rig/pendulum_m1_sim/renode/` (user-space extract of `renode-check/renode.tar.gz`),
and run outputs under `/archive/datasets/bam_rig/pendulum_m1_sim/emulator-657b5c5/stage<N>/` (stage 9:
`stage9-identity/`, `stage9-identity-replay/`, `stage9-control-mutated-elf/`).
