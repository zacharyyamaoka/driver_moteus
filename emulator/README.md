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

Stage 9 on its own wasn't enough for the rack's S1. Its scope gap (`s1-scope.json`) is closed below.

## Stages 10-16: the r4.11 (CAN 11)

```bash
uv run --project /home/bam/driver_moteus --with pyelftools python /home/bam/driver_moteus/emulator/r4_11_query.py
```

| stage | adds | where the image gets to |
|---|---|---|
| 10 | DRV8353S on the schematic nets: SDO and nFAULT open-drain with 2k pull-ups, SPI mode 1, registers per TI SLVSDY6A (`make_r4_11_models.py`) | past `DetectGateDriver`: the gate driver is found and family 0 decided. Hw pins read 0 (hwrev 3), then `mbed_die` on FDCAN1 |
| 11 | the PA10 hw-rev strap (tied to GND on the r4.11 schematic) | hw pins 4 = **family 0 hwrev 8**, matching the measured CAN 11 board |
| 12-15 | FDCAN init, ADC345, ADC12, LPTIM1 (the c1's models) | `HAL_FDCAN_Start` → ADC345 → ADC12 → LPTIM1 → **main loop** |
| 16 | FDCAN1 frame bridge (`make_fdcan_bridge_models.py`) | answers queries on FDCAN1 with bytes it wrote. The id-2 query and the no-input window are silent |

- **The gate driver is a DRV8353S, not a DRV8323.** The r4.11 schematic names U5 "DRV8353S", and `fw/drv8323.cc` uses the DRV8353 tables for hw_rev ≥ 7.
- **SPI is bit-banged on GPIO**, so there's no SPI1 model.
- **Driver config is untested.** After boot the firmware drives ENABLE low, so the chip sleeps and its config read-back fails (`tel get drv8323` fault_config 0xFC). A sleeping real chip would read the same way. The firmware re-checks the config when it enables the motor, but that path runs off the PWM interrupt, which isn't modelled.

## The rack's S1 (and S2) on the genuine images (`--backend release`)

```bash
ROBOT_ACCEPTANCE=~/.local/share/robot_acceptance_twin /home/bam/robot_skills/.venv/bin/python /home/bam/driver_moteus/tools/record_rack_acceptance.py --backend release --controls-out /home/bam/driver_moteus/docs/evidence/pendulum-m1-rack-release-s1-2026-12-10
```

`src/driver_moteus/rack_release_image.py` sets up each installed board. Its inputs are kept apart from the deployment record, which stays the grading oracle:
- **Release ELF:** the release the board was measured running (2026-12-11 identity readback).
- **Platform:** the one for its measured model (c1: stage 9; r4.11: stage 16).
- **OTP:** its measured UUID, a SIMULATION INPUT (a register readback, not a raw OTP dump).
- **Config page:** written by the image itself (`conf set id.id`, then `conf write`). The board then cold-boots from it.

All boards share `can_bridge.SharedEmulatedBus`, which collects every reply inside a query's window.

S1 asks the same questions as on the twin, plus `detected_board_vs_readback` (the image's own `tel get firmware` family/hwrev), and it judges the firmware of record.

**Controls on the stock runner, all red:**
- another CAN id;
- another board's UUID in OTP;
- the genuine 1.0.0 image;
- the r4.11 on c1 straps (fails the detected-board row, in the tests).

## The rack's S2 on the genuine images (same command; evidence `docs/evidence/pendulum-m1-rack-release-s2-2026-12-10`)

Each board's page is written by its image from the board's **measured** config (`measured_config`), never the record's:
- **Base:** the newest whole dump on the archive whose `uuid.uuid.*` is the board's measured UUID, at or before the readback. CAN 11: `rack_2026-12-11/.../can11-20261211T022558Z-before-whole.cfg`. CAN 15: `onedof_2026-11-15/.../can15.cfg`. The 11-13 "can15" dump is board d28a8925 and is skipped.
- **Then** logged writes (`config-write-1`) on the same adapter between that dump and the readback (CAN 11: 022635Z, kp/kd back to 800/12).
- **Then** the 2026-12-11 readback's config rows (9 of the 16 keys). The other 7 (position limits, Kv, R, poles, voltage mode, ilimit) come from the dump.

The image then sets the 16 S2 keys plus `id.id`, runs `conf write`, and the board cold-boots from that page. Its other ~2100 keys stay at the image's defaults: S2 reads only its 16. The grading oracle stays the record (conf get, 2026-11-17 for CAN 15 and 2026-11-30 for CAN 11). That makes the measured/record agreement real evidence (different dates and sources). What the simulation adds is that the genuine image accepts, persists, reloads and reports those values across a cold boot.

**Controls, each red on exactly its rows:**
- `S2`: kp ×1.5 set after boot. Fails kp.
- `S2.stale`: the base dump alone. CAN 11 fails kp and kd (driver-moteus-f2's measured negative); CAN 15 fails kp, kd and default_timeout.
- `S2.address_only`: the page holds only the address (wrist-coldboot-ri4wgI's page); fails on image defaults.
- `S2.erased`: an erased page; the image answers id 1, not the slot's id, so `config_read_on_can_N` fails.

Models cite RM0440 rev 8 in their headers. Board straps come from the release source's own comments
(`make_gpio_models.py`). What full emulation through FDCAN would still take:
`docs/evidence/moteus-1.1.2-emulation-2026-12-10/summary.json` (`full_image_estimate`).

Renode lives under `/archive/datasets/bam_rig/pendulum_m1_sim/renode/` (user-space extract of `renode-check/renode.tar.gz`),
and run outputs under `/archive/datasets/bam_rig/pendulum_m1_sim/emulator-657b5c5/stage<N>/` (stage 9:
`stage9-identity/`, `stage9-identity-replay/`, `stage9-control-mutated-elf/`).
