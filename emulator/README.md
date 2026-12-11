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

Each stage's control is the stage before it. Next for firmware identity: a frame bridge on the FDCAN model (RX FIFO 0 /
TX buffer elements in the message RAM), then the multiplex query for the version registers from the shared twin bus.

Models cite RM0440 rev 8 in their headers. Board straps come from the release source's own comments
(`make_gpio_models.py`). What full emulation through FDCAN would still take:
`docs/evidence/moteus-1.1.2-emulation-2026-12-10/summary.json` (`full_image_estimate`).

Renode lives under `/archive/datasets/bam_rig/pendulum_m1_sim/renode/` (user-space extract of `renode-check/renode.tar.gz`),
and run outputs under `/archive/datasets/bam_rig/pendulum_m1_sim/emulator-657b5c5/stage<N>/`.
