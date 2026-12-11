"""Run the vendor moteus firmware ELF from reset in stock Renode, headless, and measure where it stalls.

Simulation only: no hardware, no serial ports, no CAN adapters.

    uv run --with pyelftools python /home/bam/driver_moteus/emulator/run_emulation.py --stage 1

Writes into --out (default under /archive, outside git):
    renode.log         raw Renode log (every peripheral access with CPU PC)
    trace.jsonl        parsed MMIO trace, one access per line, symbolised (function, file:line)
    receipt.json       hashes, milestones reached, first stall (register, PC, function, source line)

WHY Renode (not Unicorn): it is a stock full-system emulator with an NVIC, SysTick and stock
STM32 peripheral models, and logs every unmapped access with the CPU PC, so a "first block"
is measured by the emulator itself rather than by our own CPU loop.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import signal
import subprocess
import sys
import time
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from symbolize import Symbolizer  # noqa: E402

ELF = Path.home() / ".cache/moteus-firmware/releases/firmware_v1.1.2/moteus-fw-1.1.2+g657b5c5d1f.elf"
ELF_SHA256 = "86445c7246020aa9884159b70ce561b4811055a543812d0f99102fdf0c104baa"
ELF_GIT_HASH = b"657b5c5d1fdca6ceddd066752c2ba26f3d0b3629"
SIM_ROOT = Path("/archive/datasets/bam_rig/pendulum_m1_sim")
RENODE_TARBALL = SIM_ROOT / "renode-check/renode.tar.gz"
RENODE_DIR = SIM_ROOT / "renode"
OUT_ROOT = SIM_ROOT / "emulator-657b5c5"

STAGES = {
    0: HERE / "stm32g474_bare.repl",
    1: HERE / "stm32g474_stage1.repl",
    2: HERE / "stm32g474_stage2_r4_11.repl",  # + GPIO A-G, moteus r4.11 straps (CAN 11's board)
    3: HERE / "stm32g474_stage2_c1.repl",     # + GPIO A-G, moteus c1 straps (CAN 15's board)
    4: HERE / "stm32g474_stage4_c1_adc_ideal.repl",   # + ADC1/2 (RM0440 21): c1 hardware-revision read
    5: HERE / "stm32g474_stage4_c1_adc_no_eoc.repl",  # negative control: the conversion never completes
    6: HERE / "stm32g474_stage6_c1_fdcan.repl",       # + FDCAN1-3 init handshake (RM0440 44); stage 4 is its control
    7: HERE / "stm32g474_stage7_c1_adc345.repl",      # + ADC3/4/5; stage 6 is its control
    8: HERE / "stm32g474_stage8_c1_lptim1.repl",      # + LPTIM1 (RM0440 31); stage 7 is its control
    10: HERE / "stm32g474_r4_11_drv8353.repl",       # r4.11: stage 2 + DRV8353S on its schematic nets; stage 2 is its control
    11: HERE / "stm32g474_r4_11_hwrev.repl",         # r4.11: + PA10 hw-rev strap (schematic); stage 10 is its control
    12: HERE / "stm32g474_r4_11_fdcan.repl",         # r4.11: + FDCAN1-3 init + message RAM (as stage 6); stage 11 is its control
    13: HERE / "stm32g474_r4_11_adc345.repl",        # r4.11: + ADC3/4/5 (as stage 7); stage 12 is its control
    14: HERE / "stm32g474_r4_11_adc12.repl",         # r4.11: + ADC1/2 (as stage 4); stage 13 is its control
    15: HERE / "stm32g474_r4_11_lptim1.repl",        # r4.11: + LPTIM1 (as stage 8); stage 14 is its control
    16: HERE / "stm32g474_r4_11_fdcan1_bridge.repl", # r4.11: FDCAN1 frame bridge (can_bridge, can="fdcan1"); stage 15 is its control
}

# Observation-only hooks (log when the CPU fetches these addresses); they never change state.
MILESTONES = [
    ("reset_handler", "Reset_Handler"),
    ("system_init", "SystemInit"),
    ("set_sys_clock", "SetSysClock"),
    ("hal_rcc_clock_config", "HAL_RCC_ClockConfig"),
    ("main", "main"),
    ("detect_moteus_family", "_ZN6moteus18DetectMoteusFamilyEPNS_16MillisecondTimerE"),
    ("find_hardware_pins", "_ZN6moteus16FindHardwarePinsENS_16FamilyAndVersionE"),
    ("mbed_die", "mbed_die"),
    ("enable_adc", "_ZN6moteus9EnableAdcEPNS_16MillisecondTimerEP11ADC_TypeDefiiNS_14AdcTriggerModeE"),
    ("fdcan_ctor", "_ZN6moteus5FDCanC2ERKNS0_7OptionsE"),
    ("hal_fdcan_init", "HAL_FDCAN_Init"),
    ("hal_fdcan_start", "HAL_FDCAN_Start"),
    ("main_loop_poll_millisecond", "_ZN6moteus16MoteusController15PollMillisecondEv"),
]

# Peripheral base addresses (RM0440 rev 8, table 4) to name raw addresses in the trace.
PERIPH_NAMES = [
    (0x40000000, "TIM2"), (0x40000400, "TIM3"), (0x40000800, "TIM4"), (0x40000C00, "TIM5"),
    (0x40001000, "TIM6"), (0x40001400, "TIM7"), (0x40002400, "CRS"), (0x40002800, "RTC"),
    (0x40002C00, "WWDG"), (0x40003000, "IWDG"), (0x40003400, "SPI4"), (0x40003800, "SPI2"),
    (0x40003C00, "SPI3"), (0x40004400, "USART2"), (0x40004800, "USART3"), (0x40004C00, "UART4"),
    (0x40005000, "UART5"), (0x40005400, "I2C1"), (0x40005800, "I2C2"), (0x40006400, "FDCAN1"),
    (0x40006800, "FDCAN2"), (0x40006C00, "FDCAN3"), (0x40007000, "PWR"), (0x40007800, "I2C3"),
    (0x40007C00, "LPTIM1"), (0x40008000, "LPUART1"), (0x40008400, "I2C4"),
    (0x4000A400, "FDCAN_SRAM"), (0x40010000, "SYSCFG"), (0x40010200, "VREFBUF"), (0x40010400, "EXTI"),
    (0x40012C00, "TIM1"), (0x40013000, "SPI1"), (0x40013400, "TIM8"), (0x40013800, "USART1"),
    (0x40014000, "TIM15"), (0x40014400, "TIM16"), (0x40014800, "TIM17"), (0x40015000, "TIM20"),
    (0x40020000, "DMA1"), (0x40020400, "DMA2"), (0x40020800, "DMAMUX"), (0x40021000, "RCC"),
    (0x40022000, "FLASH"), (0x40023000, "CRC"), (0x40024000, "CORDIC"), (0x40024400, "FMAC"),
    (0x48000000, "GPIOA"), (0x48000400, "GPIOB"), (0x48000800, "GPIOC"), (0x48000C00, "GPIOD"),
    (0x48001000, "GPIOE"), (0x48001400, "GPIOF"), (0x48001800, "GPIOG"), (0x50000000, "ADC12"),
    (0x50000400, "ADC345"), (0x50000800, "DAC1"), (0x50060800, "RNG"), (0xE000E000, "SCS"),
]

LINE = re.compile(
    r"\[(?P<lvl>\w+)\] (?P<who>[\w.]+): \[cpu: 0x(?P<pc>[0-9A-Fa-f]+)\] "
    r"(?:(?P<op>Read|Write)(?P<w>DoubleWord|Word|Byte) (?:from|to) non existing peripheral at 0x(?P<addr>[0-9A-Fa-f]+)"
    r"(?:, value 0x(?P<val>[0-9A-Fa-f]+))?"
    r"|(?P<op2>Read|Write)(?P<w2>UInt32|UInt16|Byte|DoubleWord|Word)? (?:from|to) 0x(?P<off>[0-9A-Fa-f]+)"
    r"(?: \((?P<reg>[^)]*)\))?(?:, (?:returned|value) 0x(?P<val2>[0-9A-Fa-f]+))?)"
)
MILESTONE_LINE = re.compile(r"MILESTONE (\w+)")


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def renode_binary() -> Path | None:
    hits = sorted(RENODE_DIR.glob("renode_*-portable/renode"))
    return hits[-1] if hits else None


def periph_name(addr: int) -> str:
    best = None
    for base, name in PERIPH_NAMES:
        if base <= addr < base + 0x400:
            best = (name, addr - base)
    return f"{best[0]}+0x{best[1]:03X}" if best else "?"


def repl_bases(repl: Path) -> dict[str, int]:
    """name -> sysbus base for every peripheral in a .repl and the files it `using`s."""
    bases: dict[str, int] = {}
    text = repl.read_text()
    for inc in re.findall(r'^using "([^"]+)"', text, re.M):
        bases.update(repl_bases(repl.parent / inc))
    for name, base in re.findall(r"^(\w+):[^\n@]*@ sysbus (0x[0-9A-Fa-f]+)", text, re.M):
        bases[name] = int(base, 16)
    for name, base in re.findall(r"^(\w+):[^\n@]*@ \{\s*sysbus (0x[0-9A-Fa-f]+)", text, re.M):
        bases[name] = int(base, 16)
    return bases


def render_repl(repl: Path, out_dir: Path) -> Path:
    """A copy of ``repl`` (and every file it ``using``s) in ``out_dir`` with absolute ``using`` / ``filename:`` paths.

    WHY (2026-12-10): Renode 1.17.1 resolves a PythonPeripheral's relative ``filename:`` neither against the process cwd
    nor against ``path add`` (stage 1 died: E38 "Could not find source file for the script: models/stm32g4_rcc.py",
    with the emulator directory on PATH). The committed .repl files stay relative and are hashed as written."""
    import re
    text = repl.read_text()
    for inc in re.findall(r'^using "([^"]+)"', text, flags=re.M):
        rendered = render_repl(repl.parent / inc, out_dir)
        text = text.replace(f'using "{inc}"', f'using "{rendered}"')
    text = re.sub(r'filename: "([^"/][^"]*)"', lambda m: f'filename: "{(repl.parent / m.group(1)).resolve()}"', text)
    target = out_dir / f"rendered_{repl.name}"
    target.write_text(text)
    return target


def write_resc(path: Path, repl: Path, log: Path, run_for: float, symbols: Symbolizer) -> None:
    hooks = []
    for key, sym in MILESTONES:
        addr = symbols.address(sym)
        if addr is not None:
            hooks.append(f'cpu AddHook 0x{addr & ~1:X} "self.Log(LogLevel.Warning, \'MILESTONE {key}\')"')
    path.write_text("\n".join([
        "using sysbus",
        'mach create "moteus"',
        f"machine LoadPlatformDescription @{repl}",
        f"logFile @{log}",
        f"sysbus LoadELF @{ELF}",
        "cpu VectorTableOffset 0x08000000",
        "sysbus LogAllPeripheralsAccess true",
        *hooks,
        f'emulation RunFor "{run_for}"',
        'echo "FINAL_PC"',
        "cpu PC",
        'echo "EXECUTED_INSTRUCTIONS"',
        "cpu ExecutedInstructions",
        "quit",
        "",
    ]))


def parse_trace(log: Path, bases: dict[str, int], symbols: Symbolizer, trace_out: Path):
    accesses = []
    milestones: list[str] = []
    with open(log, errors="replace") as fh, open(trace_out, "w") as out:
        for raw in fh:
            m = MILESTONE_LINE.search(raw)
            if m:
                if m.group(1) not in milestones:
                    milestones.append(m.group(1))
                out.write(json.dumps({"milestone": m.group(1), "seq": len(accesses)}) + "\n")
                continue
            m = LINE.search(raw)
            if not m or m.group("who") in ("flash", "sram12", "ccmsram"):
                continue
            pc = int(m.group("pc"), 16)
            if m.group("addr"):
                addr = int(m.group("addr"), 16)
                op = m.group("op")
                val = m.group("val")
                width = m.group("w")
                mapped = False
            else:
                base = bases.get(m.group("who"))
                if base is None:
                    continue
                addr = base + int(m.group("off"), 16)
                op = m.group("op2")
                val = m.group("val2")
                width = m.group("w2") or ""
                mapped = True
            rec = {
                "seq": len(accesses), "op": op, "width": width, "addr": f"0x{addr:08X}",
                "reg": periph_name(addr), "value": f"0x{int(val, 16):X}" if val else ("0x0 (unmapped)" if op == "Read" else None),
                "pc": f"0x{pc:08X}", "function": symbols.function(pc), "source": symbols.line(pc),
                "mapped": mapped,
            }
            accesses.append(rec)
            out.write(json.dumps(rec) + "\n")
    return accesses, milestones


def find_stall(accesses: list[dict]) -> dict | None:
    """Smallest repeating period of (pc, addr, op) at the tail of the trace = the polling loop."""
    if len(accesses) < 64:
        return None
    keys = [(a["pc"], a["addr"], a["op"]) for a in accesses[-4096:]]
    for period in range(1, 64):
        tail = keys[-period:]
        reps = 0
        i = len(keys) - period
        while i - period >= 0 and keys[i - period:i] == tail:
            reps += 1
            i -= period
        if reps >= 20:
            cycle = accesses[-period:]
            # The polled register: a read in the cycle outside the tick helper, else the first read.
            reads = [a for a in cycle if a["op"] == "Read"]
            poll = next((a for a in reads if a["function"] not in ("HAL_GetTick", "us_ticker_read")), reads[0] if reads else cycle[0])
            first_seq = accesses[-1]["seq"] - (reps + 1) * period + 1
            return {
                "period_accesses": period, "repetitions_seen": reps + 1,
                "first_loop_seq": first_seq,
                "polled_register": {k: poll[k] for k in ("addr", "reg", "value", "pc", "function", "source")},
                "cycle": [{k: a[k] for k in ("op", "addr", "reg", "value", "pc", "function", "source")} for a in cycle],
            }
    return None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--stage", type=int, default=max(STAGES), choices=sorted(STAGES))
    ap.add_argument("--run-for", type=float, default=0.05, help="virtual seconds")
    ap.add_argument("--wall-timeout", type=float, default=600.0)
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args()

    renode = renode_binary()
    if renode is None:
        print(f"Renode not found under {RENODE_DIR}; extract {RENODE_TARBALL} there.", file=sys.stderr)
        return 2
    elf_sha = sha256(ELF)
    if elf_sha != ELF_SHA256:
        print(f"ELF hash mismatch: {elf_sha}", file=sys.stderr)
        return 3
    if ELF_GIT_HASH not in ELF.read_bytes():
        print("ELF does not embed the expected git hash", file=sys.stderr)
        return 3

    repl = STAGES[args.stage]
    out = args.out or OUT_ROOT / f"stage{args.stage}"
    out.mkdir(parents=True, exist_ok=True)
    log, resc, console = out / "renode.log", out / "run.resc", out / "console.txt"
    trace = out / "trace.jsonl"
    log.unlink(missing_ok=True)
    symbols = Symbolizer(ELF)
    write_resc(resc, render_repl(repl, out), log, args.run_for, symbols)

    t0 = time.monotonic()
    with open(console, "w") as con:
        # cwd = this directory so the .repl's relative `using` / `filename:` paths resolve.
        proc = subprocess.Popen(
            [str(renode), "--disable-xwt", "--console", "--plain", "-e", f"include @{resc}"],
            cwd=HERE, stdout=con, stderr=subprocess.STDOUT, start_new_session=True,
        )
        (out / "renode.pid").write_text(str(proc.pid))
        try:
            proc.wait(timeout=args.wall_timeout)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=30)
    wall = time.monotonic() - t0
    (out / "renode.pid").unlink(missing_ok=True)

    text = console.read_text(errors="replace")
    def after(tag: str) -> str | None:
        # WHY: Renode's log lines are written asynchronously and can split a monitor answer into fragments
        # ("0x000" / "00" / ... / "B4" / "0" between WARNING lines, stage 8). Strip the log lines, then rejoin the
        # non-empty residue that follows the tag up to the next echoed tag or the end. When Renode's stdout loses the
        # answer altogether (stages 4/6, exit 0, console ends mid-log), this returns None: unknown, never guessed.
        stripped = re.sub(r"\[\d{2}:\d{2}:\d{2}\.\d+\] \[[A-Z]+\][^\n]*", "", text)
        head, found, rest = stripped.partition(tag)
        if not found:
            return None
        parts = []
        for line in rest.split("\n")[1:]:
            if line.strip() in ("FINAL_PC", "EXECUTED_INSTRUCTIONS"):  # not any all-caps line: "C" is a hex fragment
                break
            if line.strip() and not line.strip().startswith("("):  # skip "(moteus)" monitor prompts
                parts.append(line.strip())
        m = re.match(r"(0x[0-9A-Fa-f]+|\d+)", "".join(parts))  # the residue can end in "Renode is quitting"
        return m.group(1) if m else None
    final_pc = after("FINAL_PC")
    executed = after("EXECUTED_INSTRUCTIONS")

    bases = repl_bases(repl)
    accesses, milestones = parse_trace(log, bases, symbols, trace)
    stall = find_stall(accesses)
    final_pc_int = int(final_pc, 16) if final_pc and final_pc.startswith("0x") else None

    receipt = {
        "date": time.strftime("%Y-%m-%d"),
        "elf": {"path": str(ELF), "sha256": elf_sha, "embedded_git_hash": ELF_GIT_HASH.decode(),
                "release_tag": "firmware/v1.1.2"},
        "renode": {"binary": str(renode), "tarball": str(RENODE_TARBALL), "tarball_sha256": sha256(RENODE_TARBALL),
                   "version": renode.parent.name},
        "platform": {"stage": args.stage, "repl": str(repl), "repl_sha256": sha256(repl),
                     "included": {p.name: sha256(p) for p in sorted(HERE.glob("stm32g474_*.repl"))},
                     "models": {p.name: sha256(p) for p in sorted((HERE / "models").glob("*.py"))}},
        "run_for_virtual_s": args.run_for,
        "wall_time_s": round(wall, 2),
        "renode_exit_code": proc.returncode,
        "executed_instructions": int(executed, 0) if executed else None,
        "final_pc": final_pc,
        "final_function": symbols.function(final_pc_int) if final_pc_int else None,
        "final_source": symbols.line(final_pc_int) if final_pc_int else None,
        "milestones_reached": milestones,
        "mmio_accesses": len(accesses),
        "distinct_peripheral_regs_touched": len({a["addr"] for a in accesses}),
        "unmapped_by_block": dict(Counter(a["reg"].split("+")[0] for a in accesses if not a["mapped"]).most_common()),
        "stall": stall,
        "trace": {"path": str(trace), "sha256": sha256(trace)},
    }
    (out / "receipt.json").write_text(json.dumps(receipt, indent=2) + "\n")
    print(json.dumps({k: receipt[k] for k in ("milestones_reached", "executed_instructions", "final_function",
                                              "final_source", "wall_time_s")}, indent=2))
    if stall:
        print("stall:", json.dumps(stall["polled_register"]))
    print("receipt:", out / "receipt.json")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
