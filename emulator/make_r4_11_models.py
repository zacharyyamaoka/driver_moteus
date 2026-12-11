"""Generate the moteus r4.11 board's GPIO port models (Renode IronPython peripherals) in models/, with the board's gate
driver, a TI DRV8353S, on the pins the schematic wires it to.

    python3 /home/bam/driver_moteus/emulator/make_r4_11_models.py

GPIO register semantics are make_gpio_models.py's (RM0440 rev 8, section 9.4); that generator and its outputs (the c1
and the stage-2 r4.11 files) are untouched. This one adds, per port, the nets of the r4.11 schematic
(hw/controller/r4.11/controller.sch of the 657b5c5 source tree, Eagle netlist read 2026-12-10):

  net            MCU pin  far end                                      modelled as
  MOTOR_ENABLE   PA3      U5 (DRV8353S) ENABLE                         chip input
  DRV8323_SCLK   PA5      U5 SCLK                                      chip input
  DRV8323_MISO   PA6      U5 SDO (open drain), R13 2k to +3V3          chip output, external pull-up
  DRV8323_MOSI   PA7      U5 SDI                                       chip input
  DRV8323_CS     PC4      U5 nSCS                                      chip input
  MOTOR_FAULT    PB6      U5 nFAULT (open drain), R14 2k to +3V3       chip output, external pull-up
  GND            PA10     tied to ground                               strap: reads 0
  (none)         PC6, PA15, PB10                                       floating
  AS5047_CS      PB11     U3 (AS5147) CS/ input                        floating (an input)

WHY a DRV8353S and not a DRV8323 (2026-12-10): the r4.11 schematic's U5 is deviceset "DRV8353S", and the firmware agrees:
fw/drv8323.cc WriteConfig uses its drv8323 tables only for "family 0 && hw_rev <= 6" or family 2; r4.11 is family 0
hw_rev 8 (fw/moteus_hw.cc: '"r4.11" - 8'), so it programs the drv8353 tables, OCP_ACT and CAL_MODE.

WHY the PA10 strap (2026-12-10): DetectMoteusFamily (fw/moteus_hw.cc:178-200) reads hwrev0 PC6, hwrev1 PA15, hwrev2 PA10
with pull-ups and computes this_hw_pins = 0x07 & ~(PC6 | PA15<<1 | PA10<<2); kFamily0HardwareInterlock[8] = 4 (the
r4.10/r4.11 entry), i.e. PA10 low, PC6 and PA15 high. The schematic has PA10 on GND. The stage-2 straps
(make_gpio_models.py) set only PB10/PB11, so with PA10 floating the image reads hw pins 0 -> hw_version 3 (r4.1).
The `_nostrap` GPIOA variant keeps that stage-2 behaviour as the control.

DRV8353S behaviour, TI SLVSDY6A (DRV835x datasheet, Aug 2018, rev. June 2019):
  - pin functions table (section 6, 40-pin RTA/RGZ S variants): nSCS "A logic low ... enables serial interface
    communication"; SDI "captured on the falling edge of SCLK"; SDO "OD ... shifted out on the rising edge of SCLK ...
    requires an external pullup resistor"; nFAULT "OD ... pulled logic low during a fault condition and requires an
    external pullup resistor".
  - 7.5 Electrical Characteristics, LOGIC-LEVEL INPUTS (ENABLE, INHx, INLx, nSCS, SCLK, SDI): RPD 100 kOhm to GND,
    VIH min 1.5 V. An undriven MCU pin therefore reads 0 at the chip, unless the MCU's own pull-up (STM32G474 RPU
    ~40 kOhm, DS12288 "I/O static characteristics") is on: 3.3 V * 100/(100+40) = 2.4 V > VIH -> 1.
  - 8.4.1.1 Sleep Mode: ENABLE low -> "the SPI bus is disabled. In sleep mode all the device registers will reset to
    their default values"; ENABLE high -> wakes, tWAKE (7.5: max 1 ms) / tREADY (7.6: max 1 ms) before ready. The model
    is ready at once (any ready time <= 1 ms is within the datasheet; both firmware paths wait >= 1 ms anyway) and
    resets the registers at the ENABLE falling edge (tSLEEP <= 1 ms).
  - 8.5.1.1 SPI: 16-bit frames, MSB first; data captured on SCLK falling, propagated on SCLK rising; SCLK must be low at
    both nSCS transitions; "A full 16 SCLK cycles must occur"; otherwise "a frame error occurs and the data word is
    ignored"; nSCS high -> SCLK/SDI ignored and SDO Hi-Z. 8.5.1.1.1 / Tables 7-8: SDI = W0(B15: 0 write, 1 read)
    A3..A0(B14:B11) D10..D0; SDO = 5 don't-care bits then D10..D0, "the data currently in the register being
    accessed" -- in the SAME frame (for a write: "the existing data in the register being written to is shifted out
    ... following the 5 bit command data"). The model releases SDO (Hi-Z) for the 5 don't-care bits.
  - 8.6 register map, field tables 11-19 (defaults): 0x00 Fault Status 1 R 0x000; 0x01 VGS Status 2 R 0x000;
    0x02 Driver Control R/W 0x000 (CLR_FLT bit 0 "automatically resets after being written"); 0x03 Gate Drive HS
    R/W 0x3FF (LOCK 011b, IDRIVEP_HS 1111b, IDRIVEN_HS 1111b); 0x04 Gate Drive LS R/W 0x7FF (CBC 1, TDRIVE 11b,
    1111b, 1111b); 0x05 OCP Control R/W 0x169 per Table 17 (TRETRY 0, DEAD_TIME 01b, OCP_MODE 01b, OCP_DEG 10b,
    VDS_LVL 1001b -- NOTE Figure 60 prints OCP_DEG 01b / VDS_LVL 1101b; the table is used); 0x06 CSA Control R/W 0x283
    (VREF_DIV 1, CSA_GAIN 10b, SEN_LVL 11b); 0x07 Driver Configuration R/W 0x000 (bits 10:1 reserved R/W, CAL_MODE 0).
    Table 15 LOCK: "Write 110b to lock the settings by ignoring further register writes except to these bits and
    address 0x02h bits 0-2"; while unlocked any LOCK value other than 110b has no effect; while locked only 011b
    unlocks. Addresses 0x08-0x0F are "not listed": the model reads them as 0 and ignores writes.
  - Fault status bits and nFAULT: no fault source is modelled (no supply, MOSFETs, temperature or current), so every
    status bit stays at its 0b default and nFAULT stays released (R14 pulls it high). This is the datasheet's power-up
    state, not a claim about the real board's faults.

Shared chip: ONE register file per Renode process, in System.AppDomain data "moteus_r4_11_drv8353s", driven by
whichever port model sees a net change. Every completed SPI frame is logged to the Renode log as
"DRV8353S frame ..." and appended to the chip's "frames" list.
"""

from pathlib import Path

HERE = Path(__file__).resolve().parent
# RM0440 9.4.1 MODER reset: port A 0xABFFFFFF, port B 0xFFFFFEBF, port C 0xFFFFFFFF; 9.4.4 PUPDR reset: A 0x64000000,
# B 0x00000100, C 0.
RESET = {"A": (0xABFFFFFF, 0x64000000), "B": (0xFFFFFEBF, 0x00000100), "C": (0xFFFFFFFF, 0)}

# port -> (static external levels {pin: level}, chip inputs {pin: net}, chip open-drain outputs {pin: net})
DRV_A = ({3: "ENABLE", 5: "SCLK", 7: "SDI"}, {6: "SDO"})
VARIANTS = {
    "stm32g4_gpioa_r4_11_drv8353.py": ("A", {10: 0}, *DRV_A),
    "stm32g4_gpioa_r4_11_drv8353_nostrap.py": ("A", {}, *DRV_A),
    "stm32g4_gpiob_r4_11_drv8353.py": ("B", {}, {}, {6: "nFAULT"}),
    "stm32g4_gpioc_r4_11_drv8353.py": ("C", {}, {4: "nSCS"}, {}),
}

TEMPLATE = '''# GENERATED by make_r4_11_models.py -- STM32G4 GPIO{port}, moteus r4.11 board nets + its DRV8353S gate driver.
# GPIO: RM0440 rev 8, section 9.4. Board nets: hw/controller/r4.11/controller.sch. Chip: TI SLVSDY6A. See the generator.
if request.IsInit:
    import System
    EXTERNAL = {external!r}     # static board levels (straps)
    CHIP_IN = {chip_in!r}       # MCU pin -> DRV8353S input net
    CHIP_OUT = {chip_out!r}     # MCU pin -> DRV8353S open-drain output net (2k pull-up on the board)
    regs = {{0x00: 0x{moder:08X}, 0x0C: 0x{pupdr:08X}}}
    KEY = "moteus_r4_11_drv8353s"
    DEFAULTS = [0x000, 0x000, 0x000, 0x3FF, 0x7FF, 0x169, 0x283, 0x000]   # SLVSDY6A tables 11-19

    chip = System.AppDomain.CurrentDomain.GetData(KEY)
    if chip is None:
        chip = {{"regs": list(DEFAULTS), "lv": {{"ENABLE": 0, "nSCS": 0, "SCLK": 0, "SDI": 0}}, "awake": 0,
                 "frame": None, "sdo_low": 0, "frames": [], "frame_errors": 0}}
        System.AppDomain.CurrentDomain.SetData(KEY, chip)

    def _log(message):
        try:
            from Antmicro.Renode.Logging import Logger, LogLevel
            Logger.Log(LogLevel.Info, message)
        except Exception:
            pass

    def _chip_reg(addr):
        return chip["regs"][addr] if addr < 8 else 0

    def _chip_write(addr, data):
        regs8 = chip["regs"]
        locked = ((regs8[3] >> 8) & 7) == 6
        if addr == 3:
            lock = (data >> 8) & 7
            if locked:
                if lock == 3:
                    regs8[3] = (regs8[3] & 0xFF) | (3 << 8)
            else:
                keep = 6 if lock == 6 else (regs8[3] >> 8) & 7
                regs8[3] = (keep << 8) | (data & 0xFF)
        elif addr == 2:
            if locked:
                regs8[2] = (regs8[2] & ~0x7) | (data & 0x6)
            else:
                regs8[2] = data & 0x7FE          # CLR_FLT (bit 0) self-clears
        elif 4 <= addr <= 7 and not locked:
            regs8[addr] = data & 0x7FF

    def _chip_edge(net, level):
        lv = chip["lv"]
        lv[net] = level
        if net == "ENABLE":
            if level:
                chip["awake"] = 1
            else:                                  # 8.4.1.1: sleep, registers back to defaults
                chip["awake"] = 0
                chip["regs"] = list(DEFAULTS)
            chip["frame"] = None
            chip["sdo_low"] = 0
            return
        if not chip["awake"]:
            return
        if net == "nSCS":
            frame = chip["frame"]
            if level == 0:
                chip["frame"] = {{"n": 0, "shift": 0, "resp": 0, "sclk_ok": lv["SCLK"] == 0}}
            elif frame is not None:
                word = frame["shift"]
                valid = frame["n"] == 16 and frame["sclk_ok"] and lv["SCLK"] == 0
                record = {{"word": "0x%04X" % word, "rw": "R" if word >> 15 else "W", "addr": (word >> 11) & 0xF,
                           "data": "0x%03X" % (word & 0x7FF), "sdo": "0x%03X" % frame["resp"], "bits": frame["n"],
                           "valid": bool(valid)}}
                if valid and not (word >> 15):
                    _chip_write((word >> 11) & 0xF, word & 0x7FF)
                if not valid:
                    chip["frame_errors"] += 1
                record["after"] = "0x%03X" % _chip_reg((word >> 11) & 0xF)
                chip["frames"].append(record)
                _log("DRV8353S frame %s %s addr=%d data=%s sdo=%s after=%s bits=%d valid=%s" % (
                    record["word"], record["rw"], record["addr"], record["data"], record["sdo"], record["after"],
                    record["bits"], record["valid"]))
                chip["frame"] = None
            chip["sdo_low"] = 0                     # Hi-Z until the first SCLK rising edge / after nSCS high
            return
        frame = chip["frame"]
        if frame is None or lv["nSCS"] == 1:
            return
        if net == "SCLK":
            k = frame["n"]
            if level:                               # rising: propagate B(15-k) on SDO
                if 5 <= k < 16:
                    chip["sdo_low"] = 0 if (frame["resp"] >> (15 - k)) & 1 else 1
                else:
                    chip["sdo_low"] = 0
            else:                                   # falling: capture SDI
                frame["shift"] = ((frame["shift"] << 1) | lv["SDI"]) & 0xFFFF
                frame["n"] = k + 1
                if frame["n"] == 5:
                    frame["resp"] = _chip_reg(frame["shift"] & 0xF)

    def _chip_out_level(net):
        if net == "SDO":
            low = chip["awake"] and chip["frame"] is not None and chip["lv"]["nSCS"] == 0 and chip["sdo_low"]
        else:                                       # nFAULT: FAULT (reg 0 bit 10) mirrors it; no fault source
            low = chip["awake"] and (chip["regs"][0] >> 10) & 1
        return 0 if low else 1

    def _pin_level(pin):
        """The level the MCU puts on a chip input net."""
        mode = (regs.get(0x00, 0) >> (2 * pin)) & 3
        odr = (regs.get(0x14, 0) >> pin) & 1
        if mode == 1 and not ((regs.get(0x04, 0) >> pin) & 1 and odr):
            return odr
        return 1 if ((regs.get(0x0C, 0) >> (2 * pin)) & 3) == 1 else 0

    def _sync():
        for pin in sorted(CHIP_IN):
            level = _pin_level(pin)
            if chip["lv"][CHIP_IN[pin]] != level:
                _chip_edge(CHIP_IN[pin], level)

    def _idr():
        value = 0
        for pin in range(16):
            mode = (regs.get(0x00, 0) >> (2 * pin)) & 3
            if mode == 1:
                bit = (regs.get(0x14, 0) >> pin) & 1
            elif mode == 3:
                bit = 0
            elif pin in CHIP_OUT:
                bit = _chip_out_level(CHIP_OUT[pin])
            elif pin in EXTERNAL:
                bit = EXTERNAL[pin]
            else:
                bit = 1 if ((regs.get(0x0C, 0) >> (2 * pin)) & 3) == 1 else 0
            value |= bit << pin
        return value
else:
    off = request.Offset & ~3
    if request.IsWrite:
        value = request.Value & 0xFFFFFFFF
        if off == 0x18:  # BSRR: reset high half, then set low half (RM0440 9.4.7: BSx has priority over BRx)
            odr = regs.get(0x14, 0)
            odr = (odr & ~((value >> 16) & 0xFFFF)) | (value & 0xFFFF)
            regs[0x14] = odr & 0xFFFF
        elif off == 0x28:  # BRR: reset
            regs[0x14] = regs.get(0x14, 0) & ~(value & 0xFFFF)
        elif off != 0x10:  # IDR is read-only
            regs[off] = value
        if CHIP_IN and off in (0x00, 0x04, 0x0C, 0x14, 0x18, 0x28):
            _sync()
    else:
        if off == 0x10:
            request.Value = _idr()
        elif off in (0x18, 0x28):
            request.Value = 0
        else:
            request.Value = regs.get(off, 0)
'''


def main() -> None:
    out = HERE / "models"
    for name, (port, external, chip_in, chip_out) in VARIANTS.items():
        moder, pupdr = RESET[port]
        (out / name).write_text(TEMPLATE.format(port=port, external=external, chip_in=chip_in, chip_out=chip_out,
                                                moder=moder, pupdr=pupdr))


if __name__ == "__main__":
    main()
