# STM32G4 RCC (reset and clock control) as a Renode Python peripheral (IronPython).
# Register semantics: RM0440 rev 8, section 7.4 "RCC registers".
# Every register is a plain read/write store with its RM reset value, plus the
# "ready" flags that real silicon raises once an enabled oscillator/PLL is stable.
# We model an ideal clock tree: a ready flag follows its enable bit immediately.
# The HSE crystal is modelled as present (moteus r4 boards fit one).
#
#   RCC_CR      0x00 reset 0x00000500 (HSION=1, HSIRDY=1)
#               HSIRDY(10)  <- HSION(8)     RM0440 7.4.1
#               HSERDY(17)  <- HSEON(16)    RM0440 7.4.1
#               PLLRDY(25)  <- PLLON(24)    RM0440 7.4.1
#   RCC_CFGR    0x08 reset 0x00000005: SWS[3:2] <- SW[1:0]   RM0440 7.4.3
#   RCC_PLLCFGR 0x0C reset 0x00001000                         RM0440 7.4.4
#   RCC_BDCR    0x90 LSERDY(1) <- LSEON(0)                    RM0440 7.4.26
#   RCC_CSR     0x94 reset 0x0C000000 (PINRSTF|BORRSTF after power-on);
#               LSIRDY(1) <- LSION(0); RMVF(23) write clears the reset flags  RM0440 7.4.27
#   RCC_CRRCR   0x98 HSI48RDY(1) <- HSI48ON(0)                 RM0440 7.4.28
#   RCC_ICSCR   0x04 reset 0x40000000 (HSITRIM=0x40, HSICAL factory -> 0)  RM0440 7.4.2
if request.IsInit:
    regs = {0x00: 0x00000500, 0x04: 0x40000000, 0x08: 0x00000005, 0x0C: 0x00001000,
            0x94: 0x0C000000}

    def _ready(off, val):
        if off == 0x00:
            val &= ~((1 << 10) | (1 << 17) | (1 << 25))
            if val & (1 << 8):
                val |= 1 << 10
            if val & (1 << 16):
                val |= 1 << 17
            if val & (1 << 24):
                val |= 1 << 25
        elif off == 0x08:
            val = (val & ~0xC) | ((val & 0x3) << 2)
        elif off in (0x90, 0x94, 0x98):
            val = (val & ~0x2) | ((val & 0x1) << 1)
        return val
else:
    off = request.Offset & ~3
    if request.IsWrite:
        val = request.Value & 0xFFFFFFFF
        if off == 0x94 and val & (1 << 23):
            val &= 0x00FFFFFF & ~(1 << 23)
        regs[off] = _ready(off, val)
    else:
        request.Value = regs.get(off, 0)
