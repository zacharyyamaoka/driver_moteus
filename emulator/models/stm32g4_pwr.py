# STM32G4 PWR as a Renode Python peripheral. RM0440 rev 8, section 6.4 "PWR registers".
# Plain read/write store with RM reset values. Status flags read as "settled":
#   PWR_CR1  0x00 reset 0x00000200 (VOS=01 range 1)              RM0440 6.4.1
#   PWR_SR2  0x14 VOSF(10)=0 and REGLPF(9)=0: regulator already at
#            the requested voltage scale / main regulator mode    RM0440 6.4.8
#            (read-only; writes ignored)
#   PWR_CR5  0x80 reset 0x00000100 (R1MODE=1, range-1 normal)     RM0440 6.4.21
if request.IsInit:
    regs = {0x00: 0x00000200, 0x80: 0x00000100}
else:
    off = request.Offset & ~3
    if request.IsWrite:
        if off != 0x14:
            regs[off] = request.Value & 0xFFFFFFFF
    else:
        request.Value = 0 if off == 0x14 else regs.get(off, 0)
