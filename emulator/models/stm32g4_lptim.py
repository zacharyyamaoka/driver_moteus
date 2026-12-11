# STM32G4 LPTIM (one instance) as a Renode Python peripheral: register file + the ARR/CMP write-acknowledge handshake.
# Register semantics: RM0440 rev 8, section 31.7 "LPTIM registers".
#   ISR 0x00 (ro): CMPM(0) ARRM(1) EXTTRIG(2) CMPOK(3) ARROK(4) UP(5) DOWN(6)         31.7.1
#   ICR 0x04 (wo): writing 1 clears the matching ISR flag                             31.7.2
#   IER 0x08  CFGR 0x0C  CR 0x10: ENABLE(0) SNGSTRT(1) CNTSTRT(2) COUNTRST(3) RSTARE(4)  31.7.3-31.7.5
#   CMP 0x14: "CMPOK ... set by hardware to inform application that the APB bus write operation to the LPTIM_CMP
#             register has been successfully completed"; ARR 0x18: likewise ARROK (31.7.1). Both are writable only
#             while ENABLE=1 (31.4.?: "LPTIM_CMP / LPTIM_ARR must only be modified when the LPTIM is enabled").
#   CNT 0x1C reads 0 (the counter is not run: nothing in this model consumes its triggers)   OR 0x20
if request.IsInit:
    regs = {0x18: 0x00000001}
else:
    off = request.Offset & 0x3C
    if request.IsWrite:
        value = request.Value & 0xFFFFFFFF
        enabled = regs.get(0x10, 0) & 1
        if off == 0x04:
            regs[0x00] = regs.get(0x00, 0) & ~value
        elif off == 0x18 and enabled:
            regs[0x18] = value & 0xFFFF
            regs[0x00] = regs.get(0x00, 0) | (1 << 4)
        elif off == 0x14 and enabled:
            regs[0x14] = value & 0xFFFF
            regs[0x00] = regs.get(0x00, 0) | (1 << 3)
        elif off == 0x10:
            regs[0x10] = value & 0x1F
        elif off not in (0x00, 0x14, 0x18, 0x1C):
            regs[off] = value
    else:
        request.Value = 0 if off == 0x1C else regs.get(off, 0)
