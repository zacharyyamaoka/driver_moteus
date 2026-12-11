# STM32G4 embedded-flash interface registers as a Renode Python peripheral.
# RM0440 rev 8, section 5.7 "FLASH registers".
#   FLASH_ACR  0x00 reset 0x00000600; LATENCY/PRFTEN/ICEN/DCEN read back as written
#              (HAL_FLASH_SET_LATENCY verifies the read-back)          RM0440 5.7.1
#   FLASH_SR   0x10 BSY(16)=0: no operation in progress                RM0440 5.7.5
#   FLASH_CR   0x14 reset 0xC0000000 (LOCK, OPTLOCK)                   RM0440 5.7.6
#   FLASH_OPTR 0x20 reset = loaded option bytes; factory value 0xFFEFF8AA  RM0440 5.7.8
# Flash programming/erase is not modelled.
if request.IsInit:
    regs = {0x00: 0x00000600, 0x14: 0xC0000000, 0x20: 0xFFEFF8AA}
else:
    off = request.Offset & ~3
    if request.IsWrite:
        if off != 0x10:
            regs[off] = request.Value & 0xFFFFFFFF
    else:
        request.Value = regs.get(off, 0)
