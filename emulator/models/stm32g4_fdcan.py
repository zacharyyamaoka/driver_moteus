# STM32G4 FDCAN (one instance) as a Renode Python peripheral: the INITIALIZATION handshake and register file only.
# Register semantics: RM0440 rev 8, section 44.8 "FDCAN registers"; behaviour 44.3.2 "Operating modes".
#   CREL 0x00 reset 0x32141218 (ro)      ENDN 0x04 reset 0x87654321 (ro)            44.8.1/44.8.2
#   DBTP 0x0C reset 0x00000A33           NBTP 0x1C reset 0x06000A03                 44.8.3/44.8.8
#   TDCR 0x48                            RXGFC 0x80  XIDAM 0x84 reset 0x1FFFFFFF    44.8.17/44.8.23/44.8.24
#   CCCR 0x18 reset 0x00000001: INIT(0) CCE(1) ASM(2) CSA(3,ro) CSR(4) MON(5) DAR(6) TEST(7) FDOE(8) BRSE(9)
#        PXHD(12) EFBI(13) TXP(14) NISO(15)                                           44.8.6
#        - CCE can be set only while INIT=1; clearing INIT clears CCE (44.3.2).
#        - CSA follows CSR (clock-stop acknowledged immediately: no pending transfer in this model).
#        - Protected configuration registers (DBTP NBTP TDCR TSCC TOCC TEST RWD RXGFC XIDAM TXBC and CCCR bits 2..15)
#          accept writes only while CCE=1 and INIT=1 (44.8: "write access ... only when CCE and INIT are set").
#   PSR 0x44 reset 0x00000707 (LEC=7 no change, DLEC=7); ACT(4:3) reads 01 "idle" once INIT is cleared        44.8.14
#   IR 0x50 (rc_w1)   IE 0x54   ILS 0x58   ILE 0x5C                                    44.8.18-44.8.21
#   RXF0S 0x90 / RXF1S 0x98: fill level 0 (no frame is ever received: no bus bridge yet)
#   TXFQS 0xC4: TFFL = 3 free TX buffers, TFQF = 0 (nothing is ever sent: no bus bridge yet)                  44.8.33
#   TXBRP 0xC8 (ro) reads 0: a TXBAR request is NOT transmitted and NOT acknowledged -- a frame needs a bus.
# NOT modelled: bit timing, transmission, reception, error counters, the message RAM's meaning (plain SRAM in the .repl).
PROTECTED = (0x0C, 0x10, 0x14, 0x1C, 0x20, 0x28, 0x48, 0x80, 0x84, 0xC0)
if request.IsInit:
    regs = {0x00: 0x32141218, 0x04: 0x87654321, 0x0C: 0x00000A33, 0x18: 0x00000001, 0x1C: 0x06000A03,
            0x44: 0x00000707, 0x84: 0x1FFFFFFF}
else:
    off = request.Offset & 0x3FC
    cccr = regs.get(0x18, 1)
    configurable = (cccr & 0x3) == 0x3
    if request.IsWrite:
        value = request.Value & 0xFFFFFFFF
        if off == 0x18:
            init = value & 1
            new = init
            if init and (value & 2) and (cccr & 1):
                new |= 2
            if configurable:
                new |= value & 0xFFF4  # ASM, CSR, MON, DAR, TEST, FDOE, BRSE, PXHD, EFBI, TXP, NISO
            else:
                new |= cccr & 0xFFF4
            if new & (1 << 4):
                new |= 1 << 3  # CSA follows CSR
            if not init:
                new &= ~2
            regs[0x18] = new
            if not init:
                regs[0x44] = (regs.get(0x44, 0x707) & ~0x18) | (1 << 3)  # ACT = idle
        elif off == 0x50:
            regs[0x50] = regs.get(0x50, 0) & ~value
        elif off in PROTECTED:
            if configurable:
                regs[off] = value
        elif off in (0x00, 0x04, 0x44, 0x90, 0x98, 0xC4, 0xC8):
            pass  # read-only
        else:
            regs[off] = value
    else:
        if off == 0xC4:
            request.Value = 3  # TFFL=3, TFGI=0, TFQPI=0, TFQF=0
        elif off in (0x90, 0x98, 0xC8):
            request.Value = 0
        else:
            request.Value = regs.get(off, 0)
