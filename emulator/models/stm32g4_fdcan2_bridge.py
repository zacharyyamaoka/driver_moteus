# STM32G4 FDCAN2 as a Renode Python peripheral: stm32g4_fdcan.py's INITIALIZATION handshake + a FRAME BRIDGE.
# The bridge carries frames between the firmware's message RAM and the host, through the registers the firmware uses.
#
# Register semantics: RM0440 rev 8, section 44 "FDCAN"; register bit positions from ST's CMSIS stm32g474xx.h; the
# message-RAM layout from ST's stm32g4xx_hal_fdcan.c (SRAMCAN_*):
#   per instance 0x350 bytes, FDCAN2's at SRAMCAN_BASE 0x4000A400 + 0x350 = 0x4000A750
#   FLSSA 0x000 (28 x 1 word standard filters)   FLESA 0x070 (8 x 2 word extended filters)
#   RF0SA 0x0B0 (3 x 18 words)  RF1SA 0x188 (3 x 18 words)  TEFSA 0x260 (3 x 2 words)  TFQSA 0x278 (3 x 18 words)
#
# RECEIVE (RM0440 44.3.x "Acceptance filtering", "Rx FIFOs"): a host frame waits in the bridge inbox until the next
# register access; it is then run through the filters the FIRMWARE wrote (RXGFC LSS/LSE/ANFS/ANFE/RRFS/RRFE, XIDAM,
# the filter elements in message RAM, first match wins) and, if accepted, written as an Rx element at RXF0S/RXF1S's
# put index. R0 = ESI(31) XTD(30) RTR(29) ID(28:0; standard id in 28:18); R1 = ANMF(31) FIDX(30:24) FDF(21) BRS(20)
# DLC(19:16) RXTS(15:0) (RXTS 0: no timestamp counter modelled). RXFnS: FnFL(3:0) FnGI(9:8) FnPI(17:16) FnF(24)
# RFnL(25); RXFnA (0x94/0x9C) FnAI(1:0) releases up to that element. A full FIFO in blocking mode (F0OM/F1OM=0)
# drops the frame and sets RFnL. IR: RF0N(0) RF0F(1) RF0L(2), RF1N(3) RF1F(4) RF1L(5), TC(7).
#
# TRANSMIT (44.3.x "Tx FIFO"): TXFQS TFFL(2:0) TFGI(9:8) TFQPI(17:16) TFQF(21). A TXBAR bit makes that buffer pending;
# the bridge reads its element (T0 = ESI XTD RTR ID, T1 = MM(31:24) EFC(23) FDF(21) BRS(20) DLC(19:16), data from T2)
# out of message RAM -- the bytes the firmware itself wrote there -- appends it to the outbox, and completes it at once:
# TXBTO bit set, TXBRP bit cleared, IR.TC set, get index advances. TXBCR on a pending buffer cancels it (TXBCF).
#
# NOT modelled: bit timing (frames take no bus time), arbitration, ACK/error frames, error counters, Tx event FIFO,
# timestamps, interrupt LINES (IE/ILS/ILE are stored but no IRQ is raised; 1.1.2 polls FDCan::Poll from its main loop).
#
# Bridge files (paths given by the host in bridge.json next to this run, read once at init):
#   inbox  : JSON lines {"id": int, "xtd": bool, "fdf": bool, "brs": bool, "rtr": bool, "data": hex}; the host
#            appends only while the emulation is paused, so a frame arrives at the first FDCAN2 access after resume.
#   outbox : JSON lines the bridge appends per transmitted frame, with the CPU PC of the TXBAR write.
#   events : JSON lines per received frame: accepted (fifo, index, filter) or rejected (and by what).
import json
import os

RAM = 0x4000A750
FLSSA, FLESA, RF0SA, RF1SA, TFQSA = 0x000, 0x070, 0x0B0, 0x188, 0x278
ELEM = 72
DLC_BYTES = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64]
PROTECTED = (0x0C, 0x10, 0x14, 0x1C, 0x20, 0x28, 0x48, 0x80, 0x84, 0xC0)
BRIDGE_CONFIG = os.environ.get("MOTEUS_EMU_BRIDGE", "")


def bus():
    from Antmicro.Renode.Core import EmulationManager
    return list(EmulationManager.Instance.CurrentEmulation.Machines)[0].SystemBus


def rd(offset):
    return bus().ReadDoubleWord(RAM + offset) & 0xFFFFFFFF


def wr(offset, value):
    bus().WriteDoubleWord(RAM + offset, value & 0xFFFFFFFF)


def log(path, record):
    with open(path, "a") as fh:
        fh.write(json.dumps(record, sort_keys=True) + "\n")


def cpu_pc():
    try:
        from Antmicro.Renode.Core import EmulationManager
        machine = list(EmulationManager.Instance.CurrentEmulation.Machines)[0]
        return "0x%08X" % int(machine.SystemBus.GetCPUs()[0].PC.RawValue)
    except Exception:
        return None


def virtual_time():
    try:
        from Antmicro.Renode.Core import EmulationManager
        machine = list(EmulationManager.Instance.CurrentEmulation.Machines)[0]
        return str(machine.ElapsedVirtualTime.TimeElapsed)
    except Exception:
        return None


def std_filter_match(fid, word):
    sft, sfec = (word >> 30) & 3, (word >> 27) & 7
    id1, id2 = (word >> 16) & 0x7FF, word & 0x7FF
    if sfec == 0 or sft == 3:
        return None
    if sft == 0:
        hit = id1 <= fid <= id2
    elif sft == 1:
        hit = fid in (id1, id2)
    else:
        hit = (fid & id2) == (id1 & id2)
    return sfec if hit else None


def ext_filter_match(fid, xidam, w0, w1):
    efec, id1 = (w0 >> 29) & 7, w0 & 0x1FFFFFFF
    eft, id2 = (w1 >> 30) & 3, w1 & 0x1FFFFFFF
    if efec == 0:
        return None
    masked = fid & xidam
    if eft == 0:
        hit = id1 <= masked <= id2
    elif eft == 1:
        hit = masked in (id1, id2)
    elif eft == 2:
        hit = (masked & id2) == (id1 & id2)
    else:
        hit = id1 <= fid <= id2
    return efec if hit else None


def route(frame):
    """(fifo 0/1 or None, filter index or None, why) for one frame, from the firmware's filter configuration."""
    rxgfc = regs.get(0x80, 0)
    xtd, rtr, fid = frame["xtd"], frame["rtr"], frame["id"]
    if rtr and ((rxgfc >> (0 if xtd else 1)) & 1):
        return None, None, "remote frame rejected (RXGFC.RRF%s)" % ("E" if xtd else "S")
    if not xtd:
        for index in range((rxgfc >> 16) & 0x1F):
            sfec = std_filter_match(fid, rd(FLSSA + 4 * index))
            if sfec is not None:
                return ((None, None, "standard filter %d rejects" % index) if sfec in (3,) else
                        ((0 if sfec in (1, 5) else 1 if sfec in (2, 6) else None), index, "standard filter %d" % index))
        anf = (rxgfc >> 4) & 3
    else:
        xidam = regs.get(0x84, 0x1FFFFFFF)
        for index in range((rxgfc >> 24) & 0xF):
            efec = ext_filter_match(fid, xidam, rd(FLESA + 8 * index), rd(FLESA + 8 * index + 4))
            if efec is not None:
                return ((None, None, "extended filter %d rejects" % index) if efec in (3,) else
                        ((0 if efec in (1, 5) else 1 if efec in (2, 6) else None), index, "extended filter %d" % index))
        anf = (rxgfc >> 2) & 3
    if anf == 0:
        return 0, None, "non-matching, ANF%s accepts to FIFO 0" % ("E" if xtd else "S")
    if anf == 1:
        return 1, None, "non-matching, ANF%s accepts to FIFO 1" % ("E" if xtd else "S")
    return None, None, "no filter matches and ANF%s rejects" % ("E" if xtd else "S")


def fifo_store(fifo, frame, fidx):
    base, status, irbit = (RF0SA, 0x90, 0) if fifo == 0 else (RF1SA, 0x98, 3)
    fill, put = fifos[fifo]["fill"], fifos[fifo]["put"]
    if fill >= 3:
        fifos[fifo]["lost"] = True
        regs[0x50] = regs.get(0x50, 0) | (1 << (irbit + 2))
        return None
    payload = bytearray.fromhex(frame["data"])
    dlc = next(code for code, size in enumerate(DLC_BYTES) if size >= len(payload))
    payload = payload + bytearray(DLC_BYTES[dlc] - len(payload))
    r0 = ((1 << 30) | (frame["id"] & 0x1FFFFFFF)) if frame["xtd"] else ((frame["id"] & 0x7FF) << 18)
    r0 |= (1 << 29) if frame["rtr"] else 0
    r1 = ((0 if fidx is not None else 1) << 31) | (((fidx or 0) & 0x7F) << 24)
    r1 |= (1 << 21 if frame["fdf"] else 0) | (1 << 20 if frame["brs"] else 0) | (dlc << 16)
    element = base + put * ELEM
    wr(element, r0)
    wr(element + 4, r1)
    for word in range((len(payload) + 3) // 4):
        chunk = payload[4 * word:4 * word + 4] + bytearray(4)
        wr(element + 8 + 4 * word, chunk[0] | (chunk[1] << 8) | (chunk[2] << 16) | (chunk[3] << 24))
    fifos[fifo]["put"] = (put + 1) % 3
    fifos[fifo]["fill"] = fill + 1
    regs[0x50] = regs.get(0x50, 0) | (1 << irbit) | ((1 << (irbit + 1)) if fill + 1 == 3 else 0)
    return put


def fifo_status(fifo):
    state = fifos[fifo]
    return (state["fill"] | (state["get"] << 8) | (state["put"] << 16) | ((1 << 24) if state["fill"] == 3 else 0)
            | ((1 << 25) if state["lost"] else 0))


def fifo_ack(fifo, index):
    state = fifos[fifo]
    released = (index - state["get"]) % 3 + 1
    if state["fill"] == 0 or released > state["fill"]:
        return
    state["fill"] -= released
    state["get"] = (index + 1) % 3


def pump_inbox():
    """Deliver every frame the host appended since the last access (the emulation was paused while it wrote)."""
    if not bridge or (regs.get(0x18, 1) & 1):
        return  # no bridge, or the controller is in INIT (not participating on the bus): frames are not received
    path = bridge["inbox"]
    if not os.path.exists(path) or os.path.getsize(path) <= inbox["offset"]:
        return
    with open(path, "rb") as fh:
        fh.seek(inbox["offset"])
        lines = fh.read().decode("utf-8")
        inbox["offset"] = fh.tell()
    for line in lines.splitlines():
        if not line.strip():
            continue
        frame = json.loads(line)
        fifo, fidx, why = route(frame)
        record = {"frame": frame, "accepted": fifo is not None, "why": why}
        if fifo is not None:
            record.update({"fifo": fifo, "element": fifo_store(fifo, frame, fidx)})
            if record["element"] is None:
                record.update({"accepted": False, "why": why + ", but FIFO %d is full: frame lost (RF%dL)" % (fifo, fifo)})
        log(bridge["events"], record)


def transmit(mask):
    for index in range(3):
        if not (mask >> index) & 1:
            continue
        element = TFQSA + index * ELEM
        t0, t1 = rd(element), rd(element + 4)
        xtd = bool((t0 >> 30) & 1)
        size = DLC_BYTES[(t1 >> 16) & 0xF]
        data = bytearray()
        for word in range((size + 3) // 4):
            value = rd(element + 8 + 4 * word)
            data += bytearray([value & 0xFF, (value >> 8) & 0xFF, (value >> 16) & 0xFF, (value >> 24) & 0xFF])
        frame = {"id": (t0 & 0x1FFFFFFF) if xtd else ((t0 >> 18) & 0x7FF), "xtd": xtd, "rtr": bool((t0 >> 29) & 1),
                 "esi": bool((t0 >> 31) & 1), "fdf": bool((t1 >> 21) & 1), "brs": bool((t1 >> 20) & 1),
                 "dlc": (t1 >> 16) & 0xF, "data": "".join("%02x" % b for b in data[:size]), "buffer": index,
                 "t0": "0x%08X" % t0, "t1": "0x%08X" % t1, "txbar_pc": cpu_pc(),
                 "virtual_time": virtual_time()}
        if bridge:
            log(bridge["outbox"], frame)
        regs[0xD4] = regs.get(0xD4, 0) | (1 << index)        # TXBTO: transmission occurred
        regs[0x50] = regs.get(0x50, 0) | (1 << 7)             # IR.TC
        tx["get"] = (index + 1) % 3


if request.IsInit:
    regs = {0x00: 0x32141218, 0x04: 0x87654321, 0x0C: 0x00000A33, 0x18: 0x00000001, 0x1C: 0x06000A03,
            0x44: 0x00000707, 0x84: 0x1FFFFFFF}
    fifos = [{"fill": 0, "get": 0, "put": 0, "lost": False}, {"fill": 0, "get": 0, "put": 0, "lost": False}]
    tx = {"put": 0, "get": 0}
    # WHY a dict, not a module-level int: the script runs once per access in one scope, and a `global` rebinding from
    # inside a function did not persist under Renode's IronPython (the first frame was delivered on every access).
    inbox = {"offset": 0}
    bridge = json.load(open(BRIDGE_CONFIG)) if BRIDGE_CONFIG and os.path.exists(BRIDGE_CONFIG) else None
    if bridge and os.path.exists(bridge["inbox"]):
        inbox["offset"] = os.path.getsize(bridge["inbox"])  # frames written before this boot are not on this bus
else:
    pump_inbox()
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
            new |= (value & 0xFFF4) if configurable else (cccr & 0xFFF4)
            if new & (1 << 4):
                new |= 1 << 3  # CSA follows CSR
            if not init:
                new &= ~2
            regs[0x18] = new
            if not init:
                regs[0x44] = (regs.get(0x44, 0x707) & ~0x18) | (1 << 3)  # ACT = idle
            elif not (cccr & 1):
                # RM0440 44.3.2: entering INIT does not touch the message RAM; HAL_FDCAN_Init then re-clears it and the
                # FIFO / Tx queue state is reset here (FIFO indices restart at 0 after a re-initialisation).
                for state in fifos:
                    state.update({"fill": 0, "get": 0, "put": 0, "lost": False})
                tx.update({"put": 0, "get": 0})
        elif off == 0x50:
            regs[0x50] = regs.get(0x50, 0) & ~value
        elif off == 0x94:
            fifo_ack(0, value & 3)
        elif off == 0x9C:
            fifo_ack(1, value & 3)
        elif off == 0xCC:  # TXBAR: add request for the buffers whose bit is set
            mask = value & 7
            tx["put"] = (tx["put"] + bin(mask).count("1")) % 3
            transmit(mask)
        elif off == 0xD0:  # TXBCR: cancel a pending request (none stays pending: completes as TXBCF, not TXBTO)
            regs[0xD8] = regs.get(0xD8, 0) | (value & 7 & ~regs.get(0xD4, 0))
        elif off in PROTECTED:
            if configurable:
                regs[off] = value
        elif off in (0x00, 0x04, 0x44, 0x90, 0x98, 0xC4, 0xC8, 0xD4, 0xD8):
            pass  # read-only
        else:
            regs[off] = value
    else:
        if off == 0x90:
            request.Value = fifo_status(0)
        elif off == 0x98:
            request.Value = fifo_status(1)
        elif off == 0xC4:
            pending = 0  # every request completes when it is added
            request.Value = (3 - pending) | (tx["get"] << 8) | (tx["put"] << 16)
        elif off == 0xC8:
            request.Value = 0  # TXBRP: nothing stays pending
        else:
            request.Value = regs.get(off, 0)
