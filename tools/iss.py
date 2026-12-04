"""Cycle-level ProtoCore reference. step() returns registered pads just after the edge.

Direct bus operations take no clocks. The bit-level host port uses the same bus
decode. Engine decisions see pre-edge pins, timestamp, flags and FIFO contents.
"""
from collections import deque
from dataclasses import dataclass, field

from . import isa_constants as isa


def _bit(value, n):
    return (value >> n) & 1


def _replace(value, base, width, bits):
    mask = (1 << width) - 1
    return (value & ~(mask << base)) | ((bits & mask) << base)


def _pinbus(value, base, width, bits):
    for i in range(width):
        pin = (base + i) & 15
        if pin != 15:
            value = _replace(value, pin, 1, bits >> i)
    return value


@dataclass
class Engine:
    clkdiv: int = 1
    execctrl: int = (isa.IMEM_DEPTH - 1) << 6
    pinctrl: int = 0
    btu_cfg: int = 0
    crc_poly: int = 0
    crc_init: int = 0
    crc: int = 0
    pc: int = 0
    x: int = 0
    y: int = 0
    osr: int = 0
    isr: int = 0
    osr_cnt: int = 8
    isr_cnt: int = 0
    out: int = 0
    oe: int = 0
    div_cnt: int = 0
    delay_cnt: int = 0
    timeout_flag: bool = False
    btu_flag: bool = False
    irq_wait: bool = False
    nrzi_tx: int = 0
    nrzi_rx: int = 0
    last_bit: int = 0
    run_cnt: int = 0
    rx_last_bit: int = 0
    rx_run_cnt: int = 0
    manch_phase: bool = False
    rs_prev: int = 0
    prev_pins: int = 0
    tx: deque = field(default_factory=deque)
    rx: deque = field(default_factory=deque)

    @property
    def crc_mask(self):
        return (1 << (((self.btu_cfg >> 8) & 15) + 1)) - 1

    def reset_btu(self):
        self.crc = self.crc_init & self.crc_mask
        self.nrzi_tx = self.nrzi_rx = self.run_cnt = self.rx_run_cnt = 0
        self.last_bit = self.rx_last_bit = 0
        self.manch_phase = False

    def restart(self):
        self.pc = self.execctrl & 63
        self.div_cnt = self.delay_cnt = self.osr = self.isr = self.isr_cnt = 0
        self.x = self.y = 0
        self.osr_cnt = 8
        self.irq_wait = self.timeout_flag = self.btu_flag = False
        self.tx.clear()
        self.rx.clear()
        self.reset_btu()

    def feed_crc(self, bit, force=False):
        if not force and not self.btu_cfg & 64:
            return
        if self.btu_cfg & 128:
            feedback = (self.crc & 1) ^ bit
            shifted = self.crc >> 1
        else:
            feedback = _bit(self.crc, (self.btu_cfg >> 8) & 15) ^ bit
            shifted = self.crc << 1
        self.crc = (shifted ^ (self.crc_poly if feedback else 0)) & self.crc_mask

    def tx_symbol(self, bit):
        """Return (pad level, instruction complete). Commit CRC once per real bit."""
        mode = self.btu_cfg & 3
        limit = (self.btu_cfg >> 2) & 7
        stuff = bool(limit and self.run_cnt == limit and self.btu_cfg & 32)
        symbol = 1 - self.last_bit if stuff else bit
        level = symbol
        if mode == 1:
            self.nrzi_tx ^= symbol ^ (1 - _bit(self.btu_cfg, 12))
            level = self.nrzi_tx
        elif mode == 2:
            if not self.manch_phase:
                self.manch_phase = True
                return symbol, False
            self.manch_phase = False
            level ^= 1
        self.run_cnt = min(self.run_cnt + 1, 7) if symbol == self.last_bit else 1
        self.last_bit = symbol
        if stuff:
            self.btu_flag = True
            return level, False
        if limit and self.run_cnt == limit and not self.btu_cfg & 32:
            self.btu_flag = True
        self.feed_crc(bit)
        return level, True

    def rx_symbol(self, level):
        bit = level
        if self.btu_cfg & 3 == 1:
            bit = int(level == self.nrzi_rx) ^ _bit(self.btu_cfg, 12)
            self.nrzi_rx = level
        limit = (self.btu_cfg >> 2) & 7
        discard = bool(limit and self.rx_run_cnt == limit and self.btu_cfg & 32)
        same = bit == self.rx_last_bit
        self.rx_last_bit = bit
        if discard:
            self.rx_run_cnt = 1
            if same:
                self.btu_flag = True
            return None
        self.rx_run_cnt = min(self.rx_run_cnt + 1, 7) if same else 1
        self.feed_crc(bit)
        return bit


class ProtoCoreCoreModel:
    """Direct register interface plus a chip clock, without host SPI framing."""
    def __init__(self):
        self.engines = [Engine() for _ in range(isa.NUM_ENGINES)]
        self.imem = [0] * isa.IMEM_DEPTH
        self.imem_addr = self.run = self.irq_flags = self.ts_cnt = 0
        self.od = self.owner_lo = self.owner_hi = 0
        self.uo_out = self.uio_out = self.uio_oe = 0
        self.ui_meta = self.ui_sync = 1
        self.uio_meta = self.uio_sync = 0
        self.miso = 0

    def load_program(self, program):
        self.imem[program.origin:program.origin + len(program.words)] = program.words

    def _sm_addr(self, addr):
        sm, offset = divmod(addr - isa.SM_REG_BASE, isa.SM_REG_STRIDE)
        return (self.engines[sm], offset) if 0 <= sm < isa.NUM_ENGINES else (None, offset)

    def write_reg(self, addr, val):
        val &= 0xffff
        g, r = isa.GLOBAL_REGS, isa.SM_REGS
        if addr == g["CTRL"]:
            self.run = val & 15
            for k, e in enumerate(self.engines):
                if _bit(val, 4 + k):
                    e.restart()
                if _bit(val, 8 + k):
                    e.div_cnt = 0
            if val & 0x1000:
                self.ts_cnt = 0
        elif addr == g["IRQ_REG"]:
            self.irq_flags = (self.irq_flags & ~val) | ((val >> 12) & 15)
            for k, e in enumerate(self.engines):
                if _bit(val, k + 4):
                    e.timeout_flag = False
                if _bit(val, k + 8):
                    e.btu_flag = False
        elif addr == g["IMEM_ADDR"]:
            self.imem_addr = val & (isa.IMEM_DEPTH - 1)
        elif addr == g["IMEM_DATA"]:
            self.imem[self.imem_addr] = val
            self.imem_addr = (self.imem_addr + 1) & (isa.IMEM_DEPTH - 1)
        elif addr == g["OD_MASK"]:
            self.od = val
        elif addr == g["PIN_OWNER_LO"]:
            self.owner_lo = val
        elif addr == g["PIN_OWNER_HI"]:
            self.owner_hi = val & 0x3fff
        else:
            e, offset = self._sm_addr(addr)
            if e is None:
                return
            if offset == r["CLKDIV"]:
                e.clkdiv = val
            elif offset == r["EXECCTRL"]:
                mask = isa.IMEM_DEPTH - 1
                e.execctrl = (val & 0xf000) | (((val >> 6) & mask) << 6) | (val & mask)
            elif offset == r["PINCTRL"]:
                e.pinctrl = val
            elif offset == r["TX_FIFO"] and len(e.tx) < isa.FIFO_DEPTH:
                e.tx.append(val & 255)
            elif offset == r["BTU_CFG"]:
                e.btu_cfg = val & 0x3fff
            elif offset == r["CRC_POLY"]:
                e.crc_poly = val
            elif offset == r["CRC_INIT"]:
                e.crc_init = val
                e.crc = val & e.crc_mask

    def read_reg(self, addr):
        g, r = isa.GLOBAL_REGS, isa.SM_REGS
        if addr == g["STATUS"]:
            return sum((int(len(e.tx) == isa.FIFO_DEPTH) | int(not e.tx) << 4 |
                        int(len(e.rx) == isa.FIFO_DEPTH) << 8 | int(not e.rx) << 12) << k
                       for k, e in enumerate(self.engines))
        if addr == g["IRQ_REG"]:
            return self.irq_flags | sum((int(e.timeout_flag) << 4 | int(e.btu_flag) << 8) << k
                                        for k, e in enumerate(self.engines))
        global_values = {"CTRL": self.run, "IMEM_ADDR": self.imem_addr,
                         "IMEM_DATA": self.imem[self.imem_addr], "OD_MASK": self.od,
                         "PIN_OWNER_LO": self.owner_lo, "PIN_OWNER_HI": self.owner_hi,
                         "TS_CNT": self.ts_cnt, "VERSION": 0x5043,
                         "CAPABILITY": isa.IMEM_DEPTH // 16 << 12 | isa.NUM_ENGINES << 8 | 1}
        for name, value in global_values.items():
            if addr == g[name]:
                return value
        e, offset = self._sm_addr(addr)
        if e is None:
            return 0
        if offset == r["RX_FIFO"]:
            return 256 | e.rx.popleft() if e.rx else 0
        return {r["CLKDIV"]: e.clkdiv, r["EXECCTRL"]: e.execctrl, r["PINCTRL"]: e.pinctrl,
                r["TX_FIFO"]: len(e.tx) << 8 | len(e.rx), r["PC_STATE"]: e.pc << 8 | e.x,
                r["BTU_CFG"]: e.btu_cfg, r["CRC_POLY"]: e.crc_poly, r["CRC_INIT"]: e.crc_init,
                r["CRC_VAL"]: e.crc}.get(offset, 0)

    def _pins(self, e):
        if e.btu_cfg & 0x2000:
            return ((self.uo_out >> 1) << 8 | (self.uio_out & self.uio_oe) |
                    (self.uio_sync & ~self.uio_oe))
        return (self.ui_sync >> 3) << 8 | self.uio_sync

    def _pads(self):
        data = oe = dedicated = 0
        owners = self.owner_lo | self.owner_hi << 16
        for p in range(15):
            k = (owners >> (p * 2)) & 3
            e = self.engines[k]
            raw = _bit(e.out, p)
            if p >= 8:
                dedicated |= raw << (p - 7)
            else:
                raw ^= _bit(self.od, p + 8)
                if _bit(self.od, p):
                    oe |= (_bit(self.run, k) & (1 - raw)) << p
                else:
                    data |= raw << p
                    oe |= _bit(e.oe, p) << p
        return dedicated, data, oe

    def _execute(self, e, pins, source, source_ready, rx_full, irq, ts, status):
        """One engine tick. Return IRQ set/clear masks to resolve at the chip edge."""
        if e.delay_cnt:
            e.delay_cnt -= 1
            return 0, 0
        w = self.imem[e.pc]
        op, side, delay, a = w >> 13, w >> 11 & 3, w >> 8 & 7, w & 255
        sel = a >> 5
        outbase, inbase = e.pinctrl & 15, e.pinctrl >> 4 & 15
        inputs = ((pins | pins << 16) >> inbase) & 255
        old_side = _bit(e.out, e.pinctrl >> 8 & 15)
        jump_pin = _bit(pins, e.pinctrl >> 12)
        mask = isa.IMEM_DEPTH - 1
        next_pc = e.execctrl & mask if e.pc == (e.execctrl >> 6 & mask) else (e.pc + 1) & mask
        irq_set = irq_clear = 0
        if op == isa.OPCODES["JMP"]:
            cond = delay
            taken = (True, e.x == 0, e.x != 0, e.y == 0, e.y != 0, jump_pin,
                     e.osr_cnt < 8, status & 12)[cond]
            if cond == 2:
                e.x = (e.x - 1) & 255
            if cond == 4:
                e.y = (e.y - 1) & 255
            if taken:
                next_pc = a & mask
                if cond == 7:
                    e.timeout_flag = e.btu_flag = False
            delay = a >> 6
        elif op == isa.OPCODES["WAIT"]:
            pol, src, idx = a >> 7, sel & 3, a & 15
            pin = (inbase + (idx & 7 if src == 3 else idx)) & 15
            if src == 2:
                ready = _bit(irq, idx & 3) == pol
            elif src == 3:
                ready = _bit(pins, pin) == pol and _bit(e.prev_pins, pin) != pol
            else:
                ready = _bit(pins, idx if src == 1 else pin) == pol
            if not ready:
                if not a & 16:
                    return 0, 0
                if e.y:
                    e.y -= 1
                    return 0, 0
                e.timeout_flag = True
            elif src == 2 and pol and idx & 8:
                irq_clear = 1 << (idx & 3)
        elif op in (isa.OPCODES["IN"], isa.OPCODES["OUT"]):
            n = min(a & 15 or 8, 8)
            if a & 16 or (op == isa.OPCODES["OUT"] and sel in (6, 7)):
                n = 1
            mask = (1 << n) - 1
            transform = bool(a & 16 and n == 1)
            if op == isa.OPCODES["IN"]:
                bits = (inputs, e.x, e.y, 0, e.isr, e.osr, e.crc, ts)[sel] & mask
                if transform:
                    bits = e.rx_symbol(bits)
                if bits is not None:
                    if e.execctrl & 0x8000:
                        e.isr = e.isr >> n | bits << (8 - n)
                    else:
                        e.isr = ((e.isr << n) | bits) & 255
                    e.isr_cnt = min(8, e.isr_cnt + n)
            else:
                right = bool(e.execctrl & 0x4000)
                bits = (e.osr if right else e.osr >> (8 - n)) & mask
                complete = True
                if transform and sel != 6:
                    bits, complete = e.tx_symbol(bits)
                if sel == 7 or (sel == 0 and transform and e.btu_cfg & 3 == 3):
                    e.out = _pinbus(e.out, outbase, 2, (bits & 1) | ((1 - (bits & 1)) << 1))
                elif sel == 0:
                    e.out = _pinbus(e.out, outbase, n, bits)
                elif sel == 1:
                    e.oe = _pinbus(e.oe, outbase, n, bits)
                if not complete:
                    return 0, 0
                if sel == 2:
                    e.x = bits
                elif sel == 3:
                    e.y = bits
                elif sel == 5:
                    next_pc = bits & mask
                elif sel == 6:
                    e.feed_crc(bits & 1, force=True)
                e.osr = e.osr >> n if right else (e.osr << n) & 255
                e.osr_cnt = min(8, e.osr_cnt + n)
        elif op == isa.OPCODES["FIFO"]:
            conditional, block = bool(a & 64), bool(a & 32)
            if a & 128:
                if not conditional or e.osr_cnt >= 8:
                    if not source_ready and block:
                        return 0, 0
                    if source_ready:
                        e.osr = source.popleft()
                        e.osr_cnt = 0
            elif not conditional or e.isr_cnt >= 8:
                if rx_full and block:
                    return 0, 0
                if not rx_full:
                    e.rx.append({1: ts, 2: ts >> 8, 3: e.crc, 4: e.crc >> 8}.get(a & 31, e.isr) & 255)
                    if (a & 31) not in (1, 2, 3, 4):
                        e.isr = e.isr_cnt = 0
        elif op == isa.OPCODES["MOV"]:
            src, action = a & 7, a >> 3 & 3
            if src == 7:
                bits = ((ts if action & 1 else e.crc) >> (8 if action & 2 else 0)) & 255
            else:
                bits = (inputs, e.x, e.y, 0, status, e.isr, e.osr)[src]
                if action == 1:
                    bits ^= 255
                elif action == 2:
                    bits = int(f"{bits:08b}"[::-1], 2)
            if sel == 0:
                e.out = _pinbus(e.out, outbase, 8, bits)
            elif sel == 1:
                e.x = bits
            elif sel == 2:
                e.y = bits
            elif sel == 3:
                e.oe = _pinbus(e.oe, outbase, 8, bits)
            elif sel == 4:
                next_pc = bits & mask
            elif sel == 5:
                e.isr, e.isr_cnt = bits, 0
            elif sel == 6:
                e.osr, e.osr_cnt = bits, 0
            else:
                e.reset_btu()
        elif op == isa.OPCODES["IRQ"]:
            mode, flag = (a >> 4) & 3, 1 << (a & 3)
            if mode == 0:
                if a & 128:
                    irq_clear = flag
                elif a & 64:
                    if not e.irq_wait:
                        e.irq_wait = True
                        return flag, 0
                    if irq & flag:
                        return 0, 0
                    e.irq_wait = False
                else:
                    irq_set = flag
            elif mode == 1:
                e.reset_btu()
            elif mode == 2:
                e.div_cnt = 0
            else:
                e.isr = (ts >> (8 if a & 1 else 0)) & 255
                e.isr_cnt = 8
        else:
            imm = a & 31
            if sel == 0:
                e.out = _pinbus(e.out, outbase, 5, imm)
            elif sel == 1:
                e.oe = _pinbus(e.oe, outbase, 5, imm)
            elif sel == 2:
                e.x = imm
            elif sel == 3:
                e.y = imm
            elif sel == 4:
                e.x = (e.x & 31) | ((imm & 7) << 5)
            elif sel == 5:
                e.y = (e.y & 31) | ((imm & 7) << 5)
            elif sel == 6:
                e.out = _pinbus(e.out, outbase, 2, imm)
                e.oe = _pinbus(e.oe, outbase, 2, 3)
            else:
                delay = (imm + 1) * 4
        if side:
            p = e.pinctrl >> 8 & 15
            # Concurrent writes use the pre-edge level for TOGGLE.
            level = (1 - old_side) if side == 3 else side - 1
            e.out = _pinbus(e.out, p, 1, level)
        e.pc = next_pc
        e.delay_cnt = delay
        return irq_set, irq_clear

    def _host(self):
        return None

    def step(self, ui_in=1, uio_in=0, rst_n=1):
        if not rst_n:
            memory = self.imem
            self.__init__()
            self.imem = memory
            return 0, 0, 0
        dedicated, data, oe = self._pads()
        inputs = [self._pins(e) for e in self.engines]
        counts = [(len(e.tx), len(e.rx)) for e in self.engines]
        # Host RX reads take priority over competing linked consumers.
        self._host_claim = None
        transfer = self._host()
        ctrl = transfer[1] if transfer and transfer[0] == isa.GLOBAL_REGS["CTRL"] else 0
        irq_write = transfer is not None and transfer[0] == isa.GLOBAL_REGS["IRQ_REG"]
        flags = transfer[1] if irq_write else 0
        full = [rx == isa.FIFO_DEPTH for _, rx in counts]
        available = [bool(rx) and k != self._host_claim for k, (_, rx) in enumerate(counts)]
        sets, clears = (flags >> 12) & 15, flags & 15
        for k, (e, pins) in enumerate(zip(self.engines, inputs)):
            p = ((e.pinctrl >> 4 & 15) + (e.clkdiv >> 12 & 3)) & 15
            rs_pin = _bit(pins, p)
            # MOV STATUS and JMP FLAG see old flags. An engine event on the
            # same edge as a host W1C wins over the host clear.
            status = (int(not counts[k][0]) | int(not counts[k][1]) << 1 |
                      int(e.timeout_flag) << 2 | int(e.btu_flag) << 3)
            if _bit(flags, 4 + k):
                e.timeout_flag = False
            if _bit(flags, 8 + k):
                e.btu_flag = False
            tick = False
            if _bit(self.run, k):
                tick = e.div_cnt == 0
                div = max(e.clkdiv & 4095, 1)
                e.div_cnt = 0 if e.div_cnt >= div - 1 else e.div_cnt + 1
                if e.clkdiv & 0x8000 and rs_pin != e.rs_prev and rs_pin == _bit(e.clkdiv, 14):
                    e.div_cnt = 0
                if tick and not _bit(ctrl, k + 4):
                    link = e.execctrl >> 12 & 3
                    peer = (k + link) % isa.NUM_ENGINES
                    source = self.engines[peer].rx if link else e.tx
                    ready = available[peer] if link else counts[k][0]
                    before = len(source)
                    set_mask, clear_mask = self._execute(e, pins, source, ready, full[k],
                                                          self.irq_flags, self.ts_cnt, status)
                    if link and len(source) < before:
                        available[peer] = False
                    sets |= set_mask
                    clears |= clear_mask
            if tick or not _bit(self.run, k):
                e.prev_pins = pins
            e.rs_prev = rs_pin
        self.irq_flags = (self.irq_flags & ~clears) | sets
        self.ts_cnt = (self.ts_cnt + 1) & 65535
        if transfer is not None and not irq_write:
            self.write_reg(*transfer)
        self.ui_meta, self.ui_sync = ui_in & 255, self.ui_meta
        self.uio_meta, self.uio_sync = uio_in & 255, self.uio_meta
        self.uo_out, self.uio_out, self.uio_oe = dedicated | self.miso, data, oe
        return self.uo_out, self.uio_out, self.uio_oe


class ProtoCoreISS(ProtoCoreCoreModel):
    """Complete chip model including synchronized, burst-capable Mode 0 SPI."""
    def __init__(self):
        super().__init__()
        self.pending_read = self.pending_write = None
        self.sck_prev = self.spi_count = self.spi_rx = self.spi_tx = self.spi_cmd = 0

    def _host(self):
        old_tx = self.spi_tx
        transfer, self.pending_write = self.pending_write, None
        if self.pending_read is not None:
            addr = self.pending_read
            self.pending_read = None
            e, offset = self._sm_addr(addr)
            if e is not None and offset == isa.SM_REGS["RX_FIFO"]:
                self._host_claim = (addr - isa.SM_REG_BASE) // isa.SM_REG_STRIDE
            self.spi_tx = self.read_reg(addr)
        cs, sck, mosi = self.ui_sync & 1, _bit(self.ui_sync, 1), _bit(self.ui_sync, 2)
        rising, falling = sck > self.sck_prev, sck < self.sck_prev
        self.sck_prev = sck
        if cs:
            self.spi_count = self.spi_rx = self.spi_tx = self.miso = 0
        elif rising and self.spi_count < 24:
            self.spi_rx = (self.spi_rx << 1 | mosi) & 65535
            self.spi_count += 1
            if self.spi_count == 8:
                self.spi_cmd = self.spi_rx & 255
                if not self.spi_cmd & 128:
                    self.pending_read = self.spi_cmd
            elif self.spi_count == 24 and self.spi_cmd & 128:
                addr = self.spi_cmd & 127
                e, offset = self._sm_addr(addr)
                if addr == isa.GLOBAL_REGS["IMEM_DATA"] or (e and offset == isa.SM_REGS["TX_FIFO"]):
                    self.spi_count = 8
                self.pending_write = addr, self.spi_rx
        elif falling and 8 <= self.spi_count < 24 and not self.spi_cmd & 128:
            self.miso = old_tx >> 15
            self.spi_tx = (old_tx << 1) & 65535
        elif falling:
            self.miso = 0
        return transfer
