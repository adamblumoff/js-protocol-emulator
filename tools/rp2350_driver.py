"""MicroPython register driver for ProtoCore on the Tiny Tapeout demo board.

Pass configured machine.SPI and machine.Pin objects for the board wiring.
SCK/MOSI/CS drive ui_in[1]/[2]/[0], MISO reads uo_out[0]. Use mode 0,
MSB first, and allow at least three chip clocks per half SCK period. Select
the project and start its clock on the demo board before using this driver.
Copy this file and isa_constants.py together onto the RP2350.
"""
import struct

try:
    from . import isa_constants as isa
except ImportError:
    import isa_constants as isa


class ProtoCoreDriver:
    def __init__(self, spi, cs):
        self.spi = spi
        self.cs = cs
        self.cs.value(1)

    def _frame(self, addr, value=None):
        if not 0 <= addr < 128:
            raise ValueError("invalid register address")
        tx = bytearray(3)
        rx = bytearray(3)
        tx[0] = addr
        if value is not None:
            if not 0 <= value <= 65535:
                raise ValueError("invalid register value")
            tx[0] |= 128
            tx[1], tx[2] = value >> 8, value & 255
        self.cs.value(0)
        try:
            self.spi.write_readinto(tx, rx)
        finally:
            self.cs.value(1)
        return rx[1] << 8 | rx[2]

    def read_reg(self, addr):
        return self._frame(addr)

    def write_reg(self, addr, value):
        self._frame(addr, value)

    def _xfer(self, tx):
        """One CS-low frame of arbitrary length; returns the MISO bytes."""
        rx = bytearray(len(tx))
        self.cs.value(0)
        try:
            self.spi.write_readinto(tx, rx)
        finally:
            self.cs.value(1)
        return rx

    def write_burst(self, addr, values):
        """Burst write: one frame, every 16 further bits write the same register."""
        frame = bytearray(1 + 2 * len(values))
        frame[0] = addr | 128
        for n, v in enumerate(values):
            if not 0 <= v <= 65535:
                raise ValueError("invalid register value")
            frame[1 + 2 * n], frame[2 + 2 * n] = v >> 8, v & 255
        self._xfer(frame)

    def read_burst(self, addr, count):
        """Burst read of `count` words from one register in a single frame. Each
        word's side effect (RX_FIFO pop, SRAM_DATA increment) happens exactly once."""
        rx = self._xfer(bytearray([addr]) + bytearray(2 * count))
        return list(struct.unpack_from(">%dH" % count, rx, 1)) if count else []

    # ------------------------------------------------------------------ global config
    def sys_cfg(self, sram_en=None, pair01=None, pair23=None, imem_bcast=None):
        """Read-modify-write SYS_CFG; returns the new value."""
        addr = isa.GLOBAL_REGS["SYS_CFG"]
        value = self.read_reg(addr)
        for bit, flag in ((0, sram_en), (1, pair01), (2, pair23), (3, imem_bcast)):
            if flag is not None:
                value = (value | 1 << bit) if flag else (value & ~(1 << bit))
        self.write_reg(addr, value)
        return value

    def upload(self, words, origin=0, verify=True, bank=None):
        """Load IMEM. bank=None broadcasts words origin..31 to all four banks
        (v1 behaviour, imem_bcast = 1). bank=k writes bank k only, starting at
        word `origin` (0..63): a 64-word pair-mode program for engine 0 (2)
        uses bank=0 (2) and runs on into bank 1 (3). Verification reads back
        while the banks are idle (a running bank reads 0)."""
        words = list(words)
        if any(not 0 <= w <= 65535 for w in words):
            raise ValueError("invalid instruction word")
        if bank is None:
            if not 0 <= origin < isa.IMEM_DEPTH or len(words) > isa.IMEM_DEPTH - origin:
                raise ValueError("program exceeds IMEM")
            self.sys_cfg(imem_bcast=True)
            start = origin
        else:
            if not 0 <= bank < isa.IMEM_BANKS or not 0 <= origin < 2 * isa.IMEM_DEPTH:
                raise ValueError("invalid bank or origin")
            start = bank * isa.IMEM_DEPTH + origin
            if start + len(words) > isa.IMEM_BANKS * isa.IMEM_DEPTH:
                raise ValueError("program exceeds IMEM")
            self.sys_cfg(imem_bcast=False)
        addr, data = isa.GLOBAL_REGS["IMEM_ADDR"], isa.GLOBAL_REGS["IMEM_DATA"]
        self.write_reg(addr, start)
        self.write_burst(data, words)
        if verify:
            for n, expected in enumerate(words):
                pc = start + n
                self.write_reg(addr, pc)
                actual = self.read_reg(data)
                if actual != expected:
                    raise OSError("IMEM[%d]: expected %04x, read %04x" % (pc, expected, actual))

    @staticmethod
    def _reg(sm, name):
        if not 0 <= sm < isa.NUM_ENGINES:
            raise ValueError("invalid engine")
        return isa.sm_reg(sm, isa.SM_REGS[name])

    def configure(self, sm, wrap_bot, wrap_top, clkdiv=1, in_base=0, out_base=0,
                  sideset_pin=0, jmp_pin=0, tx_src=0, in_right=False, out_right=False,
                  btu_cfg=0, crc_poly=0, crc_init=0, shiftctrl=None, clkfrac=None,
                  btu_cfg2=None, sync_cfg=None, crc_res=None):
        """Write an engine's configuration. The v2 registers (SHIFTCTRL, CLKFRAC,
        BTU_CFG2, SYNC_CFG, CRC_RES) are only written when given."""
        if not 0 <= wrap_bot <= wrap_top < 2 * isa.IMEM_DEPTH or not 0 <= tx_src <= 3:
            raise ValueError("invalid wrap range or linked FIFO")
        if any(not 0 <= p <= 15 for p in (in_base, out_base, sideset_pin, jmp_pin)):
            raise ValueError("invalid virtual pin")
        self.write_reg(self._reg(sm, "CLKDIV"), clkdiv)
        self.write_reg(self._reg(sm, "EXECCTRL"),
                       wrap_bot | wrap_top << 6 | tx_src << 12 |
                       int(bool(out_right)) << 14 | int(bool(in_right)) << 15)
        self.write_reg(self._reg(sm, "PINCTRL"),
                       out_base | in_base << 4 | sideset_pin << 8 | jmp_pin << 12)
        self.write_reg(self._reg(sm, "BTU_CFG"), btu_cfg)
        self.write_reg(self._reg(sm, "CRC_POLY"), crc_poly)
        self.write_reg(self._reg(sm, "CRC_INIT"), crc_init)
        for name, value in (("SHIFTCTRL", shiftctrl), ("CLKFRAC", clkfrac),
                            ("BTU_CFG2", btu_cfg2), ("SYNC_CFG", sync_cfg), ("CRC_RES", crc_res)):
            if value is not None:
                self.write_reg(self._reg(sm, name), value)

    @staticmethod
    def shiftctrl(autopush=False, autopull=False, push_thr=8, pull_thr=8, wrap_cond=0):
        """Encode SHIFTCTRL (thresholds 1..8)."""
        if not (1 <= push_thr <= 8 and 1 <= pull_thr <= 8 and 0 <= wrap_cond <= 3):
            raise ValueError("invalid SHIFTCTRL field")
        return (int(bool(autopush)) | int(bool(autopull)) << 1 | (push_thr & 7) << 2 |
                (pull_thr & 7) << 5 | wrap_cond << 8)

    def enable(self, sm, run=True, restart=False):
        self._reg(sm, "CLKDIV")
        ctrl = isa.GLOBAL_REGS["CTRL"]
        running = self.read_reg(ctrl) & 15
        running = (running | 1 << sm) if run else (running & ~(1 << sm))
        self.write_reg(ctrl, running | (int(bool(restart)) << (sm + 4)))

    def put(self, sm, byte):
        """Nonblocking push. Return False if the host TX FIFO is full."""
        addr = self._reg(sm, "TX_FIFO")
        if not 0 <= byte <= 255:
            raise ValueError("invalid TX byte")
        if self.read_reg(isa.GLOBAL_REGS["STATUS"]) & (1 << sm):
            return False
        self.write_reg(addr, byte)
        return True

    def get(self, sm):
        """Nonblocking pop. Return None when the RX FIFO is empty."""
        value = self.read_reg(self._reg(sm, "RX_FIFO"))
        return (value & 255) if value & 256 else None

    # ------------------------------------------------------------------ SRAM mailbox
    def sram_write(self, bank, word, values):
        """Burst-write 16-bit words to SRAM bank 0/1 starting at `word`."""
        if bank not in (0, 1) or not 0 <= word < isa.SRAM_WORDS:
            raise ValueError("invalid SRAM address")
        self.write_reg(isa.GLOBAL_REGS["SRAM_ADDR"], bank << 8 | word)
        self.write_burst(isa.GLOBAL_REGS["SRAM_DATA"], list(values))

    def sram_read(self, bank, word, count):
        """Burst-read `count` words in one SPI frame. The frame also captures
        the word after the last one (read-ahead), so that word should hold a
        defined value."""
        if bank not in (0, 1) or not 0 <= word < isa.SRAM_WORDS:
            raise ValueError("invalid SRAM address")
        self.write_reg(isa.GLOBAL_REGS["SRAM_ADDR"], bank << 8 | word)
        return self.read_burst(isa.GLOBAL_REGS["SRAM_DATA"], count)

    def sram_status(self):
        v = self.read_reg(isa.GLOBAL_REGS["SRAM_STATUS"])
        return {"busy": v & 1, "underrun": v >> 1 & 1, "la_locked": v >> 2 & 1,
                "dropped": v >> 3 & 1}

    # ------------------------------------------------------------------ DMA
    @staticmethod
    def _dma(ch, name):
        if ch not in ("A", "B"):
            raise ValueError("DMA channel is 'A' or 'B'")
        return isa.GLOBAL_REGS["DMA_%s_%s" % (ch, name)]

    def dma_setup(self, ch, sm, tx, base, length, chunk=False, trig_flag=None,
                  done_flag=None, commit_flag=None, go=True):
        """Configure DMA channel 'A'/'B' between engine `sm`'s FIFO and bank 0
        bytes base..base+length-1. trig_flag: start when flags[n] is set (auto-
        cleared). done_flag: also set flags[n] on completion. commit_flag: RX
        stop / TX chunk commit flag (LEN.CMT_EN)."""
        if not 0 <= sm < isa.NUM_ENGINES or not 0 <= base < 512 or not 0 <= length < 1024:
            raise ValueError("invalid DMA parameters")
        f = isa.field
        ctrl = f("DMA_CTRL", "SM", sm) | f("DMA_CTRL", "TX", int(bool(tx))) | \
            f("DMA_CTRL", "CHUNK", int(bool(chunk)))
        if trig_flag is not None:
            ctrl |= f("DMA_CTRL", "TRIG_EN", 1) | f("DMA_CTRL", "TRIG_SEL", trig_flag)
        if done_flag is not None:
            ctrl |= f("DMA_CTRL", "DONE_EN", 1) | f("DMA_CTRL", "DONE_SEL", done_flag)
        ln = f("DMA_LEN", "LEN", length)
        if commit_flag is not None:
            ln |= f("DMA_LEN", "CMT_EN", 1) | f("DMA_LEN", "CMT_SEL", commit_flag)
        self.write_reg(self._dma(ch, "CTRL"), ctrl | f("DMA_CTRL", "ABORT", 1))
        self.write_reg(self._dma(ch, "CUR"), 0xE000)
        self.write_reg(self._dma(ch, "BASE"), base)
        self.write_reg(self._dma(ch, "LEN"), ln)
        if go:
            self.write_reg(self._dma(ch, "CTRL"), ctrl | f("DMA_CTRL", "GO", 1))
        return ctrl

    def dma_go(self, ch, ctrl):
        self.write_reg(self._dma(ch, "CTRL"), ctrl | isa.field("DMA_CTRL", "GO", 1))

    def dma_commit(self, ch, ctrl):
        self.write_reg(self._dma(ch, "CTRL"), ctrl | isa.field("DMA_CTRL", "COMMIT", 1))

    def dma_abort(self, ch):
        self.write_reg(self._dma(ch, "CTRL"), isa.field("DMA_CTRL", "ABORT", 1))

    def dma_status(self, ch):
        v = self.read_reg(self._dma(ch, "CUR"))
        return {"count": v & 0x3FF, "armed": v >> 10 & 1, "busy": v >> 12 & 1,
                "done": v >> 13 & 1, "ovf": v >> 14 & 1, "conflict": v >> 15 & 1}

    def dma_wait(self, ch, polls=1000):
        for _ in range(polls):
            st = self.dma_status(ch)
            if st["done"]:
                return st
        raise OSError("DMA %s did not finish" % ch)

    # ------------------------------------------------------------------ CRC-32
    def crc32_config(self, src=0, reflect=True, init_ones=True, xorout_ones=True,
                     append_fcs=False, poly=None, residue=None, init=True):
        """Attach CRC-32 to DMA A/B or MRX (src 0 = detached). Defaults are
        IEEE 802.3 (reflected 0xEDB88320, residue 0xDEBB20E3)."""
        src = {0: 0, None: 0, "A": 1, "B": 2, "MRX": 3}[src]
        g = isa.GLOBAL_REGS
        if poly is not None:
            self.write_reg(g["CRC32_POLY_LO"], poly & 0xFFFF)
            self.write_reg(g["CRC32_POLY_HI"], poly >> 16)
        if residue is not None:
            self.write_reg(g["CRC32_RES_LO"], residue & 0xFFFF)
            self.write_reg(g["CRC32_RES_HI"], residue >> 16)
        ctrl = (src | int(bool(reflect)) << 2 | int(bool(init_ones)) << 3 |
                int(bool(xorout_ones)) << 4 | int(bool(append_fcs)) << 5)
        self.write_reg(g["CRC32_CTRL"], ctrl | int(bool(init)) << 6)
        return ctrl

    def crc32_value(self):
        g = isa.GLOBAL_REGS
        return self.read_reg(g["CRC32_VAL_HI"]) << 16 | self.read_reg(g["CRC32_VAL_LO"])

    # ------------------------------------------------------------------ logic analyzer
    def la_arm(self, presc=0, src_sel=0, tick_sm=None, trig_mode=0, trig_flag=0,
               trig_mask=0, trig_value=0, post=0, cap_mask=0xFF):
        """Arm the RLE logic analyzer on bank 1. tick_sm=None samples every
        presc+1 clocks, else on engine tick_sm's tick. post = words written after
        the trigger (0 = 256). trig_mode 0 immediate, 1 pattern, 2 flag, 3 either."""
        g = isa.GLOBAL_REGS
        self.write_reg(g["LA_CTRL"], isa.field("LA_CTRL", "STOP", 1))
        self.write_reg(g["LA_PRESC"], presc)
        self.write_reg(g["LA_TRIG"], trig_mask << 8 | trig_value)
        self.write_reg(g["LA_POST"], cap_mask << 8 | (post & 0xFF))
        ctrl = (1 | src_sel << 1 | int(tick_sm is not None) << 2 | (tick_sm or 0) << 3 |
                trig_mode << 5 | trig_flag << 7)
        self.write_reg(g["LA_CTRL"], ctrl)

    def la_stop(self):
        self.write_reg(isa.GLOBAL_REGS["LA_CTRL"], isa.field("LA_CTRL", "STOP", 1))

    def la_status(self):
        v = self.read_reg(isa.GLOBAL_REGS["LA_STATUS"])
        return {"armed": v >> 15 & 1, "triggered": v >> 14 & 1, "done": v >> 13 & 1,
                "wrapped": v >> 12 & 1, "overflow": v >> 11 & 1, "wptr": v & 0xFF}

    def la_read(self):
        """Return the captured words oldest first (the whole ring once it wrapped)."""
        st = self.la_status()
        if st["armed"]:
            raise OSError("logic analyzer still armed")
        if st["wrapped"]:
            ring = self.sram_read(1, 0, isa.SRAM_WORDS)
            return ring[st["wptr"]:] + ring[:st["wptr"]]
        return self.sram_read(1, 0, st["wptr"]) if st["wptr"] else []

    @staticmethod
    def rle_decode(words):
        """Decode LA words into [(value, ticks since the previous value)]. EXT
        words before the first VAL word (from a wrapped ring) are dropped."""
        out, ext, seen = [], 0, False
        for w in words:
            if w & 0x8000:
                ext += (w & 0x7FFF) << 7
            else:
                if seen:
                    out.append(((w >> 7) & 0xFF, ext + (w & 0x7F)))
                else:
                    out.append(((w >> 7) & 0xFF, None))
                    seen = True
                ext = 0
        return out

    def usb_packet_words(self, labels, pid, payload, token=False):
        """Prepare a LS token or data packet with usb_ls_tx loaded at address 0.

        Uses SM0 (internal outputs 8/9), SM1 (capture), and IRQ0 exclusively.
        The wire transmitter can subsequently use any SM. Pass the full PID
        byte and either an 11-bit token or up to eight data bytes. Returns TX
        FIFO bytes including EOP. Preparation uses dedicated pins 8 and 9.
        """
        if not 0 <= pid <= 255 or (pid >> 4) ^ (pid & 15) != 15:
            raise ValueError("invalid complemented USB PID")
        if token:
            if not isinstance(payload, int) or not 0 <= payload < 2048:
                raise ValueError("expected an 11-bit token")
            body = [(payload >> n) & 1 for n in range(11)]
            width, polynomial = 5, 0x14
        else:
            payload = bytes(payload)
            if len(payload) > 8:
                raise ValueError("low-speed data payload exceeds 8 bytes")
            body = [byte >> n & 1 for byte in payload for n in range(8)]
            width, polynomial = 16, 0xa001

        mask = (1 << width) - 1
        cfg = (width - 1) << 8 | 128 | 32 | 6 << 2 | 1
        owner = isa.GLOBAL_REGS["PIN_OWNER_HI"]
        original = self.read_reg(owner)
        self.enable(0, False)
        self.enable(1, False)
        self.write_reg(owner, original & ~15)
        self.configure(0, labels["encode"], labels["encend"], out_base=8, out_right=True,
                       btu_cfg=cfg, crc_poly=polynomial, crc_init=mask)
        self.configure(1, labels["capture"], labels["capend"], in_base=8, btu_cfg=0x2000)
        self.write_reg(isa.GLOBAL_REGS["IRQ_REG"], 1)
        self.enable(1, restart=True)
        self.enable(0, restart=True)

        levels = []
        ones = zeros = 0
        current_cfg = cfg

        def symbol(bit, crc=False, flush=False):
            nonlocal ones, zeros, current_cfg
            # USB stuffs after ones only. Disable the symmetric BTU stuffer on
            # the next bit following a run of six zeros; leave NRZI/CRC live.
            setting = cfg | (64 if crc else 0)
            if zeros >= 6:
                setting &= ~32
            if setting != current_cfg:
                self.write_reg(self._reg(0, "BTU_CFG"), setting)
                current_cfg = setting
            if not self.put(0, bit):
                raise OSError("USB encoder FIFO full")
            for _ in range(1024):
                pair = self.get(1)
                if pair is not None:
                    break
            else:
                raise OSError("USB internal capture timed out")
            if ones == 6:
                levels.append(pair >> 1 & 1)
                ones, zeros = 0, 1
            if not flush:
                levels.append(pair & 1)
            ones = ones + 1 if bit else 0
            zeros = 0 if bit else zeros + 1

        try:
            for byte in (0x80, pid):
                for n in range(8):
                    symbol(byte >> n & 1)
            for bit in body:
                symbol(bit, crc=True)
            crc = self.read_reg(self._reg(0, "CRC_VAL")) ^ mask
            for n in range(width):
                symbol(crc >> n & 1)
            if ones == 6:
                symbol(1, flush=True)
        finally:
            self.enable(0, False)
            self.enable(1, False)
            self.write_reg(owner, original)
        words = bytearray()
        for i in range(0, len(levels), 4):
            group = levels[i:i + 4]
            words.append((sum(b << n for n, b in enumerate(group)) << 4) |
                         (labels["four"] + 4 - len(group)))
        words.append(labels["eop"])
        return words

    def send_usb_words(self, labels, words, sm=0, out_base=0):
        """Transmit prepared descriptors at 1.5 Mb/s (48 MHz chip, 6 MHz SPI).

        Wait for the preceding packet to finish before reusing the engine.
        The firmware preloads FIFO entries while idle to absorb the short final
        descriptor. TX starts from the first continuous burst automatically.
        """
        if not words or words[-1] != labels["eop"] or not 0 <= out_base <= 6:
            raise ValueError("invalid USB descriptors or differential pad pair")
        self.enable(sm, False)
        self.configure(sm, labels["wire"], labels["encode"] - 1, clkdiv=4,
                       out_base=out_base, out_right=True)
        self.enable(sm, restart=True)
        self.burst_put(sm, words)

    def burst_put(self, sm, data):
        """Write one continuous TX_FIFO burst. Caller must pace SCK to available FIFO space."""
        addr = self._reg(sm, "TX_FIFO")
        frame = bytearray(1 + 2 * len(data))
        frame[0] = addr | 128
        for n, byte in enumerate(data):
            frame[2 + 2 * n] = byte
        self.cs.value(0)
        try:
            self.spi.write(frame)
        finally:
            self.cs.value(1)


def ethernet_words(frame):
    """Pack a MAC frame (including FCS) plus Ethernet preamble/SFD for eth_10baset_tx."""
    octets = b'\x55' * 7 + b'\xd5' + bytes(frame)
    bits = [byte >> n & 1 for byte in octets for n in range(8)]
    words = bytearray()
    for i in range(0, len(bits), 5):
        group = bits[i:i + 5]
        if i == 0:
            group = group[1:]  # start emits the first preamble bit while enabling the driver
        address = (8 if group[-1] else 2) + 5 - len(group)
        words.append(sum(b << (4 + n) for n, b in enumerate(group[:-1])) | address)
    words.append(0)
    return words


# ====================================================================== low-speed USB device
# Host side of firmware/usb_ls_device.pasm. The chip's SIE handles everything with a
# USB timing requirement on its own: line RX/TX, NRZI, stuffing, CRC5 (as an exact match
# of the expected token bytes) and CRC16, PID and address match, ACK/NAK/DATA within the
# 2..6.5 bit-time turnaround, and replay of an unacknowledged 8-byte chunk. The host parses
# SETUP requests from the SRAM ring, arms descriptor chunks (NAK covers its latency),
# and switches the address after it sees the status-stage ACK.
USB_PID = {"OUT": 0xE1, "IN": 0x69, "SETUP": 0x2D, "DATA0": 0xC3, "DATA1": 0x4B,
           "ACK": 0xD2, "NAK": 0x5A}
USB_PROTO, USB_LINK = 0, 2          # paired engines: SM0+SM1 protocol, SM2+SM3 link
USB_RING_BASE, USB_RING_MSG = 256, 10  # SETUP ring in bank 0: [8 request bytes, CRC16]
USB_RING_LEN = 25 * USB_RING_MSG
USB_FLAG_TRIG, USB_FLAG_CMT = 5, 7   # event flags 1 and 3 (EVT_REG)
USB_RESIDUE = (0x01, 0xB0)          # reflected CRC16 register after data + CRC: 0xB001


def usb_bits(data):
    return [b >> n & 1 for b in data for n in range(8)]


def usb_crc5(bits):
    """Transmitted CRC5 bits (complemented, LSB first) of a token payload."""
    reg = 0x1F
    for bit in bits:
        fb = (reg >> 4 & 1) ^ bit
        reg = (reg << 1 & 0x1F) ^ (0x05 if fb else 0)
    return [1 ^ (reg >> (4 - n) & 1) for n in range(5)]


def usb_crc16(data):
    """Transmitted CRC16 of a data payload as a 16-bit value (low byte sent first)."""
    reg = 0xFFFF
    for bit in usb_bits(data):
        fb = (reg & 1) ^ bit
        reg = (reg >> 1) ^ (0xA001 if fb else 0)
    return reg ^ 0xFFFF


def usb_token_bytes(address, endpoint=0):
    """The two bytes after a token PID: address + endpoint + CRC5, LSB first."""
    bits = [address >> n & 1 for n in range(7)] + [endpoint >> n & 1 for n in range(4)]
    bits += usb_crc5(bits)
    return sum(b << n for n, b in enumerate(bits[:8])), sum(b << n for n, b in enumerate(bits[8:]))


def usb_address_regs(address):
    """(CRC_INIT, CRC_RES) of the protocol engine for `address`, EP0. CRC_INIT holds the
    expected token bytes; CRC_RES is that value after the CRC16 residue bytes are fed
    through the engine's poly-1 (XOR) CRC."""
    lo, hi = usb_token_bytes(address)
    init = hi << 8 | lo
    reg = init
    for bit in usb_bits(USB_RESIDUE):
        fb = (reg >> 15 & 1) ^ bit
        reg = (reg << 1 & 0xFFFF) ^ (1 if fb else 0)
    return init, reg


def usb_start_plan(programs, address=0, rs_phase=6):
    """Register plan that loads and starts the SIE. programs = {"proto": prog, "link":
    prog} from tools.asm.assemble_programs. Steps are ("w", addr, value) and
    ("burst", addr, [values])."""
    g = isa.GLOBAL_REGS
    f = isa.field
    proto, link = programs["proto"], programs["link"]

    def r(sm, name):
        return isa.sm_reg(sm, isa.SM_REGS[name])

    def image(p):
        words = [0] * 64
        for pc, w in enumerate(p.words, p.origin):
            words[pc] = w
        return words

    def execctrl(bot, top, tx_src=0, out_right=False, in_right=False):
        return bot | top << 6 | tx_src << 12 | int(out_right) << 14 | int(in_right) << 15

    init, res = usb_address_regs(address)
    link_cfg = (1 | 6 << 2 | 32 | 64 | 128 | 15 << 8 | 1 << 13)   # NRZI, stuff 6, CRC16, tap
    plan = [
        ("w", g["CTRL"], 0),
        ("w", g["SYS_CFG"], f("SYS_CFG", "SRAM_EN", 1) | f("SYS_CFG", "PAIR01", 1) |
         f("SYS_CFG", "PAIR23", 1)),
        ("w", g["IMEM_ADDR"], 0),
        ("burst", g["IMEM_DATA"], image(proto) + image(link)),
        ("w", g["PIN_OWNER_LO"], USB_LINK | USB_LINK << 2),        # uio0 = D-, uio1 = D+
        ("w", g["OD_MASK"], 0),
        # link: DPLL at 26.667 clocks/bit, 3 ticks per bit, resync on both D- edges
        ("w", r(USB_LINK, "CLKDIV"), 8 | 1 << 15),
        ("w", r(USB_LINK, "CLKFRAC"), 228 | rs_phase << 8),
        ("w", r(USB_LINK, "EXECCTRL"), execctrl(link.labels["wait0"], 63, 0, True, True)),
        ("w", r(USB_LINK, "PINCTRL"), 14 << 12),                  # JMP PIN = uo_out[7] toggle
        ("w", r(USB_LINK, "BTU_CFG"), link_cfg),
        ("w", r(USB_LINK, "CRC_POLY"), 0xA001),
        ("w", r(USB_LINK, "CRC_INIT"), 0xFFFF),
        ("w", r(USB_LINK, "CRC_RES"), 0xB001),
        ("w", r(USB_LINK, "BTU_CFG2"), 0x200 | 8 | 4 | 2 | 1),    # SE0 flag, both edges,
        ("w", r(USB_LINK, "SHIFTCTRL"), 0x003),                   # crc inv, rx_pair, USB
        # proto
        ("w", r(USB_PROTO, "CLKDIV"), 1),
        ("w", r(USB_PROTO, "EXECCTRL"), execctrl(proto.labels["top"], 63, 2, True, False)),
        ("w", r(USB_PROTO, "PINCTRL"), 8 | 8 << 4 | 14 << 8 | 15 << 12),
        ("w", r(USB_PROTO, "BTU_CFG"), 64 | 15 << 8 | 1 << 13),    # MSB-first 16-bit, tap
        ("w", r(USB_PROTO, "CRC_POLY"), 1),
        ("w", r(USB_PROTO, "CRC_INIT"), init),
        ("w", r(USB_PROTO, "CRC_RES"), res),
        ("w", r(USB_PROTO, "BTU_CFG2"), 0),
        ("w", r(USB_PROTO, "SHIFTCTRL"), 0x003),
        ("w", g["IRQ_REG"], 0x0FFF),
        ("w", g["EVT_REG"], 0x000F),
        ("w", g["CTRL"], 0x55),                                   # restart + run SM0, SM2
        # loops only after the restart (restart enters at wrap_bot)
        ("w", r(USB_LINK, "EXECCTRL"), execctrl(link.labels["pay"], link.labels["pay"], 0,
                                                True, True)),
        ("w", r(USB_LINK, "SHIFTCTRL"), 0x203),
        ("w", r(USB_PROTO, "EXECCTRL"), execctrl(proto.labels["dr"], proto.labels["dr"], 2,
                                                 True, False)),
        ("w", r(USB_PROTO, "SHIFTCTRL"), 0x203),
        ("w", r(USB_LINK, "TX_FIFO"), 0),                         # fills the link OSR
    ]
    plan += usb_ring_plan()
    return plan


def usb_ring_plan():
    """(Re)arm DMA-B: protocol engine RX FIFO -> SETUP ring in bank 0."""
    g = isa.GLOBAL_REGS
    f = isa.field
    return [("w", g["DMA_B_CTRL"], f("DMA_CTRL", "ABORT", 1)),
            ("w", g["DMA_B_CUR"], 0xE000),
            ("w", g["DMA_B_BASE"], USB_RING_BASE),
            ("w", g["DMA_B_LEN"], USB_RING_LEN),
            ("w", g["DMA_B_CTRL"], f("DMA_CTRL", "SM", USB_PROTO) | f("DMA_CTRL", "GO", 1))]


def usb_in_plan(base, length, status=False):
    """Arm DMA-A for an IN data stage: `length` bytes at bank-0 byte `base`, sent as
    8-byte chunks on each IN, committed when the host ACKs. status=True arms the
    zero-length status stage of a control-write transfer with the commit flag left for
    the host to see (cmt_en = 0)."""
    g = isa.GLOBAL_REGS
    f = isa.field
    ctrl = (f("DMA_CTRL", "SM", USB_LINK) | f("DMA_CTRL", "TX", 1) | f("DMA_CTRL", "CHUNK", 1) |
            f("DMA_CTRL", "TRIG_EN", 1) | f("DMA_CTRL", "TRIG_SEL", USB_FLAG_TRIG))
    ln = f("DMA_LEN", "LEN", length)
    if not status:
        ln |= f("DMA_LEN", "CMT_EN", 1) | f("DMA_LEN", "CMT_SEL", USB_FLAG_CMT)
    return [("w", g["DMA_A_CTRL"], ctrl | f("DMA_CTRL", "ABORT", 1)),
            ("w", g["EVT_REG"], 0b1011),          # stale A_DONE, TRIG, CMT
            ("w", g["DMA_A_CUR"], 0xE000),
            ("w", g["DMA_A_BASE"], base),
            ("w", g["DMA_A_LEN"], ln),
            ("w", g["DMA_A_CTRL"], ctrl | f("DMA_CTRL", "GO", 1))]


def usb_address_plan(address):
    """Switch the device address (after the SET_ADDRESS status ACK, or on bus reset)."""
    init, res = usb_address_regs(address)
    return [("w", isa.sm_reg(USB_PROTO, isa.SM_REGS["CRC_INIT"]), init),
            ("w", isa.sm_reg(USB_PROTO, isa.SM_REGS["CRC_RES"]), res)]


USB_RESET_CLOCKS = 100                # SE0 longer than 2.5 us at 40 MHz is a bus reset
USB_RESET_POST = 3


def usb_reset_watch_plan():
    """Arm the RLE logic analyzer (bank 1) to time the next SE0 on D-/D+ (uio[1:0])."""
    g = isa.GLOBAL_REGS
    f = isa.field
    return [("w", g["LA_CTRL"], f("LA_CTRL", "STOP", 1)),
            ("w", g["EVT_REG"], 0b0100),                       # LA_DONE
            ("w", g["LA_PRESC"], 0),
            ("w", g["LA_TRIG"], 0x03 << 8 | 0x00),             # trigger: SE0
            ("w", g["LA_POST"], 0x03 << 8 | USB_RESET_POST),
            ("w", g["LA_CTRL"], f("LA_CTRL", "ARM", 1) | f("LA_CTRL", "TRIG_MODE", 1))]


def usb_se0_clocks(words):
    """Words written from the trigger on (oldest first) -> clocks the SE0 lasted. An EXT
    word may come first (the idle J before it was long). If an EXT word follows the SE0's
    own word, only a lower bound (128 per EXT) is known, which already exceeds 2.5 us.
    None if the capture holds no SE0 word followed by another word."""
    for n, w in enumerate(words):
        if not w >> 15 and not w >> 7 & 3:
            rest = words[n + 1:]
            if not rest:
                return None
            if rest[0] >> 15:
                ext = 0
                for v in rest:
                    if not v >> 15:
                        return ext * 128 + (v & 0x7F)
                    ext += v & 0x7FFF
                return ext * 128
            return rest[0] & 0x7F
    return None


def usb_parse_setup(msg):
    """One 10-byte ring message -> dict, or None if its CRC16 is bad (the SIE did not ACK
    it either)."""
    if len(msg) != USB_RING_MSG or usb_crc16(msg[:8]) != (msg[8] | msg[9] << 8):
        return None
    return {"bmRequestType": msg[0], "bRequest": msg[1], "wValue": msg[2] | msg[3] << 8,
            "wIndex": msg[4] | msg[5] << 8, "wLength": msg[6] | msg[7] << 8}


def usb_abort_plan():
    """Stop answering IN with data (NAK) until the host arms a new stage."""
    f = isa.field
    return [("w", isa.GLOBAL_REGS["DMA_A_CTRL"], f("DMA_CTRL", "ABORT", 1)),
            ("w", isa.GLOBAL_REGS["EVT_REG"], 0b1011)]


def usb_flag_hack():
    """EVT_REG bit that reads 1 once the host ACKed a status stage armed by
    usb_in_plan(status=True) (the commit flag, left for the host)."""
    return 1 << (USB_FLAG_CMT - 4)


class UsbLsDevice:
    """Synchronous (MicroPython) wrapper running the plans on a ProtoCoreDriver."""

    def __init__(self, drv, programs):
        self.drv = drv
        self.programs = programs
        self.ring_read = 0

    def run(self, plan):
        for step in plan:
            if step[0] == "w":
                self.drv.write_reg(step[1], step[2])
            else:
                self.drv.write_burst(step[1], step[2])

    def start(self, address=0):
        self.ring_read = 0
        self.run(usb_start_plan(self.programs, address))

    def poll_setup(self):
        """Return the next SETUP request from the ring (None if none yet)."""
        cur = self.drv.read_reg(isa.GLOBAL_REGS["DMA_B_CUR"]) & 0x3FF
        if cur - self.ring_read < USB_RING_MSG:
            return None
        start = USB_RING_BASE + self.ring_read
        words = self.drv.sram_read(0, start >> 1, USB_RING_MSG // 2 + 1)
        raw = [b for w in words for b in (w & 255, w >> 8)][:USB_RING_MSG]
        self.ring_read += USB_RING_MSG
        if self.ring_read >= USB_RING_LEN - 5 * USB_RING_MSG and cur == self.ring_read:
            self.ring_read = 0     # re-arm before DMA-B completes: its done flag is TRIG
            self.run(usb_ring_plan())
        return usb_parse_setup(raw) or {"bad_crc": True}

    def arm_in(self, base, length):
        self.run(usb_in_plan(base, length))

    def arm_status_in(self):
        self.run(usb_in_plan(0, 0, status=True))

    def status_acked(self):
        return bool(self.drv.read_reg(isa.GLOBAL_REGS["EVT_REG"]) & usb_flag_hack())

    def set_address(self, address):
        self.run(usb_address_plan(address))

    def abort_in(self):
        self.run(usb_abort_plan())

    def watch_reset(self):
        self.run(usb_reset_watch_plan())

    def reset_seen(self):
        """Poll the reset watch. On a bus reset, NAK everything, go back to address 0
        and return True. Re-arms the watch after every SE0."""
        st = self.drv.la_status()
        if not st["done"]:
            return False
        start = (st["wptr"] - USB_RESET_POST) & 255
        words = self.drv.sram_read(1, start, USB_RESET_POST)
        clocks = usb_se0_clocks(words)
        self.watch_reset()
        if clocks is None or clocks <= USB_RESET_CLOCKS:
            return False
        self.abort_in()
        self.set_address(0)
        return True


# ====================================================================== 10BASE-T transceiver
# Host side of firmware/eth_10baset_trx.pasm at 40 MHz. SM0 drives uio0
# (TD) into a line driver. The squelched receiver drives uio1 (RD).
# eth_start_plan uses SM1's DPLL alone. Eth10BaseTTrx probes for the
# Manchester receive queue, falling back to two samplers on older chips.
ETH_TX_SM, ETH_RX_SM, ETH_LATE_SM, ETH_GUARD_SM = 0, 1, 2, 3
ETH_LATE_EOF = 3
ETH_RX_MASK = (1 << ETH_RX_SM) | (1 << ETH_LATE_SM) | (1 << ETH_GUARD_SM)
ETH_TD, ETH_RD = 0, 1                  # uio pins
ETH_FLAG_GO, ETH_FLAG_EOF, ETH_FLAG_TRIG = 0, 1, 2
ETH_RX_BASE, ETH_RX_MAX = 0, 256       # bank-0 bytes 0..255: received frame (DA .. FCS)
ETH_TX_BASE = 256                      # bank-0 bytes 256..511: frame to send (DA .. payload)
ETH_CLOCK_HZ = 40000000
ETH_NLP_CLOCKS = 16 * ETH_CLOCK_HZ // 1000   # 16 ms link pulse period
ETH_MIN_FRAME = 60                     # DA .. payload before the FCS (64 bytes with it)


def crc32(data, crc=0):
    """IEEE 802.3 CRC-32 (zlib.crc32), bitwise: MicroPython has no zlib.crc32."""
    crc ^= 0xFFFFFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ (0xEDB88320 if crc & 1 else 0)
    return crc ^ 0xFFFFFFFF


def eth_nlp_period(z, x, y):
    """Clocks between link pulses (rising edge to rising edge) for the TX idle counts."""
    return (z + 1) * ((x + 1) * (y + 5) + 6) + 7


def eth_nlp_counts(clocks):
    """(z, x, y) giving an NLP period as close to `clocks` as possible (>= 18 clocks)."""
    best = None
    for z in range(256):
        inner = (clocks - 7) / (z + 1) - 6
        for x in range(256):
            y = round(inner / (x + 1) - 5)
            if 0 <= y <= 255:
                err = abs(eth_nlp_period(z, x, y) - clocks)
                if best is None or err < best[0]:
                    best = (err, z, x, y)
        if best is not None and best[0] == 0:
            break
    if best is None:
        raise ValueError("NLP period out of range")
    return best[1:]


def eth_tx_image(program, nlp_clocks=ETH_NLP_CLOCKS):
    """The 32-word TX bank image with the NLP counts patched into its SET immediates."""
    z, x, y = eth_nlp_counts(nlp_clocks)
    words = list(program.words) + [0] * (isa.IMEM_DEPTH - len(program.words))
    lab = program.labels
    for pc, value in ((lab["idle"], z), (lab["mid"], x), (lab["outer"], y)):
        words[pc] = (words[pc] & ~31) | (value & 31)          # SET X/Y, low 5 bits
        words[pc + 1] = (words[pc + 1] & ~31) | (value >> 5)  # SET X_HI/Y_HI
    return words


def eth_start_plan(programs, nlp_clocks=ETH_NLP_CLOCKS):
    """Load and start both engines. programs = assemble_programs(eth_10baset_trx.pasm)."""
    g = isa.GLOBAL_REGS
    f = isa.field
    tx, rx = programs["tx"], programs["rx"]

    def r(sm, name):
        return isa.sm_reg(sm, isa.SM_REGS[name])

    def execctrl(bot, top, out_right=False, in_right=False):
        return bot | top << 6 | int(out_right) << 14 | int(in_right) << 15

    rx_words = list(rx.words) + [0] * (isa.IMEM_DEPTH - len(rx.words))
    t, k = ETH_TX_SM, ETH_RX_SM
    data = rx.labels["data"]
    return [
        ("w", g["CTRL"], 0),
        ("w", g["SYS_CFG"], f("SYS_CFG", "SRAM_EN", 1)),          # banked IMEM, SRAM on
        ("w", g["IMEM_ADDR"], t * isa.IMEM_DEPTH),
        ("burst", g["IMEM_DATA"], eth_tx_image(tx, nlp_clocks) + rx_words),
        ("w", g["PIN_OWNER_LO"], t << (2 * ETH_TD)),
        ("w", g["OD_MASK"], 1 << (8 + ETH_TD)),                   # invert TD: IEEE polarity
        # TX: one clock per tick, BTU Manchester, autopull from DMA-A
        ("w", r(t, "CLKDIV"), 1),
        ("w", r(t, "EXECCTRL"), execctrl(tx.labels["idle"], tx.labels["idle"], True)),
        ("w", r(t, "PINCTRL"), ETH_TD),
        ("w", r(t, "BTU_CFG"), 2),
        ("w", r(t, "BTU_CFG2"), 0x100),
        ("w", r(t, "SHIFTCTRL"), 0x002),
        # RX: DPLL on RD (in_base 14 + rs_off 3 = pin 1), both edges, rs_phase 3,
        # window +-1 clock, carrier-loss flag; pin 14 = decoded bit
        ("w", r(k, "CLKDIV"), 4 | ((ETH_RD - 14) & 3) << 12 | 1 << 15),
        ("w", r(k, "CLKFRAC"), 3 << 8),
        ("w", r(k, "EXECCTRL"), execctrl(rx.labels["w"], rx.labels["w"], False, True)),
        ("w", r(k, "PINCTRL"), 14 << 4 | 14 << 12),
        ("w", r(k, "BTU_CFG"), 0),
        ("w", r(k, "BTU_CFG2"), 8 | 6 << 4 | 8 << 8),
        ("w", r(k, "SHIFTCTRL"), 0x001),
        ("w", g["IRQ_REG"], 0x0FFF),
        ("w", g["EVT_REG"], 0x000F),
        ("w", g["CTRL"], (0x11 << t) | (0x11 << k)),              # restart + run both
        # the loops are set after the restart (restart enters at wrap_bot)
        ("w", r(k, "EXECCTRL"), execctrl(data, data, False, True)),
        ("w", r(k, "SHIFTCTRL"), 0x101),                          # wrap exit on carrier loss
        ("w", r(t, "EXECCTRL"), execctrl(tx.labels["pay"], tx.labels["pay"], True)),
        ("w", r(t, "SHIFTCTRL"), 0x202),                          # wrap exit when data gone
    ]


def eth_rx_plan(base=ETH_RX_BASE, length=ETH_RX_MAX):
    """Arm DMA-B + CRC-32 (residue check) for the next received frame."""
    g = isa.GLOBAL_REGS
    f = isa.field
    ctrl = f("DMA_CTRL", "SM", ETH_RX_SM)
    return [("w", g["DMA_B_CTRL"], f("DMA_CTRL", "ABORT", 1)),
            ("w", g["DMA_B_CUR"], 0xE000),
            ("w", g["CRC32_CTRL"], 0x5E),                          # DMA-B, IEEE 802.3, init
            ("w", g["DMA_B_BASE"], base),
            ("w", g["DMA_B_LEN"], f("DMA_LEN", "LEN", length) | f("DMA_LEN", "CMT_EN", 1) |
             f("DMA_LEN", "CMT_SEL", ETH_FLAG_EOF)),
            ("w", g["IRQ_REG"], 1 << ETH_FLAG_EOF),
            ("w", g["EVT_REG"], 0b1010),                           # DMA_B_DONE, CRC32_OK
            ("w", g["DMA_B_CTRL"], ctrl | f("DMA_CTRL", "GO", 1))]


def eth_tx_plan(length, base=ETH_TX_BASE):
    """Send `length` bytes (DA .. payload, >= 60) from bank-0 byte `base` with a hardware
    FCS: DMA-A waits for the TX engine's TRIG flag, then GO starts the frame."""
    g = isa.GLOBAL_REGS
    f = isa.field
    ctrl = (f("DMA_CTRL", "SM", ETH_TX_SM) | f("DMA_CTRL", "TX", 1) |
            f("DMA_CTRL", "TRIG_EN", 1) | f("DMA_CTRL", "TRIG_SEL", ETH_FLAG_TRIG))
    return [("w", g["DMA_A_CTRL"], f("DMA_CTRL", "ABORT", 1)),
            ("w", g["DMA_A_CUR"], 0xE000),
            ("w", g["CRC32_CTRL"], 0x7D),                          # DMA-A, IEEE, append FCS
            ("w", g["DMA_A_BASE"], base),
            ("w", g["DMA_A_LEN"], f("DMA_LEN", "LEN", length)),
            ("w", g["EVT_REG"], 0b0001),                           # DMA_A_DONE
            ("w", g["DMA_A_CTRL"], ctrl | f("DMA_CTRL", "GO", 1)),
            ("w", g["IRQ_REG"], 1 << (12 + ETH_FLAG_GO))]          # W1S GO


def eth_la_plan(post=0, presc=0):
    """Arm the RLE logic analyzer (bank 1) on TD/RD; it triggers when RD first goes high
    (carrier) and stores `post` words from there (0 = 256, the whole ring)."""
    g = isa.GLOBAL_REGS
    f = isa.field
    pins = 1 << ETH_TD | 1 << ETH_RD
    return [("w", g["LA_CTRL"], f("LA_CTRL", "STOP", 1)),
            ("w", g["EVT_REG"], 0b0100),                           # LA_DONE
            ("w", g["LA_PRESC"], presc),
            ("w", g["LA_TRIG"], (1 << ETH_RD) << 8 | 1 << ETH_RD),
            ("w", g["LA_POST"], pins << 8 | (post & 0xFF)),
            ("w", g["LA_CTRL"], f("LA_CTRL", "ARM", 1) | f("LA_CTRL", "TRIG_MODE", 1))]


def la_runs(words):
    """LA words (oldest first) -> [(pins, ticks since the previous value)]; the first
    value's delta is None. EXT words before the first value are dropped."""
    return ProtoCoreDriver.rle_decode(words)


def manchester_decode(levels, half=2):
    """Independent IEEE 802.3 Manchester decoder for a per-clock TD/RD trace starting at
    the first half of the first bit: returns (bits, leftover levels after the last bit).
    Every half bit must hold one level for exactly `half` clocks and every bit needs its
    mid-bit transition (value = level after it)."""
    bits, n = [], 0
    while n + 2 * half <= len(levels):
        a, b = levels[n:n + half], levels[n + half:n + 2 * half]
        if len(set(a)) != 1 or len(set(b)) != 1 or a[0] == b[0]:
            break
        bits.append(b[0])
        n += 2 * half
    return bits, levels[n:]


def bits_to_bytes(bits):
    return bytes(sum(bits[i + j] << j for j in range(8)) for i in range(0, len(bits) - 7, 8))


def ip_checksum(data):
    data = bytes(data) + (b"\0" if len(data) % 2 else b"")
    s = sum(data[i] << 8 | data[i + 1] for i in range(0, len(data), 2))
    while s >> 16:
        s = (s & 0xFFFF) + (s >> 16)
    return ~s & 0xFFFF


def eth_pad(frame):
    """Pad DA .. payload to the 60-byte minimum (the FCS makes it 64)."""
    return bytes(frame) + b"\0" * max(0, ETH_MIN_FRAME - len(frame))


def arp_request(src_mac, src_ip, target_ip):
    """Broadcast ARP who-has (60 bytes, no FCS)."""
    return eth_pad(b"\xff" * 6 + bytes(src_mac) + b"\x08\x06" + b"\x00\x01\x08\x00\x06\x04" +
                   b"\x00\x01" + bytes(src_mac) + bytes(src_ip) + b"\0" * 6 + bytes(target_ip))


def arp_reply(request, my_mac, my_ip):
    """ARP is-at for a who-has addressed to my_ip, or None (60 bytes, no FCS)."""
    req = bytes(request)
    if len(req) < 42 or req[12:14] != b"\x08\x06" or req[14:22] != \
            b"\x00\x01\x08\x00\x06\x04\x00\x01" or req[38:42] != bytes(my_ip):
        return None
    sha, spa = req[22:28], req[28:32]
    return eth_pad(sha + bytes(my_mac) + b"\x08\x06" + b"\x00\x01\x08\x00\x06\x04\x00\x02" +
                   bytes(my_mac) + bytes(my_ip) + sha + spa)


def icmp_echo_reply(request, my_mac, my_ip):
    """ICMP echo reply for an IPv4 echo request to my_ip, or None (no FCS)."""
    req = bytes(request)
    if len(req) < 42 or req[12:14] != b"\x08\x00" or req[14] >> 4 != 4:
        return None
    ihl = (req[14] & 15) * 4
    ip = req[14:14 + (req[16] << 8 | req[17])]
    if ip[9] != 1 or ip[16:20] != bytes(my_ip) or ip_checksum(ip[:ihl]) != 0:
        return None
    icmp = bytearray(ip[ihl:])
    if not icmp or icmp[0] != 8:
        return None
    icmp[0], icmp[2], icmp[3] = 0, 0, 0
    c = ip_checksum(icmp)
    icmp[2], icmp[3] = c >> 8, c & 255
    hdr = bytearray(ip[:ihl])
    hdr[8] = 64
    hdr[12:16], hdr[16:20] = ip[16:20], ip[12:16]
    hdr[10] = hdr[11] = 0
    c = ip_checksum(hdr)
    hdr[10], hdr[11] = c >> 8, c & 255
    return eth_pad(req[6:12] + bytes(my_mac) + b"\x08\x00" + bytes(hdr) + bytes(icmp))


# Skip the SPI command byte, reverse each 16-bit word and omit odd padding.
try:
    import micropython
except ImportError:
    class micropython:
        # Keep the same receive code runnable in the CPython simulator.
        @staticmethod
        def native(fn):
            return fn

    def _copy_words(src, dst, length):
        for i in range(length):
            dst[i] = src[1 + (i ^ 1)]
else:
    @micropython.viper
    def _copy_words(src, dst, length: int):
        data = ptr8(src)
        out = ptr8(dst)
        i = 0
        while i < length:
            out[i] = data[1 + (i ^ 1)]
            i += 1


def _check_rx_length(length, buf):
    if not 1 <= length <= ETH_RX_MAX:
        raise OSError("invalid MRX descriptor length")
    if buf is not None and len(buf) < length:
        raise ValueError("receive buffer too small")


class _MRXReader:
    """Cache pairs of SPI views by word count over two fixed buffers."""

    def __init__(self, drv):
        g = isa.GLOBAL_REGS
        self.cs = drv.cs.value
        self.transfer = drv.spi.write_readinto
        self.head = bytes([g["MRX_HEAD"], 0, 0])
        self.pop = bytes([g["MRX_HEAD"] | 128, 0, 1])
        self.addr = bytearray([g["SRAM_ADDR"] | 128, 0, 0])
        self.header = bytearray(3)
        self.request = bytearray(ETH_RX_MAX + 1)
        self.request[0] = g["SRAM_DATA"]
        self.payload = bytearray(ETH_RX_MAX + 1)
        self.views = {}

    @micropython.native
    def read(self, buf=None):
        cs, transfer = self.cs, self.transfer
        header = self.header
        try:
            cs(0)
            transfer(self.head, header)
            cs(1)
            if not header[1] & 64:
                return None
            length = (header[1] & 1) << 8 | header[2]
            _check_rx_length(length, buf)
            valid = bool(header[1] & 32) and length >= ETH_MIN_FRAME + 4
            size = 1 + length + (length & 1)
            views = self.views.get(size)
            if views is None:
                views = memoryview(self.request)[:size], memoryview(self.payload)[:size]
                self.views[size] = views
            self.addr[2] = (header[1] & 14) << 4
            cs(0)
            transfer(self.addr, header)
            cs(1)
            cs(0)
            transfer(views[0], views[1])
            cs(1)
            # In place, even offsets read two bytes ahead and odd offsets
            # read themselves. No store clobbers a later source byte.
            dst = self.payload if buf is None else buf
            _copy_words(self.payload, dst, length)
            if buf is None:
                result = bytes(views[1][:length]), valid
            else:
                result = length if valid else -length
            # Do not release a descriptor on a failed SRAM read.
            cs(0)
            transfer(self.pop, header)
            return result
        finally:
            cs(1)


class Eth10BaseTTrx:
    """Half duplex. RX owns bank 0 until stop_rx() or send(). On chips
    with MRX, poll_rx() releases one frame and leaves capture running."""

    def __init__(self, drv, programs, mac, ip):
        self.drv = drv
        self.queued = False
        self._receiving = False
        self.rx_source = None
        self.programs = programs
        self.mac, self.ip = bytes(mac), bytes(ip)

    def run(self, plan):
        for step in plan:
            if step[0] == "w":
                self.drv.write_reg(step[1], step[2])
            else:
                self.drv.write_burst(step[1], step[2])

    def start(self, nlp_clocks=ETH_NLP_CLOCKS, use_queue=True, ethertype=None, prefer_early=False):
        """Optionally match the outer EtherType or favor early phase excursions."""
        if ethertype is not None and not (isinstance(ethertype, int) and 0 <= ethertype <= 65535):
            raise ValueError("invalid EtherType")
        self.ethertype = ethertype
        self._options = (2 if ethertype is not None else 0) | (4 if prefer_early else 0)
        g = isa.GLOBAL_REGS
        self.stop_rx()
        self.run(eth_start_plan(self.programs, nlp_clocks))
        self.drv.write_reg(g["CTRL"], 1 << ETH_TX_SM)
        self.queued = bool(use_queue and self.drv.read_reg(g["MRX_HEAD"]) & 0x8000)
        if self._options and not self.queued:
            raise RuntimeError("requested MRX options require the hardware queue")
        if self.queued:
            self._reader = _MRXReader(self.drv) if hasattr(self.drv, "spi") else None
            self.arm_rx()
            return
        # Older images need two fixed phases and an independent idle detector.
        rx = self.programs["rx"]
        for sm, entry in ((ETH_RX_SM, "early"), (ETH_LATE_SM, "late"), (ETH_GUARD_SM, "guard")):
            if sm != ETH_RX_SM:
                self.drv.upload(rx.words, bank=sm)
            guard = sm == ETH_GUARD_SM
            self.drv.configure(sm, rx.labels[entry], rx.labels["park" if guard else "again"],
                               in_base=ETH_RD, jmp_pin=ETH_RD, in_right=True,
                               btu_cfg2=0, clkfrac=0, shiftctrl=0 if guard else 1)
        self.arm_rx()

    def arm_rx(self):
        """Start RX. Repeated arms preserve unread frames on queue-capable chips."""
        g = isa.GLOBAL_REGS
        if self.queued:
            if not self._receiving:
                self.drv.dma_abort("A")
                self.drv.dma_abort("B")
                self.drv.crc32_config("MRX", poly=0xEDB88320, residue=0xDEBB20E3)
                if self.ethertype is not None:
                    self.drv.write_reg(g["MRX_CTRL"], 0)
                    self.drv.write_reg(g["MRX_TYPE"], self.ethertype)
                config = 0xD501 | ETH_RD << 4 | self._options
                self.drv.write_reg(g["MRX_CTRL"], config)
                if self._options and self.drv.read_reg(g["MRX_CTRL"]) != config:
                    self.drv.write_reg(g["MRX_CTRL"], 0)
                    raise RuntimeError("requested MRX options unavailable on this image")
                self._receiving = True
                self.rx_source = None
            return
        running = self._stop_rx()
        # Both samplers continue into idle after the guard commits. Flush
        # their partial bytes and FIFOs before either DMA can see them.
        self.drv.write_reg(g["CTRL"], running | ETH_RX_MASK << 4)
        self.drv.write_reg(g["IRQ_REG"], 1 << ETH_LATE_EOF)
        self.drv.dma_setup("A", ETH_LATE_SM, False, ETH_TX_BASE, ETH_RX_MAX,
                           commit_flag=ETH_LATE_EOF)
        self.run(eth_rx_plan())
        self.drv.write_reg(g["CTRL"], running | ETH_RX_MASK)
        self._receiving = True
        self.rx_source = None

    def stop_rx(self):
        """Release bank 0 and discard any queued frames and statistics."""
        if not self._receiving:
            return
        if self.queued:
            self.drv.write_reg(isa.GLOBAL_REGS["MRX_CTRL"], 0)
            self._receiving = False
        else:
            self._stop_rx()

    def rx_stats(self):
        """Read wrapping 16-bit counters. Good and bad include queue drops."""
        if not self.queued:
            raise RuntimeError("no hardware receive queue")
        g = isa.GLOBAL_REGS
        return tuple(self.drv.read_reg(g[key]) for key in ("MRX_GOOD", "MRX_BAD", "MRX_DROPS"))

    def rx_filtered(self):
        """Frames intentionally excluded from the queue, modulo 65536."""
        if not self.queued or self.ethertype is None:
            return 0
        return self.drv.read_reg(isa.GLOBAL_REGS["MRX_FILTERED"])

    def rx_failure(self):
        """First invalid frame since arming the dual-edge FPGA, or None.

        Read before stopping RX. Samples are chronological, LSB first,
        alternating rising and falling edges at 12.5 ns intervals.
        """
        read = self.drv.read_reg
        if read(0x77) != 0xDD01:
            raise RuntimeError("FPGA receive recorder unavailable")
        status = read(0x70)
        if status == 0xD000:
            return None
        if status & 0xF800 != 0xD800:
            raise OSError("invalid receive recorder status")
        cursor = read(0x75)
        if cursor >= 2048:
            raise OSError("invalid receive recorder cursor")
        wrapped = status & 0x400
        count = 2048 if wrapped else cursor
        self.drv.write_reg(0x75, cursor if wrapped else 0)
        samples = bytearray(count * 2)
        for start in range(0, count, 64):
            words = self.drv.read_burst(0x76, min(64, count - start))
            for i, word in enumerate(words):
                struct.pack_into("<H", samples, 2 * (start + i), word)
        reasons = ("short", "overflow", "end", "crc")
        result = {
            "length": read(0x71), "crc": read(0x72) | read(0x73) << 16,
            "good_before": read(0x74), "filtered": bool(status & 32),
            "missed": bool(status & 16), "end_level": (status >> 9) & 1,
            "trailing_bits": (status >> 6) & 7,
            "errors": [name for bit, name in enumerate(reasons) if status & (1 << bit)],
            "samples": samples,
        }
        if read(0x70) != status:
            raise OSError("receive recorder reset during read")
        return result

    def _stop_rx(self):
        g = isa.GLOBAL_REGS
        running = self.drv.read_reg(g["CTRL"]) & 15 & ~ETH_RX_MASK
        self.drv.write_reg(g["CTRL"], running)
        self.drv.dma_abort("A")
        self.drv.dma_abort("B")
        # ABORT leaves DONE latched. Do not report a receive as TX completion.
        self.drv.write_reg(g["DMA_A_CUR"], 1 << 13)
        self.drv.write_reg(g["EVT_REG"], 1 << isa.EVENTS["DMA_A_DONE"])
        self._receiving = False
        return running

    def _read_frame(self, base, status):
        count = status["count"]
        if not 0 < count <= ETH_RX_MAX or status["ovf"] or status["conflict"]:
            return b""
        words = self.drv.sram_read(0, base >> 1, (count + 1) >> 1)
        return bytes(b for w in words for b in (w & 255, w >> 8))[:count]

    @micropython.native
    def poll_rx_into(self, buf):
        """Fill a bytearray with one queued frame including FCS.

        Return None if idle, positive length if valid, negative length if
        invalid. A short buffer leaves the frame queued for retry. Reuse
        ETH_RX_MAX bytes for all supported lengths. Requires MRX.
        """
        if not isinstance(buf, bytearray):
            raise TypeError("receive buffer must be a bytearray")
        if not self._receiving:
            return None
        if not self.queued:
            raise RuntimeError("no hardware receive queue")
        return self._poll_queue(buf)

    @micropython.native
    def _poll_queue(self, buf):
        if self._reader:
            result = self._reader.read(buf)
            if result is None:
                return None
            valid = result[1] if buf is None else result > 0
        else:
            reg = isa.GLOBAL_REGS["MRX_HEAD"]
            head = self.drv.read_reg(reg)
            if not head & 0x4000:
                return None
            length = head & 511
            _check_rx_length(length, buf)
            words = self.drv.sram_read(0, (head >> 9 & 7) * 32, (length + 1) // 2)
            frame = struct.pack("<%dH" % len(words), *words)[:length]
            valid = bool(head & 0x2000) and length >= ETH_MIN_FRAME + 4
            if buf is None:
                result = frame, valid
            else:
                buf[:length] = frame
                result = length if valid else -length
            self.drv.write_reg(reg, 1)
        self.rx_source = "MRX hardware CRC" if valid else None
        return result

    def poll_rx(self):
        """Return (frame including FCS, valid) or None while reception is pending."""
        if not self._receiving:
            return None
        if self.queued:
            return self._poll_queue(None)
        primary = self.drv.dma_status("B")
        frame = b""
        if primary["done"]:
            frame = self._read_frame(ETH_RX_BASE, primary)
            evt = self.drv.read_reg(isa.GLOBAL_REGS["EVT_REG"])
            if len(frame) >= ETH_MIN_FRAME + 4 and evt & (1 << isa.EVENTS["CRC32_OK"]):
                self.rx_source = "SM1 hardware CRC"
                self._stop_rx()
                return frame, True
        late = self.drv.dma_status("A")
        if late["done"]:
            alt = self._read_frame(ETH_TX_BASE, late)
            if (len(alt) >= ETH_MIN_FRAME + 4 and
                    crc32(alt[:-4]).to_bytes(4, "little") == alt[-4:]):
                self.rx_source = "SM2 software CRC"
                self._stop_rx()
                return alt, True
            if primary["done"]:
                self._stop_rx()
                return frame, False
        return None

    def send(self, frame):
        """Queue DA .. payload (padded to 60 bytes); the hardware appends the FCS."""
        frame = eth_pad(frame)
        if len(frame) > 512 - ETH_TX_BASE:
            raise ValueError("frame too long for the TX buffer")
        self.stop_rx()
        data = frame + (b"\0" if len(frame) % 2 else b"")
        self.drv.sram_write(0, ETH_TX_BASE >> 1,
                            [data[i] | data[i + 1] << 8 for i in range(0, len(data), 2)])
        self.run(eth_tx_plan(len(frame)))

    def tx_done(self):
        return not self._receiving and bool(self.drv.dma_status("A")["done"])

    def reply(self, frame, crc_ok):
        """Answer an ARP who-has or ICMP echo for our address. Frames with a bad FCS
        are dropped. Returns the reply sent, or None."""
        if not crc_ok:
            return None
        body = frame[:-4]
        out = arp_reply(body, self.mac, self.ip) or icmp_echo_reply(body, self.mac, self.ip)
        if out is not None:
            self.send(out)
        return out

    def la_arm(self, post=0):
        self.run(eth_la_plan(post))

    def la_capture(self):
        """After LA_DONE: the captured [(pins, ticks)] runs from the trigger on."""
        return la_runs(self.drv.la_read())


# ====================================================================== I2C controller
class I2cController:
    """Host side of firmware/i2c_transfer.pasm: writes, reads and repeated starts.
    `program` is the assembled image, SDA is uio[sda] and SCL the next pin."""

    def __init__(self, drv, program, sm=0, sda=0):
        self.drv, self.program, self.sm, self.sda = drv, program, sm, sda

    def start(self, frequency=400000, clock_hz=40000000):
        """Load and start the engine. SCL runs at or below `frequency`."""
        div = -(-clock_hz // (10 * frequency))
        if not 1 <= div <= 4095:
            raise ValueError("I2C frequency out of range")
        g, p, sm = isa.GLOBAL_REGS, self.program, self.sm
        self.drv.enable(sm, run=False)
        self.drv.upload(p.words, p.origin, bank=sm)
        self.drv.configure(sm, p.wrap_bot, p.wrap_top, clkdiv=div, in_base=self.sda,
                           out_base=self.sda, sideset_pin=self.sda + 1)
        self.drv.write_reg(g["OD_MASK"], self.drv.read_reg(g["OD_MASK"]) | 3 << self.sda)
        owner = self.drv.read_reg(g["PIN_OWNER_LO"]) & ~(15 << 2 * self.sda)
        self.drv.write_reg(g["PIN_OWNER_LO"], owner | (sm | sm << 2) << 2 * self.sda)
        self.drv.enable(sm, restart=True)

    def _get(self, polls):
        for _ in range(polls):
            value = self.drv.get(self.sm)
            if value is not None:
                return value
        raise OSError("I2C bus is stuck")

    def _byte(self, value, ninth, polls):
        for v in (value, ninth << 7):
            if not self.drv.put(self.sm, v):
                raise OSError("I2C engine does not accept data")
        return self._get(polls), self._get(polls)

    def _go(self, label):
        self.drv.put(self.sm, self.program.labels[label])

    def transfer(self, address, data=b"", read=0, polls=2000):
        """Write `data`, then read `read` bytes after a repeated START. Either part may be
        empty. Returns the bytes read, or None if the target did not acknowledge."""
        if not 0 <= address < 128:
            raise ValueError("invalid I2C address")
        parts = [(address << 1, bytes(data), 0)] if data or not read else []
        if read:
            parts.append((address << 1 | 1, b"", read))
        result = bytearray()
        for n, (head, out, count) in enumerate(parts):
            if n:
                self._go("again")
            nack = self._byte(head, 1, polls)[1]
            for value in out:
                if nack:
                    break
                self._go("byte")
                nack = self._byte(value, 1, polls)[1]
            if nack:
                self._go("stop")
                return None
            for left in range(count, 0, -1):
                self._go("byte")
                result.append(self._byte(0xFF, int(left == 1), polls)[0])
        self._go("stop")
        return bytes(result)


# ====================================================================== CAN 2.0 node
# Host side of firmware/can.pasm at 40 MHz. uio0 = TXD, uio1 = RXD of a transceiver.
CAN_TX_SM, CAN_LINK_SM, CAN_PARSE_SM = 0, 2, 3    # SM0+SM1 pair, SM2, SM3
CAN_TXD, CAN_RXD, CAN_IDLE, CAN_SENDING, CAN_SOF = 0, 1, 8, 9, 10    # virtual pins, 8 = uo_out[1]
CAN_FLAG_GO = 0
CAN_CLOCK_HZ, CAN_TICKS = 40000000, 40            # transmit ticks per bit
CAN_RING, CAN_RX_WINDOW = 512, 480                # bank 0 is the receive ring, less 32 bytes
CAN_POLY = 0x4599
CAN_ACKED, CAN_NO_ACK, CAN_LOST, CAN_BUS_ERROR = 0, 128, 3, 4    # results of one attempt


def _can_table():
    table = []
    for n in range(16):
        crc = n << 11
        for _ in range(4):
            crc = (crc << 1 & 0x7FFF) ^ (CAN_POLY if crc & 0x4000 else 0)
        table.append(crc)
    return table


_CAN_TABLE = _can_table()


def can_crc(data):
    """CRC-15/CAN over whole bytes. Leading zero bits leave the register at zero, so a
    frame may be padded on the left."""
    crc = 0
    for b in data:
        crc = (crc << 4 & 0x7FFF) ^ _CAN_TABLE[crc >> 11 ^ b >> 4]
        crc = (crc << 4 & 0x7FFF) ^ _CAN_TABLE[crc >> 11 ^ b & 15]
    return crc


def _can_header(ident, dlc, extended, remote):
    """SOF through DLC, right aligned in 3 (11-bit) or 5 (29-bit) bytes."""
    if extended:
        value = (ident >> 18) << 27 | 3 << 25 | (ident & 0x3FFFF) << 7
    else:
        value = ident << 7
    return (value | int(remote) << 6 | dlc).to_bytes(5 if extended else 3, "big")


def can_tx_bytes(ident, data=b"", extended=False, remote=False, dlc=None):
    """The transmit engine's bytes for one frame: lead-in ones, a 0, SOF .. data."""
    dlc = len(data) if dlc is None else dlc
    if not 0 <= ident < (1 << 29 if extended else 1 << 11):
        raise ValueError("invalid CAN identifier")
    if not 0 <= dlc <= 8 or (len(data) if remote else len(data) != dlc):
        raise ValueError("invalid CAN data length")
    head = bytearray(_can_header(ident, dlc, extended, remote))
    if not extended:
        head[0] |= 0xF0
    return bytes(head) + bytes(data)


def can_record_length(buf):
    """Length of the receive record at the start of `buf`: 0 if no record starts here,
    None if more bytes are needed to tell."""
    if buf[0] >> 3 != 31:
        return 0
    head = 3
    if len(buf) < head:
        return None
    if buf[2] & 0x40:
        head = 6
        if len(buf) < head:
            return None
        if buf[3] >> 5:
            return 0
    last = buf[head - 1]
    dlc = last >> 1 & 15
    if last & 0x20 or dlc > 8 or (head == 6 and last & 0x40):
        return 0
    return head + (0 if last & 0x80 else dlc) + 3


def can_decode(record):
    """One complete record -> (ident, data, extended, remote, dlc, own), or None if the
    count, the CRC or the delimiter is wrong."""
    extended = bool(record[2] & 0x40)
    head = 6 if extended else 3
    ident = (record[0] & 7) << 8 | record[1]
    if extended:
        ident = ident << 18 | (record[2] >> 1 & 31) << 13 | record[3] << 8 | record[4]
    last = record[head - 1]
    remote, dlc = bool(last & 0x80), last >> 1 & 15
    # count (7 bits), data, CRC (15), delimiter: the last byte holds seven bits
    size = 0 if remote else dlc
    tail = int.from_bytes(bytes(record[head:-1]), "big") << 7 | record[-1]
    data = (tail >> 16 & (1 << 8 * size) - 1).to_bytes(size, "big") if size else b""
    crc = can_crc(_can_header(ident, dlc, extended, remote) + data)
    if (record[-1] >> 7 or tail >> 16 + 8 * size != (size + 1) << 3 | 7 or
            tail & 0xFFFF != crc << 1 | 1):
        return None
    return ident, data, extended, remote, dlc, bool(last & 1)


def can_ack_delay(div):
    """Ticks to add before driving the ACK slot, so it never starts inside the CRC
    delimiter. The delimiter is sampled ten ticks before the slot. The parser then takes
    14 clocks and the transmit engine at least six ticks."""
    return max(0, (4 * div - 14 + div - 1) // div)


def can_start_plan(programs, bitrate=500000):
    """Load and start the node. programs = assemble_programs(can.pasm)."""
    div, rest = divmod(CAN_CLOCK_HZ, CAN_TICKS * bitrate)
    if rest or not 1 <= div <= 25:
        raise ValueError("bit rate must be 1 MHz / n, n = 1..25")
    g = isa.GLOBAL_REGS
    f = isa.field
    tx, link, parse = programs["tx"], programs["link"], programs["parse"]
    t, k, p = CAN_TX_SM, CAN_LINK_SM, CAN_PARSE_SM

    def r(sm, name):
        return isa.sm_reg(sm, isa.SM_REGS[name])

    def image(prog, size):
        return list(prog.words) + [0] * (size - len(prog.words))

    tx_words = image(tx, 2 * isa.IMEM_DEPTH)
    tx_words[tx.labels["ack"]] |= can_ack_delay(div) << 8
    half = CAN_TICKS * div // 2
    tx_loop = tx.wrap_bot | tx.wrap_top << 6
    bit = link.labels["bit"]
    crc = 64 | 14 << 8
    return [
        ("w", g["CTRL"], 0),
        ("w", g["SYS_CFG"], f("SYS_CFG", "SRAM_EN", 1) | f("SYS_CFG", "PAIR01", 1)),
        ("w", g["IMEM_ADDR"], 0),
        ("burst", g["IMEM_DATA"], tx_words + image(link, isa.IMEM_DEPTH) +
         image(parse, isa.IMEM_DEPTH)),
        ("w", g["OD_MASK"], 0),
        ("w", g["PIN_OWNER_LO"], t << 2 * CAN_TXD),
        ("w", g["PIN_OWNER_HI"], k << 2 * (CAN_IDLE - 8) | t << 2 * (CAN_SENDING - 8) |
         p << 2 * (CAN_SOF - 8)),
        ("w", r(t, "CLKDIV"), div),
        ("w", r(t, "CLKFRAC"), 0),
        ("w", r(t, "EXECCTRL"), tx.labels["init"] * 65),
        ("w", r(t, "PINCTRL"), CAN_TXD | CAN_RXD << 4 | CAN_SENDING << 8 | CAN_RXD << 12),
        ("w", r(t, "BTU_CFG"), 5 << 2 | 32 | crc | 1 << 13),
        ("w", r(t, "BTU_CFG2"), 0x100),
        ("w", r(t, "CRC_POLY"), CAN_POLY),
        ("w", r(t, "CRC_INIT"), 0),
        ("w", r(t, "SHIFTCTRL"), 0x003),
        ("w", r(k, "CLKDIV"), half | 1 << 15),                    # resync on RXD falling
        ("w", r(k, "CLKFRAC"), half // 2 << 8),
        ("w", r(k, "EXECCTRL"), link.labels["end"] * 65),
        ("w", r(k, "PINCTRL"), CAN_RXD << 4 | CAN_IDLE << 8),
        ("w", r(k, "BTU_CFG"), 5 << 2 | 32 | 1 << 13),
        ("w", r(k, "BTU_CFG2"), 0x100),
        ("w", r(k, "SHIFTCTRL"), 1 | 1 << 2),                     # autopush every bit
        ("w", r(p, "CLKDIV"), 1),
        ("w", r(p, "CLKFRAC"), 0),
        ("w", r(p, "EXECCTRL"), parse.labels["start"] * 65 | 3 << 12 | 1 << 14),
        ("w", r(p, "PINCTRL"), CAN_SOF - 6 | CAN_SENDING << 4 | CAN_SOF << 8 | CAN_IDLE << 12),
        ("w", r(p, "BTU_CFG"), crc | 1 << 13),
        ("w", r(p, "BTU_CFG2"), 0x100),
        ("w", r(p, "CRC_POLY"), CAN_POLY),
        ("w", r(p, "CRC_INIT"), 0),
        ("w", r(p, "CRC_RES"), CAN_POLY),
        ("w", r(p, "SHIFTCTRL"), 3 | 1 << 5),                     # autopull every bit
        ("w", g["IRQ_REG"], 0x0FFF),
        ("w", g["CTRL"], (1 << t | 1 << k | 1 << p) * 0x11),
        # The loops are set after the restart (restart enters at wrap_bot). Each engine
        # repeats its first instruction until then. The parser goes first: it must not
        # spend the link's two wake bits on that.
        ("w", r(p, "EXECCTRL"), parse.labels["body"] | parse.labels["last"] << 6 |
         3 << 12 | 1 << 14),
        ("w", r(k, "SHIFTCTRL"), 0x105),
        ("w", r(k, "EXECCTRL"), bit * 65),
        ("w", r(t, "SHIFTCTRL"), 0x203),
        ("w", r(t, "EXECCTRL"), tx_loop),
    ]


class CanController:
    """CAN 2.0A/B node. poll_tx() and poll_rx() never block."""

    def __init__(self, drv, programs):
        self.drv = drv
        self.programs = programs
        self._tx = None

    def start(self, bitrate=500000):
        self.idle_pc = self.programs["link"].labels["bit"]
        self._tx = None
        self._buf = bytearray()
        self._base = self._read = 0    # DMA-B base, and its count up to which we have read
        self._tx_at = None
        self.drv.dma_abort("A")
        self.drv.dma_abort("B")
        for op, addr, value in can_start_plan(self.programs, bitrate):
            (self.drv.write_reg if op == "w" else self.drv.write_burst)(addr, value)
        self.drv.dma_setup("B", CAN_PARSE_SM, False, 0, CAN_RX_WINDOW)

    @property
    def sending(self):
        return self._tx is not None

    # -------------------------------------------------------------- transmit
    def send(self, ident, data=b"", extended=False, remote=False, dlc=None, attempts=16):
        """Start sending one frame. Poll poll_tx() for the outcome. The frame is sent
        again after every lost arbitration, and up to `attempts` times without an ACK."""
        if self._tx is not None:
            raise RuntimeError("a CAN frame is already being sent")
        frame = can_tx_bytes(ident, data, extended, remote, dlc)
        self._tx = [frame, attempts]    # attempts left
        self.tx_results = {}
        self._attempt()

    def _attempt(self):
        """Queue the frame just past the end of the receive window. The window stays short
        of it until the attempt is over."""
        frame = self._tx[0]
        self._tx_at = (self._base + self._read + CAN_RX_WINDOW + 1 & -2) % CAN_RING
        padded = frame + b"\0" * (len(frame) & 1)
        self.drv.sram_write(0, self._tx_at >> 1, struct.unpack("<%dH" % (len(padded) // 2), padded))
        self.drv.dma_setup("A", CAN_TX_SM, True, self._tx_at, len(frame))
        self.drv.write_reg(isa.GLOBAL_REGS["IRQ_REG"], 1 << (12 + CAN_FLAG_GO))

    def poll_tx(self):
        """None while pending, True once acknowledged, False when out of attempts.
        tx_results counts the outcomes of this frame by code (CAN_ACKED .. CAN_BUS_ERROR)."""
        if self._tx is None:
            return None
        result = self.drv.get(CAN_TX_SM)
        if result is None:
            return None
        self._tx_at = None
        self.tx_results[result] = self.tx_results.get(result, 0) + 1
        if result != CAN_LOST:
            self._tx[1] -= 1
        if result != CAN_ACKED and self._tx[1] > 0:
            self._attempt()
            return None
        self._tx = None
        return result == CAN_ACKED

    # -------------------------------------------------------------- receive
    # DMA-B never stops in normal use. Its addresses wrap at 512 bytes and it runs until
    # its count equals LEN, which the driver keeps moving ahead of the bytes it has read.
    # Only a host that falls a whole window behind stops it. The chip then runs out of
    # room, stops acknowledging, and the senders repeat their frames.
    def _room(self):
        if self._tx_at is None:
            return CAN_RX_WINDOW
        return min(CAN_RX_WINDOW, (self._tx_at - self._base - self._read) % CAN_RING)

    def _between_frames(self):
        pc = self.drv.read_reg(isa.sm_reg(CAN_LINK_SM, isa.SM_REGS["PC_STATE"])) >> 8
        return pc < self.idle_pc

    def _fetch(self):
        """Move new ring bytes to the buffer and give their space back."""
        status = self.drv.dma_status("B")
        new = (status["count"] - self._read) & 0x3FF
        if new:
            first = (self._base + self._read) % CAN_RING
            words = self.drv.sram_read(0, first >> 1, (first % 2 + new + 1) >> 1)
            self._buf += struct.pack("<%dH" % len(words), *words)[first % 2:first % 2 + new]
            self._read = status["count"]
        if not status["busy"]:      # the window was full
            self._base, self._read = (self._base + self._read) % CAN_RING, 0
            if not self._room():    # step over the frame waiting to be sent
                self._base = (self._tx_at + 16) % CAN_RING
            self.drv.dma_setup("B", CAN_PARSE_SM, False, self._base, self._room())
        elif new:
            self.drv.write_reg(isa.GLOBAL_REGS["DMA_B_LEN"], (self._read + self._room()) & 0x3FF)

    def poll_rx(self, own=False):
        """Next valid frame as (ident, data, extended, remote, dlc), or None. Frames this
        node sent are skipped unless own=True, which appends the own flag to the tuple."""
        quiet = self._between_frames()
        self._fetch()
        # Quiet on both sides of the count: every byte of the last frame is in.
        quiet = self._between_frames() and quiet
        buf = self._buf
        while buf:
            size = can_record_length(buf)
            if size is None or size > len(buf):
                if not quiet:
                    return None
                size = 0    # cut short by an error
            frame = can_decode(buf[:size]) if size else None
            if frame is None:
                self._buf = buf = buf[1:]
                continue
            self._buf = buf = buf[size:]
            if own:
                return frame
            if not frame[5]:
                return frame[:5]
        return None
