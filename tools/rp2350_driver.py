"""MicroPython register driver for ProtoCore on the Tiny Tapeout demo board.

Pass configured machine.SPI and machine.Pin objects for the board wiring.
SCK/MOSI/CS drive ui_in[1]/[2]/[0], MISO reads uo_out[0]. Use mode 0,
MSB first, and allow at least three chip clocks per half SCK period. Select
the project and start its clock on the demo board before using this driver.
Copy this file and isa_constants.py together onto the RP2350.
"""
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

    def upload(self, words, origin=0, verify=True):
        words = list(words)
        if not 0 <= origin < isa.IMEM_DEPTH or len(words) > isa.IMEM_DEPTH - origin:
            raise ValueError("program exceeds IMEM")
        if any(not 0 <= w <= 65535 for w in words):
            raise ValueError("invalid instruction word")
        addr, data = isa.GLOBAL_REGS["IMEM_ADDR"], isa.GLOBAL_REGS["IMEM_DATA"]
        self.write_reg(addr, origin)
        for w in words:
            self.write_reg(data, w)
        if verify:
            for pc, expected in enumerate(words, origin):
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
                  btu_cfg=0, crc_poly=0, crc_init=0):
        if not 0 <= wrap_bot <= wrap_top < isa.IMEM_DEPTH or not 0 <= tx_src <= 3:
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
