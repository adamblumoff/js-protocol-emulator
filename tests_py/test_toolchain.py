"""Black-box protocol checks sample registered pads in chip-clock time."""
import sys
import zlib
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tools import isa_constants as isa
from tools.asm import assemble, disassemble
from tools.iss import ProtoCoreCoreModel, ProtoCoreISS
from tools.rp2350_driver import ProtoCoreDriver, ethernet_words


def program(name):
    return assemble(ROOT / "firmware" / (name + ".pasm"))


class DirectDriver(ProtoCoreDriver):
    """Bus master driving the host register strobes directly: one chip clock per
    register access (plus `gap` idle clocks, which SRAM_DATA reads need for the
    mailbox prefetch)."""
    def __init__(self, model, gap=0):
        self.model = model
        self.gap = gap

    def _idle(self):
        for _ in range(self.gap):
            self.model.step(self.model.ui_in, self.model.uio_in)

    def read_reg(self, addr):
        value = self.model.read_reg(addr)
        self._idle()
        return value

    def write_reg(self, addr, value):
        self.model.write_reg(addr, value)
        self._idle()

    def write_burst(self, addr, values):
        for v in values:
            self.write_reg(addr, v)

    def read_burst(self, addr, count):
        out = []
        for _ in range(8):  # let a pending SRAM prefetch land first
            self.model.step(self.model.ui_in, self.model.uio_in)
        for _ in range(count):
            out.append(self.model.read_reg(addr))
            for _ in range(max(self.gap, 8)):
                self.model.step(self.model.ui_in, self.model.uio_in)
        return out


def configured(name, **config):
    p = program(name)
    m = ProtoCoreCoreModel()
    m.load_program(p)
    d = DirectDriver(m)
    d.configure(0, config.pop("wrap_bot", p.wrap_bot), config.pop("wrap_top", p.wrap_top), **config)
    m.write_reg(isa.GLOBAL_REGS["CTRL"], 0x11)
    return m, p


def put(m, data, k=0):
    """Host TX_FIFO writes, one chip clock each."""
    for b in data:
        assert len(m.engines[k].tx) < isa.FIFO_DEPTH
        m.write_reg(isa.sm_reg(k, isa.SM_REGS["TX_FIFO"]), b)


def feed_clock(m, words, k=0, level=4):
    """Advance one clock; that clock is a TX_FIFO write while the FIFO holds
    fewer than `level` bytes and words remain. Returns the pads."""
    if words and len(m.engines[k].tx) < level:
        put(m, [words.pop(0)], k)
    else:
        m.step()
    return m.pads


def pop(m, k=0):
    return m.read_reg(isa.sm_reg(k, isa.SM_REGS["RX_FIFO"]))


def lsb(value, width=8):
    return [(value >> n) & 1 for n in range(width)]


def byte_value(bits):
    return sum(b << i for i, b in enumerate(bits))


def uart_bits(byte, stop=1):
    return [0] + lsb(byte) + [stop]


def held(values, cycles):
    return [v for v in values for _ in range(cycles)]


def test_instruction_encoding_and_relocation():
    p = assemble(".origin 0x1d\n.wrap_target\nagain: SET X, 31 side tog [7] ; test\n"
                 " JMP X-- again [3] side 0 # back\n.wrap\n IRQ STAMP HI")
    assert p.words == [0xffff & (0xe000 | 3 << 11 | 7 << 8 | 2 << 5 | 31), 0x0add, 0xc031]
    assert (p.origin, p.wrap_bot, p.wrap_top) == (29, 29, 30)
    assert p.labels == {"again": 29} and p.source_map == {29: 3, 30: 4, 31: 6}


def test_every_machine_word_disassembly_round_trip():
    for word in range(65536):
        assert assemble(disassemble(word)).words == [word]


@pytest.mark.parametrize("source", [
    "", "OUT PINS, 0", "OUT PINS, 9", "SET PINS, 32", "JMP start", "JMP 64",
    "JMP 0 [4]", "IRQ SET 16", "MOV X, MAYBE", "IN X, 1 side 2", "WAIT 2 PIN 0",
    "PULL TS_LO", "PULL BLOCK NOBLOCK", "PUSH TS_LO TS_HI", ".wrap\nSET X, 3",
    "a: SET X, 1\nA: JMP 0", ".origin 63\nSET X, 0\nSET X, 1", "IRQ STAMP HELLO",
    "OUT CRC_FEED, CRC_BIT", "IN PINS, STUFF_FLUSH", "OUT PINS, CRC_BIT BTU", "JMP X!=Y",
    ".origin 64\nSET X, 0", "JMP X==Y, 3",
])
def test_invalid_assembly(source):
    with pytest.raises(ValueError):
        assemble(source)


def test_uart_tx_wire():
    m, _ = configured("uart_tx", out_right=True)
    for _ in range(12):
        m.step()
    assert m.uio_out & m.uio_oe & 1
    put(m, [0xa6, 0x39])
    trace = [m.step()[1] & 1 for _ in range(180)]
    pos = 0
    for byte in (0xa6, 0x39):
        start = trace.index(0, pos)
        frame = trace[start:start + 80]
        assert frame == held(uart_bits(byte), 8)
        assert byte_value(frame[12:72:8]) == byte
        pos = start + 80


def test_uart_rx_wire_and_bad_stop():
    m, _ = configured("uart_rx", in_right=True)
    for line in held([1, 1] + uart_bits(0x4d, stop=0) + [1, 1] + uart_bits(0x93)
                     + uart_bits(0x28) + [1], 8):
        m.step(uio_in=line)
    assert [pop(m), pop(m), pop(m)] == [0x193, 0x128, 0]


@pytest.mark.parametrize("mode", range(4))
def test_spi_wire(mode):
    p = program("spi_master")
    cpha, cpol = mode & 1, mode >> 1
    m, _ = configured("spi_master", wrap_bot=p.labels["cpha" + str(cpha)],
                      wrap_top=p.labels["end" + str(cpha)], in_base=2, sideset_pin=1)
    m.write_reg(isa.GLOBAL_REGS["OD_MASK"], cpol << 9)
    for _ in range(8):
        m.step()
    put(m, [0x96])
    reply = list(reversed(lsb(0x6d)))
    received, transitions = [], []
    prev = cpol
    miso = reply[0]
    for t in range(100):
        _, bus, oe = m.step(uio_in=miso << 2)
        clock = bus >> 1 & 1
        assert oe & 3 == 3
        if clock != prev:
            transitions.append(t)
            if (clock != cpol) != bool(cpha):
                received.append(bus & 1)
            elif len(received) < 8:
                miso = reply[len(received)]
            prev = clock
        if len(m.engines[0].rx):
            break
    # CPHA=0's last trailing edge appears in the pad register one tick after PUSH.
    if len(transitions) == 15:
        _, bus, _ = m.step()
        assert (bus >> 1) & 1 == cpol
        transitions.append(t + 1)
    assert received == list(reversed(lsb(0x96)))
    assert len(transitions) == 16
    assert all(b-a == 4 for a, b in zip(transitions, transitions[1:]))
    assert pop(m) == 0x16d


def test_i2c_write_address_ack_stretch_stop():
    m, _ = configured("i2c_master", sideset_pin=1)
    m.write_reg(isa.GLOBAL_REGS["OD_MASK"], 3)
    put(m, [1, 0xa4, 0x35])
    prev = 3
    active = ack = stretched = False
    hold = 0
    samples, edges = [], []
    for t in range(600):
        master = ~m.uio_oe & 3
        if active and len(samples) == 4 and not stretched and not (master & 2):
            hold, stretched = 19, True
        external = master & ~(1 if ack else 0) & ~(2 if hold else 0)
        m.step(uio_in=external)
        assert m.uio_out & 3 == 0
        bus = (~m.uio_oe & 3) & ~(1 if ack else 0) & ~(2 if hold else 0)
        if hold:
            hold -= 1
        # Detect START only after the bus has reached its initial idle level.
        if not active and prev == 3 and bus == 2 and t > 4:
            active = True
            edges.append("start")
        elif active:
            if not prev & 2 and bus & 2:
                samples.append(bus & 1)
            if prev & 2 and not bus & 2:
                ack = len(samples) in (8, 17)
            if prev == 2 and bus == 3:
                edges.append("stop")
                break
        prev = bus
    assert edges == ["start", "stop"] and stretched
    # STOP setup raises SCL once more with SDA low.
    assert samples == list(reversed(lsb(0xa4))) + [0] + list(reversed(lsb(0x35))) + [0, 0]
    assert [pop(m), pop(m)] == [0x100, 0x100]


def test_ps2_keyboard_waveform():
    m, _ = configured("ps2_rx", in_right=True, btu_cfg=64, crc_poly=1)
    for byte, stop, bad_parity in ((0x19, 0, 0), (0x9a, 1, 1), (0xe0, 1, 0), (0x75, 1, 0)):
        bits = lsb(byte)
        for data in [0] + bits + [1 ^ (sum(bits) & 1) ^ bad_parity, stop]:
            for clock in (1, 0):
                for _ in range(7):
                    m.step(uio_in=clock << 1 | data)
    for _ in range(6):
        m.step(uio_in=3)
    assert [pop(m), pop(m), pop(m)] == [0x1e0, 0x175, 0]


def usb_crc(bits, width):
    # Independent MSB-oriented polynomial division; USB transmits remainders reversed.
    reg = (1 << width) - 1
    poly = 0x05 if width == 5 else 0x8005
    for bit in bits:
        feedback = (reg >> (width-1)) ^ bit
        reg = ((reg << 1) & ((1 << width)-1)) ^ (poly if feedback else 0)
    return [1 ^ b for b in reversed(lsb(reg, width))]


@pytest.mark.parametrize("pid,payload,token", [
    (0xe1, 0x3ff, True), (0x69, 0, True), (0xc3, bytes.fromhex("ffff00f8ff807e00"), False),
    (0x4b, b"", False),
])
def test_usb_bit_cells_crc_and_eop(pid, payload, token):
    m = ProtoCoreCoreModel()
    p = program("usb_ls_tx")
    m.load_program(p)
    d = DirectDriver(m)
    words = list(d.usb_packet_words(p.labels, pid, payload, token=token))
    body = lsb(payload, 11) if token else [bit for byte in payload for bit in lsb(byte)]
    logical = lsb(0x80) + lsb(pid) + body + usb_crc(body, 5 if token else 16)
    levels = []
    ones = level = 0
    for bit in logical:
        level ^= 1 ^ bit
        levels.append(1 if level else 2)
        ones = ones + 1 if bit else 0
        if ones == 6:
            level ^= 1
            levels.append(1 if level else 2)
            ones = 0
    d.configure(0, p.wrap_bot, p.wrap_top, clkdiv=4, out_right=True)
    d.enable(0, restart=True)
    trace = []
    for _ in range(32 * (len(levels) + 16)):
        _, out, oe = feed_clock(m, words)
        trace.append(out & 3 if oe & 3 == 3 else None)
    start = trace.index(1)
    expected = held(levels + [0, 0, 2], 32)
    assert trace[start:start + len(expected)] == expected
    assert trace[start + len(expected)] is None


def test_ethernet_complete_frame_at_10_mbps():
    m, _ = configured("eth_10baset_tx", out_right=True, btu_cfg=2, clkdiv=2)
    body = bytes.fromhex("ffffffffffff0200000000010800") + bytes(range(46))
    frame = body + zlib.crc32(body).to_bytes(4, "little")
    words = list(ethernet_words(frame))
    bits = [b for octet in b"\x55" * 7 + b"\xd5" + frame for b in lsb(octet)]
    trace = []
    for _ in range(4 * len(bits) + 24):
        _, out, oe = feed_clock(m, words)
        trace.append(out & 1 if oe & 1 else None)
    first = next(t for t, level in enumerate(trace) if level is not None)
    expected = [level for b in bits for level in (b, b, 1 ^ b, 1 ^ b)]
    assert trace[first:first + len(expected)] == expected
    assert trace[first + len(expected)] is None


def test_ethernet_linked_feeder_runs_whole_frame_without_host_writes():
    # A 15-word on-chip RLE producer + shared 3-word FIFO relay (32 IMEM words
    # total with eth_10baset_tx) emits a complete 64-byte CRC-32 Ethernet frame
    # at 10 Mb/s across linked on-chip FIFOs with zero host writes during TX.
    p = program("eth_10baset_tx")
    body = bytearray([0x55] * 60)
    frame = bytes(body) + zlib.crc32(body).to_bytes(4, "little")
    words = ethernet_words(frame)
    alternating = [0x58, 0xa2]
    assert list(words[:-9]) == ([0x29, 0xa2] + alternating * 5 + [0xd8, 0xa2] + alternating * 47)
    assert words[-9] == 0x58
    feeder = assemble(f"""
        .origin {len(p.words)}
        .wrap_target
        SET Y, 2
        SET Y_HI, 5
        rle: PULL
        OUT X, 8
        JMP X-- emit
        tail: PULL
        MOV ISR, OSR
        tailend: PUSH
        JMP tail
        emit: PULL
        lp: MOV ISR, OSR
        PUSH
        MOV ISR, Y
        PUSH
        JMP X-- lp
        .wrap
    """)
    assert len(p.words) + len(feeder.words) == isa.IMEM_DEPTH
    m = ProtoCoreCoreModel()
    m.load_program(p)
    m.load_program(feeder)
    d = DirectDriver(m)
    # SM0: Ethernet TX <- SM1: RLE producer <- SM2: relay <- SM3: relay
    d.configure(0, p.wrap_bot, p.wrap_top, clkdiv=2, btu_cfg=2, out_right=True, tx_src=1)
    d.configure(1, feeder.wrap_bot, feeder.wrap_top, tx_src=1)
    d.configure(2, feeder.labels["tail"], feeder.labels["tailend"], tx_src=1)
    d.configure(3, feeder.labels["tail"], feeder.labels["tailend"])
    # Start SM1/SM2/SM3 (holding SM0 stopped) to prime the RLE commands and tail bytes.
    m.write_reg(0, 0xee)
    stream = [1, 0x29, 5, 0x58, 1, 0xd8, 47, 0x58, 0] + list(words[-9:])
    for i in range(0, len(stream), 4):
        put(m, stream[i:i + 4], 3)
        for _ in range(32):
            m.step()
    # Now release SM0: the entire 64-byte frame + preamble + SFD + FCS transmits with zero host writes!
    m.write_reg(0, 0x0f)
    bits = [b for byte in b"\x55"*7 + b"\xd5" + frame for b in lsb(byte)]
    trace = []
    for _ in range(4 * len(bits) + 24):
        _, out, oe = m.step()
        trace.append(out & 1 if oe & 1 else None)
    start = next(t for t, level in enumerate(trace) if level is not None)
    assert trace[start:start + 4*len(bits)] == [v for b in bits for v in (b, b, 1^b, 1^b)]
    assert trace[start + 4*len(bits)] is None


def test_linked_bridge_with_passive_edge_timestamps():
    p = program("bridge_sniffer")
    m = ProtoCoreCoreModel()
    m.load_program(p)
    d = DirectDriver(m)
    d.configure(0, p.labels["rx"], p.labels["rxok"], in_base=0, in_right=True)
    d.configure(1, p.labels["tx"], p.labels["txend"], out_base=1, sideset_pin=1,
                out_right=True, tx_src=3)
    d.configure(2, p.labels["sniff"], p.labels["snifend"], in_base=1, btu_cfg=0x2000)
    m.write_reg(isa.GLOBAL_REGS["PIN_OWNER_LO"], 1 << 2)
    m.write_reg(isa.GLOBAL_REGS["CTRL"], 0x77)
    timestamps, trace = [], []
    initial_ts = m.ts_cnt
    for t, line in enumerate(held([1, 1] + uart_bits(0xa5) + 12*[1], 8)):
        # External input for the TX pad is always zero. Only an internal tap can see its edges.
        # Every fourth clock is a host RX_FIFO read of the sniffer (a bus clock).
        m.uio_in = line
        if t % 4 == 3:
            item = pop(m, 2)
            if item:
                timestamps.append(item & 255)
        else:
            m.step(uio_in=line)
        trace.append(m.uio_out >> 1 & 1)
    start = next(t for t in range(1, len(trace)) if trace[t-1:t+1] == [1, 0])
    assert trace[start:start+80] == held(uart_bits(0xa5), 8)
    edges = [t for t in range(start, len(trace)) if trace[t-1] != trace[t]]
    # First clock samples the registered tap, second executes PUSH TS_LO.
    for _ in range(6):
        item = pop(m, 2)
        if item:
            timestamps.append(item & 255)
    assert timestamps == [(initial_ts + t + 2) & 255 for t in edges]
    assert pop(m, 0) == 0


class SpiPins:
    """Mode 0 RP2350 SPI/CS test double connected to actual ISS pins."""
    def __init__(self, model):
        self.m = model
        self.cs = 1

    def hold(self, clock=0, data=0):
        for _ in range(4):
            self.m.step(self.cs | clock << 1 | data << 2)
        return self.m.uo_out & 1

    def value(self, high):
        self.cs = high
        self.hold()

    def transfer(self, data):
        rx = bytearray()
        for byte in data:
            received = 0
            for b in reversed(lsb(byte)):
                self.hold(0, b)
                received = received << 1 | self.hold(1, b)
            rx.append(received)
        self.hold()
        return rx

    def write_readinto(self, tx, rx):
        rx[:] = self.transfer(tx)

    def write(self, data):
        self.transfer(data)


def test_rp2350_driver_over_synchronized_spi():
    m = ProtoCoreISS()
    m.step(1, 0, rst_n=0)
    bus = SpiPins(m)
    d = ProtoCoreDriver(bus, bus)
    assert d.read_reg(isa.GLOBAL_REGS["VERSION"]) == 0x5044 == isa.VERSION
    assert d.read_reg(isa.GLOBAL_REGS["CAPABILITY"]) == 0x24FF == isa.CAPABILITY
    assert d.read_reg(isa.GLOBAL_REGS["STATUS"]) == 0xf0f0
    p = assemble(".origin 27\nPULL\nMOV ISR, OSR\nPUSH")
    d.upload(p.words, p.origin)
    d.configure(3, p.wrap_bot, p.wrap_top)
    d.enable(3, restart=True)
    d.burst_put(3, [0, 0x55, 0xff, 0x81])
    assert [d.get(3) for _ in range(5)] == [0, 0x55, 255, 0x81, None]
    d.enable(3, run=False)
    for i in range(isa.FIFO_DEPTH):
        assert d.put(3, i)
    assert not d.put(3, 99)
    d.enable(3, run=False, restart=True)
    assert d.read_reg(isa.sm_reg(3, isa.SM_REGS["TX_FIFO"])) == 0
    last_addr = isa.IMEM_DEPTH - 1
    d.write_reg(isa.GLOBAL_REGS["IMEM_ADDR"], last_addr)
    bus.value(0)
    bus.write(bytes.fromhex("84 12 34 ab cd"))
    bus.value(1)
    assert m.imem[last_addr] == 0x1234 and m.imem[0] == 0xabcd
    assert d.read_reg(isa.GLOBAL_REGS["IMEM_ADDR"]) == 1
    # Deselect mid-write, then issue a fresh frame.
    bus.value(0)
    bus.write(bytes.fromhex("85 ff"))
    bus.value(1)
    assert d.read_reg(isa.GLOBAL_REGS["OD_MASK"]) == 0


def test_host_driver_detects_corrupt_readback_and_deasserts_cs():
    m = ProtoCoreISS()

    class FaultySPI(SpiPins):
        def write_readinto(self, tx, rx):
            super().write_readinto(tx, rx)
            if tx[0] == isa.GLOBAL_REGS["IMEM_DATA"]:
                rx[2] ^= 1

    bus = FaultySPI(m)
    driver = ProtoCoreDriver(bus, bus)
    with pytest.raises(OSError, match=r"IMEM\[3\]"):
        driver.upload([0x1337], 3)
    assert bus.cs == 1


def simple(source, run=True, **config):
    """Load + configure SM0, then restart it (and start it when run=True). The
    next step() is the engine's first executing clock."""
    m = ProtoCoreCoreModel()
    p = assemble(source)
    m.load_program(p)
    DirectDriver(m).configure(0, p.wrap_bot, p.wrap_top, **config)
    m.write_reg(0, 0x11 if run else 0x10)
    return m, m.engines[0]


def test_fifo_timeout_delay_and_irq_stall_sideset_once():
    m, e = simple("PULL BLOCK side tog\nSET Y, 2\nWAIT 1 PIN 0 TIMEOUT side tog [2]\n"
                  "IRQ SET WAIT 2 side tog\nJMP FLAG 6\nSET X, 1\nSET DELAY_EXT, 31 [7]")
    for _ in range(4):
        m.step()
        assert (e.pc, e.out) == (0, 0)
    put(m, [0xac])
    m.step()
    assert (e.pc, e.out, e.osr) == (1, 1, 0xac)
    m.step()
    for y in (1, 0):
        m.step()
        assert (e.pc, e.y, e.out, e.timeout_flag) == (2, y, 1, False)
    m.step()
    assert (e.pc, e.out, e.delay_cnt, e.timeout_flag) == (3, 0, 2, True)
    m.step()
    m.step()
    m.step()
    assert (e.pc, m.irq_flags, e.out) == (3, 4, 0)
    m.step()
    m.write_reg(isa.GLOBAL_REGS["IRQ_REG"], 4)
    m.step()
    assert (e.pc, e.out) == (4, 1)
    m.step()
    assert (e.pc, e.timeout_flag) == (6, False)
    m.step()
    assert (e.pc, e.x, e.delay_cnt) == (0, 0, 128)
    m.write_reg(0, 0)  # the stop write's own clock still ticks the delay once
    m.step()
    assert e.delay_cnt == 127
    m.write_reg(0, 0x11)
    assert (e.pc, e.osr_cnt, e.delay_cnt, e.x) == (0, 8, 0, 0)


def test_registered_outputs_input_sync_edges_and_divider_resync():
    m, e = simple("WAIT 1 EDGE 0 side tog\nSET PINDIRS, 1", clkdiv=0xc005)
    m.step(uio_in=0)
    assert e.div_cnt == 1 and e.pc == 0
    m.step(uio_in=1)
    m.step(uio_in=1)
    assert e.div_cnt == 3 and e.pc == 0
    m.step(uio_in=1)
    assert e.div_cnt == 0
    assert m.step(uio_in=1)[1] & 1 == 0
    assert e.pc == 1 and e.out == 1
    assert m.step(uio_in=1)[1] & 1 == 1


def test_linked_fifo_single_reader_arbitration():
    m = ProtoCoreCoreModel()
    m.load_program(assemble("PULL BLOCK"))
    d = DirectDriver(m)
    d.configure(0, 0, 0, tx_src=3)
    d.configure(1, 0, 0, tx_src=2)
    m.write_reg(0, 0x33)
    m.engines[3].rx.extend([17, 23])
    m.step()
    assert (m.engines[0].osr, m.engines[1].osr_cnt, list(m.engines[3].rx)) == (17, 8, [23])
    m.write_reg(0, 2)  # SM0 still runs during this bus clock and wins again
    assert (m.engines[0].osr, m.engines[1].osr_cnt, list(m.engines[3].rx)) == (23, 8, [])
    m.engines[3].rx.append(31)
    m.step()
    assert (m.engines[0].osr, m.engines[1].osr, m.engines[1].osr_cnt) == (23, 31, 0)


def test_btu_stuffed_bit_holds_osr_and_pc_and_crc():
    m, e = simple("PULL\nOUT DIFF, 1 BTU\nOUT DIFF, 1 BTU\nOUT DIFF, 1 BTU side tog",
                  out_right=True, sideset_pin=4, btu_cfg=1 | 2 << 2 | 32 | 64 | 128 | 4 << 8,
                  crc_poly=0x14, crc_init=31)
    put(m, [3])
    for _ in range(3):
        m.step()
    before = e.crc
    m.step()
    assert (e.pc, e.osr_cnt, e.tx_run, e.crc, bool(e.out & 16)) == (3, 2, 1, before, False)
    assert (e.out & 3, e.btu_flag) == (1, True)
    m.step()
    assert (e.pc, e.osr_cnt, e.out & 19) == (0, 3, 18)


@pytest.mark.parametrize("stuff,error", [(0, False), (1, True)])
def test_rx_destuff_preserves_shift_register_and_crc(stuff, error):
    m, e = simple("IN PINS, 1 BTU", run=False, btu_cfg=2 << 2 | 32 | 64 | 7 << 8,
                  crc_poly=7, crc_init=0)
    m.step(uio_in=1)
    m.step(uio_in=1)
    m.write_reg(0, 1)  # starts SM0; its first tick is the next clock
    # Input at the sampling edge is the external pad value from two clocks ago.
    m.step(uio_in=stuff)
    m.step(uio_in=0)
    before = e.crc
    e.btu_flag = False
    m.step()
    assert (e.isr, e.isr_cnt, e.crc, e.btu_flag) == (3, 2, before, error)


def test_timestamp_wrap_high_byte_and_irq_masks():
    m, e = simple("IRQ STAMP HI\nPUSH IFFULL\nPUSH TS_LO\nIRQ SET 3")
    m.ts_cnt = 0xfffe
    for _ in range(4):
        m.step()
    m.write_reg(0, 0)  # stop (IRQ STAMP still runs in this clock)
    assert [pop(m), pop(m)] == [0x1ff, 0x100]
    assert m.read_reg(isa.GLOBAL_REGS["TS_CNT"]) == 5  # value before the read clock
    m.write_reg(isa.GLOBAL_REGS["IRQ_REG"], 1 << 12 | 8)
    assert m.read_reg(isa.GLOBAL_REGS["IRQ_REG"]) == 1
    m.write_reg(0, 0x1000)
    assert m.ts_cnt == 0


def rtl_sources():
    src = ROOT / "src"
    names = ("project", "host_spi", "bitstream_unit", "proto_engine", "sram_port", "crc32_unit",
             "dma_engine", "logic_analyzer", "manchester_rx", "mem_subsys", "protocore_top")
    model = ROOT / "test" / "sram_model"
    return [str(src / (n + ".v")) for n in names] + [
        str(model / "RM_IHPSG13_1P_256x16_c2_bm_bist.v"),
        str(model / "RM_IHPSG13_1P_core_behavioral_bm_bist.v")]


def test_rtl_and_iss_usb_spi_and_wire_lockstep(tmp_path):
    """Replay the RP2350's exact clocks through independently compiled RTL."""
    import os
    import shutil
    import subprocess

    def binary(name):
        found = shutil.which(name)
        if found:
            return found
        cad = Path(os.environ.get("OSS_CAD_SUITE", Path.home() / ".local/opt/oss-cad-suite"))
        candidate = cad / "bin" / name
        if candidate.is_file():
            return str(candidate)
        pytest.skip("requires Icarus Verilog for the optional RTL comparison")

    class Recorder(ProtoCoreISS):
        def __init__(self):
            super().__init__()
            self.vectors = []

        def step(self, ui_in=1, uio_in=0, rst_n=1):
            pads = super().step(ui_in, uio_in, rst_n)
            value = rst_n << 40 | ui_in << 32 | uio_in << 24 | pads[0] << 16 | pads[1] << 8 | pads[2]
            self.vectors.append(f"{value:011x}")
            return pads

    m = Recorder()
    m.step(rst_n=0)
    bus = SpiPins(m)
    driver = ProtoCoreDriver(bus, bus)
    p = program("usb_ls_tx")
    driver.upload(p.words)
    words = driver.usb_packet_words(p.labels, 0xe1, 0x3ff, token=True)
    arm = len(m.vectors)
    driver.send_usb_words(p.labels, words)
    for _ in range(700):
        m.step()
    assert m.uio_oe & 3 == 0
    pads = [int(v, 16) & 0xffff for v in m.vectors[arm:]]
    line = [(v >> 8) & 3 if v & 3 == 3 else None for v in pads]
    start = line.index(1)
    end = line.index(0, start)
    assert (end - start) % 32 == 0
    cells = line[start:end:32]
    assert line[start:end] == held(cells, 32)
    raw = [int(a == b) for a, b in zip([2] + cells, cells)]
    decoded, ones = [], 0
    for bit in raw:
        if ones == 6:
            assert bit == 0
            ones = 0
        else:
            decoded.append(bit)
            ones = ones + 1 if bit else 0
    assert decoded == lsb(0x80) + lsb(0xe1) + lsb(0x3ff, 11) + usb_crc(lsb(0x3ff, 11), 5)
    assert line[end:end + 97] == 64 * [0] + 32 * [2] + [None]
    (tmp_path / "vectors.mem").write_text("\n".join(m.vectors))
    count = len(m.vectors)
    bench = """
module compare;
  reg clk = 0, rst_n, ena = 1;
  reg [7:0] ui_in, uio_in;
  wire [7:0] uo_out, uio_out, uio_oe;
  reg [40:0] vectors [0:COUNT-1];
  integer n;
  tt_um_adamblumoff_protocore dut(.*);
  initial begin
    $readmemh("vectors.mem", vectors);
    for (n=0; n<COUNT; n=n+1) begin
      {rst_n, ui_in, uio_in} = vectors[n][40:24];
      #1; clk = 1; #1;
      if ({uo_out, uio_out, uio_oe} !== vectors[n][23:0])
        $fatal(1, "cycle %0d: expected %h got %h", n, vectors[n][23:0], {uo_out, uio_out, uio_oe});
      clk = 0;
    end
    $finish;
  end
endmodule
""".replace("COUNT", str(count))
    (tmp_path / "compare.sv").write_text(bench)
    files = rtl_sources()
    subprocess.run([binary("iverilog"), "-g2012", "-DFUNCTIONAL", "-DSIM", "-I", str(ROOT / "src"),
                    "-s", "compare", "-o", "compare.vvp", "compare.sv", *files],
                   check=True, cwd=tmp_path)
    subprocess.run([binary("vvp"), "compare.vvp"], check=True, cwd=tmp_path)


# ====================================================================== v2 assembler
G = isa.GLOBAL_REGS


def word(line):
    return assemble(line).words[0]


def test_v2_assembler_syntax():
    assert word("JMP X!=Y, 47") == 6 << 8 | 47
    assert word("JMP X!=Y, 5 [3] side 1") == 2 << 11 | 6 << 8 | 3 << 6 | 5
    assert disassemble(6 << 8 | 47) == "JMP X!=Y, 47"
    # BTU sub-ops: count 2 / 3 with the btu bit
    assert word("OUT PINS, STUFF_FLUSH") == word("OUT PINS, 2 BTU") == 0x6012
    assert word("OUT DIFF, CRC_BIT") == 0x6000 | 7 << 5 | 16 | 3
    assert disassemble(0x6012) == "OUT PINS, STUFF_FLUSH"
    assert disassemble(0x6000 | 6 << 5 | 16 | 2) == "OUT CRC_FEED, 2 BTU"  # no sub-op on CRC_FEED
    # 8 flags: 4..7 are the hardware event flags, index[3] is WAIT's auto-clear
    assert word("WAIT 1 IRQ 15") & 15 == 15 and word("IRQ SET 7") == 0xc007
    assert word("IRQ CLEAR 4") == 0xc084
    # 64-word programs for pair mode
    src = "\n".join(["SET X, 3", "SET Y, 4", "JMP far"] + ["JMP 0"] * 37 +
                    ["far: JMP X!=Y, done", "SET Y, 3", "done: JMP done"])
    p = assemble(src)
    assert p.labels == {"far": 40, "done": 42} and p.wide and p.wrap_top == 42
    assert p.words[2] == 40 and not assemble("SET X, 1").wide
    assert assemble(".origin 62\nSET X, 1\nSET X, 2").wrap_top == 63


# ====================================================================== v2 registers / ISS
def fresh():
    m = ProtoCoreISS()
    m.step(rst_n=0)
    m.step()
    return m


def test_v2_identity_reset_values_and_widths():
    m = fresh()
    r = m.read_reg
    assert (r(G["VERSION"]), r(G["CAPABILITY"])) == (0x5044, 0x24FF)
    assert r(G["SYS_CFG"]) == 0x8 and r(G["EVT_REG"]) == 0 and r(G["STATUS"]) == 0xF0F0
    assert r(isa.sm_reg(1, 13)) == 0x100, "BTU_CFG2 flag_mask resets to the v1 stuff/code event"
    assert (r(G["CRC32_CTRL"]), r(G["CRC32_POLY_HI"]), r(G["CRC32_RES_LO"])) == (0x1C, 0xEDB8, 0x20E3)
    assert r(G["LA_POST"]) == 0xFF00
    for reg_, value, expect in ((isa.sm_reg(1, 1), 0xCFFF, 0xCFFF), (isa.sm_reg(2, 11), 0xFFFF, 0x3FF),
                                (isa.sm_reg(2, 12), 0x1234, 0x1234), (isa.sm_reg(2, 13), 0xFFFF, 0xFFF),
                                (isa.sm_reg(3, 0), 0xFFFF, 0xFFFF), (G["SYS_CFG"], 0xFFFF, 0xF)):
        m.write_reg(reg_, value)
        assert r(reg_) == expect, hex(reg_)
    # EVT_REG: [7:4] W1S, [3:0] W1C; engines see them as flags 4..7
    m.write_reg(G["EVT_REG"], 0xA0)
    assert r(G["EVT_REG"]) == 0xA
    m.write_reg(G["EVT_REG"], 0x02)
    assert r(G["EVT_REG"]) == 0x8
    # 8-entry FIFOs with 4-bit counts; the 9th write is dropped
    for i in range(9):
        m.write_reg(isa.sm_reg(0, 3), i)
    assert r(isa.sm_reg(0, 3)) == 8 << 8 and r(G["STATUS"]) & 1


def test_v2_event_flags_wait_irq_and_x_ne_y():
    src = "WAIT 1 IRQ 13\nIRQ SET 6\nSET X, 5\nSET Y, 5\nJMP X!=Y, 0\nSET Y, 4\nJMP X!=Y, 8\nIRQ SET 0\nJMP 8"
    m, e = simple(src)
    for _ in range(5):
        m.step()
    assert e.pc == 0, "WAIT on event flag 5 (DMA_B_DONE slot) stalls"
    m.write_reg(G["EVT_REG"], 0x20)  # W1S evt flag 1 = flags[5]
    m.step()
    assert e.pc == 1 and m.evt_flags == 0, "WAIT 1 IRQ 13 auto-clears flags[5]"
    for _ in range(8):
        m.step()
    assert m.evt_flags == 0x4, "IRQ SET 6 sets event flag 2"
    assert e.pc == 8 and m.irq_flags == 0, "X!=Y fell through once, then jumped over IRQ SET 0"


def test_v2_banked_imem_pair_mode_and_readback():
    m = fresh()
    d = DirectDriver(m)
    bank0 = [word("SET X, 3"), word("SET Y, 4"), word("JMP 40")] + [word("JMP 31")] * 29
    bank1 = [word("JMP 63")] * 8 + [word("JMP X!=Y, 42"), word("SET X, 31"), word("IN X, 8"),
                                    word("PUSH"), word("SET Y, 3"), word("JMP X!=Y, 47"),
                                    word("IN Y, 8"), word("PUSH"), word("JMP 48")]
    d.upload(bank0 + bank1, bank=0)  # 49 words: bank 0 and the start of bank 1
    assert m.banks[0][:3] == bank0[:3] and m.banks[1][8] == bank1[8] and m.banks[2][0] == 0
    other = [word("SET PINDIRS, 1"), word("SET PINS, 1"), word("SET PINS, 0")]
    d.upload(other, bank=2)
    assert m.banks[2][:3] == other and m.banks[0][0] == bank0[0]
    d.sys_cfg(pair01=True)
    d.configure(0, 0, 63)
    d.configure(2, 0, 2, clkdiv=2)
    m.write_reg(G["CTRL"], 0x77)  # run + restart SM0, SM1 (held: paired) and SM2
    for _ in range(30):
        m.step()
    assert m.engines[0].pc == 48 and m.engines[1].pc == 0
    assert [pop(m) for _ in range(3)] == [0x103, 0x103, 0], "pc 42..48 in bank 1, X!=Y both ways"
    m.write_reg(G["IMEM_ADDR"], 1 << 5 | 8)
    assert m.read_reg(G["IMEM_DATA"]) == 0, "bank 1 is borrowed by running SM0"
    m.write_reg(G["IMEM_ADDR"], 3 << 5 | 0)
    assert m.read_reg(G["IMEM_DATA"]) == 0, "bank 3 idle and never written"
    m.write_reg(G["CTRL"], 0x04)
    m.write_reg(G["IMEM_ADDR"], 1 << 5 | 8)
    assert m.read_reg(G["IMEM_DATA"]) == bank1[8], "readable again once SM0 stops"
    assert m.engines[2].oe & 1 and m.engines[2].pc != 0, "SM2 ran its own bank-2 program"


def test_v2_pad_release_on_stop_pairing_and_restart():
    m, e = simple("SET PINDIRS, 1\nSET PINS, 1\nJMP 2")
    for _ in range(4):
        m.step()
    assert m.uio_oe & 1 and m.uio_out & 1
    m.write_reg(G["CTRL"], 0)
    m.step()
    assert m.uio_oe == 0 and e.oe & 1, "stopping releases the pad, sm_oe is kept"
    m.write_reg(G["CTRL"], 1)
    m.step()
    assert m.uio_oe & 1, "running again drives it again"
    m.write_reg(G["CTRL"], 0x10 | 1)  # restart clears sm_oe
    assert e.oe == 0
    m.step()
    assert m.uio_oe == 0, "pad released for the clock after the restart"
    # an engine paired away (SM1 under pair01) is held and released
    m.write_reg(G["PIN_OWNER_LO"], 1)  # uio[0] belongs to SM1 now
    d = DirectDriver(m)
    d.configure(1, 0, 2)
    m.write_reg(G["CTRL"], 0x22)
    for _ in range(4):
        m.step()
    assert m.uio_oe & 1
    m.write_reg(G["SYS_CFG"], 0xA)  # pair01: SM1 is held
    m.step()
    assert m.uio_oe & 1 == 0 and m.read_reg(G["CTRL"]) == 2


def test_v2_fractional_divider_average_period():
    m, e = simple(".wrap_target\nSET PINS, 1\nSET PINS, 0\n.wrap", clkdiv=3)
    m.write_reg(isa.sm_reg(0, 12), 0x40)  # 3 + 64/256 = 3.25 clocks per tick
    m.write_reg(G["CTRL"], 0x11)
    edges, prev = [], e.out & 1
    for t in range(800):
        m.step()
        if e.out & 1 != prev:
            prev = e.out & 1
            edges.append(t)
    gaps = [b - a for a, b in zip(edges, edges[1:])]
    assert set(gaps) == {3, 4}, "fractional carry stretches one period by a clock"
    assert sum(gaps[:200]) == 650, "200 ticks take 200 * 3.25 clocks"


def test_v2_dpll_window_rejects_mid_bit_edges_and_flags_carrier_loss():
    # Manchester-like input: an edge every 8 clocks, the bit boundary every 16.
    # CLKDIV=16 with both-edge resync. dpll_win=6 (W = 16 >> 2 = 4) accepts only
    # the edges near the expected count and keeps a 16-clock period; with no
    # window (v1) every edge resyncs and the period collapses to 8.
    def run(win, stop_toggling=False):
        m, e = simple("JMP 0", run=False, clkdiv=0x8000 | 16)
        m.write_reg(isa.sm_reg(0, 13), (0x800 if stop_toggling else 0x100) | win << 4 | 1 << 3)
        m.write_reg(G["CTRL"], 0x11)
        counts, level = [], 0
        for t in range(256):
            if t % 8 == 5 and not (stop_toggling and t > 128):
                level ^= 1
            m.step(uio_in=level)
            counts.append(e.div_cnt)
        wraps = [t for t in range(1, len(counts)) if counts[t] == 0]
        return [b - a for a, b in zip(wraps, wraps[1:])], e

    periods, e = run(6)
    assert set(periods[1:]) == {16} and not e.btu_flag
    periods, _ = run(0)
    assert set(periods[1:]) == {8}
    _, e = run(6, stop_toggling=True)
    assert e.btu_flag, "a window without an accepted edge raises carrier loss (flag_mask[3])"


def test_v2_background_autopush_autopull():
    m, e = simple(".wrap_target\nOUT X, 4\nIN X, 4\n.wrap", clkdiv=2,
                  shiftctrl=ProtoCoreDriver.shiftctrl(True, True))
    put(m, [0xA5, 0x3C, 0x01])
    for _ in range(60):
        m.step()
    assert [pop(m) for _ in range(4)] == [0x1A5, 0x13C, 0x101, 0]
    # thresholds: autopush every 4 bits
    m, e = simple(".wrap_target\nIN Y, 2\nSET Y, 3\nIN Y, 2\nSET Y, 0\n.wrap", clkdiv=2,
                  shiftctrl=ProtoCoreDriver.shiftctrl(autopush=True, push_thr=4))
    for _ in range(40):
        m.step()
    assert [pop(m) for _ in range(3)] == [0x103, 0x103, 0x103]


def test_v2_btu_usb_stuffing_crc_bit_and_stuff_flush():
    """NRZ line on uio[0], one line bit per clock: USB stuffing (zero after six
    ones), CRC5 shifted out inverted with CRC_BIT, STUFF_FLUSH emitting the
    final pending stuff bit. Checked against an independent CRC/stuffer."""
    def expected_line(bits, crc):
        out, ones = [], 0
        for b in bits + crc + ["flush"]:
            if ones == 6:
                out.append(0)
                ones = 0
            if b == "flush":
                break
            out.append(b)
            ones = ones + 1 if b else 0
        return out

    # pick an 11-bit token whose line ends in a pending stuff bit
    token = next(t for t in range(2048) if _ends_with_six_ones(lsb(t, 11) + usb_crc(lsb(t, 11), 5)))
    data = lsb(token, 11)
    crc = usb_crc(data, 5)
    src = ("SET PINDIRS, 1\nPULL\n" + "OUT PINS, 1 BTU\n" * 8 + "PULL\n" + "OUT PINS, 1 BTU\n" * 3 +
           "OUT PINS, CRC_BIT\n" * 5 + "OUT PINS, STUFF_FLUSH\nSET PINS, 0\nend: JMP end")
    cfg = 0 | 6 << 2 | 32 | 64 | 128 | 4 << 8  # NRZ, stuff 6, auto, crc_en, LSB-first CRC5
    m, e = simple(src, run=False, out_right=True, btu_cfg=cfg, crc_poly=0x14, crc_init=0x1F,
                  btu_cfg2=0x100 | 1 | 4)  # ones_only, crc_tx_inv
    put(m, [token & 255, token >> 8])
    m.write_reg(G["CTRL"], 1)
    trace = [m.step()[1] & 1 for _ in range(40)]
    line = expected_line(data, crc)
    # pads lag one clock; tick 0 = SET PINDIRS, tick 1 = PULL (hold), then one line bit per tick,
    # with the second PULL holding the previous level once after the 8th data bit's OUT.
    got = trace[3:]
    # rebuild the expected per-clock trace: insert one hold after the line bit of data bit 8
    n8 = _line_index_of_data_bit(data + crc, 8)
    exp = line[:n8] + [line[n8 - 1]] + line[n8:]
    assert got[:len(exp)] == exp, (got[:len(exp)], exp)
    assert exp[-7:] == [1] * 6 + [0], "STUFF_FLUSH emitted the trailing stuffed zero"


def _ends_with_six_ones(bits):
    ones = 0
    for b in bits:
        if ones == 6:
            ones = 0
        ones = ones + 1 if b else 0
    return ones == 6


def _line_index_of_data_bit(bits, n):
    """Line position of the first line bit (stuff or data) emitted for logical bit n."""
    pos = ones = 0
    for i, b in enumerate(bits):
        if i == n:
            return pos
        if ones == 6:
            pos, ones = pos + 1, 0
        pos += 1
        ones = ones + 1 if b else 0
    return pos


def test_v2_crc_ok_pin_lags_one_clock():
    # Feed 0xA5 LSB-first into a CRC-8 (poly 0x07 MSB-first); CRC_RES = expected value.
    reg_ = 0
    for b in lsb(0xA5):
        fb = (reg_ >> 7) ^ b
        reg_ = ((reg_ << 1) & 255) ^ (7 if fb else 0)
    src = "PULL\n" + "OUT CRC_FEED, 1\n" * 8 + "JMP PIN bad\nok: JMP PIN good\nbad: JMP bad\ngood: JMP good"
    m, e = simple(src, run=False, out_right=True, btu_cfg=64 | 7 << 8, crc_poly=7, crc_init=0,
                  jmp_pin=15, crc_res=reg_)
    put(m, [0xA5])
    m.write_reg(G["CTRL"], 1)
    for _ in range(14):
        m.step()
    p = assemble(src)
    assert e.crc == reg_ and e.pc == p.labels["good"], \
        "first JMP PIN right after the last step still sees crc_ok = 0, the next sees 1"


def test_v2_btu_rx_sync_match_and_se0_events():
    # D+ on uio0, D- on uio1 (differential), NRZ, rx_pair. SYNC = LSB-first 0x80.
    cfg2 = 1 << 1 | 1 << 7 | 0b0110 << 8   # rx_pair, sync_en, flags: SE0 + SYNC
    m, e = simple(".wrap_target\nIN PINS, 1 BTU\n.wrap", run=False, clkdiv=2, in_right=True,
                  btu_cfg2=cfg2, sync_cfg=0xFF80)
    for _ in range(4):
        m.step(uio_in=1)  # idle J, not SE0
    m.write_reg(G["CTRL"], 1)

    def send(bits, both_low=False):
        for b in bits:
            level = 0 if both_low else (b | (b ^ 1) << 1)
            for _ in range(2):
                m.step(uio_in=level)

    send([1] * 8)  # fill the matcher history (the first 1 after reset matches 0x80)
    m.write_reg(G["IRQ_REG"], 1 << 8)
    send([0, 1, 1, 0, 1])
    assert not e.btu_flag
    send(lsb(0x80))
    send([1, 1])  # sync detection lands within the next ticks
    assert e.btu_flag, "SYNC matched"
    m.write_reg(G["IRQ_REG"], 1 << 8)
    send([0], both_low=True)
    send([1])
    assert not e.btu_flag, "one SE0 sample is not an EOP"
    send([0, 0], both_low=True)
    send([1, 1])
    assert e.btu_flag, "two consecutive SE0 samples raise SE0/EOP"


# ====================================================================== v2 memory subsystem
def le_words(data):
    data = bytes(data) + (b"\0" if len(data) % 2 else b"")
    return [data[i] | data[i + 1] << 8 for i in range(0, len(data), 2)]


def le_bytes(words, n):
    return [b for w in words for b in (w & 255, w >> 8)][:n]


def test_v2_sram_mailbox_over_spi_pins_with_burst_read():
    m = ProtoCoreISS()
    m.step(1, 0, rst_n=0)
    bus = SpiPins(m)
    d = ProtoCoreDriver(bus, bus)
    d.sys_cfg(sram_en=True)
    d.sram_write(0, 0, [0] * 32)
    d.sram_write(1, 0, [0] * 32)
    d.sram_write(0, 0x10, [0x1234, 0xABCD, 0x0F0F, 0xF00D])
    d.sram_write(1, 0x10, [0x5555, 0x6666, 0x7777, 0x8888])
    assert d.sram_read(0, 0x10, 4) == [0x1234, 0xABCD, 0x0F0F, 0xF00D]
    assert d.read_reg(G["SRAM_ADDR"]) == 0x14, "exactly one increment per burst word"
    assert d.sram_read(1, 0x10, 4) == [0x5555, 0x6666, 0x7777, 0x8888], "banks are separate"
    assert d.sram_status() == {"busy": 0, "underrun": 0, "la_locked": 0, "dropped": 0}
    d.sys_cfg(sram_en=False)
    d.write_reg(G["SRAM_ADDR"], 0x10)
    assert d.sram_status()["dropped"] == 1, "sram_en = 0 drops mailbox accesses"
    d.write_reg(G["SRAM_STATUS"], 0xA)
    assert d.read_reg(G["SRAM_STATUS"]) == 0


def test_v2_dma_crc32_fcs_append_linked_rx_and_residue():
    m = fresh()
    d = DirectDriver(m, gap=4)
    d.sys_cfg(sram_en=True)
    d.sram_write(0, 0, [0] * 256)
    payload = list(b"ProtoCore v2!")
    fcs = list(zlib.crc32(bytes(payload)).to_bytes(4, "little"))
    d.sram_write(0, 0, le_words(payload))
    # SM0 echoes TX -> RX; SM1 autopulls SM0's RX FIFO (linked) and autopushes it on.
    echo = assemble("PULL\nMOV ISR, OSR\nPUSH")
    fwd = assemble(".origin 3\n.wrap_target\nOUT X, 8\nIN X, 8\n.wrap")
    m.load_program(echo)
    m.load_program(fwd)
    d.configure(0, 0, 2)
    d.configure(1, 3, 4, clkdiv=2, tx_src=3, shiftctrl=ProtoCoreDriver.shiftctrl(True, True))
    d.write_reg(G["CTRL"], 0x33)
    d.crc32_config("A", append_fcs=True)
    d.dma_setup("B", 1, False, 200, len(payload) + 4)
    d.dma_setup("A", 0, True, 0, len(payload))
    assert d.dma_wait("A")["count"] == len(payload)
    st = d.dma_wait("B")
    assert st["count"] == len(payload) + 4 and not st["ovf"]
    assert m.evt_flags & 3 == 3
    got = le_bytes(d.sram_read(0, 100, 9), len(payload) + 4)
    assert got == payload + fcs
    # second pass: frame + FCS back through the chain, CRC-32 checks the residue on DMA-B
    d.write_reg(G["EVT_REG"], 0xF)
    d.crc32_config("B")
    d.dma_setup("B", 1, False, 300, len(payload) + 4)
    d.dma_setup("A", 0, True, 200, len(payload) + 4)
    d.dma_wait("B")
    assert d.crc32_value() == 0xDEBB20E3
    assert m.evt_flags == 0b1011, "DMA_A_DONE, DMA_B_DONE and CRC32_OK"


def test_v2_dma_rx_stop_flag_and_overflow():
    m = fresh()
    d = DirectDriver(m, gap=4)
    d.sys_cfg(sram_en=True)
    d.sram_write(0, 0, [0] * 64)
    p = assemble("PULL\nMOV ISR, OSR\nPUSH")
    m.load_program(p)
    d.configure(0, 0, 2)
    d.write_reg(G["CTRL"], 0x11)
    d.dma_setup("A", 0, False, 10, 4, commit_flag=2, done_flag=3)
    for b in range(7):
        d.put(0, 0x40 + b)
    for _ in range(80):
        m.step()
    assert d.dma_status("A")["busy"] and d.dma_status("A")["ovf"], "kept draining past LEN"
    m.write_reg(G["IRQ_REG"], 1 << 14)  # flags[2] = end of frame
    st = d.dma_wait("A")
    assert st["count"] == 4 and st["ovf"]
    assert m.irq_flags == 1 << 3, "stop flag auto-cleared, done flag 3 set"
    assert le_bytes(d.sram_read(0, 5, 2), 4) == [0x40, 0x41, 0x42, 0x43]


def test_rle_decode():
    words = [0 << 7 | 0, 0x8000 | 3, 0x5A << 7 | 10, 0xA5 << 7 | 127, 0x8000 | 1, 0x8000 | 2, 0 << 7 | 5]
    assert ProtoCoreDriver.rle_decode(words) == [(0, None), (0x5A, 394), (0xA5, 127), (0, 389)]
    assert ProtoCoreDriver.rle_decode([0x8000 | 9, 7 << 7 | 3]) == [(7, None)]


def test_v2_logic_analyzer_rle_capture_matches_pins():
    m = fresh()
    d = DirectDriver(m)
    d.sys_cfg(sram_en=True)
    d.sram_write(1, 0, [0] * 256)
    d.la_arm(presc=0, post=0)  # immediate trigger, 256 post words: stops when the ring is full
    assert d.sram_status()["la_locked"]
    d.write_reg(G["SRAM_ADDR"], 0x100)
    m.step()  # the queued prefetch is dropped on the next clock
    assert d.sram_status()["dropped"], "bank 1 is locked while armed"
    d.write_reg(G["SRAM_STATUS"], 8)
    seq = [(0x5A, 10), (0xA5, 200), (0x00, 5), (0x3C, 400), (0xFF, 8)]
    values = []
    for v, n in seq:
        for _ in range(n):
            m.step(uio_in=v)
            values.append(m.uio_sync)
    st = d.la_status()
    assert st["armed"] and not st["overflow"]
    d.la_stop()
    words = d.la_read()
    runs = ProtoCoreDriver.rle_decode(words)
    assert any(w >> 15 for w in words), "EXT words for runs of 128+ ticks"
    # independent run-length encoding of the synchronized pin values seen while stepping
    exp = []
    for v in values:
        if exp and exp[-1][0] == v:
            exp[-1][1] += 1
        else:
            exp.append([v, 1])
    got_vals = [v for v, _ in runs]
    i = got_vals.index(0x5A)
    assert got_vals[i:i + 5] == [0x5A, 0xA5, 0x00, 0x3C, 0xFF]
    assert [t for _, t in runs[i + 1:i + 5]] == [n for _, n in exp[1:5]]


# ====================================================================== stage B2: LS USB device
from tools.asm import assemble_programs  # noqa: E402
import tools.rp2350_driver as usbdrv  # noqa: E402

USB_J, USB_K, USB_SE0 = 0b01, 0b10, 0b00  # uio0 = D-, uio1 = D+
USB_BIT = 40e6 / 1.5e6


def usb_line(bits):
    """SYNC + bits -> NRZI line states with USB stuffing, then the EOP."""
    out, level, ones = [], USB_J, 0
    for b in lsb(0x80) + bits:
        if not b:
            level ^= 3
        out.append(level)
        ones = ones + 1 if b else 0
        if ones == 6:
            level ^= 3
            out.append(level)
            ones = 0
    return out + [USB_SE0, USB_SE0, USB_J]


def usb_unline(levels):
    bits, prev, ones = [], USB_J, 0
    for lv in levels:
        b = int(lv == prev)
        prev = lv
        if ones == 6:
            assert b == 0, "stuff error"
            ones = 0
            continue
        bits.append(b)
        ones = ones + 1 if b else 0
    assert bits[:8] == lsb(0x80)
    return bits[8:]


class UsbBus:
    """ISS + bus: host line states, device pads (D-/D+ on uio[1:0]) and a pull-up J."""

    def __init__(self):
        self.m = ProtoCoreISS()
        self.m.step(1, USB_J, 0)
        self.m.uio_in = USB_J
        self.pads = (0, 0, 0)
        self.sched, self.trace, self.clk = {}, [], 0
        self.progs = assemble_programs(ROOT / "firmware" / "usb_ls_device.pasm")
        self.run(usbdrv.usb_start_plan(self.progs))

    def level(self, host):
        oe = self.pads[2] & 3
        assert host is None or oe == 0, "bus contention"
        assert oe in (0, 3)
        return host if host is not None else (self.pads[1] & 3 if oe else USB_J)

    def clock(self, access=None):
        lv = self.level(self.sched.pop(self.clk, None))
        if access:
            self.m.uio_in = lv
            value = access()
        else:
            value = None
            self.m.step(1, lv)
        self.pads = self.m.pads
        self.trace.append((self.pads[2] & 3 == 3, lv))
        self.clk += 1
        return value

    def step(self, n):
        for _ in range(n):
            self.clock()

    def wr(self, a, v):
        self.clock(lambda: self.m.write_reg(a, v))

    def rd(self, a):
        return self.clock(lambda: self.m.read_reg(a))

    def run(self, plan):
        for op, a, v in plan:
            for value in (v if op == "burst" else [v]):
                self.wr(a, value)

    def send(self, bits):
        levels = usb_line(bits)
        t0 = self.clk + 60
        for i, lv in enumerate(levels):
            for c in range(round(t0 + i * USB_BIT), round(t0 + (i + 1) * USB_BIT)):
                self.sched[c] = lv
        self.step(max(self.sched) - self.clk + 1)
        return round(t0 + (len(levels) - 1) * USB_BIT)

    def reply(self, j):
        """Device packet after host SE0 -> J at clock j: (turnaround clocks, bits)."""
        base = len(self.trace) - (self.clk - j)
        for _ in range(400):               # 16 bit times: a host's turnaround timeout
            self.clock()
            if self.trace[-1][0]:
                break
        else:
            return None, None
        while self.trace[-1][0]:
            self.clock()
        seg = self.trace[base:]
        k0 = next(i for i, (d, lv) in enumerate(seg) if d and lv == USB_K)
        end = next(i for i in range(k0, len(seg)) if not seg[i][0])
        cells = []
        i = k0
        while i < end:
            n = 1
            while i + n < end and seg[i + n][1] == seg[i][1]:
                n += 1
            cells += [seg[i][1]] * max(1, round(n / USB_BIT))
            i += n
        eop = cells.index(USB_SE0)
        assert cells[eop:eop + 2] == [USB_SE0, USB_SE0]
        return k0, usb_unline(cells[:eop])


def test_usb_ls_device_firmware_assembles_and_enumerates_on_iss():
    """firmware/usb_ls_device.pasm fits two 64-word pairs, its PID landing pads sit at
    PID[5:0], and it answers SETUP + IN on ProtoCoreISS with no host help in between."""
    progs = assemble_programs(ROOT / "firmware" / "usb_ls_device.pasm")
    assert set(progs) == {"link", "proto"}
    for p in progs.values():
        assert p.origin == 0 and len(p.words) == 64, "exactly one 64-word pair image"
    pads = {"pD0": 0xC3, "pD1": 0x4B, "pACK": 0xD2, "pOUT": 0xE1, "pIN": 0x69, "pSETUP": 0x2D}
    for label, pid in pads.items():
        assert progs["proto"].labels[label] == pid & 63, label
    assert progs["link"].labels["pay"] == 56 and progs["link"].words[63] >> 13 == 7, \
        "the EOP tail ends at pc 63 and falls into wait0 at 0"

    bus = UsbBus()
    bus.step(300)
    request = [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x12, 0x00]
    bus.send(lsb(0x2D) + lsb(0, 11) + usb_crc(lsb(0, 11), 5))
    body = [b for x in request for b in lsb(x)]
    t, bits = bus.reply(bus.send(lsb(0xC3) + body + usb_crc(body, 16)))
    assert bits == lsb(0xD2) and 2 * USB_BIT <= t <= 6.5 * USB_BIT, "ACK in the window"
    bus.step(50)
    assert bus.rd(G["DMA_B_CUR"]) & 0x3FF == 10, "SETUP request + CRC16 in the ring"
    desc = [0x12, 1, 0x10, 1, 0, 0, 0, 8, 0x34, 0x12, 0x78, 0x56, 1, 0, 1, 2, 0, 1]
    for i in range(0, 18, 2):
        bus.wr(G["SRAM_ADDR"], i // 2)
        bus.step(8)
        bus.wr(G["SRAM_DATA"], desc[i] | desc[i + 1] << 8)
        bus.step(8)
    bus.run(usbdrv.usb_in_plan(0, 18))
    bus.step(40)
    t, bits = bus.reply(bus.send(lsb(0x69) + lsb(0, 11) + usb_crc(lsb(0, 11), 5)))
    data = desc[:8]
    body = [b for x in data for b in lsb(x)]
    assert bits == lsb(0x4B) + body + usb_crc(body, 16), "DATA1, chunk 0, CRC16"
    assert 2 * USB_BIT <= t <= 6.5 * USB_BIT


def test_usb_driver_token_and_address_registers():
    assert usbdrv.usb_token_bytes(0) == (0x00, 0x10)      # SETUP 0x2D 0x00 0x10 on the wire
    for addr in (0, 5, 127):
        lo, hi = usbdrv.usb_token_bytes(addr)
        bits = lsb(lo) + lsb(hi)
        assert bits[11:] == usb_crc(bits[:11], 5)
    req = [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x12, 0x00]
    crc = usbdrv.usb_crc16(req)
    body = [b for x in req for b in lsb(x)]
    assert lsb(crc, 16) == usb_crc(body, 16)
    assert usbdrv.usb_parse_setup(req + [crc & 255, crc >> 8])["wLength"] == 18
    assert usbdrv.usb_parse_setup(req + [crc & 255 ^ 1, crc >> 8]) is None
    assert usbdrv.usb_se0_clocks([0x34, 0x8003, 0x90]) == 400
    assert usbdrv.usb_se0_clocks([0x34, 0xb5, 0x8002]) == 53
    assert usbdrv.usb_se0_clocks([0x8001, 0x6f, 0x8003]) == 384   # lower bound, idle EXT first
    assert usbdrv.usb_se0_clocks([0x8001, 0x6f]) is None


def test_v2_irq_crc_rst_reloads_only_the_crc():
    """IRQ CRC_RST (BTU_RST with index 1) reloads the CRC and keeps the NRZI history."""
    src = "PULL\nOUT PINS, 1 BTU\nOUT PINS, 1 BTU\nIRQ CRC_RST\nOUT PINS, 1 BTU\nend: JMP end"
    m, e = simple(src, run=False, out_right=True, btu_cfg=1 | 64 | 128 | 15 << 8,
                  crc_poly=0xA001, crc_init=0xFFFF)
    m.write_reg(0, 0x01)
    put(m, [0b101])
    for _ in range(12):
        m.step()
    assert e.nrzi_tx == 1, "NRZI level carried across CRC_RST: 1, 0 (toggle), 1"
    reg = 0xFFFF
    fb = (reg & 1) ^ 1
    reg = (reg >> 1) ^ (0xA001 if fb else 0)
    assert e.crc == reg, "CRC holds only the bit after the reload"
    assert assemble("IRQ CRC_RST").words == [0xC000 | 1 << 4 | 1]
    assert disassemble(0xC011) == "IRQ CRC_RST"


def test_v2_crc_all_stuffed_symbols_and_wrap_while():
    """3 ticks per bit (OUT [2]): a stuffed bit lasts 3 ticks like a data bit (the symbol
    stall loads the delay), CRC_ALL shifts out the complemented CRC5 plus the stuffed bit it
    leaves pending, and the wrap_cond 2 while loop sends every queued byte."""
    token = next(t for t in range(2048)
                 if _ends_with_six_ones(lsb(t, 11) + usb_crc(lsb(t, 11), 5))
                 and 1 in [_ends_with_six_ones(lsb(t, 11)[:n]) for n in range(1, 11)])
    data = lsb(token, 11) + [0] * 5          # two bytes; only 11 bits are the token
    src = "SET PINDIRS, 1\nloop: OUT PINS, 1 BTU [2]\nOUT PINS, CRC_ALL [2]\nSET PINS, 1\nend: JMP end"
    p = assemble(src)
    cfg = 0 | 6 << 2 | 32 | 64 | 128 | 4 << 8  # NRZ, stuff 6, auto, crc_en, LSB-first CRC5
    m, e = simple(src, run=False, out_right=True, btu_cfg=cfg, crc_poly=0x14, crc_init=0x1F,
                  btu_cfg2=0x100 | 1 | 4)
    put(m, [byte_value(data[:8]), byte_value(data[8:])])
    for reg, value in (("EXECCTRL", p.labels["loop"] * 65 | 1 << 14),
                       ("SHIFTCTRL", 0x200 | 2)):            # autopull 8, wrap_cond 2
        m.write_reg(isa.sm_reg(0, isa.SM_REGS[reg]), value)
    m.write_reg(0, 0x01)
    trace = [m.step()[1] & 1 for _ in range(300)]
    bits = data
    expect, ones = [], 0
    for b in bits + usb_crc(bits, 5):
        if ones == 6:
            expect.append(0)
            ones = 0
        expect.append(b)
        ones = ones + 1 if b else 0
    if ones == 6:
        expect.append(0)
    start = 2                                 # SET PINDIRS; pads one clock late
    assert trace[start:start + 3 * len(expect)] == held(expect, 3), \
        "every symbol, stuffed or not, lasts 3 ticks; CRC_ALL ends with the trailing stuff"
    assert trace[start + 3 * len(expect)] == 1 and e.pc == p.labels["end"]
    assert e.crc_cnt == 0


def test_v2_wrap_while_skips_empty_loop():
    """wrap_cond 2: falling into wrap_bot with an empty OSR and pull source skips the loop."""
    src = "SET X, 1\nloop: OUT Y, 8\nSET X, 2\nend: JMP end"
    p = assemble(src)
    m, e = simple(src, run=False, clkdiv=4)
    for reg, value in (("EXECCTRL", p.labels["loop"] * 65), ("SHIFTCTRL", 0x200 | 2)):
        m.write_reg(isa.sm_reg(0, isa.SM_REGS[reg]), value)
    m.write_reg(0, 0x01)
    for _ in range(40):
        m.step()
    assert e.x == 2 and e.pc == p.labels["end"], "loop body skipped, no deadlock"


def test_v2_osr_write_does_not_wait_for_an_impossible_autopull():
    """Autopull with an empty source no longer blocks MOV OSR (a pure write)."""
    src = "OUT Y, 8\nMOV OSR, ~NULL\nOUT X, 8\nend: JMP end"
    p = assemble(src)
    m, e = simple(src, run=False)
    m.write_reg(isa.sm_reg(0, isa.SM_REGS["SHIFTCTRL"]), 2)
    put(m, [0x5A])
    m.write_reg(0, 0x01)
    for _ in range(12):
        m.step()
    assert e.y == 0x5A and e.x == 0xFF and e.pc == p.labels["end"]


def test_v2_dpll_ignores_edges_the_engine_drives():
    """The same pad edges re-phase the divider when they come from outside, but not while the
    engine drives that pin itself (half-duplex TX on a receive line)."""
    periods = {}
    for own in (0, 1):
        src = f"SET PINDIRS, {own}\nl: SET PINS, 1 [1]\nSET PINS, 0\nJMP l"
        m, e = simple(src, run=False, clkdiv=4 | 1 << 15, btu_cfg2=0x100 | 8, clkfrac=2 << 8)
        m.write_reg(0, 0x01)
        ticks = []
        for n in range(200):
            m.step(uio_in=m.uio_out & 1)
            if e.tick_q:
                ticks.append(n)
        periods[own] = {b - a for a, b in zip(ticks[5:], ticks[6:])}
    assert periods[1] == {4}, f"own edges ignored: steady period ({periods[1]})"
    assert periods[0] != {4}, "external edges re-phase the divider"


# ---------------------------------------------------------------------- stage B3: 10BASE-T
ETH_MAC = bytes.fromhex("020000c0ffee")
ETH_IP = bytes([10, 0, 0, 2])
HOST_MAC = bytes.fromhex("02000000beef")
HOST_IP = bytes([10, 0, 0, 1])


def eth_halves(octets):
    """Independent IEEE 802.3 Manchester encoder: one level per 50 ns half bit, then TP_IDL."""
    out = []
    for byte in octets:
        for n in range(8):
            b = byte >> n & 1
            out += [1 - b, b]
    return out + [1] * 6


class EthBus:
    """ISS + an external 10BASE-T link partner driving RD (uio1) and watching TD (uio0)."""

    def __init__(self, nlp_clocks=300):
        self.m = ProtoCoreISS()
        self.m.step(1, 0, 0)
        self.rd, self.td = 0, []
        self.progs = assemble_programs(ROOT / "firmware" / "eth_10baset_trx.pasm")
        self.run(usbdrv.eth_start_plan(self.progs, nlp_clocks))

    def clock(self, access=None):
        self.m.uio_in = self.rd << usbdrv.ETH_RD
        value = access() if access else self.m.step(1, self.m.uio_in)
        _, out, oe = self.m.pads
        self.td.append(out & 1 if oe & 1 else None)
        return value

    def step(self, n):
        for _ in range(n):
            self.clock()

    def run(self, plan):
        for op, a, v in plan:
            for x in (v if op == "burst" else [v]):
                self.clock(lambda: self.m.write_reg(a, x))

    def rdreg(self, a):
        return self.clock(lambda: self.m.read_reg(a))

    def sram_write(self, byte_addr, data):
        data = bytes(data) + (b"\0" if len(data) % 2 else b"")
        self.run([("w", G["SRAM_ADDR"], byte_addr >> 1)])
        for i in range(0, len(data), 2):
            self.run([("w", G["SRAM_DATA"], data[i] | data[i + 1] << 8)])
            self.step(4)

    def sram_read(self, byte_addr, n):
        out = []
        for w in range(byte_addr >> 1, (byte_addr + n + 1) >> 1):
            self.run([("w", G["SRAM_ADDR"], w)])
            self.step(8)
            v = self.rdreg(G["SRAM_DATA"])
            out += [v & 255, v >> 8]
        return bytes(out[:n])

    def send(self, frame, phase=0):
        """Drive preamble + SFD + frame (incl. FCS) + TP_IDL on RD, `phase` clocks late."""
        self.step(phase)
        for lv in eth_halves(b"\x55" * 7 + b"\xd5" + bytes(frame)):
            self.rd = lv
            self.step(2)
        self.rd = 0
        self.step(40)


def test_eth_10baset_trx_firmware_on_iss():
    """firmware/eth_10baset_trx.pasm: TX fills bank 0 exactly, RX fits bank 1; NLPs; RX of
    an ARP request at all four clock phases with the hardware CRC-32 residue check; a bad
    FCS is rejected; the ARP reply goes out with a hardware FCS, decoded independently."""
    progs = assemble_programs(ROOT / "firmware" / "eth_10baset_trx.pasm")
    assert len(progs["tx"].words) == 32 and progs["tx"].origin == 0
    assert len(progs["rx"].words) <= 32 and progs["rx"].origin == 0
    for clocks in (300, 640000, 1234):
        z, x, y = usbdrv.eth_nlp_counts(clocks)
        assert abs(usbdrv.eth_nlp_period(z, x, y) - clocks) <= max(1, clocks // 100000)

    for zxy in ((2, 1, 3), (1, 0, 0)):        # the period formula, outer counter included
        bus = EthBus(nlp_clocks=usbdrv.eth_nlp_period(*zxy))
        bus.step(5 * usbdrv.eth_nlp_period(*zxy))
        rises = [i for i in range(1, len(bus.td)) if bus.td[i] is not None and bus.td[i - 1] is None]
        assert len(rises) >= 4 and {b - a for a, b in zip(rises, rises[1:])} == \
            {usbdrv.eth_nlp_period(*zxy)}, rises
    bus = EthBus(nlp_clocks=300)
    bus.step(1300)
    pulses = [i for i in range(1, len(bus.td)) if bus.td[i] is not None and bus.td[i - 1] is None]
    period = usbdrv.eth_nlp_period(*usbdrv.eth_nlp_counts(300))
    assert len(pulses) >= 4 and {b - a for a, b in zip(pulses, pulses[1:])} == {period}
    for p in pulses:
        assert bus.td[p:p + 5] == [1, 1, 1, 1, None], "NLP: high for 100 ns (4 clocks)"

    request = usbdrv.arp_request(HOST_MAC, HOST_IP, ETH_IP)
    good = request + zlib.crc32(request).to_bytes(4, "little")
    for phase in range(4):
        bus.run(usbdrv.eth_rx_plan())
        bus.send(good, phase)
        cur = bus.rdreg(G["DMA_B_CUR"])
        assert cur >> 13 & 1 and cur & 0x3FF == 64, f"phase {phase}: DMA-B {cur:#06x}"
        assert bus.rdreg(G["EVT_REG"]) & 0b1010 == 0b1010, "DMA_B_DONE + CRC32_OK"
        assert bus.sram_read(usbdrv.ETH_RX_BASE, 64) == good
    bad = bytearray(good)
    bad[30] ^= 0x10
    bus.run(usbdrv.eth_rx_plan())
    bus.send(bad, 1)
    assert bus.rdreg(G["DMA_B_CUR"]) & 0x3FF == 64
    assert bus.rdreg(G["EVT_REG"]) & 0b1010 == 0b0010, "bad FCS: no CRC32_OK"

    reply = usbdrv.arp_reply(good[:-4], ETH_MAC, ETH_IP)
    assert len(reply) == 60 and reply[:6] == HOST_MAC and reply[20:22] == b"\x00\x02"
    bus.sram_write(usbdrv.ETH_TX_BASE, reply)
    start = len(bus.td)
    bus.run(usbdrv.eth_tx_plan(len(reply)))
    bus.step(80 + 4 * 8 * (8 + 64) + 40)
    td = bus.td[start:]
    first = next(i for i in range(1, len(td)) if td[i] == 0 and td[i - 1] is None)
    seg = td[first:]
    seg = seg[:seg.index(None)]
    halves = eth_halves(b"\x55" * 7 + b"\xd5" + reply + zlib.crc32(reply).to_bytes(4, "little"))
    expect = [lv for lv in halves[:-6] for _ in range(2)] + [1] * 12
    assert seg[:len(expect) - 12] == expect[:-12], "preamble, SFD, reply, FCS: 50 ns half bits"
    assert seg[len(expect) - 12:] == [1] * 12, "TP_IDL: high 300 ns, then released"
    bits, _ = usbdrv.manchester_decode(seg)
    assert usbdrv.bits_to_bytes(bits)[8:] == reply + zlib.crc32(reply).to_bytes(4, "little")


def test_eth_arp_and_icmp_reply_framing():
    req = usbdrv.arp_request(HOST_MAC, HOST_IP, ETH_IP)
    rep = usbdrv.arp_reply(req, ETH_MAC, ETH_IP)
    assert rep[:6] == HOST_MAC and rep[6:12] == ETH_MAC and rep[12:14] == b"\x08\x06"
    assert rep[28:32] == ETH_IP and rep[32:38] == HOST_MAC and rep[38:42] == HOST_IP
    assert usbdrv.arp_reply(usbdrv.arp_request(HOST_MAC, HOST_IP, bytes(4)), ETH_MAC, ETH_IP) is None
    icmp = bytearray(b"\x08\x00\x00\x00\x12\x34\x00\x01" + b"ping")
    c = usbdrv.ip_checksum(icmp)
    icmp[2:4] = bytes([c >> 8, c & 255])
    ip = bytearray(b"\x45\x00" + (20 + len(icmp)).to_bytes(2, "big") + b"\x00\x01\x00\x00\x40\x01\0\0"
                   + HOST_IP + ETH_IP)
    c = usbdrv.ip_checksum(ip)
    ip[10:12] = bytes([c >> 8, c & 255])
    frame = ETH_MAC + HOST_MAC + b"\x08\x00" + bytes(ip) + bytes(icmp)
    out = usbdrv.icmp_echo_reply(frame, ETH_MAC, ETH_IP)
    assert out[:6] == HOST_MAC and len(out) == 60
    oip = out[14:34]
    assert usbdrv.ip_checksum(oip) == 0 and oip[12:16] == ETH_IP and oip[16:20] == HOST_IP
    assert out[34] == 0 and usbdrv.ip_checksum(out[34:34 + len(icmp)]) == 0
    assert out[38:46] == icmp[4:]


def test_b3_dpll_acquisition_one_edge_per_window_and_edge_level_pin():
    """Stage B3 DPLL fixes (spec/semantics.md section 4): an unlocked DPLL accepts the next
    edge anywhere; a second edge in the same window opening (one clock after an accepted
    edge: the reload count is in the window) is ignored; virtual pin 14 holds the level
    after the last accepted edge and clears on carrier loss."""
    def setup(win):
        m, e = simple(".wrap_target\nMOV X, PINS\n.wrap", run=False,
                      clkdiv=0x8000 | 2 << 12 | 4, in_base=14)   # resync pin (14 + 2) = uio0
        m.write_reg(isa.sm_reg(0, isa.SM_REGS["CLKFRAC"]), 3 << 8)
        m.write_reg(isa.sm_reg(0, isa.SM_REGS["BTU_CFG2"]), 0x800 | win << 4 | 1 << 3)
        m.write_reg(G["CTRL"], 0x11)
        return m, e

    m, e = setup(6)
    for _ in range(20):
        m.step(uio_in=0)
    assert (e.dp_lock, e.rs_lvl, e.btu_flag) == (0, 0, 1), "idle: unlocked, carrier lost"
    while e.div_cnt != 2:
        m.step(uio_in=0)
    trace = []
    for u in [1] + [0] * 15:             # a 1-clock pulse: rise, then fall one clock later
        m.step(uio_in=u)
        trace.append((e.div_cnt, e.dp_lock, e.rs_lvl, e.x & 1))
    # the rise reaches the engine (2-FF sync) at count 0, outside the +-1 window: taken
    # because the DPLL is unlocked; it reloads rs_phase = 3
    assert trace[2][:3] == (3, 1, 1), trace
    # the fall arrives at count 3, inside the window but in the same opening: ignored
    assert trace[3][2] == 1 and trace[3][0] == 0, trace
    assert any(t[3] for t in trace), "MOV X, PINS saw pin 14 = 1"
    assert trace[-1][1:3] == (0, 0), "no edge in the next window: carrier loss clears it"
    assert e.btu_flag
    m, e = setup(0)                      # window off: pin 14 reads 0 (v1)
    for t in range(40):
        m.step(uio_in=t >> 2 & 1)
        assert e.x & 1 == 0
