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
    """Bus master with one chip edge per transaction."""
    def __init__(self, model):
        self.model = model

    def read_reg(self, addr):
        self.model.step()
        return self.model.read_reg(addr)

    def write_reg(self, addr, value):
        self.model.step()
        self.model.write_reg(addr, value)


def configured(name, **config):
    p = program(name)
    m = ProtoCoreCoreModel()
    m.load_program(p)
    d = DirectDriver(m)
    d.configure(0, config.pop("wrap_bot", p.wrap_bot), config.pop("wrap_top", p.wrap_top), **config)
    m.write_reg(isa.GLOBAL_REGS["CTRL"], 0x11)
    return m, p


def put(m, data, k=0):
    for b in data:
        assert len(m.engines[k].tx) < isa.FIFO_DEPTH
        m.write_reg(isa.sm_reg(k, isa.SM_REGS["TX_FIFO"]), b)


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
    p = assemble(".origin 0x3d\n.wrap_target\nagain: SET X, 31 side tog [7] ; test\n"
                 " JMP X-- again [3] side 0 # back\n.wrap\n IRQ STAMP HI")
    assert p.words == [0xffff & (0xe000 | 3 << 11 | 7 << 8 | 2 << 5 | 31), 0x0afd, 0xc031]
    assert (p.origin, p.wrap_bot, p.wrap_top) == (61, 61, 62)
    assert p.labels == {"again": 61} and p.source_map == {61: 3, 62: 4, 63: 6}


def test_every_machine_word_disassembly_round_trip():
    for word in range(65536):
        assert assemble(disassemble(word)).words == [word]


@pytest.mark.parametrize("source", [
    "", "OUT PINS, 0", "OUT PINS, 9", "SET PINS, 32", "JMP start", "JMP 64",
    "JMP 0 [4]", "IRQ SET 16", "MOV X, MAYBE", "IN X, 1 side 2", "WAIT 2 PIN 0",
    "PULL TS_LO", "PULL BLOCK NOBLOCK", "PUSH TS_LO TS_HI", ".wrap\nSET X, 3",
    "a: SET X, 1\nA: JMP 0", ".origin 63\nSET X, 0\nSET X, 1", "IRQ STAMP HELLO",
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
        if words and len(m.engines[0].tx) < 4:
            put(m, [words.pop(0)])
        _, out, oe = m.step()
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
        if words and len(m.engines[0].tx) < 4:
            put(m, [words.pop(0)])
        _, out, oe = m.step()
        trace.append(out & 1 if oe & 1 else None)
    first = next(t for t, level in enumerate(trace) if level is not None)
    expected = [level for b in bits for level in (b, b, 1 ^ b, 1 ^ b)]
    assert trace[first:first + len(expected)] == expected
    assert trace[first + len(expected)] is None


def test_ethernet_linked_feeder_runs_whole_frame_without_host_writes():
    # An on-chip producer emits the alternating payload in runs. The two
    # exceptions cover the SFD and first octet of the unicast source MAC.
    # A second peer holds the FCS tail across its two four-byte FIFOs.
    p = program("eth_10baset_tx")
    body = bytearray([0x55] * 60)
    body[6] = 0x54
    frame = bytes(body) + zlib.crc32(body).to_bytes(4, "little")
    words = ethernet_words(frame)
    alternating = [0x58, 0xa2]
    assert list(words[:-8]) == ([0x29, 0xa2] + alternating * 5 + [0xd8, 0xa2] + alternating * 4 +
                                [0x18, 0xa2] + alternating * 42 + [0x58])
    lines = [f".origin {len(p.words)}", "producer: PULL", "MOV ISR, OSR", "PUSH",
             "PULL", "MOV ISR, OSR", "PUSH", "SET Y, 24", "SET Y_HI, 2"]
    for i, (count, exception) in enumerate([(5, 0xd8), (4, 0x18), (42, None)]):
        lines += [f"SET X, {(count-1) & 31}"]
        if count > 32:
            lines += [f"SET X_HI, {(count-1) >> 5}"]
        lines += [f"pair{i}: MOV ISR, Y", "PUSH", "MOV ISR, OSR", "PUSH", f"JMP X-- pair{i}"]
        if exception is not None:
            lines += [f"SET X, {exception & 31}"]
            if exception >> 5:
                lines += [f"SET X_HI, {exception >> 5}"]
            lines += ["MOV ISR, X", "PUSH", "MOV ISR, OSR", "PUSH"]
    lines += ["MOV ISR, Y", "PUSH", "tail: PULL", "MOV ISR, OSR", "PUSH", "JMP tail",
              "relay: PULL", "MOV ISR, OSR", "relayend: PUSH"]
    feeder = assemble("\n".join(lines))
    m = ProtoCoreCoreModel()
    m.load_program(p)
    m.load_program(feeder)
    d = DirectDriver(m)
    d.configure(0, p.wrap_bot, p.wrap_top, clkdiv=2, btu_cfg=2, out_right=True, tx_src=1)
    d.configure(1, feeder.labels["producer"], feeder.labels["relay"]-1, tx_src=1)
    d.configure(2, feeder.labels["relay"], feeder.labels["relayend"])
    m.write_reg(0, 0x76)
    put(m, words[:2], 2)
    for _ in range(24):
        m.step()
    put(m, words[-8:-4], 2)
    for _ in range(16):
        m.step()
    put(m, words[-4:], 2)
    m.write_reg(0, 7)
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
    for line in held([1, 1] + uart_bits(0xa5) + 12*[1], 8):
        # External input for the TX pad is always zero. Only an internal tap can see its edges.
        _, out, _ = m.step(uio_in=line)
        trace.append(out >> 1 & 1)
        item = pop(m, 2)
        if item:
            timestamps.append(item & 255)
    start = next(t for t in range(1, len(trace)) if trace[t-1:t+1] == [1, 0])
    assert trace[start:start+80] == held(uart_bits(0xa5), 8)
    edges = [t for t in range(start, len(trace)) if trace[t-1] != trace[t]]
    # First clock samples the registered tap, second executes PUSH TS_LO.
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
    assert d.read_reg(isa.GLOBAL_REGS["VERSION"]) == 0x5043
    assert d.read_reg(isa.GLOBAL_REGS["CAPABILITY"]) == 0x4401
    assert d.read_reg(isa.GLOBAL_REGS["STATUS"]) == 0xf0f0
    p = assemble(".origin 51\nPULL\nMOV ISR, OSR\nPUSH")
    d.upload(p.words, p.origin)
    d.configure(3, p.wrap_bot, p.wrap_top)
    d.enable(3, restart=True)
    d.burst_put(3, [0, 0x55, 0xff, 0x81])
    assert [d.get(3) for _ in range(5)] == [0, 0x55, 255, 0x81, None]
    d.enable(3, run=False)
    for i in range(4):
        assert d.put(3, i)
    assert not d.put(3, 99)
    d.enable(3, run=False, restart=True)
    assert d.read_reg(isa.sm_reg(3, isa.SM_REGS["TX_FIFO"])) == 0
    d.write_reg(isa.GLOBAL_REGS["IMEM_ADDR"], 63)
    bus.value(0)
    bus.write(bytes.fromhex("84 12 34 ab cd"))
    bus.value(1)
    assert m.imem[63] == 0x1234 and m.imem[0] == 0xabcd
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


def simple(source, **config):
    m = ProtoCoreCoreModel()
    p = assemble(source)
    m.load_program(p)
    DirectDriver(m).configure(0, p.wrap_bot, p.wrap_top, **config)
    m.write_reg(0, 0x11)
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
    m.write_reg(0, 0)
    m.step()
    assert e.delay_cnt == 128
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
    m.write_reg(0, 2)
    m.step()
    assert m.engines[1].osr == 23


def test_btu_stuffed_bit_holds_osr_and_pc_and_crc():
    m, e = simple("PULL\nOUT DIFF, 1 BTU\nOUT DIFF, 1 BTU\nOUT DIFF, 1 BTU side tog",
                  out_right=True, sideset_pin=4, btu_cfg=1 | 2 << 2 | 32 | 64 | 128 | 4 << 8,
                  crc_poly=0x14, crc_init=31)
    put(m, [3])
    for _ in range(3):
        m.step()
    before = e.crc
    m.step()
    assert (e.pc, e.osr_cnt, e.run_cnt, e.crc, bool(e.out & 16)) == (3, 2, 1, before, False)
    assert (e.out & 3, e.btu_flag) == (1, True)
    m.step()
    assert (e.pc, e.osr_cnt, e.out & 19) == (0, 3, 18)


@pytest.mark.parametrize("stuff,error", [(0, False), (1, True)])
def test_rx_destuff_preserves_shift_register_and_crc(stuff, error):
    m, e = simple("IN PINS, 1 BTU", btu_cfg=2 << 2 | 32 | 64 | 7 << 8,
                  crc_poly=7, crc_init=0)
    m.write_reg(0, 0)
    m.step(uio_in=1)
    m.step(uio_in=1)
    m.write_reg(0, 1)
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
    assert [pop(m), pop(m)] == [0x1ff, 0x100]
    assert m.read_reg(isa.GLOBAL_REGS["TS_CNT"]) == 2
    m.write_reg(isa.GLOBAL_REGS["IRQ_REG"], 1 << 12 | 8)
    assert m.read_reg(isa.GLOBAL_REGS["IRQ_REG"]) == 1
    m.write_reg(0, 0x1000)
    assert m.ts_cnt == 0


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
  reg clk = 0, rst_n;
  reg [7:0] ui_in, uio_in;
  wire [7:0] uo_out, uio_out, uio_oe;
  reg [40:0] vectors [0:COUNT-1];
  integer n;
  protocore_top dut(.*);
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
    src = ROOT / "src"
    files = [src / (name + ".v") for name in ("protocore_top", "host_spi", "proto_engine", "bitstream_unit")]
    subprocess.run([binary("iverilog"), "-g2012", "-I", str(src), "-s", "compare", "-o",
                    "compare.vvp", "compare.sv", *files], check=True, cwd=tmp_path)
    subprocess.run([binary("vvp"), "compare.vvp"], check=True, cwd=tmp_path)
