# SPDX-FileCopyrightText: © 2026 Adam Blumoff
# SPDX-License-Identifier: Apache-2.0
"""ProtoCore cocotb suite for RTL and the post-route gate-level netlist.

Every test touches only the Tiny Tapeout top-level pins (clk, rst_n, ena,
ui_in, uio_in, uo_out, uio_out, uio_oe), so the same file runs with
GATES=yes. All configuration goes through the real 24-bit host SPI port on
ui_in[2:0]/uo_out[0].

A shared harness checks every rising edge after the first reset edge:
  * no X/Z on uo_out, uio_out or uio_oe;
  * the pads equal the golden model (tools/iss.py ProtoCoreISS) fed the same
    ui_in/uio_in/rst_n values. Every protocol test is therefore also a
    cycle-exact differential test.
The protocol checks use device models written from the protocol definitions,
independent of the firmware and the ISS.

Inputs only change on falling clock edges and outputs are read on the falling
edge, half a period after the rising edge that registered them, so the
zero-delay gate-level netlist sees the same timing as the RTL.
"""
import os
import random
import sys
import zlib
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import Event, FallingEdge

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools import isa_constants as isa  # noqa: E402
from tools.asm import assemble  # noqa: E402
from tools.iss import ProtoCoreISS  # noqa: E402
from tools.rp2350_driver import ethernet_words  # noqa: E402

GATES = os.environ.get("GATES") == "yes"
CLK_NS = 20
G = isa.GLOBAL_REGS
FIRMWARE = ROOT / "firmware"

# Gate-level Icarus runs are several times slower. Keep every protocol test, shorten
# the soak. Each program costs ~6.5k clocks of SPI setup, so the gate-level soak runs
# one program for longer rather than several short ones.
SOAK_PROGRAMS = 1 if GATES else 8
SOAK_CYCLES = 1000 if GATES else 2500


def reg(sm, name):
    return isa.sm_reg(sm, isa.SM_REGS[name])


def lsb(value, width=8):
    return [(value >> n) & 1 for n in range(width)]


def msb(value, width=8):
    return lsb(value, width)[::-1]


def bits_value(bits):
    return sum(b << i for i, b in enumerate(bits))


def firmware(name, origin=None):
    text = (FIRMWARE / (name + ".pasm")).read_text()
    if origin is not None:
        text = f".origin {origin}\n{text}"
    return assemble(text)


class Chip:
    """Pin-level harness: clock, reset, input drive, output checks and ISS shadow."""

    def __init__(self, dut):
        self.dut = dut
        self.iss = ProtoCoreISS()
        self.ui = 1  # HOST_CS_N idles high
        self.uio = 0
        self.rst = 0
        self.pads = (0, 0, 0)
        self.edge = Event()
        self.armed = False
        self.cycle = 0       # checked rising edges since the harness started
        self.ts = 0          # independent copy of TS_CNT after the latest edge
        self.compared = 0    # edges compared against the ISS
        self.error = None
        self.watchers = []   # called with pads after each edge (read-only phase)
        self.half = 3        # host SCK half period in chip clocks

    # ------------------------------------------------------------------ plumbing
    def fail(self, message):
        if self.error is None:
            self.error = message
            self.dut._log.error(message)

    def check(self):
        assert self.error is None, self.error

    async def tick(self, n=1):
        """Advance n clocks. Resumes on the falling edge, after the monitor has
        checked the latest rising edge, so drivers may then change inputs."""
        for _ in range(n):
            await self.edge.wait()
        self.check()

    def set_rst(self, value):
        self.rst = value
        self.dut.rst_n.value = value

    def set_ui(self, mask, value):
        self.ui = (self.ui & ~mask | value & mask) & 255
        self.dut.ui_in.value = self.ui

    def set_uio(self, mask, value):
        self.uio = (self.uio & ~mask | value & mask) & 255
        self.dut.uio_in.value = self.uio

    async def _monitor(self):
        """The only clock-edge waiter. On each falling edge it checks the outputs of
        the preceding rising edge, then releases every coroutine blocked in tick().
        Inputs only change after that release, so self.ui/uio/rst here are exactly
        the values the rising edge sampled."""
        falling = FallingEdge(self.dut.clk)
        await falling  # the clock's initial X->0 at time zero is not a real edge
        while True:
            await falling
            if self.armed or self.rst == 0:
                self.armed = True
                try:
                    self._check_edge()
                except Exception as exc:  # never leave tick() waiters stranded
                    self.fail(f"cycle {self.cycle}: monitor error {exc!r}")
            event, self.edge = self.edge, Event()
            event.set()

    def _check_edge(self):
        dut = self.dut
        values = (dut.uo_out.value, dut.uio_out.value, dut.uio_oe.value)
        if not all(v.is_resolvable for v in values):
            self.fail(f"cycle {self.cycle}: X/Z on outputs uo_out={values[0]} "
                      f"uio_out={values[1]} uio_oe={values[2]}")
            return
        pads = tuple(int(v) for v in values)
        self.ts = 0 if self.rst == 0 else (self.ts + 1) & 0xffff
        self.cycle += 1
        expected = tuple(self.iss.step(self.ui, self.uio, self.rst))
        self.compared += 1
        if pads != expected:
            self.fail(f"cycle {self.cycle}: RTL/ISS mismatch ui_in={self.ui:02x} "
                      f"uio_in={self.uio:02x} rst_n={self.rst} got (uo,uio,oe)="
                      f"{tuple(f'{p:02x}' for p in pads)} expected "
                      f"{tuple(f'{p:02x}' for p in expected)}")
        self.pads = pads
        for watch in self.watchers:
            try:
                watch(pads)
            except AssertionError as exc:
                self.fail(f"cycle {self.cycle}: {exc}")

    async def reset(self, cycles=6, noise=False, rng=None):
        await self.tick()
        self.set_rst(0)
        for _ in range(cycles):
            if noise:  # garbage on every input while reset is held
                self.set_ui(0xff, rng.randrange(256))
                self.set_uio(0xff, rng.randrange(256))
            await self.tick()
            assert self.pads == (0, 0, 0), f"outputs not cleared by reset: {self.pads}"
        self.set_ui(0xff, 1)
        self.set_uio(0xff, 0)
        await self.tick()
        self.set_rst(1)
        await self.tick(2)
        assert self.pads == (0, 0, 0)

    # ------------------------------------------------------------------ host SPI
    async def spi(self, data, abort_after=None):
        """Full-duplex Mode 0 transfer. MISO is sampled at the end of SCK high."""
        half = self.half
        self.set_ui(7, 0)
        await self.tick(half)
        rx, count = [], 0
        for byte in data:
            got = 0
            for bit in msb(byte):
                if abort_after is not None and count == abort_after:
                    break
                self.set_ui(7, bit << 2)
                await self.tick(half)
                self.set_ui(7, bit << 2 | 2)
                await self.tick(half)
                got = got << 1 | (self.pads[0] & 1)
                count += 1
            rx.append(got)
        self.set_ui(7, 0)
        await self.tick(half)
        self.set_ui(7, 1)
        await self.tick(half)
        return rx

    async def read(self, addr):
        rx = await self.spi([addr, 0, 0])
        return rx[1] << 8 | rx[2]

    async def write(self, addr, value):
        await self.spi([addr | 128, value >> 8 & 255, value & 255])

    async def burst(self, addr, values):
        frame = [addr | 128]
        for v in values:
            frame += [v >> 8 & 255, v & 255]
        await self.spi(frame)

    async def load(self, program):
        await self.write(G["IMEM_ADDR"], program.origin)
        await self.burst(G["IMEM_DATA"], program.words)

    async def configure(self, sm, wrap_bot, wrap_top, clkdiv=1, in_base=0, out_base=0,
                        sideset_pin=0, jmp_pin=0, tx_src=0, in_right=False, out_right=False,
                        btu_cfg=0, crc_poly=0, crc_init=0):
        await self.write(reg(sm, "CLKDIV"), clkdiv)
        await self.write(reg(sm, "EXECCTRL"), wrap_bot | wrap_top << 6 | tx_src << 12 |
                         int(out_right) << 14 | int(in_right) << 15)
        await self.write(reg(sm, "PINCTRL"),
                         out_base | in_base << 4 | sideset_pin << 8 | jmp_pin << 12)
        await self.write(reg(sm, "BTU_CFG"), btu_cfg)
        await self.write(reg(sm, "CRC_POLY"), crc_poly)
        await self.write(reg(sm, "CRC_INIT"), crc_init)

    async def enable(self, sm, run=True, restart=False):
        running = await self.read(G["CTRL"]) & 15
        running = running | 1 << sm if run else running & ~(1 << sm)
        await self.write(G["CTRL"], running | int(restart) << (sm + 4))

    async def put(self, sm, byte):
        if await self.read(G["STATUS"]) & 1 << sm:
            return False
        await self.write(reg(sm, "TX_FIFO"), byte)
        return True

    async def put_all(self, sm, data, limit=200):
        for byte in data:
            for _ in range(limit):
                if await self.put(sm, byte):
                    break
            else:
                raise AssertionError(f"SM{sm} TX FIFO stayed full")

    async def get(self, sm):
        value = await self.read(reg(sm, "RX_FIFO"))
        return value & 255 if value & 256 else None

    async def drain(self, sm, limit=8):
        out = []
        for _ in range(limit):
            v = await self.get(sm)
            if v is None:
                return out
            out.append(v)
        raise AssertionError(f"SM{sm} RX FIFO never emptied")

    async def wait_for(self, predicate, limit, what):
        for _ in range(limit):
            await self.tick()
            if predicate(self.pads):
                return self.cycle
        raise AssertionError(f"timed out waiting for {what}")

    async def finish(self, name):
        # Let pending input writes settle before the test returns: ending a test in the
        # timestep of a deferred write crashes some cocotb builds at shutdown.
        await self.tick(2)
        self.dut._log.info(f"{name}: {self.compared} cycles compared cycle-exact "
                           f"against ProtoCoreISS ({'GL' if GATES else 'RTL'})")


async def start(dut):
    chip = Chip(dut)
    dut.ena.value = 1
    dut.ui_in.value = 1
    dut.uio_in.value = 0
    chip.set_rst(0)
    Clock(dut.clk, CLK_NS, unit="ns").start(start_high=False)
    cocotb.start_soon(chip._monitor())
    await chip.reset()
    return chip


# ====================================================================== independent device models
async def uart_decode(chip, level, bit, count, limit=50000):
    """8N1 decoder. level(pads) returns 0, 1 or None (pad not driven).

    Checks that every clock of every bit cell holds one level.
    """
    frames, prev = [], None
    while len(frames) < count:
        limit -= 1
        assert limit, f"UART decoder timed out after {frames}"
        await chip.tick()
        now = level(chip.pads)
        if prev == 1 and now == 0:
            cells = [now]
            for _ in range(10 * bit - 1):
                await chip.tick()
                cells.append(level(chip.pads))
            for i in range(10):
                cell = cells[i * bit:(i + 1) * bit]
                assert len(set(cell)) == 1, f"UART bit cell {i} not held for {bit} clocks: {cell}"
            levels = cells[::bit]
            assert levels[0] == 0 and levels[9] == 1, f"bad UART framing {levels}"
            frames.append(bits_value(levels[1:9]))
            now = 1
        prev = now
    return frames


async def uart_send(chip, mask, frames, bit):
    for byte, stop in frames:
        for b in [0] + lsb(byte) + [stop, 1, 1]:
            chip.set_uio(mask, mask if b else 0)
            await chip.tick(bit)


def usb_crc(bits, width):
    """Independent MSB-oriented polynomial division; USB sends the inverted remainder LSB first."""
    reg_ = (1 << width) - 1
    poly = 0x05 if width == 5 else 0x8005
    for bit in bits:
        feedback = (reg_ >> (width - 1)) ^ bit
        reg_ = ((reg_ << 1) & ((1 << width) - 1)) ^ (poly if feedback else 0)
    return [1 ^ b for b in reversed(lsb(reg_, width))]


# ====================================================================== tests
@cocotb.test(timeout_time=5, timeout_unit="ms")
async def test_reset_spi_and_imem_readback(dut):
    rng = random.Random(0x5043)
    chip = await start(dut)
    # Noise on every input during reset must not leak to any output.
    await chip.reset(cycles=12, noise=True, rng=rng)
    for _ in range(8):
        await chip.tick()
        assert chip.pads == (0, 0, 0)

    assert await chip.read(G["VERSION"]) == 0x5043
    assert await chip.read(G["CAPABILITY"]) == (isa.IMEM_DEPTH // 16) << 12 | isa.NUM_ENGINES << 8 | 1
    assert await chip.read(G["STATUS"]) == 0xf0f0, "all FIFOs empty after reset"
    assert await chip.read(G["CTRL"]) == 0
    assert await chip.read(G["IRQ_REG"]) == 0
    ts0 = await chip.read(G["TS_CNT"])
    ts1 = await chip.read(G["TS_CNT"])
    assert (ts1 - ts0) & 0xffff == (2 * 24 + 3) * chip.half, "TS_CNT counts chip clocks"

    # Register write/readback including reserved-bit masking.
    for addr, value, expect in ((G["OD_MASK"], 0xa55a, 0xa55a), (G["PIN_OWNER_LO"], 0x1234, 0x1234),
                                (G["PIN_OWNER_HI"], 0xffff, 0x3fff), (reg(2, "CLKDIV"), 0x8123, 0x8123),
                                (reg(1, "EXECCTRL"), 0xcfff, 0xc7df), (reg(3, "PINCTRL"), 0xbeef, 0xbeef),
                                (reg(0, "BTU_CFG"), 0xffff, 0x3fff), (reg(3, "CRC_POLY"), 0x8005, 0x8005)):
        await chip.write(addr, value)
        assert await chip.read(addr) == expect, f"reg {addr:#x}"
    await chip.write(G["OD_MASK"], 0)
    await chip.write(G["PIN_OWNER_LO"], 0)

    # One continuous 64-word burst fills IMEM; the pointer wraps back to 0.
    words = [rng.randrange(65536) for _ in range(isa.IMEM_DEPTH)]
    await chip.write(G["IMEM_ADDR"], 0)
    await chip.burst(G["IMEM_DATA"], words)
    assert await chip.read(G["IMEM_ADDR"]) == 0
    chip.half = 2  # minimum legal SCK phase: two chip clocks per level (host_spi.v)
    for pc, word in enumerate(words):
        await chip.write(G["IMEM_ADDR"], pc)
        got = await chip.read(G["IMEM_DATA"])
        assert got == word, f"IMEM[{pc}] read {got:04x}, wrote {word:04x}"
    chip.half = 3
    # Burst across the end of memory wraps IMEM_DEPTH-1 -> 0.
    last_addr = isa.IMEM_DEPTH - 1
    await chip.write(G["IMEM_ADDR"], last_addr)
    await chip.burst(G["IMEM_DATA"], [0x1234, 0xabcd])
    assert await chip.read(G["IMEM_ADDR"]) == 1
    words[last_addr], words[0] = 0x1234, 0xabcd
    # A frame deselected after 12 bits must not write anything.
    await chip.spi([G["OD_MASK"] | 128, 0xff, 0xff], abort_after=12)
    assert await chip.read(G["OD_MASK"]) == 0

    async def echo_roundtrip():
        echo = assemble(".origin 27\nPULL\nMOV ISR, OSR\nPUSH")
        await chip.load(echo)
        await chip.configure(3, 27, 29)
        await chip.enable(3, restart=True)
        await chip.burst(reg(3, "TX_FIFO"), [0, 0x55, 0xff, 0x81])
        got = [await chip.get(3) for _ in range(5)]
        assert got == [0, 0x55, 0xff, 0x81, None], got
        await chip.enable(3, run=False)
        for i in range(4):
            assert await chip.put(3, i)
        assert not await chip.put(3, 99), "STATUS reports the TX FIFO full"
        await chip.write(reg(3, "TX_FIFO"), 99)  # raw write past STATUS: must be dropped
        assert await chip.read(reg(3, "TX_FIFO")) == 4 << 8
        await chip.enable(3)
        assert [await chip.get(3) for _ in range(5)] == [0, 1, 2, 3, None], "overflow byte dropped"

    await echo_roundtrip()

    # Reset in the middle of an SPI frame with an engine running.
    await chip.write(G["OD_MASK"], 0x00ff)
    await chip.write(G["CTRL"], 0x8)
    chip.set_ui(7, 0)
    await chip.tick(chip.half)
    chip.set_ui(7, 2 | 4)
    await chip.tick(chip.half)
    await chip.reset(cycles=4)
    assert await chip.read(G["CTRL"]) == 0
    assert await chip.read(G["OD_MASK"]) == 0
    assert await chip.read(G["STATUS"]) == 0xf0f0
    assert await chip.read(G["IMEM_ADDR"]) == 0
    assert await chip.read(reg(3, "TX_FIFO")) == 0
    # IMEM is not reset (area); its contents survive.
    for pc in (1, 2, 15, 26, 30):
        await chip.write(G["IMEM_ADDR"], pc)
        assert await chip.read(G["IMEM_DATA"]) == words[pc]
    await echo_roundtrip()
    await chip.finish("reset/spi/imem")


@cocotb.test(timeout_time=3, timeout_unit="ms")
async def test_uart_tx_and_rx_independent_monitor(dut):
    chip = await start(dut)
    tx = firmware("uart_tx")
    rx = firmware("uart_rx", origin=len(tx.words))
    await chip.load(tx)
    await chip.load(rx)
    bit = 16  # CLKDIV=2, 8 engine ticks per bit
    await chip.configure(0, tx.wrap_bot, tx.wrap_top, clkdiv=2, out_right=True)
    await chip.configure(1, rx.wrap_bot, rx.wrap_top, clkdiv=2, in_base=1, jmp_pin=1,
                         in_right=True)
    chip.set_uio(2, 2)  # RX line idles high
    await chip.write(G["CTRL"], 0x33)
    await chip.wait_for(lambda p: p[2] & 1 and p[1] & 1, 100, "TX idle high")

    def tx_owner(pads):
        assert pads[2] == 0x01, f"only uio[0] may be driven, uio_oe={pads[2]:02x}"
    chip.watchers.append(tx_owner)

    tx_bytes = [0x55, 0xa3, 0x00, 0xff, 0x42]
    rx_frames = [(0x4d, 0), (0x93, 1), (0x28, 1), (0xa5, 1), (0x5a, 1)]  # first has a bad stop bit
    decoder = cocotb.start_soon(uart_decode(chip, lambda p: p[1] & 1 if p[2] & 1 else None,
                                            bit, len(tx_bytes)))
    sender = cocotb.start_soon(uart_send(chip, 2, rx_frames, bit))
    await chip.put_all(0, tx_bytes)
    decoded = await decoder
    await sender
    assert decoded == tx_bytes, [hex(b) for b in decoded]
    await chip.tick(4 * bit)
    received = await chip.drain(1)
    assert received == [0x93, 0x28, 0xa5, 0x5a], [hex(b) for b in received]
    await chip.finish("uart")


@cocotb.test(timeout_time=3, timeout_unit="ms")
async def test_spi_all_four_modes(dut):
    chip = await start(dut)
    p = firmware("spi_master")
    await chip.load(p)
    patterns = {0: ([0x96, 0x3c], [0x6d, 0xa1]), 1: ([0xc5, 0x01], [0x7e, 0x80]),
                2: ([0x5a, 0xf0], [0x0f, 0x99]), 3: ([0xe7, 0x42], [0x18, 0xbd])}
    for mode, (mosi_bytes, miso_bytes) in patterns.items():
        cpol, cpha = mode >> 1, mode & 1
        await chip.write(G["CTRL"], 0)
        await chip.write(G["OD_MASK"], cpol << 9)  # invert SCK pad for CPOL=1
        await chip.configure(0, p.labels[f"cpha{cpha}"], p.labels[f"end{cpha}"],
                             in_base=2, sideset_pin=1)

        async def target():
            """Independent SPI target: MOSI=uio0, SCK=uio1, MISO=uio2."""
            reply = [b for byte in miso_bytes for b in msb(byte)]
            idx = 0
            if cpha == 0:  # first bit valid before the first edge
                chip.set_uio(4, reply[0] << 2)
                idx = 1
            sampled, edges = [], []
            prev_sck = prev_mosi = None
            last_mosi_change = last_sample = -100
            for _ in range(20000):
                if len(sampled) == len(reply):
                    break
                await chip.tick()
                _, out, oe = chip.pads
                if oe & 3 != 3:
                    continue
                assert oe & 4 == 0, "MISO pad must stay an input"
                sck, mosi = out >> 1 & 1, out & 1
                if prev_sck is None:
                    assert sck == cpol, f"SCK idle level {sck} != CPOL {cpol}"
                    prev_sck, prev_mosi = sck, mosi
                    continue
                if mosi != prev_mosi:
                    assert chip.cycle - last_sample >= 2, "MOSI hold violated"
                    last_mosi_change = chip.cycle
                    prev_mosi = mosi
                if sck != prev_sck:
                    edges.append(chip.cycle)
                    leading = sck != cpol
                    if leading != bool(cpha):  # sampling edge
                        assert chip.cycle - last_mosi_change >= 2, "MOSI setup violated"
                        sampled.append(mosi)
                        last_sample = chip.cycle
                    elif idx < len(reply):  # shifting edge
                        chip.set_uio(4, reply[idx] << 2)
                        idx += 1
                    prev_sck = sck
            assert len(sampled) == len(reply), f"SPI target timed out: {sampled}"
            return sampled, edges

        task = cocotb.start_soon(target())
        await chip.write(G["CTRL"], 0x11)
        await chip.put_all(0, mosi_bytes)
        sampled, edges = await task
        assert sampled == [b for byte in mosi_bytes for b in msb(byte)], f"mode {mode} MOSI"
        for n in range(len(mosi_bytes)):
            # The final CPHA=0 trailing edge lands after PUSH; check the 15 inner gaps.
            byte_edges = edges[16 * n:16 * n + 16]
            gaps = [b - a for a, b in zip(byte_edges, byte_edges[1:])]
            assert all(g == 4 for g in gaps), f"mode {mode} SCK edge spacing {gaps}"
        await chip.tick(16)
        assert chip.pads[1] >> 1 & 1 == cpol, "SCK returns to idle"
        got = await chip.drain(0)
        assert got == miso_bytes, f"mode {mode}: MISO captured {[hex(b) for b in got]}"
        dut._log.info(f"SPI mode {mode} (CPOL={cpol} CPHA={cpha}): sent "
                      f"{[hex(b) for b in mosi_bytes]} received {[hex(b) for b in got]}")
    await chip.finish("spi")


class I2CTarget:
    """Open-drain I2C bus with pull-ups plus a target that ACKs and stretches SCL."""

    def __init__(self, chip, address, stretch):
        self.chip = chip
        self.address = address
        self.stretch = dict(stretch)  # byte index -> SCL hold clocks after its 8th bit
        self.events = []
        self.sda_low = self.scl_low = False
        self.hold = 0
        self.stretch_waits = []  # clocks the master spent released but held low by us

    async def run(self, until_stop=1, limit=20000):
        chip = self.chip
        prev = (1, 1)
        bits, byte_index, selected, waited = [], 0, False, 0
        stops = 0
        while stops < until_stop:
            limit -= 1
            assert limit, f"I2C transaction never finished: {self.events} bits={bits}"
            await chip.tick()
            _, out, oe = chip.pads
            master_sda, master_scl = oe & 1, oe >> 1 & 1
            if self.hold:  # stretching: count clocks the master has released SCL
                if not master_scl:
                    waited += 1
                self.hold -= 1
                if not self.hold:
                    self.scl_low = False
                    self.stretch_waits.append(waited)
            sda = int(not (master_sda or self.sda_low))
            scl = int(not (master_scl or self.scl_low))
            if prev[1] and scl and prev[0] != sda:
                if sda == 0:
                    self.events.append("START")
                    bits, byte_index = [], 0
                else:
                    self.events.append("STOP")
                    stops += 1
            elif not prev[1] and scl:  # SCL rising: sample
                bits.append(sda)
                if len(bits) == 9:
                    value = bits_value(bits[7::-1])
                    self.events.append((value, "ACK" if bits[8] == 0 else "NACK"))
            elif prev[1] and not scl:  # SCL falling: drive for the next phase
                if len(bits) == 8:
                    value = bits_value(bits[::-1])
                    if byte_index == 0:
                        selected = value >> 1 == self.address
                    self.sda_low = selected
                    if byte_index in self.stretch:
                        self.scl_low = True
                        self.hold, waited = self.stretch.pop(byte_index), 0
                elif len(bits) == 9:
                    self.sda_low = False
                    bits = []
                    byte_index += 1
            sda = int(not (master_sda or self.sda_low))
            scl = int(not (master_scl or self.scl_low))
            prev = (sda, scl)
            chip.set_uio(3, sda | scl << 1)
        return self.events


@cocotb.test(timeout_time=3, timeout_unit="ms")
async def test_i2c_open_drain_and_clock_stretching(dut):
    chip = await start(dut)
    p = firmware("i2c_master")
    await chip.load(p)
    await chip.configure(0, p.wrap_bot, p.wrap_top, sideset_pin=1)
    await chip.write(G["OD_MASK"], 0x0003)
    chip.set_uio(3, 3)  # pull-ups

    def never_drive_high(pads):
        assert pads[1] & 0x03 == 0, f"open-drain pad driven high: uio_out={pads[1]:02x}"
        assert pads[2] & 0xfc == 0, f"unexpected driven pads: uio_oe={pads[2]:02x}"
    chip.watchers.append(never_drive_high)

    # Write 0x35, 0xC3 to target 0x52 with stretches during the address ACK and a data byte.
    target = I2CTarget(chip, 0x52, {0: 50, 1: 64})
    task = cocotb.start_soon(target.run())
    await chip.write(G["CTRL"], 0x11)
    await chip.put_all(0, [2, 0xa4, 0x35, 0xc3])
    events = await task
    assert events == ["START", (0xa4, "ACK"), (0x35, "ACK"), (0xc3, "ACK"), "STOP"], events
    assert len(target.stretch_waits) == 2 and min(target.stretch_waits) >= 40, \
        f"master must wait out each stretch: {target.stretch_waits}"
    assert await chip.drain(0) == [0, 0, 0], "master reports three ACKs"

    # Wrong address: the target stays silent and the master reports NACKs.
    target = I2CTarget(chip, 0x52, {})
    task = cocotb.start_soon(target.run())
    await chip.put_all(0, [1, 0xa0, 0x77])
    events = await task
    assert events == ["START", (0xa0, "NACK"), (0x77, "NACK"), "STOP"], events
    assert await chip.drain(0) == [1, 1]
    await chip.finish("i2c")


@cocotb.test(timeout_time=3, timeout_unit="ms")
async def test_ps2_keyboard_rx(dut):
    chip = await start(dut)
    p = firmware("ps2_rx")
    await chip.load(p)
    await chip.configure(0, p.wrap_bot, p.wrap_top, in_right=True, btu_cfg=0x40, crc_poly=1)
    chip.set_uio(3, 3)
    await chip.write(G["CTRL"], 0x11)

    def host_never_drives(pads):
        assert pads[2] == 0, f"PS/2 receiver drove a pad: uio_oe={pads[2]:02x}"
    chip.watchers.append(host_never_drives)

    async def keyboard(byte, bad_parity=False):
        """Device-clocked frame: data changes while CLK is high, host samples on CLK fall."""
        bits = lsb(byte)
        parity = 1 ^ (sum(bits) & 1) ^ int(bad_parity)
        for data in [0] + bits + [parity, 1]:
            chip.set_uio(1, data)
            await chip.tick(6)
            chip.set_uio(2, 0)
            await chip.tick(12)
            chip.set_uio(2, 2)
            await chip.tick(6)
        chip.set_uio(3, 3)
        await chip.tick(40)

    await keyboard(0x1c)  # 'A' make code
    assert await chip.drain(0) == [0x1c]
    await keyboard(0x32, bad_parity=True)  # dropped
    await keyboard(0xf0)
    await keyboard(0x1c)  # 'A' break sequence
    assert await chip.drain(0) == [0xf0, 0x1c]
    await chip.finish("ps2")


class AsyncUsbPrep:
    """Async port of ProtoCoreDriver.usb_packet_words over the pin-level SPI host.

    The chip itself computes NRZI, auto bit-stuffing and CRC on SM0 and SM1.
    """

    def __init__(self, chip):
        self.chip = chip

    async def packet_words(self, labels, pid, payload, token=False):
        c = self.chip
        if token:
            body, width, polynomial = lsb(payload, 11), 5, 0x14
        else:
            body = [b for byte in payload for b in lsb(byte)]
            width, polynomial = 16, 0xa001
        mask = (1 << width) - 1
        cfg = (width - 1) << 8 | 128 | 32 | 6 << 2 | 1  # LSB-first CRC, auto-stuff 6, NRZI
        original = await c.read(G["PIN_OWNER_HI"])
        await c.enable(0, False)
        await c.enable(1, False)
        await c.write(G["PIN_OWNER_HI"], original & ~15)
        await c.configure(0, labels["encode"], labels["encend"], out_base=8, out_right=True,
                          btu_cfg=cfg, crc_poly=polynomial, crc_init=mask)
        await c.configure(1, labels["capture"], labels["capend"], in_base=8, btu_cfg=0x2000)
        await c.write(G["IRQ_REG"], 1)
        await c.enable(1, restart=True)
        await c.enable(0, restart=True)
        levels, state = [], {"ones": 0, "zeros": 0, "cfg": cfg}

        async def symbol(bit, crc=False, flush=False):
            setting = cfg | (64 if crc else 0)
            if state["zeros"] >= 6:
                setting &= ~32
            if setting != state["cfg"]:
                await c.write(reg(0, "BTU_CFG"), setting)
                state["cfg"] = setting
            assert await c.put(0, bit), "USB encoder FIFO full"
            for _ in range(64):
                pair = await c.get(1)
                if pair is not None:
                    break
            else:
                raise AssertionError("USB internal capture timed out")
            if state["ones"] == 6:
                levels.append(pair >> 1 & 1)
                state["ones"], state["zeros"] = 0, 1
            if not flush:
                levels.append(pair & 1)
            state["ones"] = state["ones"] + 1 if bit else 0
            state["zeros"] = 0 if bit else state["zeros"] + 1

        for byte in (0x80, pid):
            for n in range(8):
                await symbol(byte >> n & 1)
        for bit in body:
            await symbol(bit, crc=True)
        crc = await c.read(reg(0, "CRC_VAL")) ^ mask
        for n in range(width):
            await symbol(crc >> n & 1)
        if state["ones"] == 6:
            await symbol(1, flush=True)
        await c.enable(0, False)
        await c.enable(1, False)
        await c.write(G["PIN_OWNER_HI"], original)
        words = []
        for i in range(0, len(levels), 4):
            group = levels[i:i + 4]
            words.append(bits_value(group) << 4 | (labels["four"] + 4 - len(group)))
        words.append(labels["eop"])
        return words, crc


@cocotb.test(timeout_time=3, timeout_unit="ms")
async def test_usb_ls_tx_nrzi_stuffing_crc_eop(dut):
    chip = await start(dut)
    p = firmware("usb_ls_tx")
    await chip.load(p)
    pid, token = 0xe1, 0x3ff  # OUT token, address/endpoint all ones forces bit stuffing
    words, crc = await AsyncUsbPrep(chip).packet_words(p.labels, pid, token, token=True)
    assert lsb(crc, 5) == usb_crc(lsb(token, 11), 5), "hardware CRC5 matches independent CRC5"

    cell = 32  # CLKDIV=4, 8 engine ticks per bit
    trace = []

    async def wire_monitor():
        """Record D+/D- (uio[1:0]) each clock while both are driven, until release."""
        seen = False
        while True:
            await chip.tick()
            _, out, oe = chip.pads
            assert oe & 0xfc == 0
            driven = oe & 3 == 3
            assert oe & 3 in (0, 3), "D+ and D- are enabled together"
            trace.append(out & 3 if driven else None)
            seen |= driven
            if seen and not driven:
                return

    task = cocotb.start_soon(wire_monitor())
    await chip.write(G["CTRL"], 0)
    await chip.configure(0, p.labels["wire"], p.labels["encode"] - 1, clkdiv=4, out_right=True)
    await chip.enable(0, restart=True)
    chip.half = 4  # 6 MHz SCK at a 48 MHz chip clock paces one descriptor per four bit cells
    await chip.burst(reg(0, "TX_FIFO"), words)
    chip.half = 3
    await task

    # Independent line decoder. LS: J = D- high (2), K = D+ high (1), SE0 = 0.
    driven = [i for i, v in enumerate(trace) if v is not None]
    line = trace[driven[0]:driven[-1] + 1]
    assert None not in line
    assert line[0] == 2, "wire idles in J before SYNC"
    start_k = line.index(1)
    eop = line.index(0, start_k)
    assert (eop - start_k) % cell == 0
    cells = line[start_k:eop:cell]
    assert line[start_k:eop] == [c for c in cells for _ in range(cell)], "bit cells held 32 clocks"
    raw = [int(a == b) for a, b in zip([2] + cells, cells)]  # NRZI: no transition = 1
    decoded, ones, stuffed = [], 0, 0
    for bit in raw:
        if ones == 6:
            assert bit == 0, "stuffed bit after six ones"
            ones, stuffed = 0, stuffed + 1
            continue
        decoded.append(bit)
        ones = ones + 1 if bit else 0
    assert stuffed >= 1, "payload exercises bit stuffing"
    assert decoded[:8] == lsb(0x80), "SYNC"
    assert decoded[8:16] == lsb(pid), "PID"
    assert decoded[16:27] == lsb(token, 11), "address/endpoint"
    assert decoded[27:] == usb_crc(lsb(token, 11), 5), "CRC5"
    assert line[eop:] == [0] * (2 * cell) + [2] * cell, "EOP = 2 bit SE0 then 1 bit J"
    dut._log.info(f"USB LS: {len(cells)} NRZI cells, {stuffed} stuffed bit(s), CRC5={crc:05b}")
    await chip.finish("usb")


@cocotb.test(timeout_time=3, timeout_unit="ms")
async def test_eth_10baset_manchester_tx(dut):
    chip = await start(dut)
    p = firmware("eth_10baset_tx")
    await chip.load(p)
    clkdiv = 32  # slow enough for the host SPI to keep the 4-entry FIFO ahead of the wire
    half = clkdiv  # one engine tick per Manchester half bit
    await chip.configure(0, p.wrap_bot, p.wrap_top, clkdiv=clkdiv, out_right=True, btu_cfg=2)
    await chip.write(G["OD_MASK"], 0x0100)  # invert uio[0]: IEEE 802.3 polarity, 1 = low->high
    body = bytes.fromhex("ffffffffffff020000000001") + b"\x88\xb5" + b"PCor"
    frame = body + zlib.crc32(body).to_bytes(4, "little")
    words = list(ethernet_words(frame))

    trace = []

    async def pad_monitor():
        seen = False
        while True:
            await chip.tick()
            _, out, oe = chip.pads
            driven = bool(oe & 1)
            trace.append(out & 1 if driven else None)
            seen |= driven
            if seen and not driven:
                return

    task = cocotb.start_soon(pad_monitor())
    await chip.write(G["CTRL"], 0x10)  # restart SM0 (clears FIFOs) without running
    await chip.put_all(0, words[:4])
    await chip.write(G["CTRL"], 0x01)
    await chip.put_all(0, words[4:])
    await task

    first = next(i for i, v in enumerate(trace) if v is not None)
    line = trace[first:-1]
    assert None not in line and len(line) % (2 * half) == 0, len(line)
    bits = []
    for n in range(0, len(line), 2 * half):
        a, b = line[n:n + half], line[n + half:n + 2 * half]
        assert len(set(a)) == 1 and len(set(b)) == 1, f"half-bit not held at bit {n // (2 * half)}"
        assert a[0] != b[0], f"missing mid-bit transition at bit {n // (2 * half)}"
        bits.append(b[0])  # IEEE: value after the mid-bit transition
    octets = bytes(bits_value(bits[i:i + 8]) for i in range(0, len(bits), 8))
    assert octets[:8] == b"\x55" * 7 + b"\xd5", "preamble + SFD"
    rx_frame = octets[8:]
    assert rx_frame == frame
    assert zlib.crc32(rx_frame[:-4]).to_bytes(4, "little") == rx_frame[-4:], "FCS"
    dut._log.info(f"10BASE-T: decoded {len(bits)} Manchester bits, FCS ok")
    await chip.finish("ethernet")


@cocotb.test(timeout_time=3, timeout_unit="ms")
async def test_concurrent_bridge_and_sniffer(dut):
    chip = await start(dut)
    p = firmware("bridge_sniffer")
    await chip.load(p)
    bit = 64  # CLKDIV=8, 8 ticks per bit
    await chip.configure(0, p.labels["rx"], p.labels["rxok"], clkdiv=8, in_right=True)
    await chip.configure(1, p.labels["tx"], p.labels["txend"], clkdiv=8, out_base=1,
                         sideset_pin=1, out_right=True, tx_src=3)
    await chip.configure(2, p.labels["sniff"], p.labels["snifend"], in_base=1, btu_cfg=0x2000)
    await chip.write(G["PIN_OWNER_LO"], 1 << 2)  # uio[1] belongs to SM1
    chip.set_uio(1, 1)
    await chip.write(G["CTRL"], 0x77)

    edges = []
    tx_level = [None]

    def edge_recorder(pads):
        level = pads[1] >> 1 & 1 if pads[2] & 2 else None
        if tx_level[0] is not None and level is not None and level != tx_level[0]:
            edges.append(chip.ts)
        tx_level[0] = level
        assert pads[2] & ~2 & 0xff == 0, "only uio[1] is driven"
    chip.watchers.append(edge_recorder)
    await chip.wait_for(lambda pads: pads[2] & 2 and pads[1] & 2, 200, "bridge TX idle high")

    for byte in (0x0f, 0x3c, 0xf0, 0xff):  # at most four edges per frame (sniffer FIFO depth)
        del edges[:]
        decoder = cocotb.start_soon(uart_decode(chip, lambda pads: pads[1] >> 1 & 1, bit, 1))
        await uart_send(chip, 1, [(byte, 1)], bit)
        assert await decoder == [byte], "bridged byte re-transmitted on uio[1]"
        await chip.tick(2 * bit)
        stamps = await chip.drain(2)
        # One clock to see the registered tap, one to execute PUSH TS_LO.
        assert stamps == [(t + 1) & 255 for t in edges], (stamps, edges)
        dut._log.info(f"bridge 0x{byte:02x}: edges at TS {edges} -> stamps {stamps}")
    status = await chip.read(G["STATUS"])
    assert status >> 12 & 1 and status >> 4 & 3 == 3, f"no host FIFO traffic on SM0/SM1: {status:04x}"
    await chip.finish("bridge")


# ---------------------------------------------------------------------- lockstep soak
def random_instruction(rng, lo=0, hi=None, pc=None):
    """Constrained-random word biased toward pad activity. Jumps mostly stay in lo..hi
    and never target their own address (an absorbing self-loop)."""
    if hi is None:
        hi = isa.IMEM_DEPTH - 1
    if rng.random() < 0.03:
        return rng.randrange(65536)  # includes reserved encodings
    op = rng.choice((0, 0, 1, 2, 3, 3, 3, 4, 5, 5, 6, 7, 7, 7))
    side = rng.choice((0, 1, 2, 3, 3))
    delay = rng.choice((0, 0, 0, 1, 2, 3, 7))
    target = pc
    while target == pc:
        target = rng.randrange(lo, hi + 1) if rng.random() < 0.85 else rng.randrange(isa.IMEM_DEPTH)
    if op == 0:  # JMP: [10:8] condition, [7:6] delay
        return side << 11 | rng.randrange(8) << 8 | rng.randrange(4) << 6 | target
    if op == 1:  # WAIT, mostly with timeout so programs keep moving
        a = rng.randrange(2) << 7 | rng.randrange(4) << 5 | (rng.random() < 0.95) << 4 | rng.randrange(16)
    elif op in (2, 3):
        a = rng.randrange(8) << 5 | (rng.random() < 0.35) << 4 | rng.randrange(8)
        if op == 3 and a >> 5 == 5 and rng.random() < 0.85:
            a = 0 << 5 | a & 31  # OUT PC rarely: prefer OUT PINS
    elif op == 4:
        pull = rng.random() < 0.5
        a = pull << 7 | rng.randrange(2) << 6 | (rng.random() < 0.08) << 5
        if not pull:
            a |= rng.choice((0, 0, 1, 2, 3, 4))
    elif op == 5:
        a = rng.randrange(256)
    elif op == 6:
        a = rng.choice((rng.randrange(2) << 7 | (rng.random() < 0.1) << 6 | rng.randrange(16),
                        16, 32, 48, 49))
    else:
        dst = rng.choice((0, 0, 1, 1, 2, 3, 4, 5, 6, 7))
        imm = rng.randrange(32)
        if dst == 7:
            imm &= 3  # DELAY_EXT up to 16 extra ticks
        a = dst << 5 | imm
    return op << 13 | side << 11 | delay << 8 | a


def random_image(rng):
    """Four equal regions of IMEM, one per engine, each opened with SET PINDIRS."""
    region = isa.IMEM_DEPTH // 4
    image = []
    for k in range(4):
        lo, hi = region * k, region * k + region - 1
        image.append(7 << 13 | 1 << 5 | rng.randrange(32))
        image += [random_instruction(rng, lo, hi, pc) for pc in range(lo + 1, hi + 1)]
    return image


def random_config(rng):
    """Random engine/pin configuration. Pin owners are drawn first; each engine then
    mostly places its outputs and side-set pin on pads it owns, so its activity is
    visible at the chip boundary."""
    region = isa.IMEM_DEPTH // 4
    owners = [rng.randrange(4) for _ in range(15)]
    owned = [[p for p in range(15) if owners[p] == k] or [15] for k in range(4)]
    engines = []
    for k in range(4):
        bot = region * k + rng.randrange(2)
        clkdiv = rng.choice((0, 1, 1, 1, 2, 3))
        if rng.random() < 0.25:
            clkdiv |= 0x8000 | rng.randrange(4) << 12  # resync on a selected input edge
        mine = owned[k]
        engines.append(dict(
            wrap_bot=bot, wrap_top=rng.randrange(bot + 3, region * k + region), clkdiv=clkdiv,
            in_base=rng.randrange(16),
            out_base=rng.choice(mine) if rng.random() < 0.8 else rng.randrange(16),
            sideset_pin=rng.choice(mine) if rng.random() < 0.8 else rng.randrange(16),
            jmp_pin=rng.randrange(16), tx_src=rng.randrange(4),
            in_right=rng.random() < 0.5, out_right=rng.random() < 0.5,
            btu_cfg=rng.randrange(1 << 14), crc_poly=rng.randrange(65536),
            crc_init=rng.randrange(65536)))
    globals_ = {
        "OD_MASK": rng.randrange(65536),
        "PIN_OWNER_LO": sum(owners[p] << 2 * p for p in range(8)),
        "PIN_OWNER_HI": sum(owners[p] << 2 * (p - 8) for p in range(8, 15)),
    }
    return engines, globals_


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def test_lockstep_random_differential(dut):
    chip = await start(dut)
    rng = random.Random(int(os.environ.get("LOCKSTEP_SEED", "0x1f00d"), 0))
    soak = 0
    stop = [False]
    activity = {"last": None, "toggles": 0, "values": set()}
    toggled = [0, 0, 0]  # per output bus: bits seen changing during random execution

    def pad_activity(pads):  # evidence that the random programs really move the pads
        last = activity["last"]
        if last is not None and pads != last:
            activity["toggles"] += 1
            activity["values"].add(pads)
            for i in range(3):
                toggled[i] |= pads[i] ^ last[i]
        activity["last"] = pads

    async def pin_noise():
        while not stop[0]:
            await chip.tick()
            if rng.random() < 0.3:
                chip.set_uio(1 << rng.randrange(8), rng.randrange(256))
            if rng.random() < 0.1:
                chip.set_ui(0xf8, rng.randrange(256))

    async def host_chaos():
        readable = [*G.values(), 0x0b, 0x0f, 0x55, 0x7f] + [
            reg(k, n) for k in range(4) for n in isa.SM_REGS]
        while not stop[0]:
            chip.half = rng.choice((2, 3, 3, 4, 5))
            sm = rng.randrange(4)
            r = rng.random()
            if r < 0.28:
                await chip.write(reg(sm, "TX_FIFO"), rng.randrange(65536))
            elif r < 0.32:
                await chip.burst(reg(sm, "TX_FIFO"), [rng.randrange(256) for _ in range(rng.randrange(2, 6))])
            elif r < 0.55:
                await chip.read(reg(sm, "RX_FIFO"))
            elif r < 0.70:
                await chip.read(rng.choice(readable))
            elif r < 0.77:
                await chip.write(G["IRQ_REG"], rng.randrange(65536))
            elif r < 0.88:
                run = 0xf if rng.random() < 0.85 else rng.randrange(16)
                restart = rng.randrange(16) if rng.random() < 0.6 else 0
                cdrst = rng.randrange(16) if rng.random() < 0.2 else 0
                await chip.write(G["CTRL"], run | restart << 4 | cdrst << 8 |
                                 (rng.random() < 0.05) << 12)
            elif r < 0.92:
                name = rng.choice(("CLKDIV", "EXECCTRL", "PINCTRL", "BTU_CFG", "CRC_POLY",
                                   "CRC_INIT"))
                value = rng.randrange(65536)
                if name == "CLKDIV":
                    value = value & 0xf000 | rng.choice((0, 1, 2, 3))
                await chip.write(reg(sm, name), value)
            elif r < 0.95:
                await chip.write(rng.choice((G["OD_MASK"], G["PIN_OWNER_LO"], G["PIN_OWNER_HI"])),
                                 rng.randrange(65536))
            elif r < 0.975:
                await chip.write(G["IMEM_ADDR"], rng.randrange(isa.IMEM_DEPTH))
                await chip.write(G["IMEM_DATA"], random_instruction(rng, 0, isa.IMEM_DEPTH - 1))
            else:  # deselect mid-frame
                await chip.spi([rng.randrange(256) for _ in range(3)], abort_after=rng.randrange(1, 24))
        chip.half = 3

    for n in range(SOAK_PROGRAMS):
        chip.half = 2  # minimum legal SCK phase keeps setup short (matters at gate level)
        await chip.write(G["IMEM_ADDR"], 0)
        await chip.burst(G["IMEM_DATA"], random_image(rng))  # engines may still be running
        engines, globals_ = random_config(rng)
        for k, config in enumerate(engines):
            await chip.configure(k, **config)
        for name, value in globals_.items():
            await chip.write(G[name], value)
        await chip.write(G["CTRL"], 0xff)
        stop[0] = False
        tasks = [cocotb.start_soon(pin_noise()), cocotb.start_soon(host_chaos())]
        begin = chip.cycle
        activity.update(last=None, toggles=0, values=set())
        chip.watchers.append(pad_activity)
        await chip.tick(SOAK_CYCLES)
        stop[0] = True
        for t in tasks:
            await t
        chip.watchers.remove(pad_activity)
        soak += chip.cycle - begin
        chip.set_uio(0xff, 0)
        chip.set_ui(0xf8, 0)
        dut._log.info(f"program {n}: {chip.cycle - begin} running cycles in lockstep, "
                      f"{activity['toggles']} pad changes, {len(activity['values'])} distinct "
                      f"pad states")
    await chip.finish("lockstep")
    covered = sum(bin(t).count("1") for t in toggled)
    dut._log.info(f"lockstep: toggle coverage uo_out={toggled[0]:08b} uio_out={toggled[1]:08b} "
                  f"uio_oe={toggled[2]:08b} ({covered}/24 output bits)")
    assert covered >= (4 if GATES else 14), "random programs barely exercised the pads"
    dut._log.info(f"lockstep: {SOAK_PROGRAMS} random programs, {soak} cycles of random "
                  f"execution, {chip.compared} total cycles identical to ProtoCoreISS")
