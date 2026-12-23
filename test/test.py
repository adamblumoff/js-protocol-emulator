# SPDX-FileCopyrightText: © 2026 Adam Blumoff
# SPDX-License-Identifier: Apache-2.0
"""ProtoCore v2 cocotb suite for RTL and the post-route gate-level netlist.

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
from tools.asm import assemble_programs  # noqa: E402
from tools import rp2350_driver as usbdrv  # noqa: E402
from tools.rp2350_driver import ethernet_words  # noqa: E402

sys.path.insert(0, str(ROOT / "test"))
from can_node import CanNode  # noqa: E402
from i2c_target import I2CRegisterTarget  # noqa: E402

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
        self.spi_writes = 0  # SPI write frames issued so far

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
        self.spi_writes += data[0] >> 7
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


async def start(dut, clk_ns=CLK_NS):
    chip = Chip(dut)
    dut.ena.value = 1
    dut.ui_in.value = 1
    dut.uio_in.value = 0
    chip.set_rst(0)
    Clock(dut.clk, clk_ns, unit="ns").start(start_high=False)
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
    rng = random.Random(0x5044)
    chip = await start(dut)
    # Noise on every input during reset must not leak to any output.
    await chip.reset(cycles=12, noise=True, rng=rng)
    for _ in range(8):
        await chip.tick()
        assert chip.pads == (0, 0, 0)

    assert await chip.read(G["VERSION"]) == 0x5044 == isa.VERSION
    assert await chip.read(G["CAPABILITY"]) == 0x24FF == isa.CAPABILITY
    assert await chip.read(G["SYS_CFG"]) == 0x8, "imem_bcast resets to 1, SRAM off"
    assert await chip.read(G["EVT_REG"]) == 0
    assert await chip.read(reg(0, "BTU_CFG2")) == 0x100
    assert await chip.read(G["STATUS"]) == 0xf0f0, "all FIFOs empty after reset"
    assert await chip.read(G["CTRL"]) == 0
    assert await chip.read(G["IRQ_REG"]) == 0
    ts0 = await chip.read(G["TS_CNT"])
    ts1 = await chip.read(G["TS_CNT"])
    assert (ts1 - ts0) & 0xffff == (2 * 24 + 3) * chip.half, "TS_CNT counts chip clocks"

    # Register write/readback including reserved-bit masking.
    for addr, value, expect in ((G["OD_MASK"], 0xa55a, 0xa55a), (G["PIN_OWNER_LO"], 0x1234, 0x1234),
                                (G["PIN_OWNER_HI"], 0xffff, 0x3fff), (reg(2, "CLKDIV"), 0x8123, 0x8123),
                                (reg(1, "EXECCTRL"), 0xcfff, 0xcfff), (reg(3, "PINCTRL"), 0xbeef, 0xbeef),
                                (reg(0, "BTU_CFG"), 0xffff, 0x3fff), (reg(3, "CRC_POLY"), 0x8005, 0x8005),
                                (reg(2, "SHIFTCTRL"), 0xffff, 0x3ff), (reg(2, "CLKFRAC"), 0xa55a, 0xa55a),
                                (reg(1, "BTU_CFG2"), 0xffff, 0xfff), (reg(0, "SYNC_CFG"), 0xff80, 0xff80),
                                (reg(3, "CRC_RES"), 0x800d, 0x800d), (G["EVT_REG"], 0x00f0, 0x000f)):
        await chip.write(addr, value)
        assert await chip.read(addr) == expect, f"reg {addr:#x}"
    await chip.write(G["OD_MASK"], 0)
    await chip.write(G["PIN_OWNER_LO"], 0)
    await chip.write(G["EVT_REG"], 0x000f)
    await chip.write(reg(1, "BTU_CFG2"), 0x100)
    await chip.write(reg(2, "SHIFTCTRL"), 0)
    await chip.write(reg(2, "CLKFRAC"), 0)
    await chip.write(reg(0, "SYNC_CFG"), 0)

    # One continuous burst fills IMEM; the pointer wraps back to 0.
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
        for i in range(isa.FIFO_DEPTH):
            assert await chip.put(3, i)
        assert not await chip.put(3, 99), "STATUS reports the TX FIFO full"
        await chip.write(reg(3, "TX_FIFO"), 99)  # raw write past STATUS: must be dropped
        assert await chip.read(reg(3, "TX_FIFO")) == isa.FIFO_DEPTH << 8
        await chip.enable(3)
        got = [await chip.get(3) for _ in range(isa.FIFO_DEPTH + 1)]
        assert got == list(range(isa.FIFO_DEPTH)) + [None], "overflow byte dropped"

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
    assert await chip.read(G["SYS_CFG"]) == 0x8
    assert await chip.read(reg(1, "EXECCTRL")) == 31 << 6, "wrap_top resets to 31"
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
                                   "CRC_INIT", "CRC_RES", "SHIFTCTRL", "CLKFRAC", "BTU_CFG2",
                                   "SYNC_CFG"))
                value = rng.randrange(65536)
                if name == "CLKDIV":
                    value = value & 0xf000 | rng.choice((0, 1, 2, 3))
                if name == "CLKFRAC":
                    value &= 0x03ff  # rs_phase must stay <= CLKDIV
                await chip.write(reg(sm, name), value)
            elif r < 0.935:
                await chip.write(rng.choice((G["OD_MASK"], G["PIN_OWNER_LO"], G["PIN_OWNER_HI"])),
                                 rng.randrange(65536))
            elif r < 0.95:
                # v2: event flags (engines WAIT/IRQ on flags 4..7) and pair mode.
                # imem_bcast stays 1 so every bank keeps a fully written image.
                if rng.random() < 0.5:
                    await chip.write(G["EVT_REG"], rng.randrange(256))
                else:
                    await chip.write(G["SYS_CFG"], 0x8 | rng.randrange(4) << 1)
            elif r < 0.975:
                await chip.write(G["IMEM_ADDR"], rng.randrange(isa.IMEM_DEPTH))
                await chip.write(G["IMEM_DATA"], random_instruction(rng, 0, isa.IMEM_DEPTH - 1))
            else:  # deselect mid-frame
                await chip.spi([rng.randrange(256) for _ in range(3)], abort_after=rng.randrange(1, 24))
        chip.half = 3

    for n in range(SOAK_PROGRAMS):
        chip.half = 2  # minimum legal SCK phase keeps setup short (matters at gate level)
        await chip.write(G["SYS_CFG"], 0x8)
        await chip.write(G["IMEM_ADDR"], 0)
        await chip.burst(G["IMEM_DATA"], random_image(rng))  # engines may still be running
        engines, globals_ = random_config(rng)
        for k, config in enumerate(engines):
            await chip.configure(k, **config)
            # v2 per-engine features: background autopush/autopull, fractional divider,
            # DPLL window / both-edge resync, BTU v2 options, wrap exits
            await chip.write(reg(k, "SHIFTCTRL"), rng.randrange(1024) if rng.random() < 0.6 else 0)
            await chip.write(reg(k, "CLKFRAC"), rng.randrange(256) if rng.random() < 0.5 else 0)
            await chip.write(reg(k, "BTU_CFG2"), rng.randrange(4096) if rng.random() < 0.6 else 0x100)
            await chip.write(reg(k, "SYNC_CFG"), rng.randrange(65536))
            await chip.write(reg(k, "CRC_RES"), rng.randrange(65536))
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


# ---------------------------------------------------------------------- v2 memory subsystem
def le_words(data):
    data = bytes(data) + (b"\0" if len(data) % 2 else b"")
    return [data[i] | data[i + 1] << 8 for i in range(0, len(data), 2)]


def le_bytes(words, n):
    return [b for w in words for b in (w & 255, w >> 8)][:n]


def rle_decode(words):
    """Independent decoder of the analyzer's RLE words: [(value, ticks since the
    previous value)]; the first value's delta is unknown (None)."""
    out, ext = [], 0
    for w in words:
        if w >> 15:
            ext += (w & 0x7fff) << 7
        else:
            out.append(((w >> 7) & 0xff, ext + (w & 0x7f) if out else None))
            ext = 0
    return out


async def sram_write(chip, addr, words):
    await chip.write(G["SRAM_ADDR"], addr)
    await chip.burst(G["SRAM_DATA"], words)


async def sram_read(chip, addr, n):
    """One burst-read frame of n words. The frame also captures the word after
    the last one (read-ahead, never side-effected): callers keep it initialized."""
    await chip.write(G["SRAM_ADDR"], addr)
    rx = await chip.spi([G["SRAM_DATA"]] + [0] * (2 * n))
    return [rx[1 + 2 * i] << 8 | rx[2 + 2 * i] for i in range(n)]


async def dma_wait(chip, cur_reg, limit=400):
    for _ in range(limit):
        cur = await chip.read(cur_reg)
        if cur >> 13 & 1:
            return cur
    raise AssertionError(f"DMA at {cur_reg:#x} never finished (CUR={cur:#06x})")


def asm_words(src, size=32, fill="JMP 0"):
    words = assemble(src).words
    return words + [assemble(fill).words[0]] * (size - len(words))


@cocotb.test(timeout_time=60, timeout_unit="ms")
async def test_sram_dma_crc32_la(dut):
    """SRAM banks, mailbox burst reads, DMA + CRC-32 FCS/residue through linked
    engines, RLE logic analyzer with wrap and EXT words, banked IMEM with a
    64-word pair-mode program, JMP X!=Y, autopush/autopull, fractional divider
    and pad release, all in cycle-exact lockstep with ProtoCoreISS."""
    chip = await start(dut)

    # ---- 1. sram_en = 0 isolates the whole memory subsystem
    await chip.write(G["SRAM_ADDR"], 0x010)
    await chip.write(G["SRAM_DATA"], 0x1234)
    assert await chip.read(G["SRAM_STATUS"]) == 0b1000, "mailbox accesses dropped"
    await chip.write(G["DMA_A_LEN"], 4)
    await chip.write(G["DMA_A_CTRL"], 1 << 13 | 1 << 2)
    await chip.write(G["LA_CTRL"], 1)
    assert await chip.read(G["DMA_A_CUR"]) == 0, "DMA GO ignored"
    assert await chip.read(G["LA_STATUS"]) == 0, "LA ARM ignored"
    await chip.write(G["SRAM_STATUS"], 0xa)
    assert await chip.read(G["SRAM_STATUS"]) == 0

    # ---- 2. both banks: same addresses, distinct data, burst readback
    await chip.write(G["SYS_CFG"], 0x9)
    await sram_write(chip, 0x000, [0] * 128)            # bank 0 words used below (+ read-ahead)
    await sram_write(chip, 0x100 | 0x20, [0] * 16)
    pat0 = [0x1234, 0xabcd, 0x0f0f, 0xf00d, 0x8001, 0x7ffe]
    pat1 = [w ^ 0xffff for w in pat0]
    await sram_write(chip, 0x020, pat0)
    await sram_write(chip, 0x120, pat1)
    assert await chip.read(G["SRAM_ADDR"]) == 0x126
    assert await sram_read(chip, 0x020, 6) == pat0
    assert await chip.read(G["SRAM_ADDR"]) == 0x026, "one increment per burst word"
    assert await sram_read(chip, 0x120, 6) == pat1
    assert await chip.read(G["SRAM_STATUS"]) == 0, "no busy / underrun / drop"

    # ---- 3. DMA-A TX (+ CRC-32 FCS) -> SM0 echo -> SM1 linked autopull/autopush -> DMA-B RX
    payload = list(b"ProtoCore v2 DMA")
    fcs = list(zlib.crc32(bytes(payload)).to_bytes(4, "little"))
    n = len(payload) + 4
    await sram_write(chip, 0, le_words(payload))
    echo = assemble("PULL\nMOV ISR, OSR\nPUSH")
    fwd = assemble(".origin 3\n.wrap_target\nOUT X, 8\nIN X, 8\n.wrap")
    await chip.load(echo)
    await chip.load(fwd)
    await chip.configure(0, 0, 2)
    await chip.configure(1, 3, 4, clkdiv=2, tx_src=3)   # pulls SM0's RX FIFO
    await chip.write(reg(1, "SHIFTCTRL"), 0x3)         # autopush + autopull, threshold 8
    await chip.write(G["CTRL"], 0x33)
    await chip.write(G["CRC32_CTRL"], 0x7d)            # attach DMA-A, IEEE, append FCS, init
    await chip.write(G["DMA_B_BASE"], 64)
    await chip.write(G["DMA_B_LEN"], n)
    await chip.write(G["DMA_B_CTRL"], 1 << 13 | 1)     # RX from SM1
    await chip.write(G["DMA_A_BASE"], 0)
    await chip.write(G["DMA_A_LEN"], len(payload))
    await chip.write(G["DMA_A_CTRL"], 1 << 13 | 1 << 2)  # TX to SM0
    cur_a = await dma_wait(chip, G["DMA_A_CUR"])
    cur_b = await dma_wait(chip, G["DMA_B_CUR"])
    assert cur_a & 0x3ff == len(payload) and cur_b & 0x3ff == n and not cur_b >> 14 & 1
    assert await chip.read(G["EVT_REG"]) == 0b0011, "DMA_A_DONE + DMA_B_DONE, no CRC check yet"
    got = le_bytes(await sram_read(chip, 32, n // 2), n)
    assert got == payload + fcs, f"FCS appended in hardware: {got}"
    # residue pass: frame + FCS back through the chain, CRC-32 checks on DMA-B
    await chip.write(G["EVT_REG"], 0xf)
    await chip.write(G["CRC32_CTRL"], 0x5e)            # attach DMA-B, IEEE, init
    await chip.write(G["DMA_B_BASE"], 128)
    await chip.write(G["DMA_B_CTRL"], 1 << 13 | 1)
    await chip.write(G["DMA_A_BASE"], 64)
    await chip.write(G["DMA_A_LEN"], n)
    await chip.write(G["DMA_A_CTRL"], 1 << 13 | 1 << 2)
    await dma_wait(chip, G["DMA_B_CUR"])
    assert await chip.read(G["EVT_REG"]) == 0b1011, "EVT_CRC32_OK (evt_flags[3])"
    val = await chip.read(G["CRC32_VAL_HI"]) << 16 | await chip.read(G["CRC32_VAL_LO"])
    assert val == 0xDEBB20E3, hex(val)
    assert le_bytes(await sram_read(chip, 64, n // 2), n) == payload + fcs
    dut._log.info(f"DMA+CRC32: {len(payload)} bytes + FCS {bytes(fcs).hex()} looped through "
                  f"SM0 -> SM1 (linked) and checked: residue {val:#010x}")
    await chip.write(G["CTRL"], 0)
    await chip.write(G["EVT_REG"], 0xf)

    # ---- 4. banked IMEM: pair-mode program in banks 0+1, own programs in banks 2 and 3
    pair = [assemble(x).words[0] for x in ("SET PINDIRS, 1", "SET Y, 7", "JMP 40")]
    pair += [assemble("JMP 2").words[0]] * (40 - len(pair))
    pair += assemble("""
        .origin 40
        top:  OUT X, 8 side 1
              JMP X!=Y, keep side 0
              SET X, 31
              SET X_HI, 7
        keep: IN X, 8
              JMP top
    """).words
    pair += [assemble("JMP 46").words[0]] * (64 - len(pair))
    bank2 = asm_words("SET PINDIRS, 1\nSET PINS, 1 [5]\nSET PINS, 0 [2]\nSET PINS, 1 [7]\nSET PINS, 0 [3]")
    bank3 = asm_words("SET PINDIRS, 1\nSET PINS, 1\nSET PINS, 0")
    await chip.write(G["SYS_CFG"], 0x1)                # imem_bcast = 0, SRAM on
    await chip.write(G["IMEM_ADDR"], 0)
    await chip.burst(G["IMEM_DATA"], pair + bank2 + bank3)
    assert await chip.read(G["IMEM_ADDR"]) == 0, "pointer wraps mod 128"
    for addr, expect in ((0, pair[0]), (32 + 8, pair[40]), (64 + 1, bank2[1]), (96 + 2, bank3[2])):
        await chip.write(G["IMEM_ADDR"], addr)
        assert await chip.read(G["IMEM_DATA"]) == expect, f"IMEM {addr:#x}"
    await chip.write(G["PIN_OWNER_LO"], 2 << 4 | 3 << 6)  # uio2 = SM2, uio3 = SM3
    await chip.configure(2, 0, 4, out_base=2)
    await chip.configure(3, 1, 2, clkdiv=2, out_base=3)
    await chip.write(reg(3, "CLKFRAC"), 0x80)          # 2.5 clocks per tick on average

    # ---- 5. RLE logic analyzer on bank 1: live pins, ring wrap, EXT words, flag trigger
    history = []          # registered pad state uio_eff, one entry per clock
    last_uio = [chip.uio]

    def record(pads):
        _, out, oe = pads
        history.append(((oe & out) | (~oe & last_uio[0])) & 0xff)
        last_uio[0] = chip.uio
    await chip.write(G["LA_PRESC"], 0)
    await chip.write(G["LA_POST"], 0xff00 | 48)
    await chip.write(G["LA_CTRL"], 1 | 2 << 5 | 1 << 7)  # ARM, trigger on flags[1]
    chip.watchers.append(record)
    assert (await chip.read(G["LA_STATUS"])) >> 15, "armed"
    assert await chip.read(G["SRAM_STATUS"]) & 4, "bank 1 locked to the analyzer"
    await chip.write(G["CTRL"], 0x44)                  # SM2 pattern generator
    await chip.write(G["IMEM_ADDR"], 64 + 1)
    assert await chip.read(G["IMEM_DATA"]) == 0, "bank 2 reads 0 while SM2 runs"
    await chip.tick(2400)                              # > 256 words: the ring wraps
    await chip.write(G["CTRL"], 0)                     # stop: uio2 released
    await chip.tick(400)                               # idle >= 128 ticks: EXT word
    chip.set_uio(0xf0, 0x50)
    await chip.tick(150)
    chip.set_uio(0xf0, 0xa0)
    await chip.tick(20)
    await chip.write(G["IRQ_REG"], 1 << 13)            # W1S flags[1]: trigger
    await chip.write(G["CTRL"], 0x04)                  # post-trigger words from SM2
    for _ in range(50):
        status = await chip.read(G["LA_STATUS"])
        if status >> 13 & 1:
            break
    chip.watchers.remove(record)
    assert status >> 11 & 0x1f == 0b01110, f"triggered, done, wrapped, disarmed, no overflow: {status:#06x}"
    assert await chip.read(G["EVT_REG"]) & 4, "LA_DONE"
    await chip.write(G["CTRL"], 0)
    await chip.write(G["IRQ_REG"], 0x000f)
    chip.half = 2
    ring = await sram_read(chip, 0x100, 256)
    chip.half = 3
    wptr = status & 0xff
    words = ring[wptr:] + ring[:wptr]
    runs = rle_decode(words)
    assert any(w >> 15 for w in words), "EXT words for the idle gap"
    # independent run-length encoding of the recorded pad history
    rec = []
    for v in history:
        if rec and rec[-1][0] == v:
            rec[-1][1] += 1
        else:
            rec.append([v, 1])
    vals = [v for v, _ in runs]
    match = None
    for j in range(len(rec) - len(runs) + 1):
        if all(rec[j + i][0] == vals[i] for i in range(len(runs))) and \
                all(rec[j + i - 1][1] == runs[i][1] for i in range(1, len(runs))):
            match = j
            break
    assert match is not None, f"LA runs not found in the pin history: {runs[:8]}..."
    assert 0x50 in vals and 0xa0 in vals
    dut._log.info(f"LA: {len(runs)} value changes edge-for-edge identical to the pins, "
                  f"{sum(w >> 15 for w in words)} EXT word(s), wptr={wptr}")

    # ---- 6. 64-word pair-mode program: JMP X!=Y in bank 1, autopush/autopull
    await chip.write(G["SYS_CFG"], 0x3)                # pair01 (+ SRAM on)
    await chip.configure(0, 0, 63)
    await chip.write(reg(0, "SHIFTCTRL"), 0x3)
    await chip.write(G["CTRL"], 0x33)                  # SM1 is held: banks 0+1 belong to SM0
    await chip.burst(reg(0, "TX_FIFO"), [3, 7, 0x55, 7, 0xaa])
    await chip.tick(40)
    got = [await chip.get(0) for _ in range(6)]
    assert got == [3, 0xff, 0x55, 0xff, 0xaa, None], got
    state = await chip.read(reg(0, "PC_STATE"))
    assert state >> 8 == 40 and state & 255 == 0xaa, f"waiting in bank 1 at pc 40: {state:#06x}"
    assert await chip.read(reg(1, "PC_STATE")) == 3 << 8, "held SM1 stays at its restart pc (wrap_bot 3)"
    assert await chip.read(G["CTRL"]) == 3
    await chip.write(G["CTRL"], 0)

    # ---- 7. fractional divider on SM3 and pad release on stop / restart
    await chip.write(G["CTRL"], 0x08)                  # SM3 has never run: starts at pc 0
    await chip.wait_for(lambda p: p[2] & 8, 50, "SM3 pad driven")
    edges, prev = [], chip.pads[1] >> 3 & 1
    while len(edges) < 41:
        await chip.tick()
        if chip.pads[1] >> 3 & 1 != prev:
            prev = chip.pads[1] >> 3 & 1
            edges.append(chip.cycle)
    span = edges[40] - edges[0]
    assert span in (99, 100, 101), f"40 ticks took {span} clocks (2.5 expected per tick)"
    await chip.write(G["CTRL"], 0)
    await chip.tick(2)
    assert chip.pads[2] & 8 == 0, "stopped engine releases its pad"
    await chip.write(G["CTRL"], 0x8)
    await chip.tick(2)
    assert chip.pads[2] & 8, "sm_oe kept across stop/run"
    await chip.write(G["CTRL"], 0x88)                  # restart clears sm_oe (pc -> wrap_bot = 1)
    seen = set()
    for _ in range(40):
        await chip.tick()
        assert chip.pads[2] & 8 == 0, "restart released the pad"
        seen.add(chip.pads[1] >> 3 & 1)
    assert seen == {0, 1}, "engine keeps running with its pad released"
    await chip.write(G["CTRL"], 0)
    await chip.finish("sram/dma/crc32/la/pair")


# ---------------------------------------------------------------------- stage B2: LS USB device
USB_J, USB_K, USB_SE0 = 0b01, 0b10, 0b00   # uio0 = D-, uio1 = D+ (J: D- high, K: D+ high)
USB_CLK_NS = 25                            # 40 MHz chip clock
USB_BIT = 40e6 / 1.5e6                     # 26.667 clocks per low-speed bit
USB_TIMEOUT = 16 * USB_BIT                 # host turnaround timeout


def usb_line(bits):
    """Independent LS transmitter: SYNC + bits -> NRZI line states with bit stuffing + EOP."""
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


def usb_unline(cells):
    """Independent LS receiver: line states (from the first SYNC K up to the EOP) -> bits
    after SYNC, stuffed-bit count, and whether the last line bit was a stuffed bit."""
    bits, prev, ones, stuffed, last_stuff = [], USB_J, 0, 0, False
    for lv in cells:
        assert lv in (USB_J, USB_K), "SE0 inside a packet"
        b = int(lv == prev)
        prev = lv
        if ones == 6:
            assert b == 0, "bit stuffing violated"
            ones, stuffed, last_stuff = 0, stuffed + 1, True
            continue
        last_stuff = False
        bits.append(b)
        ones = ones + 1 if b else 0
    assert bits[:8] == lsb(0x80), f"bad SYNC {bits[:8]}"
    return bits[8:], stuffed, last_stuff


def usb_token(pid, addr, ep=0, bad_crc=False):
    body = lsb(addr, 7) + lsb(ep, 4)
    crc = usb_crc(body, 5)
    if bad_crc:
        crc[2] ^= 1
    return lsb(pid) + body + crc


def usb_data(pid, payload, bad_crc=False):
    body = [b for x in payload for b in lsb(x)]
    crc = usb_crc(body, 16)
    if bad_crc:
        crc[9] ^= 1
    return lsb(pid) + body + crc


class UsbHost:
    """Pin-level LS USB host + bus: drives uio[1:0] when it transmits, otherwise the pads
    follow the device's drivers, otherwise the D- pull-up (J). Every clock is checked for
    contention and for a half-driven pair."""

    def __init__(self, chip):
        self.chip = chip
        self.sched = {}      # cycle -> host line state
        self.trace = {}      # cycle -> (device drives, bus line state)
        self.turnaround = []
        self.zlp_turnaround = []
        chip.watchers.append(self._bus)
        chip.set_uio(3, USB_J)

    def _bus(self, pads):
        oe, out = pads[2] & 3, pads[1] & 3
        assert oe in (0, 3), f"D+/D- half driven: uio_oe={pads[2]:02x}"
        assert pads[2] & 0xFC == 0, "no other uio pad is driven"
        nxt = self.chip.cycle + 1
        host = self.sched.pop(nxt, None)
        if host is not None:
            assert oe == 0, "bus contention: host and device drive together"
        level = host if host is not None else (out if oe else USB_J)
        self.trace[nxt] = (oe == 3, level)
        self.chip.set_uio(3, level)

    async def send(self, bits=None, levels=None, period=USB_BIT, gap=80):
        """Transmit one packet; returns the cycle of its SE0 -> J transition."""
        levels = levels or usb_line(bits)
        t0 = self.chip.cycle + gap
        for i, lv in enumerate(levels):
            for c in range(round(t0 + i * period), round(t0 + (i + 1) * period)):
                self.sched[c] = lv
        while self.sched:
            await self.chip.tick()
        return round(t0 + (len(levels) - 1) * period)

    async def reply(self, j):
        """The device's answer to the packet whose EOP returned to J at cycle j:
        (turnaround clocks, bits, stuffed count, stuffed bit before EOP), or None."""
        c = self.chip
        while c.cycle < j + USB_TIMEOUT and not self.trace.get(c.cycle, (0,))[0]:
            await c.tick()
        if not self.trace.get(c.cycle, (0,))[0]:
            return None
        while self.trace.get(c.cycle, (1,))[0]:
            await c.tick()
        await c.tick()
        seg = [self.trace[n] for n in range(j, c.cycle)]
        k0 = next(i for i, (d, lv) in enumerate(seg) if d and lv == USB_K)
        assert all(lv == USB_J for _, lv in seg[:k0]), "idle J until the reply's first K"
        cells, i = [], k0
        while i < len(seg) and seg[i][0]:
            n = 1
            while i + n < len(seg) and seg[i + n] == seg[i]:
                n += 1
            last = i + n >= len(seg) or not seg[i + n][0]
            if last and seg[i][1] == USB_J:
                assert n >= USB_BIT - 2, "EOP J lasts a bit time before release"
                cells.append(USB_J)
            else:
                k = round(n / USB_BIT)
                assert k >= 1 and abs(n - k * USB_BIT) <= 1.5, \
                    f"line state held {n} clocks: not {k} bit times at 1.5 Mb/s"
                cells += [seg[i][1]] * k
            i += n
        eop = cells.index(USB_SE0)
        assert cells[eop:] == [USB_SE0, USB_SE0, USB_J], f"EOP = SE0 SE0 J: {cells[eop:]}"
        bits, stuffed, last_stuff = usb_unline(cells[:eop])
        self.turnaround.append(k0)
        return k0, bits, stuffed, last_stuff

    async def transact(self, packets, period=USB_BIT):
        """Send host packets back to back with the minimum inter-packet delay (2 bit times
        from SE0 -> J to the next SYNC); return the reply to the last."""
        j = None
        for bits in packets:
            j = await self.send(bits, period=period, gap=round(USB_BIT) if j else 80)
        return await self.reply(j)


def usb_pid(reply):
    return bits_value(reply[1][:8])


def usb_payload(reply):
    """Check the CRC16 of a DATA reply with the independent CRC and return its bytes."""
    bits = reply[1][8:]
    assert len(bits) >= 16 and len(bits) % 8 == 0, f"{len(bits)} data bits"
    body, crc = bits[:-16], bits[-16:]
    assert crc == usb_crc(body, 16), "CRC16"
    return [bits_value(body[i:i + 8]) for i in range(0, len(body), 8)]


async def usb_run(chip, plan):
    for op, addr, value in plan:
        if op == "w":
            await chip.write(addr, value)
        else:
            await chip.burst(addr, value)


@cocotb.test(timeout_time=60, timeout_unit="ms")
async def test_usb_ls_device_enumeration(dut):
    """Low-speed USB device enumeration through the uio[1:0] pads at 40 MHz, in cycle-exact
    lockstep with ProtoCoreISS. The SIE (firmware/usb_ls_device.pasm) answers every packet
    on its own; this coroutine only plays the RP2350 (SPI) between transfers, exactly as
    tools/rp2350_driver.UsbLsDevice does."""
    chip = await start(dut, clk_ns=USB_CLK_NS)
    host = UsbHost(chip)
    progs = assemble_programs(FIRMWARE / "usb_ls_device.pasm")
    descriptor = [0x12, 0x01, 0x10, 0x01, 0x00, 0x00, 0x00, 0x08,   # bcdUSB 1.10, EP0 8 bytes
                  0xC0, 0x16, 0xD9, 0x05, 0x00, 0x01, 0x01, 0x02,   # VID 0x16C0, PID 0x05D9
                  0x00, 0x01]                                       # 1 configuration
    get_desc = [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x12, 0x00]
    G_ = isa.GLOBAL_REGS

    # ---- RP2350 bring-up: SRAM (both banks defined), firmware, descriptor, reset watch
    await chip.write(G_["SYS_CFG"], 0x9)
    chip.half = 2
    await sram_write(chip, 0x000, [0] * 256)
    await sram_write(chip, 0x100, [0] * 256)
    await sram_write(chip, 0x000, le_words(descriptor))
    chip.half = 3
    await usb_run(chip, usbdrv.usb_start_plan(progs))
    await usb_run(chip, usbdrv.usb_reset_watch_plan())
    ring = [0]

    async def next_setup():
        cur = await chip.read(G_["DMA_B_CUR"]) & 0x3FF
        assert cur - ring[0] == usbdrv.USB_RING_MSG, f"one SETUP message in the ring ({cur})"
        start_ = usbdrv.USB_RING_BASE + ring[0]
        words = await sram_read(chip, start_ // 2, usbdrv.USB_RING_MSG // 2)
        ring[0] += usbdrv.USB_RING_MSG
        return usbdrv.usb_parse_setup(le_bytes(words, usbdrv.USB_RING_MSG))

    async def se0_watch():
        """Driver side of the bus-reset watch: SE0 length in clocks, or None."""
        st = await chip.read(G_["LA_STATUS"])
        if not st >> 13 & 1:
            return None
        words = await sram_read(chip, 0x100 | ((st & 255) - usbdrv.USB_RESET_POST) & 0x1FF,
                                usbdrv.USB_RESET_POST)
        await usb_run(chip, usbdrv.usb_reset_watch_plan())
        return usbdrv.usb_se0_clocks(words)

    async def no_reply(packets, what):
        assert await host.transact(packets) is None, f"{what}: the device must stay silent"

    # ---- 1. keep-alive EOP (SE0 without SYNC) is ignored; bus reset is recognized
    await host.send(levels=[USB_SE0, USB_SE0, USB_J])
    await host.send(levels=[USB_K, USB_J])       # any later edge completes the capture
    await chip.tick(200)
    se0 = await se0_watch()
    assert se0 is not None and se0 < usbdrv.USB_RESET_CLOCKS, f"keep-alive SE0 {se0}"
    assert await chip.read(G_["DMA_B_CUR"]) & 0x3FF == 0, "no false packet reception"
    reset_se0 = round(10e-6 * 40e6)              # 10 us
    await host.send(levels=[USB_SE0] * round(reset_se0 / USB_BIT) + [USB_J])
    await chip.tick(100)
    se0 = await se0_watch()
    assert se0 is not None and se0 > usbdrv.USB_RESET_CLOCKS, f"bus reset SE0 {se0}"
    await usb_run(chip, usbdrv.usb_abort_plan() + usbdrv.usb_address_plan(0))
    dut._log.info(f"USB: keep-alive SE0 ignored; bus reset SE0 >= {se0} clocks "
                  f"({se0 / 40:.2f} us > 2.5 us) -> address 0")

    # ---- 2+3. SETUP GET_DESCRIPTOR(Device) at -1.5 %, +1.5 % and nominal host clocks
    for drift in (-0.015, 0.015, -0.02, 0.02, 0.0):
        r = await host.transact([usb_token(0x2D, 0), usb_data(0xC3, get_desc)],
                                period=USB_BIT * (1 + drift))
        assert r is not None and usb_pid(r) == 0xD2 and len(r[1]) == 8, f"ACK at {drift:+.1%}"
        req = await next_setup()
        assert req == {"bmRequestType": 0x80, "bRequest": 6, "wValue": 0x100, "wIndex": 0,
                       "wLength": 18}, req
        dut._log.info(f"USB host clock {drift:+.1%}: SETUP decoded and ACKed after {r[0]} "
                      f"clocks ({r[0] / (USB_BIT * (1 + drift)):.2f} host bit times)")

    # ---- 4+5. IN data stage: 8 + 8 + 2 bytes, DATA1/DATA0/DATA1, one lost ACK replayed
    await usb_run(chip, usbdrv.usb_in_plan(0, len(descriptor)))
    in_token = usb_token(0x69, 0)
    got, pids = [], []
    for n in range(3):
        r = await host.transact([in_token])
        assert r is not None, f"IN {n}: no data"
        pids.append(usb_pid(r))
        chunk = usb_payload(r)
        if n == 1:
            assert r[3], "six 1s at the end of the CRC: stuffed bit right before EOP"
            writes = chip.spi_writes
            replay = await host.transact([in_token])       # our ACK was "lost"
            assert replay[1:] == r[1:], "exact same chunk, PID and CRC retransmitted"
            assert chip.spi_writes == writes, "replay needed zero host SPI writes"
            dut._log.info(f"USB lost ACK: chunk 1 retransmitted bit-identically "
                          f"({len(r[1])} bits, {r[2]} stuffed) with 0 SPI writes")
        got += chunk
        await host.send(lsb(0xD2), gap=round(USB_BIT))                 # host ACK
    assert pids == [0x4B, 0xC3, 0x4B], [hex(p) for p in pids]
    assert got == descriptor, f"descriptor over the wire: {got}"

    # ---- 6. status stage: OUT + zero-length DATA1 -> ACK
    r = await host.transact([usb_token(0xE1, 0), usb_data(0x4B, [])])
    assert r is not None and usb_pid(r) == 0xD2, "status-stage ACK"

    # ---- 6. SET_ADDRESS(5): switch only after the status-stage ACK
    r = await host.transact([usb_token(0x2D, 0), usb_data(0xC3, [0x00, 0x05, 5, 0, 0, 0, 0, 0])])
    assert usb_pid(r) == 0xD2
    await usb_run(chip, usbdrv.usb_abort_plan())
    req = await next_setup()
    assert (req["bRequest"], req["wValue"]) == (5, 5)
    r = await host.transact([in_token])
    assert usb_pid(r) == 0x5A and len(r[1]) == 8, "NAK while the host prepares the status stage"
    await usb_run(chip, usbdrv.usb_in_plan(0, 0, status=True))
    r = await host.transact([in_token])
    assert usb_pid(r) == 0x4B and usb_payload(r) == [], "status ZLP DATA1"
    host.zlp_turnaround.append(r[0])
    assert not await chip.read(G_["EVT_REG"]) & usbdrv.usb_flag_hack(), "ACK lost: no switch"
    r = await host.transact([in_token])
    assert usb_pid(r) == 0x4B and usb_payload(r) == [], "address 0 still answers (replay)"
    await host.send(lsb(0xD2), gap=round(USB_BIT))
    await chip.tick(20)
    assert await chip.read(G_["EVT_REG"]) & usbdrv.usb_flag_hack(), "status ACK seen"
    await usb_run(chip, usbdrv.usb_abort_plan() + usbdrv.usb_address_plan(5))
    await no_reply([in_token], "IN to the old address 0")
    in5 = usb_token(0x69, 5)
    r = await host.transact([in5])
    assert usb_pid(r) == 0x5A, "address 5 answers (NAK: nothing armed)"

    # ---- 7. SET_CONFIGURATION(1) at address 5
    set_cfg = [0x00, 0x09, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00]
    r = await host.transact([usb_token(0x2D, 5), usb_data(0xC3, set_cfg)])
    assert usb_pid(r) == 0xD2
    await usb_run(chip, usbdrv.usb_abort_plan())
    req = await next_setup()
    assert (req["bRequest"], req["wValue"]) == (9, 1)
    await usb_run(chip, usbdrv.usb_in_plan(0, 0, status=True))
    r = await host.transact([in5])
    assert usb_pid(r) == 0x4B and usb_payload(r) == []
    host.zlp_turnaround.append(r[0])
    await host.send(lsb(0xD2), gap=round(USB_BIT))
    await usb_run(chip, usbdrv.usb_abort_plan())

    # ---- 8. negative cases: none may be ACKed (or answered at all)
    bad_pid = usb_token(0x2D, 5)
    bad_pid[:8] = lsb(0x2C)                                   # check field != ~type
    await no_reply([bad_pid, usb_data(0xC3, set_cfg)], "bad PID complement")
    await no_reply([usb_token(0x2D, 5, bad_crc=True), usb_data(0xC3, set_cfg)], "bad CRC5")
    await no_reply([usb_token(0x2D, 5), usb_data(0xC3, set_cfg, bad_crc=True)], "bad CRC16")
    await no_reply([usb_token(0x2D, 7), usb_data(0xC3, set_cfg)], "address 7 (we are 5)")
    await no_reply([usb_token(0x69, 7)], "IN to address 7")
    r = await host.transact([usb_token(0x2D, 5), usb_data(0xC3, set_cfg)])
    assert usb_pid(r) == 0xD2, "a good SETUP right after the bad ones is still ACKed"
    await usb_run(chip, usbdrv.usb_abort_plan())
    # the bad-CRC16 request was forwarded (the token was fine) but the host's own CRC16
    # check rejects it, exactly like the SIE did; the good one follows it
    assert await chip.read(G_["DMA_B_CUR"]) & 0x3FF == ring[0] + 2 * usbdrv.USB_RING_MSG
    raw = le_bytes(await sram_read(chip, (usbdrv.USB_RING_BASE + ring[0]) // 2, 10), 20)
    assert usbdrv.usb_parse_setup(raw[:10]) is None
    assert usbdrv.usb_parse_setup(raw[10:])["bRequest"] == 9
    ring[0] += 2 * usbdrv.USB_RING_MSG

    # ---- 1 again. bus reset brings the device back to address 0 (toggle/state re-init)
    se0 = await se0_watch()          # the driver's last poll: an ordinary EOP, re-armed
    assert se0 is not None and se0 < usbdrv.USB_RESET_CLOCKS
    await host.send(levels=[USB_SE0] * round(reset_se0 / USB_BIT) + [USB_J])
    await chip.tick(100)
    se0 = await se0_watch()
    assert se0 > usbdrv.USB_RESET_CLOCKS
    await usb_run(chip, usbdrv.usb_abort_plan() + usbdrv.usb_address_plan(0))
    await no_reply([in5], "IN to address 5 after bus reset")
    r = await host.transact([usb_token(0x2D, 0), usb_data(0xC3, get_desc)])
    assert usb_pid(r) == 0xD2, "default address 0 after reset"

    t = host.turnaround
    dut._log.info(f"USB turnaround (SE0->J to first K at the pads): min {min(t)} clocks "
                  f"({min(t) / USB_BIT:.2f} bit times, {min(t) * USB_CLK_NS} ns), max {max(t)} "
                  f"clocks ({max(t) / USB_BIT:.2f} bit times, {max(t) * USB_CLK_NS} ns) over "
                  f"{len(t)} replies")
    assert 2 * USB_BIT <= min(t) and max(t) <= 6.5 * USB_BIT
    await chip.finish("usb ls device")


# ---------------------------------------------------------------------- stage B3: 10BASE-T
ETH_CLK_NS = 25                            # 40 MHz chip clock: 4 clocks per 10 Mb/s bit
ETH_TD, ETH_RD = 1 << usbdrv.ETH_TD, 1 << usbdrv.ETH_RD
ETH_MAC = bytes.fromhex("020000c0ffee")
ETH_IP = bytes([10, 0, 0, 2])
PEER_MAC = bytes.fromhex("02000000beef")
PEER_IP = bytes([10, 0, 0, 1])
ETH_NLP = 600                              # short link-pulse period for the test (15 us)


def eth_wire_levels(octets, phase=0.0, jitter_ns=0.0, ppm=0.0, rng=None):
    """Independent 10BASE-T transmitter model: preamble/SFD/frame octets -> one RD level per
    chip clock. Half bit k starts at t = phase + 2k (1 + ppm 1e-6) + U(-jitter, +jitter)
    clocks; an input can only change on a falling clock edge, so each edge is applied at
    the first falling edge at or after its time. IEEE: a 1 is low then high. TP_IDL:
    high for 300 ns after the last bit, then idle (low)."""
    halves = [lv for byte in octets for n in range(8)
              for lv in (1 - (byte >> n & 1), byte >> n & 1)] + [1] * 6 + [0]
    edges = []
    for k, lv in enumerate(halves):
        t = phase + 2 * k * (1 + ppm * 1e-6)
        if jitter_ns:
            t += rng.uniform(-jitter_ns, jitter_ns) / ETH_CLK_NS
        edges.append((max(0, -(-t // 1)), lv))
    levels, cur, j = [], 0, 0
    for c in range(int(edges[-1][0]) + 2):
        while j < len(edges) and edges[j][0] <= c:
            cur = edges[j][1]
            j += 1
        levels.append(cur)
    return levels


def eth_decode_td(trace):
    """Independent Manchester receiver for the TD pad trace (None = driver released):
    checks exact 2-clock half bits with a mid-bit transition in every bit and no gap,
    returns (octets, TP_IDL clocks)."""
    start = next(i for i in range(1, len(trace)) if trace[i] is not None and trace[i - 1] is None
                 and trace[i:i + 4] != [1, 1, 1, 1])
    seg = trace[start:]
    seg = seg[:seg.index(None)]
    bits, n = [], 0
    while n + 4 <= len(seg) and seg[n] == seg[n + 1] != seg[n + 2] == seg[n + 3]:
        bits.append(seg[n + 2])
        n += 4
    tail = seg[n:]
    assert set(tail) == {1}, f"after the last bit: only the TP_IDL high, got {tail}"
    assert len(bits) % 8 == 0, f"{len(bits)} bits: not whole octets (a gap or a bad half bit)"
    return bytes(bits_value(bits[i:i + 8]) for i in range(0, len(bits), 8)), len(tail) + \
        (2 if bits[-1] else 0)


class EthLink:
    """Link partner on the pins: drives RD (uio1) from a schedule and records TD (uio0) and
    the registered pad state the logic analyzer samples, one entry per clock."""

    def __init__(self, chip):
        self.chip = chip
        self.sched = {}
        self.td = []            # TD per clock: 0/1 driven, None released
        self.history = []       # uio_eff[1:0] per clock (what LA_CTRL src 0 samples)
        self.last_uio = 0
        chip.watchers.append(self._wire)
        chip.set_uio(0xFF, 0)

    def _wire(self, pads):
        _, out, oe = pads
        assert oe & ~ETH_TD & 0xFF == 0, f"only TD is ever driven: uio_oe={oe:02x}"
        self.td.append(out & 1 if oe & 1 else None)
        self.history.append(((oe & out) | (~oe & self.last_uio)) & 3)
        self.last_uio = self.chip.uio
        lv = self.sched.pop(self.chip.cycle + 1, None)
        if lv is not None:
            self.chip.set_uio(ETH_RD, ETH_RD if lv else 0)

    async def send(self, levels, gap=20):
        """Play per-clock RD levels starting `gap` clocks from now; returns when done."""
        t0 = self.chip.cycle + gap
        for i, lv in enumerate(levels):
            self.sched[t0 + i] = lv
        while self.sched:
            await self.chip.tick()
        await self.chip.tick(40)


async def eth_rx_result(chip, nbytes=64):
    cur = await chip.read(G["DMA_B_CUR"])
    evt = await chip.read(G["EVT_REG"])
    chip.half = 2
    data = bytes(le_bytes(await sram_read(chip, usbdrv.ETH_RX_BASE // 2, nbytes // 2), nbytes))
    chip.half = 3
    return cur, evt, data


@cocotb.test(timeout_time=120, timeout_unit="ms")
async def test_eth_10baset_bidirectional(dut):
    """10BASE-T (10 Mb/s Manchester) TX + RX through uio0/uio1 at 40 MHz, in cycle-exact
    lockstep with ProtoCoreISS: link pulses, ARP request RX with DMA-B + hardware CRC-32
    residue check, phase/jitter/drift sweep, bad FCS rejected, ARP reply TX from bank 0
    with a hardware FCS (decoded independently), and a concurrent bank-1 RLE capture."""
    chip = await start(dut, clk_ns=ETH_CLK_NS)
    link = EthLink(chip)
    progs = assemble_programs(FIRMWARE / "eth_10baset_trx.pasm")
    eth = usbdrv  # tools/rp2350_driver: plans and framing helpers (the RP2350 side)

    # ---- bring-up: SRAM (both banks defined), firmware, short NLP period
    await chip.write(G["SYS_CFG"], 0x9)
    chip.half = 2
    await sram_write(chip, 0x000, [0] * 256)
    await sram_write(chip, 0x100, [0] * 256)
    chip.half = 3
    await usb_run(chip, eth.eth_start_plan(progs, ETH_NLP))

    # ---- 1. NLP link pulses while idle
    mark = len(link.td)
    await chip.tick(3 * ETH_NLP + 50)
    td = link.td[mark:]
    rises = [i for i in range(1, len(td)) if td[i] is not None and td[i - 1] is None]
    assert len(rises) >= 3, f"link pulses: {rises}"
    for r in rises:
        assert td[r:r + 5] == [1, 1, 1, 1, None], f"NLP = high 100 ns: {td[r:r + 6]}"
    gaps = {b - a for a, b in zip(rises, rises[1:])}
    period = eth.eth_nlp_period(*eth.eth_nlp_counts(ETH_NLP))
    assert gaps == {period} and abs(period - ETH_NLP) <= 1, f"NLP spacing {gaps}"
    dut._log.info(f"10BASE-T NLP: {len(rises)} pulses, {4 * ETH_CLK_NS} ns wide, every "
                  f"{period} clocks ({period * ETH_CLK_NS / 1000:.3f} us; 16 ms default)")

    # ---- 2 + 6. ARP request RX (64 bytes with FCS), RLE capture armed before it
    request = eth.arp_request(PEER_MAC, PEER_IP, ETH_IP)
    good = request + zlib.crc32(request).to_bytes(4, "little")
    pre = b"\x55" * 7 + b"\xd5"
    await usb_run(chip, eth.eth_la_plan() + eth.eth_rx_plan())
    hist0 = len(link.history)
    spi0 = chip.spi_writes
    await link.send(eth_wire_levels(pre + good))           # no host SPI traffic meanwhile
    assert chip.spi_writes == spi0
    cur, evt, data = await eth_rx_result(chip)
    assert cur >> 13 & 1 and cur & 0x3FF == 64 and not cur >> 14 & 1, f"DMA-B {cur:#06x}"
    assert evt & 0b1010 == 0b1010, f"DMA_B_DONE + EVT_CRC32_OK (evt_flags[3]): {evt:04b}"
    assert data == good, f"bank 0 holds DA .. FCS: {data.hex()}"
    dut._log.info(f"10BASE-T RX: 64-byte ARP request in bank 0, CRC-32 residue OK "
                  f"(EVT_REG={evt:04b})")

    st = await chip.read(G["LA_STATUS"])
    assert st >> 11 & 0x1F == 0b01110, f"LA triggered, done, wrapped, no overflow: {st:#06x}"
    assert await chip.read(G["EVT_REG"]) & 4, "LA_DONE"
    chip.half = 2
    ring = await sram_read(chip, 0x100, 256)
    chip.half = 3
    wptr = st & 0xFF
    words = ring[wptr:] + ring[:wptr]                      # oldest first = the trigger word
    runs = rle_decode(words)
    assert runs[0][0] & 2, "first captured value: RD high (the carrier trigger)"
    rec = []
    for v in link.history[hist0:]:
        if rec and rec[-1][0] == v:
            rec[-1][1] += 1
        else:
            rec.append([v, 1])
    vals = [v for v, _ in runs]
    match = [j for j in range(len(rec) - len(runs) + 1)
             if all(rec[j + i][0] == vals[i] for i in range(len(runs))) and
             all(rec[j + i - 1][1] == runs[i][1] for i in range(1, len(runs)))]
    assert len(match) == 1, f"LA runs found {len(match)} times in the pad history"
    assert rec[match[0] - 1][0] & 2 == 0, "trigger = the first RD rising edge of the frame"
    nlp = sum(1 for v, _ in runs if v & 1)
    dut._log.info(f"LA: {len(runs)} RLE values ({sum(w >> 15 for w in words)} EXT) identical "
                  f"edge-for-edge to TD/RD, incl. {nlp} TD link pulse(s), captured "
                  f"while DMA-B wrote bank 0; status {st:#06x}")

    # ---- 3. phase / jitter / drift sweep (RX)
    rng = random.Random(10)
    cases = [(p, 0, 0) for p in (0, 1, 2, 3)] + [(p + 0.5, 12, 0) for p in (0, 1)] + \
        [(0.5, 0, 1000), (0.5, 0, -1000)]
    for phase, jit, ppm in cases:
        await usb_run(chip, eth.eth_rx_plan())
        body = bytearray(rng.randrange(256) for _ in range(60))
        frame = bytes(body) + zlib.crc32(bytes(body)).to_bytes(4, "little")
        await link.send(eth_wire_levels(pre + frame, phase, jit, ppm, rng))
        cur, evt, data = await eth_rx_result(chip)
        ok = cur & 0x3FF == 64 and evt & 0b1010 == 0b1010 and data == frame
        assert ok, f"RX phase {phase} jitter +-{jit} ns drift {ppm} ppm: {cur:#06x} {evt:04b}"
    dut._log.info("10BASE-T RX sweep passed: integer clock phases 0..3 (+0..75 ns); +-12 ns "
                  "random edge jitter with edges mid-way between sample clocks; +-1000 ppm "
                  "frequency offset at a half-clock start phase")

    # ---- 4. bad FCS: one flipped bit -> no CRC32_OK and no reply on the wire
    await usb_run(chip, eth.eth_rx_plan())
    bad = bytearray(good)
    bad[33] ^= 0x01
    await link.send(eth_wire_levels(pre + bytes(bad), 1))
    cur, evt, data = await eth_rx_result(chip)
    assert cur & 0x3FF == 64 and evt & 0b1010 == 0b0010, f"no CRC32_OK: {evt:04b}"
    assert data == bytes(bad)
    reply = eth.arp_reply(data[:-4], ETH_MAC, ETH_IP) if evt & 8 else None
    assert reply is None
    mark = len(link.td)
    await chip.tick(2 * ETH_NLP)
    driven = [i for i, v in enumerate(link.td[mark:]) if v is not None]
    assert len(driven) <= 4 * 3, "only link pulses: no frame transmitted"

    # ---- 5. ARP reply from bank 0 with the hardware-appended FCS
    reply = eth.arp_reply(good[:-4], ETH_MAC, ETH_IP)
    assert len(reply) == 60
    chip.half = 2
    await sram_write(chip, usbdrv.ETH_TX_BASE // 2, le_words(reply))
    chip.half = 3
    mark = len(link.td)
    await usb_run(chip, eth.eth_tx_plan(len(reply)))
    await chip.tick(80 + 32 * (8 + 64) + 60)
    octets, idle = eth_decode_td(link.td[mark:])
    assert octets[:8] == pre, f"preamble + SFD: {octets[:8].hex()}"
    assert octets[8:-4] == reply, "60 reply bytes streamed from bank 0"
    assert octets[-4:] == zlib.crc32(reply).to_bytes(4, "little"), "hardware FCS = zlib.crc32"
    assert 12 <= idle <= 14, f"TP_IDL high {idle} clocks"
    assert (await chip.read(G["DMA_A_CUR"])) >> 13 & 1, "DMA_A done"
    dut._log.info(f"10BASE-T TX: ARP reply {len(octets)} octets (preamble+SFD+60+FCS), "
                  f"50 ns half bits, no gaps, FCS {octets[-4:].hex()}, TP_IDL {idle * 25} ns")
    await chip.finish("10base-t")


class RecordedWrites(usbdrv.ProtoCoreDriver):
    """Collects the register writes of a synchronous host driver for replay over SPI."""

    def __init__(self):
        self.writes = []

    def write_reg(self, addr, value):
        self.writes.append((addr, [value]))

    def write_burst(self, addr, values):
        self.writes.append((addr, list(values)))

    async def replay(self, chip):
        writes, self.writes = self.writes, []
        for addr, values in writes:
            await chip.burst(addr, values)


@cocotb.test(timeout_time=5, timeout_unit="ms")
async def test_can_arbitration_ack_and_retry(dut):
    """CAN at 1 Mb/s against an independent node. The node wins arbitration, the chip
    acknowledges its frame, and the chip's own 29-bit frame goes out on the next try."""
    chip = await start(dut)
    chip.half = 2
    chip.set_uio(2, 2)
    drv = RecordedWrites()
    can = usbdrv.CanController(drv, assemble_programs(FIRMWARE / "can.pasm"))
    await chip.write(G["SYS_CFG"], isa.field("SYS_CFG", "SRAM_EN", 1))
    await chip.write(G["SRAM_ADDR"], 0)
    await chip.burst(G["SRAM_DATA"], [0] * 32)     # no unwritten words in the readback
    can.start(1000000)
    await drv.replay(chip)

    node = CanNode(40)

    def transmits(pads):
        assert pads[2] & 0xfe == 0, f"only TXD may be driven, uio_oe={pads[2]:02x}"
    chip.watchers.append(transmits)

    async def bus():
        while True:
            await chip.tick()
            level = node.tx & (chip.pads[1] | ~chip.pads[2]) & 1
            chip.set_uio(2, level << 1)
            node.step(level)
    wires = cocotb.start_soon(bus())

    async def result():
        for _ in range(100):
            value = await chip.get(0)
            if value is not None:
                return value
        raise AssertionError("the transmit engine reported nothing")

    await chip.tick(500)
    node.send(0x100, bytes(range(8)))       # keeps the bus busy while the chip queues its frame
    node.send(0x123, b"\x5a")
    while not node.busy:
        await chip.tick()
    can.send(0x1555AAAA, b"\xc3\x00", extended=True)
    await drv.replay(chip)
    assert not node.results, "both must wait for the same end of frame"
    assert await result() == usbdrv.CAN_LOST
    can._attempt()
    await drv.replay(chip)
    outcome = await result()
    assert outcome == usbdrv.CAN_ACKED, (outcome, node.results, node.errors)
    await chip.tick(12 * 40)
    assert not node.errors, node.errors
    assert node.results == ["ack", "ack"], "the chip acknowledges the frame that beat it"
    assert node.received == [(0x100, bytes(range(8)), False, False), (0x123, b"\x5a", False, False), (0x1555AAAA, b"\xc3\x00", True, False)]

    count = (await chip.read(G["DMA_B_CUR"])) & 0x3ff
    await chip.write(G["SRAM_ADDR"], 0)
    await chip.tick(12)
    words = [await chip.read(G["SRAM_DATA"]) for _ in range((count + 1) // 2)]
    ring = [b for w in words for b in (w & 255, w >> 8)][:count]
    frames = []
    while ring:
        size = usbdrv.can_record_length(ring) or 0
        frame = usbdrv.can_decode(ring[:size]) if 0 < size <= len(ring) else None
        frames += [frame] if frame else []
        ring = ring[size if frame else 1:]
    assert frames == [(0x100, bytes(range(8)), False, False, 8, False),
                      (0x123, b"\x5a", False, False, 1, False),
                      (0x1555AAAA, b"\xc3\x00", True, False, 2, True)]
    wires.cancel()
    await chip.finish("can")


class PinDriver(usbdrv.ProtoCoreDriver):
    """The unmodified synchronous host driver on the pin-level SPI port. Its methods run
    in a cocotb bridge thread."""

    def __init__(self, chip):
        self.read_reg = cocotb.task.resume(chip.read)
        self.write_reg = cocotb.task.resume(chip.write)
        self.write_burst = cocotb.task.resume(chip.burst)


@cocotb.test(timeout_time=5, timeout_unit="ms")
async def test_i2c_register_write_and_read(dut):
    """The Pico driver writes and reads back registers of an independent target at
    400 kHz, with clock stretching and a repeated START."""
    chip = await start(dut)
    chip.half = 2
    chip.set_uio(3, 3)
    target = I2CRegisterTarget(0x52, 400000, stretch=150)

    async def bus():
        while True:
            await chip.tick()
            assert chip.pads[1] & 3 == 0, "open-drain pad driven high"
            sda = target.sda & ~chip.pads[2] & 1
            scl = target.scl & ~(chip.pads[2] >> 1) & 1
            chip.set_uio(3, sda | scl << 1)
            target.step(sda, scl)
    wires = cocotb.start_soon(bus())

    def host():
        i2c = usbdrv.I2cController(PinDriver(chip), firmware("i2c_transfer"))
        i2c.start(400000)
        return [i2c.transfer(0x52, b"\x10\xa5\x3c"), i2c.transfer(0x31, b"\x00"),
                i2c.transfer(0x52, b"\x10", read=2)]

    assert await cocotb.task.bridge(host)() == [b"", None, b"\xa5\x3c"]
    await chip.tick(1200)
    assert target.errors == []
    assert target.events[-6:] == ["START", ("address", 0xa4), "START", ("address", 0xa5),
                                  "NACK", "STOP"]
    wires.cancel()
    await chip.finish("i2c transfer")

