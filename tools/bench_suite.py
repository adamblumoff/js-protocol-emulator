"""ProtoCore v2 hardware bench suite for a Raspberry Pi Pico 2 (RP2350, MicroPython).

The Pico 2 is the ProtoCore SPI host and every protocol peer. Default wiring
(Tang Primer 25K Dock, fpga/tang25k/README.md):

    Pico 2           ProtoCore                    Dock PMOD
    GP2  SPI0 SCK -> ui_in[1]  HOST_SCK           J6 G8
    GP3  SPI0 TX  -> ui_in[2]  HOST_MOSI          J6 H7
    GP4  SPI0 RX  <- uo_out[0] HOST_MISO          J6 J5
    GP5  CS_N     -> ui_in[0]  HOST_CS_N          J6 G5
    GP6  RST_N    -> ext_rst_n                    J6 F5
    GP7  IRQ      <- uo_out[1]                    J6 G7
    GP8..GP15    <-> uio[0..7]                    J4 G11 G10 D11 D10 B11 B10 C11 C10
    GND          --  GND                          J4/J6 GND

On the Pico 2 (tools/deploy_pico2.sh copies this file, bench_firmware.py,
rp2350_driver.py and isa_constants.py):

    import bench_suite
    bench_suite.run_all()             # or stage1_spi_sram(), stage2_digital_peers(),
                                      #    stage3_dma_crc_la(), stage4_usb_eth_pio()

Every check prints one PASS/FAIL line with what it measured, and each stage
ends with a summary line. The RP2350 runs at 120 MHz so that every clock used
here divides it exactly: SPI0 4 MHz (/30), USB LS 12 MHz PIO (/10), 10BASE-T
20 MHz half-cell PIO (/6) and 60 MHz sampler (/2), UART 1 Mb/s.

Only MicroPython modules are imported. Under CPython the module still imports
(machine/rp2 are None); tests_py/test_bench_suite.py runs stages 1 and 3
against tools/iss.py by passing a Bench built from test doubles, and the
codecs below are plain functions.
"""
import struct
import sys
import time

try:
    import machine
    import rp2
except ImportError:  # CPython: hardware comes in through Bench(drv=..., rst=...)
    machine = None
    rp2 = None

try:
    from . import bench_firmware as fw
    from . import isa_constants as isa
    from . import rp2350_driver as pcd
except ImportError:
    import bench_firmware as fw
    import isa_constants as isa
    import rp2350_driver as pcd

# ====================================================================== wiring and clocks
SYS_HZ = 120_000_000
CHIP_HZ = 40_000_000

PIN_SCK, PIN_MOSI, PIN_MISO, PIN_CS, PIN_RST_N, PIN_IRQ = 2, 3, 4, 5, 6, 7
PEER_PINS = (8, 9, 10, 11, 12, 13, 14, 15)       # uio[0..7]
SPI_ID = 0
SPI_BAUD = 4_000_000     # mode 0, MSB first: 5 chip clocks per half SCK (>= 3 required)
UART_ID = 1              # UART1 TX GP8, PIO RX GP9 (stage 2)
UART_UNUSED_RX = 21      # spare RX pin for hardware UART TX in stage 2
UART_BAUD = 1_000_000


def use_alt_pins():
    """Remap uio[0..3] from GP8..GP11 to GP16..GP19 (UART0 TX GP16, PIO RX GP17, spare RX GP1)."""
    global PEER_PINS, UART_ID, UART_UNUSED_RX
    PEER_PINS = (16, 17, 18, 19, 12, 13, 14, 15)
    UART_ID = 0
    UART_UNUSED_RX = 1

# PIO state machine ids (RP2350: PIO0 = 0..3, PIO1 = 4..7, PIO2 = 8..11)
SM_PEER = 0              # stage 2 peer (UART RX, SPI target, I2C target, PS/2 device)
SM_USB_TX, SM_USB_RX = 0, 1
SM_ETH_TX, SM_ETH_RX = 4, 5
_PIO_BASE = (0x50200000, 0x50300000, 0x50400000)

G = isa.GLOBAL_REGS


# ====================================================================== small helpers
def _now_us():
    f = getattr(time, "ticks_us", None)
    return f() if f is not None else int(time.time() * 1000000)


def _elapsed_us(t0):
    f = getattr(time, "ticks_diff", None)
    return f(_now_us(), t0) if f is not None else _now_us() - t0


def _sleep_us(us):
    f = getattr(time, "sleep_us", None)
    if f is not None:
        f(int(us))
    else:
        time.sleep(us / 1000000)


crc32 = pcd.crc32


def le_words(data):
    data = bytes(data) + (b"\0" if len(data) % 2 else b"")
    return [data[i] | data[i + 1] << 8 for i in range(0, len(data), 2)]


def le_bytes(words, n):
    return bytes(b for w in words for b in (w & 255, w >> 8))[:n]


def lsb_bits(value, width=8):
    return [(value >> n) & 1 for n in range(width)]


def hexs(data, limit=16):
    s = " ".join("%02X" % b for b in bytes(data)[:limit])
    return s + (" .." if len(data) > limit else "")


def runs(values):
    """[v, v, w, ...] -> [(v, count), ...]"""
    out = []
    for v in values:
        if out and out[-1][0] == v:
            out[-1] = (v, out[-1][1] + 1)
        else:
            out.append((v, 1))
    return out


# ====================================================================== results
class Results:
    def __init__(self, stage, bench):
        self.stage = stage
        self.bench = bench
        self.items = []

    def check(self, name, ok, detail=""):
        ok = bool(ok)
        self.items.append((name, ok, detail))
        self.bench.log("  %s  %-26s %s" % ("PASS" if ok else "FAIL", name, detail))
        return ok

    def run(self, name, fn, *args):
        """Run one sub-test; an exception becomes a FAIL line (or propagates in tests)."""
        try:
            fn(self, *args)
        except Exception as exc:  # noqa: BLE001 - report and continue on the bench
            if self.bench.raise_errors:
                raise
            self.check(name, False, "%s: %s" % (type(exc).__name__, exc))

    @property
    def passed(self):
        return bool(self.items) and all(ok for _, ok, _ in self.items)

    def summary(self):
        n = sum(1 for _, ok, _ in self.items if ok)
        line = "STAGE %s: %d/%d PASS%s" % (self.stage, n, len(self.items),
                                          "" if self.passed else "   <-- FAIL")
        self.bench.log(line)
        return line


# ====================================================================== bench handles
class Bench:
    """Hardware handles. Bench() opens SPI0 and the control pins on the Pico 2.
    Tests pass drv (a ProtoCoreDriver), rst and irq (objects with value()) and
    wait_us (advances time) instead; hw is then False and stages 2/4 are refused."""

    def __init__(self, drv=None, rst=None, irq=None, wait_us=None, log=None,
                 raise_errors=False):
        self.hw = drv is None
        if self.hw:
            if machine is None:
                raise OSError("no machine module: pass drv/rst/irq for a simulated bench")
            machine.freq(SYS_HZ)
            Pin = machine.Pin
            cs = Pin(PIN_CS, Pin.OUT, value=1)
            self.spi = machine.SPI(SPI_ID, baudrate=SPI_BAUD, polarity=0, phase=0, bits=8,
                                   firstbit=machine.SPI.MSB, sck=Pin(PIN_SCK),
                                   mosi=Pin(PIN_MOSI), miso=Pin(PIN_MISO))
            drv = pcd.ProtoCoreDriver(self.spi, cs)
            rst = Pin(PIN_RST_N, Pin.OUT, value=1)
            irq = Pin(PIN_IRQ, Pin.IN, Pin.PULL_DOWN)
            self.release_peers()
        self.drv, self.rst, self.irq = drv, rst, irq
        self.wait_us = wait_us or _sleep_us
        self.log = log or print
        self.raise_errors = raise_errors

    def reset(self):
        """Pulse RST_N (the FPGA stretches the release by 16 clocks)."""
        self.rst.value(0)
        self.wait_us(100)
        self.rst.value(1)
        self.wait_us(100)

    def try_fast_spi(self):
        """On the 120 MHz Pico bench, enable 4.8 MHz only after readback checks."""
        self.need_hw()
        if machine.freq() != 120_000_000:
            raise ValueError("fast SPI requires the 120 MHz bench profile")
        passed = False
        try:
            self.spi.init(baudrate=4_800_000)
            for _ in range(32):
                if (self.drv.read_reg(G["VERSION"]) != isa.VERSION or
                        self.drv.read_reg(G["CAPABILITY"]) != isa.CAPABILITY):
                    return False
            passed = True
            return True
        finally:
            if not passed:
                self.spi.init(baudrate=SPI_BAUD)

    def release_peers(self, pull=None):
        """Peer GPIOs back to plain inputs (no PIO/UART function); discharge first for RP2350-E9."""
        if self.hw:
            for p in PEER_PINS:
                if pull == machine.Pin.PULL_DOWN:
                    machine.Pin(p, machine.Pin.OUT, value=0)
                machine.Pin(p, machine.Pin.IN, pull)

    def need_hw(self):
        if not self.hw:
            raise OSError("needs the Pico 2 peers (not available on a simulated bench)")

    def poll(self, fn, timeout_us=200000, step_us=50):
        """fn() until truthy or timeout (time spent in fn() is not counted)."""
        waited = 0
        while True:
            value = fn()
            if value or waited >= timeout_us:
                return value
            self.wait_us(step_us)
            waited += step_us


_BENCH = None


def default_bench():
    global _BENCH
    if _BENCH is None:
        _BENCH = Bench()
    return _BENCH


def _zero_sram(d):
    """Every word the mailbox read-ahead can reach holds a defined value."""
    d.sys_cfg(sram_en=True)
    d.sram_write(0, 0, [0] * isa.SRAM_WORDS)
    d.sram_write(1, 0, [0] * isa.SRAM_WORDS)


def _load(d, sm, prog, **config):
    """Upload prog into bank sm (banked IMEM) and configure engine sm on it."""
    d.upload(prog.words, prog.origin, bank=sm)
    bot = config.pop("wrap_bot", prog.wrap_bot)
    top = config.pop("wrap_top", prog.wrap_top)
    d.configure(sm, bot, top, **config)


def _get_n(bench, sm, n, timeout_us=50000):
    """Pop up to n bytes from engine sm's RX FIFO (polling)."""
    out = []

    def more():
        b = bench.drv.get(sm)
        if b is not None:
            out.append(b)
        return len(out) >= n
    while len(out) < n:
        if not bench.poll(more, timeout_us, 20):
            break
    return out


# ====================================================================== stage 1
def _imem_word(bank, n):
    """Distinct per bank and word: bank k's pattern differs from every other bank's."""
    return ((bank + 1) * 0x1111 ^ n * 0x0807 ^ n << 11) & 0xFFFF


def _sram_word(bank, n, invert=0):
    hi = n if bank == 0 else n ^ 0xFF
    lo = n ^ (0x5A if bank == 0 else 0x3C)
    return (hi << 8 | lo) ^ invert


def _read_imem(d, start, count):
    out = []
    for n in range(count):
        d.write_reg(G["IMEM_ADDR"], start + n)
        out.append(d.read_reg(G["IMEM_DATA"]))
    return out


def _s1_identity(res, bench):
    d = bench.drv
    v, c = d.read_reg(G["VERSION"]), d.read_reg(G["CAPABILITY"])
    res.check("spi.version", v == isa.VERSION, "VERSION=0x%04X (want 0x%04X)" % (v, isa.VERSION))
    res.check("spi.capability", c == isa.CAPABILITY,
              "CAPABILITY=0x%04X (want 0x%04X)" % (c, isa.CAPABILITY))
    s = d.read_reg(G["STATUS"])
    res.check("spi.status", s == 0xF0F0, "STATUS=0x%04X (all FIFOs empty = 0xF0F0)" % s)


def _s1_sram_isolated(res, bench):
    d = bench.drv
    cfg = d.read_reg(G["SYS_CFG"])
    d.write_reg(G["SRAM_STATUS"], 0xA)
    d.write_reg(G["SRAM_ADDR"], 0x000)            # queues a prefetch: dropped while sram_en = 0
    dropped = d.sram_status()["dropped"]
    d.write_reg(G["SRAM_STATUS"], 0xA)
    res.check("sys_cfg.reset", cfg == 0x0008 and not cfg & 1 and dropped,
              "SYS_CFG=0x%04X sram_en=%d imem_bcast=%d, mailbox dropped=%d"
              % (cfg, cfg & 1, cfg >> 3 & 1, dropped))


def _s1_imem(res, bench):
    d = bench.drv
    depth = isa.IMEM_DEPTH
    for bank in range(isa.IMEM_BANKS):
        d.upload([_imem_word(bank, n) for n in range(depth)], 0, verify=True, bank=bank)
    bad = 0
    for bank in range(isa.IMEM_BANKS):
        got = _read_imem(d, bank * depth, depth)
        bad += sum(1 for n, w in enumerate(got) if w != _imem_word(bank, n))
    res.check("imem.banks", bad == 0, "4 x %d words written per bank, %d mismatches "
              "(no cross-bank aliasing)" % (depth, bad))
    words = [_imem_word(7, n) ^ 0xFFFF for n in range(depth)]
    d.upload(words, 0, verify=True)               # imem_bcast = 1: one write, all banks
    d.sys_cfg(imem_bcast=False)
    bad = 0
    for bank in range(isa.IMEM_BANKS):
        got = _read_imem(d, bank * depth, depth)
        bad += sum(1 for a, b in zip(got, words) if a != b)
    res.check("imem.broadcast", bad == 0, "%d words broadcast, read back from 4 banks, "
              "%d mismatches" % (depth, bad))


def _s1_irq(res, bench):
    d = bench.drv
    p = fw.program("bench_irq_pin")
    _load(d, 3, p, out_base=8, out_right=True)
    d.write_reg(G["PIN_OWNER_HI"], 3)             # uo_out[1] (virtual pin 8) -> SM3
    d.enable(3, restart=True)
    seen = []
    for level in (1, 0, 1, 0):
        d.put(3, level)
        ok = bench.poll(lambda: bench.irq.value() == level, 2000, 10)
        seen.append(level if ok else -1)
    d.enable(3, run=False)
    d.write_reg(G["PIN_OWNER_HI"], 0)
    res.check("irq.line", seen == [1, 0, 1, 0], "uo_out[1] -> GP%d followed 1,0,1,0: %s"
              % (PIN_IRQ, "yes" if seen == [1, 0, 1, 0] else seen))


def _s1_sram(res, bench):
    d = bench.drv
    d.sys_cfg(sram_en=True)
    d.write_reg(G["SRAM_STATUS"], 0xA)
    n = isa.SRAM_WORDS
    for pass_no, inv in ((1, 0x0000), (2, 0xFFFF)):
        want = [[_sram_word(b, k, inv) for k in range(n)] for b in (0, 1)]
        d.sram_write(0, 0, want[0])
        d.sram_write(1, 0, want[1])
        got = [d.sram_read(0, 0, n), d.sram_read(1, 0, n)]
        for bank in (0, 1):
            bad = [k for k in range(n) if got[bank][k] != want[bank][k]]
            alias = [k for k in bad if got[bank][k] == want[1 - bank][k]]
            first = ("" if not bad else ", first word %d: 0x%04X != 0x%04X"
                     % (bad[0], got[bank][bad[0]], want[bank][bad[0]]))
            res.check("sram.bank%d.pass%d" % (bank, pass_no), not bad,
                      "%d words (%d B) burst write + burst read, %d mismatches, %d aliased%s"
                      % (n, 2 * n, len(bad), len(alias), first))
    st = d.sram_status()
    res.check("sram.status", not st["underrun"] and not st["dropped"] and not st["la_locked"],
              "underrun=%d dropped=%d la_locked=%d" % (st["underrun"], st["dropped"],
                                                       st["la_locked"]))


def stage1_spi_sram(bench=None):
    """SPI identity, reset state, IMEM banks (individual + broadcast), IRQ line and both
    256 x 16 SRAM banks (2 x 512 B burst write/read, no aliasing)."""
    bench = bench or default_bench()
    res = Results("1 (SPI + IMEM + SRAM)", bench)
    bench.log("== Stage 1: SPI host interface, IMEM banks, SRAM banks")
    bench.reset()
    res.run("spi.identity", _s1_identity, bench)
    res.run("sys_cfg.reset", _s1_sram_isolated, bench)
    res.run("imem", _s1_imem, bench)
    res.run("irq.line", _s1_irq, bench)
    res.run("sram", _s1_sram, bench)
    res.summary()
    return res


# ====================================================================== PIO programs (RP2350)
_PIO = {}


def _pio_programs():
    """Assemble the Pico-side PIO programs once (MicroPython only)."""
    if _PIO:
        return _PIO
    if rp2 is None:
        raise OSError("rp2 module not available")
    P = rp2.PIO

    # Sample the actual RX wire independently of the Pico UART pin mux. Wait
    # for idle, centre data bit 0 at cycle 12, then sample every 8 cycles.
    @rp2.asm_pio(in_shiftdir=P.SHIFT_RIGHT, fifo_join=P.JOIN_RX)
    def uart_rx():
        label("idle")
        wait(1, pin, 0)
        label("start")
        wait(0, pin, 0)
        set(x, 7) [10]
        label("data")
        in_(pins, 1)
        jmp(x_dec, "data") [6]
        jmp(pin, "stop")
        mov(isr, null)               # framing error, drop this byte
        jmp("idle")
        label("stop")
        push(block)
        jmp("start")

    # SPI target, MSB first, no CS. in_base = MOSI, in_base + 1 = SCK, out_base = MISO.
    # The next MISO bit goes out right after each sampling edge (the controller samples
    # MISO at its own sampling edge, through a synchroniser), and before the first edge.
    @rp2.asm_pio(out_init=P.OUT_LOW, out_shiftdir=P.SHIFT_LEFT, autopull=True, pull_thresh=8,
                 in_shiftdir=P.SHIFT_LEFT, autopush=True, push_thresh=8)
    def spi_rise():                 # modes 0 and 3: sample on the rising edge
        wrap_target()
        out(pins, 1)
        wait(0, pin, 1)
        wait(1, pin, 1)
        in_(pins, 1)
        wrap()

    @rp2.asm_pio(out_init=P.OUT_LOW, out_shiftdir=P.SHIFT_LEFT, autopull=True, pull_thresh=8,
                 in_shiftdir=P.SHIFT_LEFT, autopush=True, push_thresh=8)
    def spi_fall():                 # modes 1 and 2: sample on the falling edge
        wrap_target()
        out(pins, 1)
        wait(1, pin, 1)
        wait(0, pin, 1)
        in_(pins, 1)
        wrap()

    # I2C target (write transfers), open drain by pindirs with the pin value 0.
    # in_base = set_base = SDA, SDA + 1 = SCL = jmp_pin. After every byte it ACKs and
    # stretches SCL for 32 x 16 cycles. The host restarts it before each transfer.
    @rp2.asm_pio(set_init=(P.IN_LOW, P.IN_LOW), in_shiftdir=P.SHIFT_LEFT, autopush=True,
                 push_thresh=8)
    def i2c_target():
        label("idle")
        wait(1, pin, 0)
        wait(0, pin, 0)             # SDA falls ...
        jmp(pin, "byte")            # ... while SCL is high: START
        jmp("idle")
        label("byte")
        set(x, 7)
        label("bit")
        wait(0, pin, 1)
        wait(1, pin, 1)             # SCL rising: sample SDA
        in_(pins, 1)
        jmp(x_dec, "bit")
        wait(0, pin, 1)
        set(pindirs, 3)             # ACK (SDA low) + clock stretch (SCL low)
        set(y, 31)
        label("hold")
        jmp(y_dec, "hold") [15]
        set(pindirs, 1)             # release SCL, keep the ACK
        wait(1, pin, 1)
        wait(0, pin, 1)
        set(pindirs, 0)
        jmp("byte")

    # PS/2 device: one 11-bit frame per TX word (start, 8 data LSB first, odd parity,
    # stop). out_base = DATA, side-set = CLK. Data changes while CLK is high, the host
    # samples on the falling edge. 16/17 cycles per clock phase (40 us at 400 kHz).
    @rp2.asm_pio(out_init=P.OUT_HIGH, sideset_init=P.OUT_HIGH, out_shiftdir=P.SHIFT_RIGHT)
    def ps2_device():
        pull(block).side(1)
        set(x, 10).side(1)
        label("bit")
        out(pins, 1).side(1) [15]
        nop().side(0) [15]
        jmp(x_dec, "bit").side(1)

    # Low-speed USB host line driver. out_base = set_base = D- (GP8), D+ = GP9. Per
    # packet group: a count word (symbols - 1), then 16 two-bit line symbols per word
    # (bit 0 = D-, bit 1 = D+), 8 cycles per symbol (12 MHz = 1.5 Mb/s nominal). After
    # the last symbol (J) it releases the bus and raises IRQ 4 for the receiver. Every
    # group fills whole words (usb_tx_words pads the front with idle J), so autopull
    # stays aligned and no explicit PULL is mixed in.
    @rp2.asm_pio(out_init=(P.IN_HIGH, P.IN_LOW), set_init=(P.IN_HIGH, P.IN_LOW),
                 out_shiftdir=P.SHIFT_RIGHT, autopull=True, pull_thresh=32, fifo_join=P.JOIN_TX)
    def usb_tx():
        out(x, 32)
        set(pins, 1)                # J (D- high)
        set(pindirs, 3)
        label("sym")
        out(pins, 2) [6]
        jmp(x_dec, "sym")
        set(pindirs, 0)             # the pull-up/pull-down hold J
        irq(4)

    # Low-speed USB receiver. in_base = jmp_pin = D-. On IRQ 4 it counts J time in
    # 2-cycle steps (the turnaround), pushes the count, then samples both lines once per
    # bit (8 cycles, 12 MHz) from mid-bit of the first K. 16 samples per word, MSB first.
    @rp2.asm_pio(in_shiftdir=P.SHIFT_LEFT, autopush=True, push_thresh=32, fifo_join=P.JOIN_RX)
    def usb_rx():
        wait(1, irq, 4)
        mov(x, invert(null))
        label("turn")
        jmp(pin, "j")
        jmp("k")
        label("j")
        jmp(x_dec, "turn")
        label("k")
        in_(x, 32)
        wrap_target()
        in_(pins, 2) [7]
        wrap()

    # 10BASE-T half-cell driver: one half-cell (50 ns at 20 MHz) per bit, LSB first.
    @rp2.asm_pio(out_init=P.OUT_LOW, out_shiftdir=P.SHIFT_RIGHT, autopull=True, pull_thresh=32,
                 fifo_join=P.JOIN_TX)
    def eth_tx():
        wrap_target()
        out(pins, 1)
        wrap()

    # 10BASE-T sampler: from the first rising edge, one sample per cycle (60 MHz =
    # 6 samples per bit), 32 per word MSB first; drained by DMA.
    @rp2.asm_pio(in_shiftdir=P.SHIFT_LEFT, autopush=True, push_thresh=32, fifo_join=P.JOIN_RX)
    def eth_sampler():
        wait(1, pin, 0)
        wrap_target()
        in_(pins, 1)
        wrap()

    _PIO.update(uart_rx=uart_rx, spi_rise=spi_rise, spi_fall=spi_fall, i2c_target=i2c_target,
                ps2_device=ps2_device, usb_tx=usb_tx, usb_rx=usb_rx, eth_tx=eth_tx,
                eth_sampler=eth_sampler)
    return _PIO


_PIO_LOADED = []


def _sm(sm_id, prog, freq, **pins):
    kw = {}
    for name, value in pins.items():
        kw[name] = machine.Pin(value) if isinstance(value, int) else value
    _PIO_LOADED.append((sm_id // 4, prog))
    return rp2.StateMachine(sm_id, prog, freq=freq, **kw)


def _pio_close(*sms):
    for sm in sms:
        if sm is not None:
            sm.active(0)
    # Pass each program explicitly: MicroPython's remove_program() with no arg can leave
    # cached program offsets stale when reusing a PIO slot for a different program.
    while _PIO_LOADED:
        pio_n, prog = _PIO_LOADED.pop()
        try:
            rp2.PIO(pio_n).remove_program(prog)
        except Exception:  # noqa: BLE001 - already removed
            pass
    for n in range(3):
        try:
            rp2.PIO(n).remove_program()
        except Exception:  # noqa: BLE001 - PIO2 may not exist on an RP2040 build
            pass


def _pio_irq_clear(pio, flag):
    machine.mem32[_PIO_BASE[pio] + 0x30] = 1 << flag


def _dma_pio(sm_id, buf, nwords, rx):
    """DMA between buf (bytearray, 32-bit words) and a PIO FIFO; returns the channel."""
    pio, k = sm_id // 4, sm_id % 4
    dma = rp2.DMA()
    if rx:
        ctrl = dma.pack_ctrl(size=2, inc_read=False, inc_write=True, treq_sel=pio * 8 + 4 + k)
        dma.config(read=_PIO_BASE[pio] + 0x20 + 4 * k, write=buf, count=nwords, ctrl=ctrl,
                   trigger=True)
    else:
        ctrl = dma.pack_ctrl(size=2, inc_read=True, inc_write=False, treq_sel=pio * 8 + k)
        dma.config(read=buf, write=_PIO_BASE[pio] + 0x10 + 4 * k, count=nwords, ctrl=ctrl,
                   trigger=True)
    return dma


def _words_to_buf(words):
    buf = bytearray(4 * len(words))
    for i, w in enumerate(words):
        struct.pack_into("<I", buf, 4 * i, w & 0xFFFFFFFF)
    return buf


# ====================================================================== stage 2
UART_MESSAGE = b"ProtoCore v2 UART @ 1 Mb/s!\r\n"
SPI_BYTES = (0x96, 0x3C, 0xA5, 0x0F, 0x81, 0x7E)
SPI_CLKDIV = 8                      # 4 ticks per half SCK -> 625 kHz
I2C_ADDR = 0x52
I2C_PAYLOAD = (0x35, 0xC7, 0x01)
I2C_CLKDIV = 160                    # 4 us engine ticks -> SCL about 25 kHz
I2C_PIO_HZ = 2_000_000              # stretch = 32 x 16 cycles = 256 us
I2C_STRETCH_US = 256
PS2_FRAMES = ((0x1C, False), (0xF0, False), (0x1C, False), (0x5A, True), (0x29, False),
              (0x5A, False))        # (scan code, corrupt parity)
BRIDGE_MESSAGE = b"Bridge!\n"       # 8 bytes: the SPI engine's RX FIFO holds every reply
BRIDGE_SPI_CLKDIV = 2               # 16 clocks per SPI bit


def ps2_frame(code, bad_parity=False):
    """11-bit PS/2 frame word, LSB = start bit."""
    parity = 1 ^ (sum(lsb_bits(code)) & 1) ^ int(bool(bad_parity))
    bits = [0] + lsb_bits(code) + [parity, 1]
    return sum(b << n for n, b in enumerate(bits))


def spi_hz(clkdiv):
    """spi_master.pasm spends four engine ticks on each half of SCK."""
    return CHIP_HZ // (8 * max(1, clkdiv))


def spi_mosi_edges(data, idle=0):
    """MOSI transitions of an MSB-first SPI stream that starts at `idle` and holds the
    last bit between bytes: [(byte index, bit index, new level)]."""
    out, level = [], idle
    for i, byte in enumerate(data):
        for j in range(8):
            b = byte >> (7 - j) & 1
            if b != level:
                out.append((i, j, b))
                level = b
    return out


def _s2_uart(res, bench):
    bench.need_hw()
    d = bench.drv
    Pin = machine.Pin
    bench.reset()
    _load(d, 0, fw.program("uart_rx"), clkdiv=5, in_base=0, jmp_pin=0, in_right=True)
    _load(d, 1, fw.program("uart_tx"), clkdiv=5, out_base=1, sideset_pin=1, out_right=True)
    d.write_reg(G["PIN_OWNER_LO"], 1 << 2)        # uio1 -> SM1
    p0, p1 = PEER_PINS[0], PEER_PINS[1]
    Pin(p1, Pin.IN, Pin.PULL_UP)
    uart = machine.UART(UART_ID, baudrate=UART_BAUD, tx=Pin(p0), rx=Pin(UART_UNUSED_RX))
    sm = None
    try:
        sm = _sm(SM_PEER, _pio_programs()["uart_rx"], 8 * UART_BAUD, in_base=p1, jmp_pin=p1)
        d.write_reg(G["CTRL"], 0x33)
        bench.wait_us(200)
        sm.active(1)
        rx, tx = bytearray(), bytearray()
        for i in range(0, len(UART_MESSAGE), 8):
            chunk = UART_MESSAGE[i:i + 8]
            uart.write(chunk)
            rx.extend(_get_n(bench, 0, len(chunk)))
            # Exercise TX even when RX lost data. Both FIFOs hold eight bytes.
            for byte in chunk:
                if not d.put(1, byte):
                    raise OSError("SM1 TX FIFO full")
            bench.poll(lambda: sm.rx_fifo() >= len(chunk), 20000, 50)
            while sm.rx_fifo():
                tx.append(sm.get() >> 24 & 255)
        res.check("uart.rx.1mbps", bytes(rx) == UART_MESSAGE,
                  "Pico TX GP%d -> uio0 -> SM0: %d/%d bytes %s" % (p0, len(rx), len(UART_MESSAGE),
                                                               "match" if bytes(rx) == UART_MESSAGE
                                                               else hexs(rx)))
        res.check("uart.tx.1mbps", bytes(tx) == UART_MESSAGE,
                  "SM1 -> uio1 -> Pico PIO RX GP%d: %d/%d bytes %s" % (p1, len(tx), len(UART_MESSAGE),
                                                               "match" if bytes(tx) == UART_MESSAGE
                                                               else hexs(tx)))
    finally:
        _pio_close(sm)
        uart.deinit()
        d.write_reg(G["CTRL"], 0)
        bench.release_peers()


def _s2_spi(res, bench):
    bench.need_hw()
    d = bench.drv
    Pin = machine.Pin
    progs = _pio_programs()
    p = fw.program("spi_master")
    for mode in range(4):
        cpha, cpol = mode & 1, mode >> 1
        bench.reset()
        _load(d, 0, p, wrap_bot=p.labels["cpha%d" % cpha], wrap_top=p.labels["end%d" % cpha],
              clkdiv=SPI_CLKDIV, out_base=0, in_base=2, sideset_pin=1)
        d.write_reg(G["OD_MASK"], cpol << 9)      # invert SCK (uio1) for CPOL = 1
        p0, p1, p2 = PEER_PINS[0], PEER_PINS[1], PEER_PINS[2]
        Pin(p0, Pin.IN, Pin.PULL_DOWN)
        Pin(p1, Pin.IN, Pin.PULL_UP if cpol else Pin.PULL_DOWN)
        d.enable(0, restart=True)                 # SCK now driven at its idle level
        bench.wait_us(50)
        prog = progs["spi_rise"] if mode in (0, 3) else progs["spi_fall"]
        sm = _sm(SM_PEER, prog, SYS_HZ, in_base=p0, out_base=p2)
        try:
            replies = [b ^ 0xFF for b in SPI_BYTES]
            sent, mosi, miso = list(SPI_BYTES), [], []
            for i in range(0, len(sent), 4):
                group = sent[i:i + 4]
                for b in replies[i:i + 4]:
                    sm.put(b << 24)
                sm.active(1)
                for b in group:
                    d.put(0, b)
                miso += _get_n(bench, 0, len(group))
                while sm.rx_fifo():
                    mosi.append(sm.get() & 0xFF)
            ok = mosi == sent and miso == replies
            res.check("spi.mode%d" % mode, ok, "CPOL=%d CPHA=%d %d Hz: MOSI %s / MISO %s"
                      % (cpol, cpha, spi_hz(SPI_CLKDIV), hexs(mosi), hexs(miso)))
        finally:
            _pio_close(sm)
            d.write_reg(G["CTRL"], 0)
            bench.release_peers()


def _s2_i2c(res, bench):
    bench.need_hw()
    d = bench.drv
    Pin = machine.Pin
    progs = _pio_programs()
    bench.reset()
    _zero_sram(d)
    p = fw.program("i2c_master")
    _load(d, 0, p, clkdiv=I2C_CLKDIV, out_base=0, in_base=0, sideset_pin=1)
    d.write_reg(G["OD_MASK"], 3)                  # open-drain SDA (uio0) and SCL (uio1)
    p0, p1 = PEER_PINS[0], PEER_PINS[1]
    Pin(p0, Pin.IN, Pin.PULL_UP)                   # internal pull-ups only
    Pin(p1, Pin.IN, Pin.PULL_UP)
    sm = None
    try:
        d.enable(0, restart=True)
        bench.wait_us(100)
        for b in (0, I2C_ADDR << 1):              # address only, nobody home
            d.put(0, b)
        nack = _get_n(bench, 0, 1)
        res.check("i2c.nack", nack == [1], "address 0x%02X with no target -> %s"
                  % (I2C_ADDR, "NACK" if nack == [1] else nack))
        sm = _sm(SM_PEER, progs["i2c_target"], I2C_PIO_HZ, in_base=p0, set_base=p0, jmp_pin=p1)
        sm.active(1)
        d.la_arm(presc=CHIP_HZ // 1000000 - 1, trig_mode=0, post=0, cap_mask=0x03)  # 1 us ticks
        frame = [I2C_ADDR << 1] + list(I2C_PAYLOAD)
        d.put(0, len(I2C_PAYLOAD))
        for b in frame:
            d.put(0, b)
        acks = _get_n(bench, 0, len(frame), 200000)
        got = []
        while sm.rx_fifo():
            got.append(sm.get() & 0xFF)
        res.check("i2c.write", acks == [0] * len(frame) and got == frame,
                  "controller ACKs %s, target received %s" % (acks, hexs(got)))
        bench.wait_us(2000)
        d.la_stop()
        lows = []
        prev = None
        for value, dt in d.rle_decode(d.la_read()):
            if prev is not None and dt is not None and not prev & 2:
                lows.append(dt)
            prev = value
        longest = max(lows) if lows else 0
        res.check("i2c.stretch", longest >= I2C_STRETCH_US * 8 // 10,
                  "longest SCL low %d us (target stretch %d us, internal pull-ups only)"
                  % (longest, I2C_STRETCH_US))
    finally:
        _pio_close(sm)
        d.write_reg(G["CTRL"], 0)
        bench.release_peers()


def _s2_i2c_read(res, bench):
    """Register writes and reads against the RP2350's own I2C peripheral as the target."""
    bench.need_hw()
    d = bench.drv
    Pin = machine.Pin
    sda, scl = PEER_PINS[0], PEER_PINS[1]           # I2C0 on both wirings
    for hz in (100000, 400000):
        bench.reset()
        mem = bytearray(range(100, 116))
        target = machine.I2CTarget(0, I2C_ADDR, mem=mem, sda=Pin(sda), scl=Pin(scl))
        try:
            for p in (sda, scl):                    # internal pull-ups only
                Pin(p, Pin.ALT, pull=Pin.PULL_UP, alt=Pin.ALT_I2C)
            i2c = pcd.I2cController(d, fw.program("i2c_transfer"))
            i2c.start(hz)
            wrote = i2c.transfer(I2C_ADDR, b"\x03\xa5\x5a\x00\xff")
            got = i2c.transfer(I2C_ADDR, b"\x02", read=6)
            missing = i2c.transfer(I2C_ADDR ^ 0x63, b"\x00")
            again = i2c.transfer(I2C_ADDR, b"\x0f", read=1)
        finally:
            target.deinit()
            d.write_reg(G["CTRL"], 0)
            bench.release_peers()
        want = b"\x66\xa5\x5a\x00\xff\x6b"
        res.check("i2c_read.%dk" % (hz // 1000), wrote == b"" and got == want and
                  bytes(mem[2:8]) == want and missing is None and again == b"\x73",
                  "wrote 4, read back %s, absent address %s" % (hexs(got or b""), missing))


def _s2_ps2(res, bench):
    bench.need_hw()
    d = bench.drv
    progs = _pio_programs()
    bench.reset()
    _load(d, 0, fw.program("ps2_rx"), clkdiv=4, in_base=0, jmp_pin=0, in_right=True,
          btu_cfg=0x40, crc_poly=1, crc_init=0)
    d.enable(0, restart=True)
    sm = _sm(SM_PEER, progs["ps2_device"], 400_000, out_base=PEER_PINS[0], sideset_base=PEER_PINS[1])
    try:
        sm.active(1)
        for code, bad in PS2_FRAMES:
            sm.put(ps2_frame(code, bad))
        want = [code for code, bad in PS2_FRAMES if not bad]
        got = _get_n(bench, 0, len(want), 200000)
        bench.wait_us(2000)
        extra = d.get(0)
        res.check("ps2.rx", got == want and extra is None,
                  "%d frames at 12 kHz (1 bad parity dropped): %s" % (len(PS2_FRAMES), hexs(got)))
    finally:
        _pio_close(sm)
        d.write_reg(G["CTRL"], 0)
        bench.release_peers()


def _s2_bridge(res, bench):
    bench.need_hw()
    d = bench.drv
    Pin = machine.Pin
    progs = _pio_programs()
    bench.reset()
    _zero_sram(d)
    spi, sniff = fw.program("spi_master"), fw.program("bridge_sniffer")
    _load(d, 0, fw.program("uart_rx"), clkdiv=5, in_base=0, jmp_pin=0, in_right=True)
    _load(d, 1, spi, wrap_bot=spi.labels["cpha0"], wrap_top=spi.labels["end0"],
          clkdiv=BRIDGE_SPI_CLKDIV, out_base=1, in_base=3, sideset_pin=2, tx_src=3)
    _load(d, 2, sniff, wrap_bot=sniff.labels["sniff"], wrap_top=sniff.labels["snifend"],
          in_base=1, btu_cfg=0x2000)              # tap_internal: watches MOSI (uio1)
    d.write_reg(G["PIN_OWNER_LO"], 1 << 2 | 1 << 4)   # uio1 (MOSI), uio2 (SCK) -> SM1
    edges = spi_mosi_edges(BRIDGE_MESSAGE)
    if edges and edges[0][2] == 1:
        edges = edges[1:]                         # the sniffer starts on a falling edge
    d.dma_setup("B", 2, False, 256, len(edges))
    p0, p1, p2, p3 = PEER_PINS[0], PEER_PINS[1], PEER_PINS[2], PEER_PINS[3]
    for g in (p1, p2):
        Pin(g, Pin.OUT, value=0)                  # discharge before pull-down (RP2350-E9)
    Pin(p1, Pin.IN, Pin.PULL_DOWN)
    Pin(p2, Pin.IN, Pin.PULL_DOWN)
    sm = uart = dma_tx = dma_rx = None
    try:
        uart = machine.UART(UART_ID, baudrate=UART_BAUD, tx=Pin(p0), rx=Pin(UART_UNUSED_RX))
        d.write_reg(G["CTRL"], 0x77)              # restart + run SM0..SM2
        bench.wait_us(100)
        sm = _sm(SM_PEER, progs["spi_rise"], SYS_HZ, in_base=p1, out_base=p3)
        replies = [b ^ 0x5A for b in BRIDGE_MESSAGE]
        tx_buf = _words_to_buf([b << 24 for b in replies])
        rx_buf = bytearray(4 * len(BRIDGE_MESSAGE))
        dma_tx = _dma_pio(SM_PEER, tx_buf, len(replies), rx=False)
        dma_rx = _dma_pio(SM_PEER, rx_buf, len(BRIDGE_MESSAGE), rx=True)
        sm.active(1)
        uart.write(BRIDGE_MESSAGE)                # the host does nothing until it is over
        t0 = _now_us()
        while (dma_tx.active() or dma_rx.active()) and _elapsed_us(t0) < 20000:
            pass
        got_n = len(BRIDGE_MESSAGE) - dma_rx.count
        mosi = [struct.unpack_from("<I", rx_buf, 4 * i)[0] & 0xFF for i in range(got_n)]
        st = bench.poll(lambda: d.dma_status("B")["done"] and d.dma_status("B"), 20000)
        miso = _get_n(bench, 1, len(BRIDGE_MESSAGE))
        res.check("bridge.uart_to_spi", bytes(mosi) == BRIDGE_MESSAGE,
                  "UART 1 Mb/s -> SM0 -> linked SM1 -> SPI %d Hz: %s"
                  % (spi_hz(BRIDGE_SPI_CLKDIV), hexs(mosi)))
        res.check("bridge.spi_miso", miso == replies, "SM1 RX FIFO (target replies): %s"
                  % hexs(miso))
        count = d.dma_status("B")["count"]
        ts = le_bytes(d.sram_read(0, 128, (len(edges) + 1) // 2 + 1), len(edges))
        bit = 8 * BRIDGE_SPI_CLKDIV
        bad = 0
        for k in range(1, len(edges)):
            (i0, j0, _), (i1, j1, _) = edges[k - 1], edges[k]
            if i0 == i1 and ((ts[k] - ts[k - 1]) & 255) != (bit * (j1 - j0)) & 255:
                bad += 1
        res.check("bridge.sniffer", bool(st) and count == len(edges) and bad == 0,
                  "SM2 edge timestamps via DMA-B: %d/%d MOSI edges, %d bad intra-byte deltas "
                  "(%d clocks per bit)" % (count, len(edges), bad, bit))
    finally:
        if dma_tx is not None:
            dma_tx.close()
        if dma_rx is not None:
            dma_rx.close()
        if uart is not None:
            uart.deinit()
        _pio_close(sm)
        d.write_reg(G["CTRL"], 0)
        bench.release_peers()


def stage2_digital_peers(bench=None):
    """UART 1 Mb/s both ways, SPI modes 0-3, open-drain I2C with stretching, PS/2 RX and
    the host-free UART -> SPI bridge with an edge sniffer."""
    bench = bench or default_bench()
    res = Results("2 (digital peers)", bench)
    bench.log("== Stage 2: UART, SPI, I2C, PS/2, UART->SPI bridge")
    res.run("uart", _s2_uart, bench)
    res.run("spi", _s2_spi, bench)
    res.run("i2c", _s2_i2c, bench)
    res.run("i2c_read", _s2_i2c_read, bench)
    res.run("ps2", _s2_ps2, bench)
    res.run("bridge", _s2_bridge, bench)
    res.summary()
    return res


# ====================================================================== stage 3
S3_PAYLOAD = b"ProtoCore v2 DMA"
S3_TX_BASE, S3_RX1_BASE, S3_RX2_BASE = 0, 64, 128     # bank-0 byte addresses
S3_BYTE_CLOCKS = 18                                   # firmware/bench_dma_loopback.pasm
S3_LA_FLAG = 2


def la_edge_summary(runs_, first, last):
    """Transitions per uio bit across runs_[first..last] (values only)."""
    counts = [0] * 8
    for k in range(first + 1, last + 1):
        diff = runs_[k - 1][0] ^ runs_[k][0]
        for b in range(8):
            counts[b] += diff >> b & 1
    return counts


def _s3_dma(res, bench):
    d = bench.drv
    n = len(S3_PAYLOAD)
    fcs = crc32(S3_PAYLOAD).to_bytes(4, "little")
    frame = S3_PAYLOAD + fcs
    bench.reset()
    bench.release_peers(machine.Pin.PULL_DOWN if bench.hw else None)
    _zero_sram(d)
    d.sram_write(0, S3_TX_BASE // 2, le_words(S3_PAYLOAD))
    _load(d, 0, fw.program("bench_dma_loopback", "tx"))
    _load(d, 1, fw.program("bench_dma_loopback", "rx"), in_base=0)
    d.la_arm(presc=0, trig_mode=2, trig_flag=S3_LA_FLAG, post=0, cap_mask=0xFF)
    d.write_reg(G["CTRL"], 0x33)                  # restart + run (a restart empties the FIFOs)
    d.crc32_config("A", append_fcs=True)
    d.dma_setup("B", 1, False, S3_RX1_BASE, n + 4)
    d.dma_setup("A", 0, True, S3_TX_BASE, n)
    st_a, st_b = d.dma_wait("A"), d.dma_wait("B")
    rx1 = le_bytes(d.sram_read(0, S3_RX1_BASE // 2, (n + 5) // 2), n + 4)
    res.check("dma.fcs_append", rx1 == frame and st_a["count"] == n and
              st_b["count"] == n + 4 and not st_b["ovf"],
              "DMA-A %d B + FCS -> SM0 -> uio[7:0] -> SM1 -> DMA-B %d B; FCS %s (want %s)"
              % (st_a["count"], st_b["count"], hexs(rx1[n:]), hexs(fcs)))

    # logic analyzer (bank 1): the bytes on uio[7:0], 18 clocks each
    la = d.la_status()
    d.la_stop()
    words = d.la_read()
    rl = d.rle_decode(words)
    want = runs(frame)
    vals = [v for v, _ in rl]
    wv = [v for v, _ in want]
    start = -1
    for i in range(len(vals) - len(wv) + 1):
        if vals[i:i + len(wv)] == wv:
            start = i
            break
    timing_bad = -1
    if start >= 0:
        timing_bad = sum(1 for j in range(len(want) - 1)
                         if rl[start + j + 1][1] != want[j][1] * S3_BYTE_CLOCKS)
    res.check("la.capture", la["triggered"] and start >= 0 and timing_bad == 0,
              "flag-%d trigger=%d, %d words, %d runs; frame found at run %d, %d run lengths "
              "off the %d-clock byte period" % (S3_LA_FLAG, la["triggered"], len(words),
                                                len(rl), start, timing_bad, S3_BYTE_CLOCKS))
    if start >= 0:
        last = start + len(want) - 1
        counts = la_edge_summary(rl, start, last)
        bench.log("    LA edge summary (DL16 CH0..CH7 = uio0..uio7, first payload byte = 0 ns):")
        bench.log("      transitions per pin: " + " ".join("uio%d=%d" % (b, counts[b])
                                                          for b in range(8)))
        bench.log("      total %d transitions over %d ns (%d runs x %d ns per byte)"
                  % (sum(counts), (len(frame) - 1) * S3_BYTE_CLOCKS * 25, len(want),
                     S3_BYTE_CLOCKS * 25))
        t = 0
        for j in range(min(len(want), 8)):
            bench.log("      t=%6d ns  uio=0x%02X  (%d byte%s)" % (t, want[j][0], want[j][1],
                                                               "s" if want[j][1] > 1 else ""))
            t += want[j][1] * S3_BYTE_CLOCKS * 25

    # second pass: frame + FCS back through the chain, CRC-32 residue check on DMA-B
    d.write_reg(G["EVT_REG"], 0xF)
    d.crc32_config("B")
    d.dma_setup("B", 1, False, S3_RX2_BASE, n + 4)
    d.dma_setup("A", 0, True, S3_RX1_BASE, n + 4)
    d.dma_wait("A")
    d.dma_wait("B")
    evt = d.read_reg(G["EVT_REG"])
    val = d.crc32_value()
    rx2 = le_bytes(d.sram_read(0, S3_RX2_BASE // 2, (n + 5) // 2), n + 4)
    ok_bit = evt >> isa.EVENTS["CRC32_OK"] & 1
    res.check("crc32.residue", ok_bit and val == 0xDEBB20E3 and rx2 == frame,
              "EVT_CRC32_OK=%d CRC32_VAL=0x%08X (residue 0xDEBB20E3), EVT=0x%X"
              % (ok_bit, val, evt))
    d.write_reg(G["CTRL"], 0)


def stage3_dma_crc_la(bench=None):
    """Bank-0 DMA through SM0/SM1 over uio[7:0] with hardware CRC-32 (append, then residue)
    while the bank-1 RLE logic analyzer records the pins."""
    bench = bench or default_bench()
    res = Results("3 (DMA + CRC-32 + LA)", bench)
    bench.log("== Stage 3: DMA loopback over uio[7:0], CRC-32 FCS, RLE logic analyzer")
    res.run("dma", _s3_dma, bench)
    res.summary()
    return res


# ====================================================================== stage 4: USB codec
USB_J, USB_K, USB_SE0 = 0b01, 0b10, 0b00      # bit 0 = D- (uio0/GP8), bit 1 = D+ (uio1/GP9)
USB_PIDS = {"OUT": 0xE1, "IN": 0x69, "SETUP": 0x2D, "DATA0": 0xC3, "DATA1": 0x4B,
            "ACK": 0xD2, "NAK": 0x5A}
USB_PID_NAMES = {}
for _k, _v in USB_PIDS.items():
    USB_PID_NAMES[_v] = _k
USB_SYNC_BITS = lsb_bits(0x80)
USB_RX_HZ = 12_000_000                         # 8 cycles per bit
USB_DEVICE_DESCRIPTOR = bytes((0x12, 0x01, 0x10, 0x01, 0xFF, 0x00, 0x00, 0x08,
                               0xC0, 0x16, 0xD9, 0x05, 0x00, 0x01, 0x01, 0x02, 0x00, 0x01))
USB_GET_DEVICE_DESCRIPTOR = bytes((0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x12, 0x00))
USB_NEW_ADDRESS = 5


def usb_token(pid, address, endpoint=0):
    lo, hi = pcd.usb_token_bytes(address, endpoint)
    return bytes((USB_PIDS[pid], lo, hi))


def usb_data(pid, payload):
    crc = pcd.usb_crc16(payload)
    return bytes((USB_PIDS[pid],)) + bytes(payload) + bytes((crc & 255, crc >> 8))


def usb_handshake(pid):
    return bytes((USB_PIDS[pid],))


def usb_line(packet):
    """Packet bytes -> line symbols: SYNC, NRZI with stuffing after six ones, EOP."""
    out, level, ones = [], USB_J, 0
    for b in USB_SYNC_BITS + [bit for byte in packet for bit in lsb_bits(byte)]:
        if not b:
            level ^= 3
        out.append(level)
        ones = ones + 1 if b else 0
        if ones == 6:
            level ^= 3
            out.append(level)
            ones = 0
    return out + [USB_SE0, USB_SE0, USB_J]


def usb_symbols(packets, gap=4):
    """Back-to-back packets separated by `gap` idle J bit times."""
    out = []
    for i, p in enumerate(packets):
        if i:
            out += [USB_J] * gap
        out += usb_line(p)
    return out


def usb_tx_words(symbols):
    """usb_tx FIFO words: symbol count - 1, then 16 symbols per word (LSB first). The
    front is padded with idle J (driven while the bus idles at J anyway) to whole words."""
    symbols = [USB_J] * (-len(symbols) % 16) + list(symbols)
    words = [len(symbols) - 1]
    for i in range(0, len(symbols), 16):
        w = 0
        for n, s in enumerate(symbols[i:i + 16]):
            w |= s << (2 * n)
        words.append(w)
    return words


def usb_rx_words(turn_count, symbols):
    """Inverse of usb_decode's input (for tests): the usb_rx FIFO words."""
    words = [0xFFFFFFFF - turn_count]
    for i in range(0, len(symbols), 16):
        group = list(symbols[i:i + 16])
        group += [group[-1]] * (16 - len(group))
        w = 0
        for s in group:
            w = w << 2 | s
        words.append(w)
    return words


def usb_turnaround_bits(count):
    """Bit times from the host's SE0 -> J to the device's first K (+-0.25 bit). usb_tx
    spends 8 cycles on the J symbol and 2 on releasing the bus and raising IRQ 4;
    usb_rx wakes and loads X in 2 more, then counts 2 cycles per step: K arrives
    11 + 2 * count cycles after SE0 -> J, at 8 cycles per bit."""
    return (11 + 2 * count) / 8.0


def usb_decode(words):
    """usb_rx FIFO words -> {"turn": bit times, "pid": int, "name": str, "payload": bytes,
    "crc_ok": bool} or {"error": str}."""
    if len(words) < 2:
        return {"error": "no reply"}
    count = 0xFFFFFFFF - words[0]
    symbols = []
    for w in words[1:]:
        for i in range(15, -1, -1):
            symbols.append(w >> (2 * i) & 3)
    bits, prev, ones = [], USB_J, 0
    for i, s in enumerate(symbols):
        if s == USB_SE0:
            if symbols[i:i + 3] != [USB_SE0, USB_SE0, USB_J]:
                return {"error": "malformed EOP"}
            if ones == 6:
                return {"error": "missing stuffed bit"}
            if len(bits) % 8:
                return {"error": "partial byte before EOP"}
            break
        if s not in (USB_J, USB_K):
            return {"error": "illegal SE1"}
        b = 1 if s == prev else 0
        prev = s
        if ones == 6:
            if b:
                return {"error": "bit stuffing violation"}
            ones = 0
            continue
        bits.append(b)
        ones = ones + 1 if b else 0
    else:
        return {"error": "no EOP in %d bit samples" % len(symbols)}
    if bits[:8] != USB_SYNC_BITS:
        return {"error": "bad SYNC %s" % bits[:8]}
    data = bytes(sum(bits[8 + i + j] << j for j in range(8)) for i in range(0, len(bits) - 8, 8))
    if not data:
        return {"error": "no PID"}
    pid = data[0]
    out = {"turn": usb_turnaround_bits(count), "pid": pid,
           "name": USB_PID_NAMES.get(pid, "0x%02X" % pid), "payload": b"", "crc_ok": True}
    if (pid >> 4) ^ (pid & 15) != 15:
        out["error"] = "PID check field"
    elif pid in (USB_PIDS["ACK"], USB_PIDS["NAK"]):
        if len(data) != 1:
            out["error"] = "unexpected handshake data"
    elif pid in (USB_PIDS["DATA0"], USB_PIDS["DATA1"]):
        if len(data) > 11:
            out["error"] = "oversized low-speed data packet"
        elif len(data) < 3:
            out["error"] = "short data packet"
        else:
            out["payload"] = data[1:-2]
            out["crc_ok"] = pcd.usb_crc16(data[1:-2]) == (data[-2] | data[-1] << 8)
    else:
        out["error"] = "unexpected reply PID"
    return out


# ====================================================================== stage 4: USB host
class UsbHost:
    """RP2350 PIO low-speed USB host on GP8 (D-) / GP9 (D+). TX at 12 MHz * (1 + drift),
    RX always at the nominal 12 MHz."""

    def __init__(self, bench, drift=0.0):
        Pin = machine.Pin
        progs = _pio_programs()
        self.bench = bench
        p0, p1 = PEER_PINS[0], PEER_PINS[1]
        Pin(p0, Pin.IN, Pin.PULL_UP)               # idle J: D- pulled up (LS device side)
        Pin(p1, Pin.IN, Pin.PULL_DOWN)
        self.tx = _sm(SM_USB_TX, progs["usb_tx"], int(USB_RX_HZ * (1 + drift)), out_base=p0,
                      set_base=p0)
        self.rx = _sm(SM_USB_RX, progs["usb_rx"], USB_RX_HZ, in_base=p0, jmp_pin=p0)
        self.tx.active(1)

    def close(self):
        _pio_close(self.tx, self.rx)

    def send(self, packets, reply=True, timeout_us=10000):
        rx = self.rx
        rx.active(0)
        rx.restart()
        while rx.rx_fifo():
            rx.get()
        _pio_irq_clear(SM_USB_RX // 4, 4)
        if reply:
            rx.active(1)
        symbols = usb_symbols(packets)
        for w in usb_tx_words(symbols):
            self.tx.put(w)
        if not reply:
            _sleep_us(len(symbols) * 2 // 3 + 50)
            return None
        words = []
        t0 = _now_us()
        while _elapsed_us(t0) < timeout_us:
            if rx.rx_fifo():
                words.append(rx.get())
                # An EOP starting in either of the last two slots needs
                # one more FIFO word to verify both SE0 samples and J.
                if len(words) > 1 and (_has_se0(words[-1], 2) or
                                       len(words) > 2 and _has_se0(words[-2])):
                    break
        rx.active(0)
        return usb_decode(words)

    def in_(self, address, tries=50):
        """IN token, retried on NAK; returns the decoded reply or an error dict."""
        r = None
        for _ in range(tries):
            r = self.send([usb_token("IN", address)])
            if not _usb_ok(r, "NAK"):
                return r
            _sleep_us(200)
        return r


def _has_se0(word, skip_last=0):
    for i in range(skip_last, 16):
        if not (word >> (2 * i)) & 3:
            return True
    return False


def _usb_ok(r, name, payload=None):
    return (r is not None and "error" not in r and r["name"] == name and r["crc_ok"] and
            1.5 <= r["turn"] <= 7.0 and (payload is None or r["payload"] == bytes(payload)))


def _usb_desc(r):
    if r is None:
        return "no reply"
    if "error" in r and "pid" not in r:
        return r["error"]
    s = "%s turnaround %.2f bit" % (r["name"], r["turn"])
    if r.get("payload"):
        s += " [%s] CRC16 %s" % (hexs(r["payload"], 8), "ok" if r["crc_ok"] else "BAD")
    return s + (" (%s)" % r["error"] if "error" in r else "")


def _s4_usb(res, bench):
    bench.need_hw()
    d = bench.drv
    bench.reset()
    _zero_sram(d)
    dev = pcd.UsbLsDevice(d, {"link": fw.program("usb_ls_device", "link"),
                              "proto": fw.program("usb_ls_device", "proto")})
    host = None
    try:
        host = UsbHost(bench, 0.0)
        dev.start(0)
        bench.wait_us(1000)
        # GET_DESCRIPTOR(device): SETUP stage
        r = host.send([usb_token("SETUP", 0), usb_data("DATA0", USB_GET_DEVICE_DESCRIPTOR)])
        res.check("usb.setup.ack", _usb_ok(r, "ACK"), _usb_desc(r))
        setup = bench.poll(dev.poll_setup, 20000)
        res.check("usb.setup.ring", setup and setup.get("bRequest") == 6 and
                  setup.get("wValue") == 0x0100 and setup.get("wLength") == 18,
                  "SIE -> DMA-B ring: %s" % setup)
        d.sram_write(0, 0, le_words(USB_DEVICE_DESCRIPTOR))
        dev.arm_in(0, len(USB_DEVICE_DESCRIPTOR))
        # data stage: DATA1 chunk 0, lost ACK -> replay, then ACK each chunk
        first = host.in_(0)
        again = host.in_(0)
        res.check("usb.in.data1", _usb_ok(first, "DATA1", USB_DEVICE_DESCRIPTOR[:8]),
                  _usb_desc(first))
        if not res.check("usb.lost_ack.replay", _usb_ok(again, "DATA1", USB_DEVICE_DESCRIPTOR[:8]),
                         "no ACK, IN again -> %s" % _usb_desc(again)):
            return
        host.send([usb_handshake("ACK")], reply=False)
        got = bytearray(again["payload"])
        pids = [again["name"]]
        while len(got) < len(USB_DEVICE_DESCRIPTOR):
            r = host.in_(0)
            expected = "DATA0" if len(pids) % 2 else "DATA1"
            if not _usb_ok(r, expected, USB_DEVICE_DESCRIPTOR[len(got):len(got) + 8]):
                break
            got += r["payload"]
            pids.append(r["name"])
            host.send([usb_handshake("ACK")], reply=False)
        vid = got[8] | got[9] << 8 if len(got) >= 12 else -1
        pid = got[10] | got[11] << 8 if len(got) >= 12 else -1
        res.check("usb.descriptor", bytes(got) == USB_DEVICE_DESCRIPTOR and
                  pids == ["DATA1", "DATA0", "DATA1"],
                  "%d bytes in %s, VID 0x%04X PID 0x%04X" % (len(got), "/".join(map(str, pids)),
                                                             vid, pid))
        # status stage (OUT, zero-length DATA1)
        r = host.send([usb_token("OUT", 0), usb_data("DATA1", b"")])
        res.check("usb.status_out.ack", _usb_ok(r, "ACK"), _usb_desc(r))
        dev.abort_in()
        # SET_ADDRESS(5)
        req = bytes((0x00, 0x05, USB_NEW_ADDRESS, 0, 0, 0, 0, 0))
        r = host.send([usb_token("SETUP", 0), usb_data("DATA0", req)])
        setup = bench.poll(dev.poll_setup, 20000)
        res.check("usb.set_address.setup", _usb_ok(r, "ACK") and setup and
                  setup.get("bRequest") == 5 and setup.get("wValue") == USB_NEW_ADDRESS,
                  "%s, ring %s" % (_usb_desc(r), setup))
        dev.arm_status_in()
        r = host.in_(0)
        if not res.check("usb.set_address.status", _usb_ok(r, "DATA1", b""),
                         "zero-length " + _usb_desc(r)):
            return
        host.send([usb_handshake("ACK")], reply=False)
        acked = bench.poll(dev.status_acked, 20000)
        if acked:
            dev.set_address(USB_NEW_ADDRESS)
        dev.abort_in()
        r_new = host.send([usb_token("IN", USB_NEW_ADDRESS)])
        r_old = host.send([usb_token("IN", 0)])
        res.check("usb.address", acked and _usb_ok(r_new, "NAK") and
                  r_old.get("error") == "no reply",
                  "status ACK seen=%s; IN addr %d -> %s; IN addr 0 -> %s"
                  % (bool(acked), USB_NEW_ADDRESS, _usb_desc(r_new), _usb_desc(r_old)))
        host.close()
        host = None
        # host clock drift: SETUP + IN at -2 % and +2 %
        for drift in (-0.02, 0.02):
            host = UsbHost(bench, drift)
            r = host.send([usb_token("SETUP", USB_NEW_ADDRESS),
                           usb_data("DATA0", USB_GET_DEVICE_DESCRIPTOR)])
            setup = bench.poll(dev.poll_setup, 20000)
            ok = _usb_ok(r, "ACK") and setup and setup.get("bRequest") == 6
            if ok:
                dev.arm_in(0, len(USB_DEVICE_DESCRIPTOR))
                r = host.in_(USB_NEW_ADDRESS)
                ok = _usb_ok(r, "DATA1", USB_DEVICE_DESCRIPTOR[:8])
                if ok:
                    host.send([usb_handshake("ACK")], reply=False)
            dev.abort_in()
            res.check("usb.drift%+d%%" % round(drift * 100), ok,
                      "host TX at %.2f MHz: %s" % (USB_RX_HZ * (1 + drift) / 8e6, _usb_desc(r)))
            host.close()
            host = None
    finally:
        if host is not None:
            host.close()
        d.write_reg(G["CTRL"], 0)
        bench.release_peers()


# ====================================================================== stage 4: 10BASE-T codec
ETH_HOST_MAC = b"\x02\x00\x00\x00\xbe\xef"
ETH_HOST_IP = bytes((10, 0, 0, 1))
ETH_DUT_MAC = b"\x02\x00\x00\xc0\xff\xee"
ETH_DUT_IP = bytes((10, 0, 0, 2))
ETH_TX_HZ = 20_000_000                 # one half-cell (50 ns) per PIO cycle
ETH_RX_HZ = 60_000_000                 # 6 samples per bit
ETH_SAMPLES_PER_BIT = ETH_RX_HZ // 10_000_000
ETH_CAPTURE_WORDS = 4096               # 2.2 ms at 60 MHz
ETH_PREAMBLE = b"\x55" * 7 + b"\xd5"
ETH_SFD_BITS = lsb_bits(0xD5)


def eth_halfcells(octets):
    """IEEE 802.3 Manchester, LSB first: a 1 is low then high."""
    out = []
    for byte in octets:
        for b in lsb_bits(byte):
            out += (0, 1) if b else (1, 0)
    return out


def eth_tx_words(frame, lead=64, tp_idl=6, tail=64):
    """eth_tx FIFO words for a MAC frame (with FCS): idle, preamble + SFD, frame,
    TP_IDL high, idle. 32 half-cells per word, LSB first."""
    halves = [0] * lead + eth_halfcells(ETH_PREAMBLE + bytes(frame)) + [1] * tp_idl + [0] * tail
    halves += [0] * (-len(halves) % 32)
    words = []
    for i in range(0, len(halves), 32):
        w = 0
        for n, h in enumerate(halves[i:i + 32]):
            w |= h << n
        words.append(w)
    return words


def sample_edges(words, first_level=0):
    """eth_sampler words (MSB first) -> (edges [(sample index, new level)], total samples)."""
    edges, level, n = [], first_level, 0
    for w in words:
        if (w == 0 and level == 0) or (w == 0xFFFFFFFF and level == 1):
            n += 32
            continue
        for i in range(31, -1, -1):
            s = w >> i & 1
            if s != level:
                edges.append((n, s))
                level = s
            n += 1
    return edges, n


def manchester_bits(edges, spb, start):
    """Decode from edge `start` (a mid-bit edge): every next mid-bit edge lies 0.75..1.25
    bit after the previous one; edges in between are bit boundaries."""
    pos, bits = edges[start][0], [edges[start][1]]
    k = start + 1
    while k < len(edges):
        dt = edges[k][0] - pos
        if dt < 0.75 * spb:
            k += 1
            continue
        if dt > 1.25 * spb:
            break
        pos = edges[k][0]
        bits.append(edges[k][1])
        k += 1
    return bits


def eth_frame_from_bits(bits):
    """Preamble/SFD bits -> frame bytes after the SFD, or None."""
    for i in range(8, len(bits) - 7):
        if bits[i:i + 8] == ETH_SFD_BITS and bits[i - 8:i] == lsb_bits(0x55):
            body = bits[i + 8:]
            return bytes(sum(body[j + k] << k for k in range(8))
                         for j in range(0, len(body) - 7, 8))
    return None


def eth_decode_words(words, spb=ETH_SAMPLES_PER_BIT):
    """Sampler capture -> frame bytes after the SFD (skips link pulses before it)."""
    edges, _ = sample_edges(words)
    for start in range(len(edges)):
        if edges[start][1] != 1:
            continue
        bits = manchester_bits(edges, spb, start)
        if len(bits) >= 128:
            return eth_frame_from_bits(bits)
    return None


def la_levels(runs_, bit=0):
    """LA runs [(pins, dt)] -> per-tick levels of `bit` (the last run's length is unknown
    and is dropped)."""
    levels = []
    for k in range(len(runs_) - 1):
        levels += [runs_[k][0] >> bit & 1] * runs_[k + 1][1]
    return levels


def eth_decode_la(runs_):
    """Bank-1 LA runs of TD (40 MHz ticks, 2 per half-cell) -> frame bytes after the SFD."""
    levels = la_levels(runs_, pcd.ETH_TD)
    for r in range(1, len(levels)):
        if levels[r - 1] == 0 and levels[r] == 1:
            bits, _ = pcd.manchester_decode(levels[max(0, r - 2):], half=2)
            return eth_frame_from_bits(bits)
    return None


def _nlp_probe(tx):
    # Copy the actual drive instruction. With TD inverted, SET PINS, 1 drives
    # low at the release boundary. Then release the pad and park at JMP 3.
    # A passive falling edge includes the RC decay of the Pico pull-down.
    i = tx.labels["nlp"]
    drive, release = tx.words[i:i + 2]
    if release != 0xE020:  # SET PINDIRS, 0
        raise ValueError("unexpected link pulse release")
    # Restart clears OE but preserves the output latch. Restore inverted
    # idle high with side 0 as we release TD for the real transceiver.
    return [drive, 0xE001, release | (isa.SIDESET["LOW"] << 11), 0x0003]


def _nlp_width(bench, tx, pin):
    d = bench.drv
    d.upload(_nlp_probe(tx), bank=0)
    d.configure(0, 0, 3)
    d.write_reg(G["OD_MASK"], 1 << (8 + pcd.ETH_TD))
    sampler = _sm(SM_ETH_RX, _pio_programs()["eth_sampler"], SYS_HZ, in_base=pin)
    try:
        sampler.active(1)
        d.enable(0, restart=True)
        if not bench.poll(sampler.rx_fifo, 1000):
            return 0
        word = sampler.get()
        # WAIT already saw the first high sample. IN starts on the next tick.
        ticks = 1
        while word & 0x80000000:
            ticks += 1
            word = (word << 1) & 0xFFFFFFFF
        return ticks * 1e9 / SYS_HZ
    finally:
        d.enable(0, False)
        _pio_close(sampler)


def _nlp_periods(runs_):
    # RLE durations belong to the preceding level. Measure rising edges
    # only, so a slow discharge cannot bias the production pulse period.
    rises = []
    t = 0
    for value, dt in runs_:
        if dt is not None:
            t += dt
            if value:
                rises.append(t)
    return [b - a for a, b in zip(rises, rises[1:])]


def external_arp(bench=None, timeout_us=10_000_000):
    """Answer one off-board ARP request. Verify the reply at the peer.

    Requires a logic-level Manchester interface with squelched RD. Unlike
    stage 4, the Pico never drives the data pins. Use an isolated link.
    """
    bench = bench or default_bench()
    bench.release_peers()
    bench.reset()
    try:
        _zero_sram(bench.drv)
        programs = {k: fw.program("eth_10baset_trx", k) for k in ("tx", "rx")}
        trx = pcd.Eth10BaseTTrx(bench.drv, programs, ETH_DUT_MAC, ETH_DUT_IP)
        trx.start(ethertype=0x0806)
        bench.log("Listening for ARP who-has 10.0.0.2")
        start = _now_us()
        while _elapsed_us(start) < timeout_us:
            rx = trx.poll_rx()
            if not rx or not rx[1]:
                continue
            frame = rx[0]
            if crc32(frame[:-4]) != int.from_bytes(frame[-4:], "little"):
                raise OSError("ARP readback CRC mismatch")
            reply = pcd.arp_reply(frame[:-4], ETH_DUT_MAC, ETH_DUT_IP)
            if reply is None:
                continue
            trx.send(reply)
            if not bench.poll(trx.tx_done, 20000):
                raise OSError("ARP transmit DMA timeout")
            bench.wait_us(100)  # Let the FIFO and final FCS drain before reset.
            bench.log("ARP reply staged. Verify 02:00:00:c0:ff:ee at the peer.")
            return reply
        raise OSError("no valid ARP request for 10.0.0.2")
    finally:
        bench.reset()


def _s4_eth(res, bench):
    bench.need_hw()
    d = bench.drv
    Pin = machine.Pin
    progs = _pio_programs()
    bench.reset()
    _zero_sram(d)
    p0, p1 = PEER_PINS[0], PEER_PINS[1]
    Pin(p0, Pin.OUT, value=0)
    Pin(p0, Pin.IN, Pin.PULL_DOWN)                 # TD (uio0): released = idle low
    Pin(p1, Pin.OUT, value=0)                      # RD (uio1): squelched receiver idle low
    pad_p0 = 0x40038004 + 4 * p0                   # RP2350 PADS_BANK0:GPIO[p0] (bit 6 = IE)
    sms = []
    dma = None
    try:
        programs = {k: fw.program("eth_10baset_trx", k) for k in ("tx", "rx")}
        width = _nlp_width(bench, programs["tx"], p0)
        res.check("eth.nlp.width", 60 <= width <= 140,
                  "active-fall diagnostic, Pico PIO %.0f ns (100 ns)" % width)
        # RP2350-E9 can hold TD high after release. Disable the Pico input
        # buffer while the FPGA observes normal, unmodified link pulses.
        machine.mem32[pad_p0] &= ~(1 << 6)
        trx = pcd.Eth10BaseTTrx(d, programs, ETH_DUT_MAC, ETH_DUT_IP)
        trx.start()
        d.la_arm(cap_mask=1 << pcd.ETH_TD)
        _sleep_us(75000)
        d.la_stop()
        machine.mem32[pad_p0] |= 1 << 6
        periods = _nlp_periods(d.rle_decode(d.la_read()))
        expected = pcd.eth_nlp_period(*pcd.eth_nlp_counts(pcd.ETH_NLP_CLOCKS))
        res.check("eth.nlp.period", len(periods) >= 2 and all(p == expected for p in periods),
                  "bank-1 LA rising intervals %s clocks (want %d, %.6f ms)"
                  % (periods, expected, expected * 1e3 / CHIP_HZ))
        # ARP request into RD
        request = pcd.arp_request(ETH_HOST_MAC, ETH_HOST_IP, ETH_DUT_IP)
        frame = request + crc32(request).to_bytes(4, "little")
        tx_words = eth_tx_words(frame)
        tx = _sm(SM_ETH_TX, progs["eth_tx"], ETH_TX_HZ, out_base=p1)
        sms.append(tx)
        buf = _words_to_buf(tx_words)
        dma = _dma_pio(SM_ETH_TX, buf, len(tx_words), rx=False)
        tx.active(1)
        rx = bench.poll(trx.poll_rx, 50000)
        dma.close()
        dma = None
        got, crc_ok = rx if rx else (b"", False)
        res.check("eth.rx.arp_request", crc_ok and got == frame,
                  "64 B Manchester frame: %d B, valid=%d, %s"
                  % (len(got), crc_ok, trx.rx_source or "no valid copy"))
        trx.stop_rx()  # release the shared bank before staging TX
        # ARP reply out of TD: PIO sampler + bank-1 LA (flag 2 = DMA-A start)
        sampler = _sm(SM_ETH_RX, progs["eth_sampler"], ETH_RX_HZ, in_base=p0)
        sms.append(sampler)
        cap = bytearray(4 * ETH_CAPTURE_WORDS)
        dma = _dma_pio(SM_ETH_RX, cap, ETH_CAPTURE_WORDS, rx=True)
        d.la_arm(presc=0, trig_mode=2, trig_flag=pcd.ETH_FLAG_TRIG, post=0,
                 cap_mask=1 << pcd.ETH_TD)
        # Eth10BaseTTrx.reply() split so that the sampler starts right before GO: it
        # triggers on the first rising edge, and a link pulse may come first.
        reply = pcd.arp_reply(got[:-4], ETH_DUT_MAC, ETH_DUT_IP) if crc_ok and got == frame else None
        sent = False
        if reply is not None:
            body = reply + (b"\0" if len(reply) % 2 else b"")
            d.sram_write(0, pcd.ETH_TX_BASE >> 1, le_words(body))
            plan = pcd.eth_tx_plan(len(reply))
            trx.run(plan[:-1])
            sampler.active(1)
            trx.run(plan[-1:])                    # GO
            sent = bench.poll(trx.tx_done, 20000)
        t0 = _now_us()
        while dma.active() and _elapsed_us(t0) < 20000:
            pass
        words = [struct.unpack_from("<I", cap, 4 * i)[0] for i in range(ETH_CAPTURE_WORDS)]
        want = (reply or b"") + crc32(reply or b"").to_bytes(4, "little")
        seen = eth_decode_words(words) or b""
        res.check("eth.tx.arp_reply", reply is not None and sent and seen[:64] == want,
                  "PIO 60 MHz capture: %d B decoded, ARP is-at %s, FCS %s (want %s)"
                  % (len(seen), "ok" if seen[:60] == want[:60] else "BAD", hexs(seen[60:64]),
                     hexs(want[60:64])))
        la = bench.poll(lambda: d.la_status()["done"], 20000)
        la_frame = eth_decode_la(d.rle_decode(d.la_read())) if la else None
        n = len(la_frame or b"")
        res.check("eth.la.reply", la and n >= 12 and la_frame == want[:n],
                  "bank-1 RLE capture (256 words): %d bytes after SFD match the reply" % n)
    finally:
        machine.mem32[pad_p0] |= (1 << 6)
        if dma is not None:
            dma.close()
        _pio_close(*sms)
        # An exception before staging the reply can leave MRX running
        # independently of CTRL. The register is unused on older images.
        d.write_reg(G["MRX_CTRL"], 0)
        d.write_reg(G["CTRL"], 0)
        bench.release_peers()


def stage4_usb_eth_pio(bench=None):
    """Low-speed USB device enumeration steps and 10BASE-T ARP against RP2350 PIO peers."""
    bench = bench or default_bench()
    res = Results("4 (USB LS + 10BASE-T)", bench)
    bench.log("== Stage 4: low-speed USB device, 10BASE-T transceiver")
    res.run("usb", _s4_usb, bench)
    res.run("eth", _s4_eth, bench)
    res.summary()
    return res


# ====================================================================== all
def run_all(bench=None):
    bench = bench or default_bench()
    results = [stage1_spi_sram(bench), stage2_digital_peers(bench), stage3_dma_crc_la(bench),
               stage4_usb_eth_pio(bench)]
    bench.log("== Summary")
    for r in results:
        r.summary()
    ok = all(r.passed for r in results)
    bench.log("ALL STAGES PASS" if ok else "BENCH FAILED")
    return ok


STAGES = {"1": stage1_spi_sram, "2": stage2_digital_peers, "3": stage3_dma_crc_la,
          "4": stage4_usb_eth_pio}


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    stage = argv[argv.index("--stage") + 1] if "--stage" in argv else "all"
    if stage == "all":
        return 0 if run_all() else 1
    return 0 if STAGES[stage]().passed else 1


if __name__ == "__main__":
    sys.exit(main())
