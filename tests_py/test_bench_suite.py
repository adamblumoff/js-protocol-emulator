"""Pico 2 bench suite (tools/bench_suite.py, tools/bench_firmware.py) and the Tang
Primer 25K FPGA target (fpga/tang25k/): firmware image freshness, MicroPython-safe
imports, stages 1 and 3 end to end on ProtoCoreISS through pin-level SPI, the
USB / 10BASE-T host codecs against the real firmware on the ISS, RTL lint, the SRAM
shim against the IHP model, and the core + shim in lockstep with the ISS."""
import ast
import math
import os
import random
import shutil
import subprocess
import sys
import zlib
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tools import bench_firmware as fw  # noqa: E402
from tools import bench_suite as bs  # noqa: E402
from tools import gen_bench_firmware as gen  # noqa: E402
from tools import isa_constants as isa  # noqa: E402
from tools import rp2350_driver as pcd  # noqa: E402
from tools.asm import assemble, assemble_programs  # noqa: E402
from tools.iss import ProtoCoreISS  # noqa: E402

G = isa.GLOBAL_REGS
FPGA = ROOT / "fpga" / "tang25k"
CORE = ("project", "host_spi", "bitstream_unit", "proto_engine", "sram_port", "crc32_unit",
        "dma_engine", "logic_analyzer", "manchester_rx", "mem_subsys", "protocore_top")
CORE_SOURCES = [str(ROOT / "src" / (n + ".v")) for n in CORE]       # src/sram_bb.v excluded
SHIM = FPGA / "sram_fpga_shim.v"
FPGA_SOURCES = [str(FPGA / n) for n in ("tang25k_top.v", "tang25k_pll_40m.v",
                                        "sram_fpga_shim.v", "sim/gw5a_plla_model.v")]
IHP_MODEL = [str(ROOT / "test" / "sram_model" / n) for n in
             ("RM_IHPSG13_1P_256x16_c2_bm_bist.v", "RM_IHPSG13_1P_core_behavioral_bm_bist.v")]


def tool(name):
    found = shutil.which(name)
    if found:
        return found
    cad = Path(os.environ.get("OSS_CAD_SUITE", Path.home() / ".local/opt/oss-cad-suite"))
    if (cad / "bin" / name).is_file():
        return str(cad / "bin" / name)
    pytest.skip("requires %s" % name)


# ====================================================================== firmware image
def _as_dict(p):
    return (list(p.words), p.origin, p.wrap_bot, p.wrap_top, dict(p.labels))


def test_bench_firmware_matches_every_pasm_word_for_word():
    pasm = sorted((ROOT / "firmware").glob("*.pasm"))
    assert {p.stem for p in pasm} == set(fw.PROGRAMS) | set(fw.PROGRAM_SETS)
    for path in pasm:
        text = path.read_text()
        if path.stem in fw.PROGRAM_SETS:
            fresh = assemble_programs(text)
            assert set(fresh) == set(fw.PROGRAM_SETS[path.stem]), path.name
            for part, prog in fresh.items():
                assert _as_dict(fw.program(path.stem, part)) == _as_dict(prog), (path.name, part)
        else:
            assert _as_dict(fw.program(path.stem)) == _as_dict(assemble(text)), path.name
    for name in ("uart_tx", "uart_rx", "spi_master", "i2c_master", "ps2_rx", "bridge_sniffer",
                 "bench_irq_pin"):
        assert name in fw.PROGRAMS
    for name, parts in (("usb_ls_device", {"link", "proto"}), ("eth_10baset_trx", {"tx", "rx"}),
                        ("bench_dma_loopback", {"tx", "rx"})):
        assert set(fw.PROGRAM_SETS[name]) == parts


def test_bench_firmware_generation_is_deterministic(tmp_path):
    first, second = gen.render(), gen.render()
    assert first == second == (ROOT / "tools" / "bench_firmware.py").read_text()
    out = tmp_path / "bench_firmware.py"
    subprocess.run([sys.executable, str(ROOT / "tools" / "gen_bench_firmware.py"), "-o", str(out)],
                   check=True)
    assert out.read_text() == first
    subprocess.run([sys.executable, str(ROOT / "tools" / "gen_bench_firmware.py"), "--check"],
                   check=True)


# ====================================================================== MicroPython safety
MICROPYTHON_IMPORTS = {"machine", "rp2", "time", "struct", "sys", "micropython",
                       "isa_constants", "rp2350_driver", "bench_firmware"}


def _imports(path):
    tree = ast.parse(path.read_text(), filename=str(path))
    names = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            names |= {a.name.split(".")[0] for a in node.names}
        elif isinstance(node, ast.ImportFrom):
            if node.level:
                names |= {a.name for a in node.names}
            else:
                names.add(node.module.split(".")[0])
    return tree, names


@pytest.mark.parametrize("name", ["bench_suite", "bench_firmware", "rp2350_driver",
                                  "isa_constants"])
def test_board_files_import_only_micropython_modules(name):
    tree, names = _imports(ROOT / "tools" / (name + ".py"))
    assert names <= MICROPYTHON_IMPORTS, names - MICROPYTHON_IMPORTS
    if name in ("bench_suite", "bench_firmware"):
        for node in ast.walk(tree):
            assert not isinstance(node, (ast.JoinedStr, ast.AnnAssign)), \
                "%s:%d: keep board code to %%-formatting, no annotations" % (name, node.lineno)
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
                assert node.returns is None and not any(a.annotation for a in node.args.args)


def test_bench_suite_imports_without_hardware():
    code = ("import sys; sys.path.insert(0, %r); import bench_suite as b; "
            "assert b.machine is None and b.rp2 is None; print(sorted(b.STAGES))"
            % str(ROOT / "tools"))
    out = subprocess.run([sys.executable, "-I", "-c", code], check=True, capture_output=True,
                         text=True).stdout
    assert out.strip() == "['1', '2', '3', '4']"
    assert (bs.PIN_SCK, bs.PIN_MOSI, bs.PIN_MISO, bs.PIN_CS, bs.PIN_RST_N, bs.PIN_IRQ) == \
        (2, 3, 4, 5, 6, 7)
    assert bs.PEER_PINS == tuple(range(8, 16)) and bs.SPI_BAUD == 4_000_000
    assert bs.CHIP_HZ // bs.SPI_BAUD // 2 >= 3, "at least three chip clocks per half SCK"
    for hz in (bs.SPI_BAUD, bs.USB_RX_HZ, bs.ETH_TX_HZ, bs.ETH_RX_HZ):
        assert bs.SYS_HZ % hz == 0, "every Pico 2 clock divides 120 MHz exactly"


# ====================================================================== ISS board double
class IssBoard:
    """ProtoCoreISS behind the Pico 2 pins: SPI0 mode 0 with `half` chip clocks per half
    SCK and MISO sampled at the rising edge (a real controller's sampling point), CS_N,
    RST_N, IRQ, and uio pads that read back what they drive (undriven pads read 0)."""

    def __init__(self, half=3, wait_cap=400, record=False):
        self.m = ProtoCoreISS()
        self.half, self.wait_cap = half, wait_cap
        self.cs_level, self.rst_n = 1, 1
        self.vectors = [] if record else None

    def clock(self, n=1, sck=0, mosi=0, rd=0):
        m = self.m
        ui = self.cs_level | sck << 1 | mosi << 2
        for _ in range(n):
            uio = (m.uio_out & m.uio_oe) | (rd << pcd.ETH_RD)
            pads = m.step(ui, uio, rst_n=self.rst_n)
            if self.vectors is not None:
                self.vectors.append("%011x" % (self.rst_n << 40 | ui << 32 | uio << 24 |
                                               pads[0] << 16 | pads[1] << 8 | pads[2]))

    def write_readinto(self, tx, rx):
        for i, byte in enumerate(tx):
            v = 0
            for j in range(7, -1, -1):
                b = byte >> j & 1
                self.clock(self.half, 0, b)
                v = v << 1 | (self.m.uo_out & 1)
                self.clock(self.half, 1, b)
            rx[i] = v
        self.clock(self.half)

    def write(self, data):
        self.write_readinto(data, bytearray(len(data)))

    def wait_us(self, us):
        self.clock(max(1, min(int(us * 40), self.wait_cap)))

    def bench(self, raise_errors=True, log=None):
        board = self

        class Cs:
            def value(self, v=None):
                if v is None:
                    return board.cs_level
                board.cs_level = v
                board.clock(board.half)

        class Rst:
            def value(self, v=None):
                if v is None:
                    return board.rst_n
                board.rst_n = v
                board.clock(4)

        class Irq:
            def value(self):
                return board.m.uo_out >> 1 & 1

        drv = pcd.ProtoCoreDriver(self, Cs())
        return bs.Bench(drv=drv, rst=Rst(), irq=Irq(), wait_us=self.wait_us,
                        log=log or (lambda s: None), raise_errors=raise_errors)


def _names(res):
    return {name for name, _, _ in res.items}


def test_fast_spi_requires_stable_readback(monkeypatch):
    from unittest.mock import Mock, call

    bench = IssBoard().bench()
    bench.hw = True
    bench.spi = Mock()
    monkeypatch.setattr(bs, "machine", Mock(freq=lambda: 120_000_000))
    values = {G["VERSION"]: isa.VERSION, G["CAPABILITY"]: isa.CAPABILITY}
    bench.drv.read_reg = Mock(side_effect=values.__getitem__)
    assert bench.try_fast_spi()
    assert bench.drv.read_reg.call_count == 64
    assert bench.spi.init.call_args_list == [call(baudrate=4_800_000)]
    bench.drv.read_reg.side_effect = [isa.VERSION, isa.CAPABILITY, 0]
    assert not bench.try_fast_spi()
    assert bench.spi.init.call_args == call(baudrate=4_000_000)
    bench.drv.read_reg.side_effect = OSError("SPI fault")
    with pytest.raises(OSError, match="SPI fault"):
        bench.try_fast_spi()
    assert bench.spi.init.call_args == call(baudrate=4_000_000)


def test_stage1_spi_imem_sram_on_iss():
    board = IssBoard()
    lines = []
    res = bs.stage1_spi_sram(board.bench(log=lines.append))
    assert res.passed, "\n".join(lines)
    assert {"spi.version", "spi.capability", "sys_cfg.reset", "imem.banks", "imem.broadcast",
            "irq.line", "sram.bank0.pass1", "sram.bank1.pass1", "sram.bank0.pass2",
            "sram.bank1.pass2", "sram.status"} <= _names(res)
    assert lines[-1] == "STAGE 1 (SPI + IMEM + SRAM): 12/12 PASS"


def test_stage1_reports_aliased_sram_banks():
    board = IssBoard()
    board.m.sram[1].mem = board.m.sram[0].mem         # fault: bank 1 decodes onto bank 0
    board.m.sram[1].known = board.m.sram[0].known
    res = bs.stage1_spi_sram(board.bench(raise_errors=False))
    failed = {name for name, ok, _ in res.items if not ok}
    assert failed and failed <= {"sram.bank0.pass1", "sram.bank0.pass2"}
    detail = dict((n, d) for n, _, d in res.items)["sram.bank0.pass1"]
    assert "256 aliased" in detail


def test_stage3_dma_crc_la_on_iss():
    board = IssBoard()
    lines = []
    res = bs.stage3_dma_crc_la(board.bench(log=lines.append))
    assert res.passed, "\n".join(lines)
    assert _names(res) == {"dma.fcs_append", "la.capture", "crc32.residue"}
    text = "\n".join(lines)
    fcs = zlib.crc32(bs.S3_PAYLOAD).to_bytes(4, "little")
    assert "FCS %s" % bs.hexs(fcs) in text and "EVT_CRC32_OK=1" in text
    assert "transitions per pin" in text


def test_stages_2_and_4_need_the_pico_peers():
    bench = IssBoard().bench(raise_errors=False)
    for stage in (bs.stage2_digital_peers, bs.stage4_usb_eth_pio):
        res = stage(bench)
        assert res.items and not res.passed
        assert all("needs the Pico 2 peers" in d for _, _, d in res.items)


# ====================================================================== codecs
def test_crc32_ps2_frames_and_spi_edges():
    for data in (b"", b"a", bs.S3_PAYLOAD, bytes(range(256))):
        assert bs.crc32(data) == zlib.crc32(data)
    w = bs.ps2_frame(0x1C)
    bits = [w >> n & 1 for n in range(11)]
    assert bits[0] == 0 and bits[10] == 1 and bits[1:9] == bs.lsb_bits(0x1C)
    assert sum(bits[1:10]) % 2 == 1, "odd parity"
    assert bs.ps2_frame(0x1C, True) == w ^ 1 << 9
    edges = bs.spi_mosi_edges(b"\x80\x01")
    assert edges == [(0, 0, 1), (0, 1, 0), (1, 7, 1)]


def test_usb_host_codec_round_trip():
    setup = bs.usb_token("SETUP", 0)
    assert setup == bytes((0x2D, 0x00, 0x10))
    data = bs.usb_data("DATA1", b"\xff" * 8)                # forces bit stuffing
    sym = bs.usb_line(data)
    assert sym[-3:] == [bs.USB_SE0, bs.USB_SE0, bs.USB_J] and bs.USB_SE0 not in sym[:-3]
    group = bs.usb_symbols([setup, data], gap=4)
    assert len(group) == len(bs.usb_line(setup)) + 4 + len(sym)
    words = bs.usb_tx_words(group)
    n = words[0] + 1
    assert n % 16 == 0 and len(words) == 1 + n // 16, "whole words: autopull stays aligned"
    unpacked = [w >> (2 * k) & 3 for w in words[1:] for k in range(16)]
    assert unpacked == [bs.USB_J] * (n - len(group)) + group
    for count in (0, 5, 17):
        r = bs.usb_decode(bs.usb_rx_words(count, sym + [bs.USB_J] * 20))
        assert r["name"] == "DATA1" and r["payload"] == b"\xff" * 8 and r["crc_ok"]
        assert r["turn"] == (11 + 2 * count) / 8
    bad = bytearray(data)
    bad[3] ^= 4
    assert not bs.usb_decode(bs.usb_rx_words(3, bs.usb_line(bad)))["crc_ok"]
    assert bs.usb_decode(bs.usb_rx_words(3, bs.usb_line(bs.usb_handshake("ACK"))))["name"] == "ACK"
    assert bs.usb_decode([])["error"] == "no reply"
    assert "EOP" in bs.usb_decode(bs.usb_rx_words(3, bs.usb_line(data)[:-3]))["error"]


def _oversample(halves, per_half):
    """Half-cells -> sampler words (MSB first) from the first rising edge, like eth_sampler."""
    samples = [h for h in halves for _ in range(per_half)]
    first = next(i for i in range(1, len(samples)) if samples[i] and not samples[i - 1])
    samples = samples[first:]
    samples += [0] * (-len(samples) % 32)
    return [sum(samples[i + k] << (31 - k) for k in range(32)) for i in range(0, len(samples), 32)]


def test_eth_manchester_codec_round_trip():
    request = pcd.arp_request(bytes(6), bytes(4), bytes((10, 0, 0, 2)))
    frame = request + zlib.crc32(request).to_bytes(4, "little")
    words = bs.eth_tx_words(frame)
    halves = [w >> k & 1 for w in words for k in range(32)]
    body = bs.eth_halfcells(bs.ETH_PREAMBLE + frame)
    assert halves[64:64 + len(body)] == body
    assert halves[64 + len(body):64 + len(body) + 6] == [1] * 6
    nlp = [0] * 40 + [1] * 2 + [0] * 300                    # a link pulse before the frame
    for lead in (halves, nlp + halves):
        assert bs.eth_decode_words(_oversample(lead, 3))[:len(frame)] == frame
    # LA runs: 2 ticks per half-cell, TD on bit 0
    ticks = [0] * 9 + [h for h in body for _ in range(2)] + [0] * 9
    r = bs.runs(ticks)
    la = [(r[0][0], None)] + [(r[k][0], r[k - 1][1]) for k in range(1, len(r))]
    for capture in (la, la[1:]):                       # la[1:]: starts at the first rising edge
        got = bs.eth_decode_la(capture)
        assert got == frame[:len(got)] and len(got) >= len(frame) - 1, "last run has no length"


# ====================================================================== codecs vs firmware on the ISS
class DirectBus:
    """ISS with one register access per clock (the bus master drives the strobes) and an
    external line: `line(clock)` gives uio_in."""

    def __init__(self, line):
        self.m = ProtoCoreISS()
        self.m.step(1, 0, 0)
        self.line = line
        self.clk = 0
        self.trace = []

    def clock(self, access=None):
        self.m.uio_in = self.line(self.clk)
        value = access() if access else self.m.step(1, self.m.uio_in)
        self.trace.append(self.m.pads)
        self.clk += 1
        return value

    def step(self, n):
        for _ in range(n):
            self.clock()

    def write_reg(self, a, v):
        self.clock(lambda: self.m.write_reg(a, v))

    def read_reg(self, a):
        return self.clock(lambda: self.m.read_reg(a))

    def write_burst(self, a, values):
        for v in values:
            self.write_reg(a, v)


class DirectDriver(pcd.ProtoCoreDriver):
    def __init__(self, bus):
        self.bus = bus

    def read_reg(self, addr):
        return self.bus.read_reg(addr)

    def write_reg(self, addr, value):
        self.bus.write_reg(addr, value)
        self.bus.step(2)

    def write_burst(self, addr, values):
        for v in values:
            self.write_reg(addr, v)

    def read_burst(self, addr, count):
        out = []
        self.bus.step(8)
        for _ in range(count):
            out.append(self.bus.read_reg(addr))
            self.bus.step(8)
        return out


USB_BIT = 40e6 / 1.5e6


def test_usb_host_codec_against_usb_ls_device_firmware_on_iss():
    """The bench's host packets (tokens, CRC5/CRC16, NRZI, stuffing) reach the real SIE on
    the ISS, and usb_decode() decodes its replies sampled the way usb_rx samples them."""
    sched = {}

    def line(clk):
        host = sched.get(clk)
        if host is not None:
            return host
        _, out, oe = bus.m.pads
        return out & 3 if oe & 3 else bs.USB_J

    bus = DirectBus(line)
    dev = pcd.UsbLsDevice(DirectDriver(bus), {"link": fw.program("usb_ls_device", "link"),
                                              "proto": fw.program("usb_ls_device", "proto")})
    dev.start(0)
    bus.step(300)

    def transact(packets):
        symbols = bs.usb_symbols(packets)
        t0 = bus.clk + 40
        for i, s in enumerate(symbols):
            for c in range(round(t0 + i * USB_BIT), round(t0 + (i + 1) * USB_BIT)):
                sched[c] = s
        j_start = round(t0 + (len(symbols) - 1) * USB_BIT)   # host SE0 -> J
        start = len(bus.trace)
        bus.step(round(t0 + len(symbols) * USB_BIT) - bus.clk + 4000)
        seg = bus.trace[start:]
        base = bus.clk - len(seg)
        levels = [(p[1] & 3 if p[2] & 3 else None) for p in seg]
        k0 = next((i for i in range(j_start - base, len(seg)) if levels[i] == bs.USB_K), None)
        if k0 is None:
            return None
        cycles = (k0 + base - j_start) / USB_BIT * 8
        count = max(0, round((cycles - 11) / 2))
        symbols_rx = []
        t = k0 + USB_BIT / 2
        while t < len(seg):
            lv = levels[int(t)]
            symbols_rx.append(bs.USB_J if lv is None else lv)
            if symbols_rx[-3:] == [bs.USB_SE0, bs.USB_SE0, bs.USB_J]:
                break
            t += USB_BIT
        return bs.usb_decode(bs.usb_rx_words(count, symbols_rx))

    r = transact([bs.usb_token("SETUP", 0), bs.usb_data("DATA0", bs.USB_GET_DEVICE_DESCRIPTOR)])
    assert r["name"] == "ACK" and 2 <= r["turn"] <= 6.75, r
    bus.step(50)
    setup = dev.poll_setup()
    assert setup["bRequest"] == 6 and setup["wLength"] == 18
    dev.drv.sram_write(0, 0, bs.le_words(bs.USB_DEVICE_DESCRIPTOR))
    dev.arm_in(0, 18)
    bus.step(40)
    r = transact([bs.usb_token("IN", 0)])
    assert r["name"] == "DATA1" and r["crc_ok"] and r["payload"] == bs.USB_DEVICE_DESCRIPTOR[:8]
    assert 2 <= r["turn"] <= 6.75
    again = transact([bs.usb_token("IN", 0)])            # lost ACK: the chunk is replayed
    assert again["name"] == "DATA1" and again["payload"] == r["payload"]
    assert transact([bs.usb_handshake("ACK")]) is None
    r = transact([bs.usb_token("IN", 0)])
    assert r["name"] == "DATA0" and r["payload"] == bs.USB_DEVICE_DESCRIPTOR[8:16]
    assert transact([bs.usb_token("IN", 9)]) is None, "another address: no reply"


def test_eth_nlp_probe_then_normal_pulses():
    bus = DirectBus(lambda _: 0)
    d = DirectDriver(bus)
    programs = {k: fw.program("eth_10baset_trx", k) for k in ("tx", "rx")}
    d.upload(bs._nlp_probe(programs["tx"]), bank=0)
    d.configure(0, 0, 3)
    d.write_reg(G["OD_MASK"], 1 << 8)
    d.enable(0, restart=True)
    bus.step(12)
    assert [pins & 1 for _, pins, oe in bus.trace if oe & 1] == [1, 1, 1, 1, 0]
    d.enable(0, False)

    # No reset between diagnostic and production TX. A stale inverted
    # output latch would drive every normal link pulse low.
    trx = pcd.Eth10BaseTTrx(d, programs, bs.ETH_DUT_MAC, bs.ETH_DUT_IP)
    trx.start(nlp_clocks=300)
    d.la_arm(cap_mask=1)
    bus.step(1050)
    d.la_stop()
    period = pcd.eth_nlp_period(*pcd.eth_nlp_counts(300))
    periods = bs._nlp_periods(d.rle_decode(d.la_read()))
    assert len(periods) >= 2 and set(periods) == {period}
    # Unequal release times must not change the rising-edge interval.
    assert bs._nlp_periods([(0, None), (1, 7), (0, 62), (1, 640000 - 62),
                            (0, 61), (1, 640000 - 61)]) == [640000, 640000]


def test_external_arp_waits_for_valid_request_and_resets(monkeypatch):
    from unittest.mock import Mock

    bus = DirectBus(lambda _: 0)
    bench = bs.Bench(drv=DirectDriver(bus), wait_us=lambda us: bus.step(40 * us))
    bench.reset = Mock(side_effect=lambda: bus.m.step(1, 0, 0))
    request = pcd.arp_request(bs.ETH_HOST_MAC, bs.ETH_HOST_IP, bs.ETH_DUT_IP)
    other = pcd.arp_request(bs.ETH_HOST_MAC, bs.ETH_HOST_IP, bs.ETH_HOST_IP)

    def peer(message):
        if not message.startswith("Listening"):
            return
        for body, corrupt in [(request, 1), (other, 0), (request, 0)]:
            frame = body + (zlib.crc32(body) ^ corrupt).to_bytes(4, "little")
            levels = bs.eth_halfcells(bs.ETH_PREAMBLE + frame) + [1] * 6 + [0] * 186
            start = bus.clk
            bus.line = lambda clk: levels[(clk - start) // 2] << pcd.ETH_RD
            bus.step(2 * len(levels))
            bus.line = lambda _: 0

    bench.log = peer
    monkeypatch.setattr(bs, "_now_us", lambda: bus.clk // 40)
    assert bs.external_arp(bench) == pcd.arp_reply(request, bs.ETH_DUT_MAC, bs.ETH_DUT_IP)
    assert bench.reset.call_count == 2
    bench.log = lambda _: None
    with pytest.raises(OSError, match="no valid ARP"):
        bs.external_arp(bench, timeout_us=10)
    assert bench.reset.call_count == 4


def test_eth_codec_and_la_decode_against_eth_firmware_on_iss():
    """The bench's half-cell stream is received by eth_10baset_trx on the ISS (CRC32_OK),
    and the ARP reply it sends decodes from a 60 MHz resampling of TD and from the bank-1
    LA capture armed on the TX trigger flag, as stage 4 does."""
    rd = {"halves": [], "t0": None}

    def line(clk):
        h, t0 = rd["halves"], rd["t0"]
        if t0 is None or clk < t0 or clk >= t0 + 2 * len(h):
            return 0
        return h[(clk - t0) // 2] << pcd.ETH_RD

    bus = DirectBus(line)
    d = DirectDriver(bus)
    d.sys_cfg(sram_en=True)
    d.sram_write(0, 0, [0] * 256)
    d.sram_write(1, 0, [0] * 256)
    trx = pcd.Eth10BaseTTrx(d, {"tx": fw.program("eth_10baset_trx", "tx"),
                                "rx": fw.program("eth_10baset_trx", "rx")},
                            bs.ETH_DUT_MAC, bs.ETH_DUT_IP)
    trx.start()
    request = pcd.arp_request(bs.ETH_HOST_MAC, bs.ETH_HOST_IP, bs.ETH_DUT_IP)
    frame = request + bs.crc32(request).to_bytes(4, "little")
    rd["halves"] = [w >> k & 1 for w in bs.eth_tx_words(frame) for k in range(32)]
    rd["t0"] = bus.clk + 10
    bus.step(2 * len(rd["halves"]) + 20)
    got, crc_ok = trx.poll_rx()
    assert crc_ok and got == frame
    trx.stop_rx()

    d.la_arm(presc=0, trig_mode=2, trig_flag=pcd.ETH_FLAG_TRIG, post=0,
             cap_mask=1 << pcd.ETH_TD)
    reply = pcd.arp_reply(got[:-4], bs.ETH_DUT_MAC, bs.ETH_DUT_IP)
    d.sram_write(0, pcd.ETH_TX_BASE >> 1, bs.le_words(reply))
    plan = pcd.eth_tx_plan(len(reply))
    trx.run(plan[:-1])
    start = len(bus.trace)
    trx.run(plan[-1:])
    bus.step(4 * 8 * 72 + 900)
    assert trx.tx_done()
    want = reply + bs.crc32(reply).to_bytes(4, "little")
    td = [(p[1] & 1 if p[2] & 1 else 0) for p in bus.trace[start:]]
    samples = [td[i * 2 // 3] for i in range(len(td) * 3 // 2)]         # 60 MHz
    first = next(i for i in range(1, len(samples)) if samples[i] and not samples[i - 1])
    samples = samples[first:] + [0] * 64
    samples += [0] * (-len(samples) % 32)
    words = [sum(samples[i + k] << (31 - k) for k in range(32))
             for i in range(0, len(samples), 32)]
    assert bs.eth_decode_words(words)[:64] == want
    st = d.la_status()
    assert st["done"] and st["triggered"], st
    la_frame = bs.eth_decode_la(d.rle_decode(d.la_read()))
    assert la_frame and len(la_frame) >= 12 and la_frame == want[:len(la_frame)]


# ====================================================================== RTL lint
@pytest.mark.parametrize("flags", [[], ["-DPC_MRX_DDR", "-DPC_FPGA_IMEM"]])
def test_fpga_rtl_lints_clean_with_verilator_and_icarus(tmp_path, flags):
    sources = FPGA_SOURCES + CORE_SOURCES
    v = subprocess.run([tool("verilator"), "--lint-only", "-Wall", "-I" + str(ROOT / "src"),
                        *flags, "--top-module", "tang25k_top", *sources], capture_output=True, text=True)
    assert v.returncode == 0 and "%Warning" not in v.stderr and "%Error" not in v.stderr, v.stderr
    i = subprocess.run([tool("iverilog"), "-g2012", "-Wall", "-I", str(ROOT / "src"),
                        *flags, "-s", "tang25k_top", "-o", str(tmp_path / "top.vvp"), *sources],
                       capture_output=True, text=True)
    assert i.returncode == 0 and not i.stdout.strip() and not i.stderr.strip(), i.stderr
    v = subprocess.run([tool("verilator"), "--lint-only", "-Wall", "-I" + str(ROOT / "src"),
                        *flags, "--top-module", "tt_um_adamblumoff_protocore", str(SHIM), *CORE_SOURCES],
                       capture_output=True, text=True)
    assert v.returncode == 0 and "%Warning" not in v.stderr, v.stderr


def _vvp(tmp_path, top, sources, defines=(), plusargs=()):
    out = tmp_path / (top + ".vvp")
    subprocess.run([tool("iverilog"), "-g2012", "-Wall", *("-D" + x for x in defines),
                    "-I", str(ROOT / "src"), "-s", top, "-o", str(out), *sources],
                   check=True, cwd=tmp_path)
    run = subprocess.run([tool("vvp"), "-n", str(out), *plusargs], cwd=tmp_path,
                         capture_output=True, text=True)
    assert run.returncode == 0 and "FAIL" not in run.stdout and "PASS" in run.stdout, \
        run.stdout + run.stderr
    return run.stdout


# ====================================================================== SRAM shim vs IHP model
SHIM_TB = r"""
`timescale 1ns / 1ps
module shim_vs_ihp;
  reg clk = 1'b0;
  reg        men [0:1], wen [0:1], ren [0:1];
  reg [7:0]  addr [0:1];
  reg [15:0] din [0:1], bm [0:1];
  wire [15:0] ref0, ref1, dut0, dut1;
  integer n, b, errors = 0, holds = 0, reads = 0, writes = 0;
  reg [15:0] prev0, prev1;
  reg [31:0] lfsr [0:1];

  RM_IHPSG13_1P_256x16_c2_bm_bist ref_0 (.A_CLK(clk), .A_MEN(men[0]), .A_WEN(wen[0]),
    .A_REN(ren[0]), .A_ADDR(addr[0]), .A_DIN(din[0]), .A_DLY(1'b1), .A_DOUT(ref0), .A_BM(bm[0]),
    .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0),
    .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0), .A_BIST_DIN(16'd0), .A_BIST_BM(16'd0));
  RM_IHPSG13_1P_256x16_c2_bm_bist ref_1 (.A_CLK(clk), .A_MEN(men[1]), .A_WEN(wen[1]),
    .A_REN(ren[1]), .A_ADDR(addr[1]), .A_DIN(din[1]), .A_DLY(1'b1), .A_DOUT(ref1), .A_BM(bm[1]),
    .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0),
    .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0), .A_BIST_DIN(16'd0), .A_BIST_BM(16'd0));
  SHIM_UNDER_TEST dut_0 (.A_CLK(clk), .A_MEN(men[0]), .A_WEN(wen[0]),
    .A_REN(ren[0]), .A_ADDR(addr[0]), .A_DIN(din[0]), .A_DLY(1'b1), .A_DOUT(dut0), .A_BM(bm[0]),
    .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0),
    .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0), .A_BIST_DIN(16'd0), .A_BIST_BM(16'd0));
  SHIM_UNDER_TEST dut_1 (.A_CLK(clk), .A_MEN(men[1]), .A_WEN(wen[1]),
    .A_REN(ren[1]), .A_ADDR(addr[1]), .A_DIN(din[1]), .A_DLY(1'b1), .A_DOUT(dut1), .A_BM(bm[1]),
    .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0),
    .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0), .A_BIST_DIN(16'd0), .A_BIST_BM(16'd0));

  function [31:0] step(input [31:0] x);
    step = {x[30:0], x[31] ^ x[21] ^ x[1] ^ x[0]};
  endfunction

  task tick;
    begin
      #5 clk = 1'b1;
      #5 clk = 1'b0;
    end
  endtask

  task drive(input integer k, input m, input w, input r, input [7:0] a, input [15:0] d,
             input [15:0] mask);
    begin
      men[k] = m; wen[k] = w; ren[k] = r; addr[k] = a; din[k] = d; bm[k] = mask;
    end
  endtask

  initial begin
    lfsr[0] = 32'hACE1_2468; lfsr[1] = 32'h1357_BDF0;
    // define every word of both banks (the IHP model powers up X): bank 1 = ~bank 0
    for (n = 0; n < 256; n = n + 1) begin
      drive(0, 1, 1, 0, n[7:0], {n[7:0], ~n[7:0]}, 16'hFFFF);
      drive(1, 1, 1, 0, n[7:0], ~{n[7:0], ~n[7:0]}, 16'hFFFF);
      tick;
    end
    // dual-bank independence: read both banks back
    for (n = 0; n < 256; n = n + 1) begin
      drive(0, 1, 0, 1, n[7:0], 16'h0, 16'h0);
      drive(1, 1, 0, 1, n[7:0], 16'h0, 16'h0);
      tick;
      if (dut0 !== {n[7:0], ~n[7:0]} || dut1 !== ~{n[7:0], ~n[7:0]}) begin
        $display("FAIL bank independence at %0d: %h %h", n, dut0, dut1);
        errors = errors + 1;
      end
    end
    // random reads, masked writes and idle cycles (WEN and REN never both high, as from
    // sram_port), compared with the IHP model every cycle
    for (n = 0; n < 40000; n = n + 1) begin
      for (b = 0; b < 2; b = b + 1) begin
        lfsr[b] = step(step(step(lfsr[b])));
        case (lfsr[b][3:1])
          3'd0, 3'd1, 3'd2: drive(b, 1, 0, 1, lfsr[b][15:8], lfsr[b][31:16], lfsr[b][27:12]);
          3'd3, 3'd4: drive(b, 1, 1, 0, lfsr[b][15:8], lfsr[b][31:16],
                             lfsr[b][4] ? (lfsr[b][5] ? 16'hFF00 : 16'h00FF) : lfsr[b][27:12]);
          3'd5: drive(b, 1, 0, 0, lfsr[b][15:8], lfsr[b][31:16], lfsr[b][27:12]);
          default: drive(b, 0, lfsr[b][6], lfsr[b][7], lfsr[b][15:8], lfsr[b][31:16],
                         lfsr[b][27:12]);
        endcase
      end
      prev0 = dut0; prev1 = dut1;
      tick;
      if (dut0 !== ref0 || dut1 !== ref1) begin
        if (errors < 10)
          $display("FAIL cycle %0d: bank0 %h/%h bank1 %h/%h", n, dut0, ref0, dut1, ref1);
        errors = errors + 1;
      end
      if (!(men[0] && !wen[0] && ren[0])) begin
        holds = holds + 1;
        if (dut0 !== prev0) errors = errors + 1;
      end else reads = reads + 1;
      if (men[0] && wen[0]) writes = writes + 1;
    end
    if (errors == 0) $display("PASS %0d cycles: %0d reads, %0d writes, %0d holds", n, reads,
                              writes, holds);
    $finish;
  end
endmodule
"""


def test_sram_fpga_shim_matches_ihp_macro_model(tmp_path):
    (tmp_path / "shim.v").write_text(SHIM.read_text().replace(
        "module RM_IHPSG13_1P_256x16_c2_bm_bist", "module SHIM_UNDER_TEST"))
    (tmp_path / "tb.v").write_text(SHIM_TB)
    out = _vvp(tmp_path, "shim_vs_ihp", [str(tmp_path / "tb.v"), str(tmp_path / "shim.v"),
                                         *IHP_MODEL], defines=("FUNCTIONAL", "SIM"))
    assert "PASS 40000 cycles" in out


# ====================================================================== core + shim lockstep
LOCKSTEP_TB = r"""
`timescale 1ns / 1ps
module lockstep;
  reg clk = 0, rst_n, ena = 1;
  reg [7:0] ui_in, uio_in;
  wire [7:0] uo_out, uio_out, uio_oe;
  reg [40:0] vectors [0:COUNT-1];
  integer n;
  tt_um_adamblumoff_protocore dut(.*);
  initial begin
    $readmemh("vectors.mem", vectors);
    for (n = 0; n < COUNT; n = n + 1) begin
      {rst_n, ui_in, uio_in} = vectors[n][40:24];
      #1; clk = 1; #1;
      if ({uo_out, uio_out, uio_oe} !== vectors[n][23:0]) begin
        $display("FAIL cycle %0d: expected %h got %h", n, vectors[n][23:0],
                 {uo_out, uio_out, uio_oe});
        $finish;
      end
      clk = 0;
    end
    $display("PASS %0d cycles", COUNT);
    $finish;
  end
endmodule
"""


@pytest.mark.parametrize("defines", [(), ("PC_MRX_DDR", "PC_FPGA_IMEM")])
def test_core_with_sram_shim_runs_stage3_in_lockstep_with_iss(tmp_path, defines):
    """tt_um_adamblumoff_protocore + sram_fpga_shim.v (the FPGA netlist's RTL) replays the
    whole of stage 3 (pin-level SPI, SRAM mailbox bursts on both banks, DMA-A/B, CRC-32
    append + residue, RLE logic analyzer on bank 1) cycle for cycle against the ISS."""
    board = IssBoard(record=True)
    board.rst_n = 0                                    # the RTL starts in reset, too
    res = bs.stage3_dma_crc_la(board.bench())
    assert res.passed
    _check_lockstep(board, tmp_path, defines)


def _check_lockstep(board, tmp_path, defines=()):
    (tmp_path / "vectors.mem").write_text("\n".join(board.vectors))
    (tmp_path / "tb.v").write_text(LOCKSTEP_TB.replace("COUNT", str(len(board.vectors))))
    out = _vvp(tmp_path, "lockstep", [str(tmp_path / "tb.v"), str(SHIM), *CORE_SOURCES], defines)
    assert "PASS %d cycles" % len(board.vectors) in out


def test_block_fetch_follows_bank_and_pc_changes(tmp_path):
    # Compare each synchronous bank output with a shadow asynchronous
    # read on every cycle. Include a live write collision at a looping PC.
    tb = r"""
`timescale 1ns/1ps
module fetch_test;
  reg clk=0, rst_n=0;
  integer i;
  protocore_top dut(.clk(clk), .rst_n(rst_n), .ui_in(8'h01), .uio_in(8'd0),
                    .s0_dout(16'd0), .s1_dout(16'd0));
  task tick(input [6:0] addr, input [15:0] data);
    begin
      force dut.reg_wr_en = 1;
      force dut.reg_addr = addr;
      force dut.reg_wdata = data;
      #1; clk=1; #1; clk=0; #1;
    end
  endtask
  genvar k;
  generate for (k=0; k<4; k=k+1) begin: bank
    wire [4:0] pc = dut.pc_all[6*k +: 5];
    wire [4:0] owner;
    if (k%2) assign owner = dut.sys_cfg[1+k/2] ? dut.pc_all[6*(k-1) +: 5] : pc;
    else assign owner = pc;
    wire [4:0] addr = dut.bank_busy[k] ? owner : dut.imem_addr[4:0];
    always @(negedge clk) if (rst_n && dut.bank_q_all[16*k +: 16] !== dut.g_eng[k].mem[addr])
      $fatal(1, "FAIL bank %0d address %0d", k, addr);
  end endgenerate
  initial begin
    tick(0,0); tick(0,0); rst_n=1;
    tick(3,0);
    for (i=0;i<32;i=i+1) tick(4,16'h0000);
    tick(0,16'hff);
    tick(3,0); tick(4,16'h0001); tick(3,1);
    tick(12,0);
    for (i=0;i<128;i=i+1) tick(4,(i*7+9) & 31);
    tick(17,16'h0fdf); tick(49,16'h0fdf);
    tick(12,6); tick(0,16'hf5);
    repeat(24) tick(127,0);
    tick(12,2); tick(0,16'hfd);
    tick(12,4); tick(0,16'hf7);
    tick(0,0); tick(12,0);
    for (i=0;i<128;i=i+1) tick(3,i);
    $display("PASS block RAM fetch");
    $finish;
  end
endmodule
"""
    (tmp_path / "fetch.v").write_text(tb)
    _vvp(tmp_path, "fetch_test", [str(tmp_path / "fetch.v"), *CORE_SOURCES], ("PC_FPGA_IMEM",))


# ====================================================================== Tang 25K top
TOP_TB = r"""
`timescale 1ns / 1ps
module top_tb;
  reg clk_50m = 0, btn_rst = 0, ext_rst_n = 1;
  reg cs_n = 1, sck = 0, mosi = 0;
  reg [1:0] gp_in = 2'b00;
  wire miso, irq, led_done, led_ready, dbg_clk_div, dbg_lock;
  wire [5:0] gp_out;
  tri [7:0] uio;
  pulldown pd[7:0] (uio);
  integer errors = 0, k;
  realtime t0, t1;
  reg [15:0] word;

  tang25k_top #(.HEARTBEAT_HALF(10)) dut (
    .clk_50m(clk_50m), .btn_rst(btn_rst), .led_done(led_done), .led_ready(led_ready),
    .host_cs_n(cs_n), .host_sck(sck), .host_mosi(mosi), .host_miso(miso),
    .ext_rst_n(ext_rst_n), .host_irq(irq), .dbg_clk_div(dbg_clk_div), .dbg_lock(dbg_lock),
    .uio(uio), .gp_out(gp_out), .gp_in(gp_in));

  always #10 clk_50m = ~clk_50m;

  task spi_bit(input b, output r);
    begin
      mosi = b; #125; r = miso; sck = 1; #125; sck = 0;
    end
  endtask

  task spi_frame(input [7:0] a, input [15:0] w, output [15:0] q);
    reg r;
    integer i;
    begin
      cs_n = 0; #125;
      for (i = 7; i >= 0; i = i - 1) spi_bit(a[i], r);
      for (i = 15; i >= 0; i = i - 1) begin spi_bit(w[i], r); q[i] = r; end
      #125; cs_n = 1; #250;
    end
  endtask

  task check(input ok, input [8*64-1:0] what);
    begin
      if (!ok) begin $display("FAIL %0s", what); errors = errors + 1; end
    end
  endtask

  initial begin
    #500;
    check(led_done == 1'b0 && dbg_lock == 1'b0, "core held in reset before PLL lock");
    wait (dbg_lock === 1'b1);
    #1000;
    check(led_done === 1'b1, "led_done after lock + reset release");
    @(posedge dbg_clk_div); t0 = $realtime; @(posedge dbg_clk_div); t1 = $realtime;
    check(t1 - t0 == 100.0, "dbg_clk_div = 10 MHz");
    @(posedge led_ready); t0 = $realtime; @(negedge led_ready); t1 = $realtime;
    check(t1 - t0 == 250.0, "heartbeat half period = HEARTBEAT_HALF clocks");
    spi_frame(8'h09, 16'h0, word);
    check(word == 16'h5044, "VERSION over the J6 SPI pins");
    check(uio === 8'h00, "uio released (pulled down) after reset");
    // SM0 drives uio0 high: IMEM[0..1] = SET PINDIRS, 1 / SET PINS, 1
    spi_frame(8'h83, 16'h0000, word);
    spi_frame(8'h84, `W0, word);
    spi_frame(8'h83, 16'h0001, word);
    spi_frame(8'h84, `W1, word);
    spi_frame(8'h91, 16'h0040, word);    // SM0 EXECCTRL: wrap 0..1
    spi_frame(8'h80, 16'h0011, word);    // CTRL: restart + run SM0
    #500;
    check(uio === 8'h01, "uio0 driven high through the tristate, others released");
    ext_rst_n = 0; #200;
    check(led_done === 1'b0 && uio === 8'h00, "ext_rst_n low resets the core");
    ext_rst_n = 1; #1000;
    check(led_done === 1'b1, "release after ext_rst_n");
    btn_rst = 1; #200;
    check(led_done === 1'b0, "S2 button resets the core");
    btn_rst = 0; #1000;
    spi_frame(8'h0A, 16'h0, word);
    check(word == 16'h24FF, "CAPABILITY after the button reset");
    if (errors == 0) $display("PASS tang25k_top");
    $finish;
  end
endmodule
"""


def test_tang25k_top_reset_clock_leds_spi_and_uio_tristate(tmp_path):
    p = assemble(".wrap_target\nSET PINDIRS, 1\nSET PINS, 1\n.wrap")
    assert p.wrap_bot == 0 and p.wrap_top == 1
    tb = TOP_TB.replace("`W0", "16'h%04X" % p.words[0]).replace("`W1", "16'h%04X" % p.words[1])
    (tmp_path / "tb.v").write_text(tb)
    out = _vvp(tmp_path, "top_tb", [str(tmp_path / "tb.v"), *FPGA_SOURCES, *CORE_SOURCES])
    assert "PASS tang25k_top" in out


# ====================================================================== build files
def test_tang25k_constraints_match_the_documented_pinout():
    cst = (FPGA / "tang25k.cst").read_text()
    loc = dict(l.split('"')[1:3] for l in cst.splitlines() if l.startswith("IO_LOC"))
    loc = {k: v.strip(" ;") for k, v in loc.items()}
    expect = {"clk_50m": "E2", "btn_rst": "H10", "led_done": "D7", "led_ready": "E8",
              "host_cs_n": "G5", "host_sck": "G8", "host_mosi": "H7", "host_miso": "J5",
              "ext_rst_n": "F5", "host_irq": "G7", "dbg_clk_div": "H8", "dbg_lock": "H5"}
    expect.update({"uio[%d]" % i: p for i, p in
                   enumerate(("G11", "G10", "D11", "D10", "B11", "B10", "C11", "C10"))})
    expect.update({"gp_out[%d]" % i: p for i, p in
                   enumerate(("A11", "A10", "E11", "E10", "K11", "L11"))})
    expect.update({"gp_in[0]": "L5", "gp_in[1]": "K5"})
    assert loc == expect
    assert len(set(loc.values())) == len(loc), "no pin used twice"
    port = {l.split('"')[1]: l for l in cst.splitlines() if l.startswith("IO_PORT")}
    assert all("IO_TYPE=LVCMOS33" in l and "BANK_VCCIO=3.3" in l for l in port.values())
    assert "PULL_MODE=DOWN" in port["btn_rst"] and "PULL_MODE=UP" in port["ext_rst_n"]
    assert "PULL_MODE=UP" in port["host_cs_n"] and "PULL_MODE=DOWN" in port["host_sck"]
    readme = (FPGA / "README.md").read_text()
    for name, pin in expect.items():
        assert pin in readme, (name, pin)
    make = (FPGA / "Makefile").read_text()
    assert "--device $(DEVICE)" in make and "-d $(FAMILY)" in make
    assert any(l.split()[:2] in (["DEVICE", ":="], ["DEVICE", "?="]) and
               l.split()[2].startswith("GW5A-LV25MG121N") for l in make.splitlines() if l.strip())
    assert "FAMILY  := GW5A-25A" in make and "--freq $(FREQ)" in make and "FREQ    := 40" in make
    assert "src/sram_bb.v" not in make.replace("# src/sram_bb.v", "")


# ====================================================================== deployment
def test_deploy_script_copies_the_four_files_then_runs_a_stage(tmp_path):
    fake = tmp_path / "mpremote"
    fake.write_text('#!/bin/sh\nfor a in "$@"; do printf "%s|" "$a"; done; echo\n')
    fake.chmod(0o755)
    run = subprocess.run([str(ROOT / "tools" / "deploy_pico2.sh"), "--stage", "3", "--alt-pins", "--port", "X"],
                         env=dict(os.environ, MPREMOTE=str(fake)), capture_output=True,
                         text=True, check=True)
    copy, copied, call = run.stdout.split("\n", 2)
    assert copied.startswith("copied ")
    files = ["isa_constants.py", "rp2350_driver.py", "bench_firmware.py", "bench_suite.py"]
    assert copy.split("|")[:2] == ["connect", "X"]
    assert [a for a in copy.split("|") if a.startswith(":")] == [":" + f for f in files]
    assert call.startswith("connect|X|soft-reset|+|exec|import bench_suite")
    assert "bench_suite.use_alt_pins()" in call
    assert "STAGES['3']().passed" in call
    bad = subprocess.run([str(ROOT / "tools" / "deploy_pico2.sh"), "--stage", "5"],
                         env=dict(os.environ, MPREMOTE=str(fake)), capture_output=True)
    assert bad.returncode == 2


def test_board_files_compile_with_mpy_cross(tmp_path):
    mpy = os.environ.get("MPY_CROSS") or shutil.which("mpy-cross")
    if not mpy:
        pytest.skip("mpy-cross not installed (MPY_CROSS=/path/to/mpy-cross to enable)")
    for name in ("isa_constants", "rp2350_driver", "bench_firmware", "bench_suite"):
        subprocess.run([mpy, "-march=armv7emsp", "-o", str(tmp_path / (name + ".mpy")),
                        str(ROOT / "tools" / (name + ".py"))], check=True)


def test_usb_rejects_malformed_replies():
    ack = bs.usb_handshake("ACK")
    symbols = bs.usb_line(ack)
    body, eop = symbols[:-3], symbols[-3:]
    # An ACK's EOP starts in a fresh word. Never accept just a prefix.
    for wire in (body + [bs.USB_SE0, bs.USB_J], body + [bs.USB_J] + eop,
                 body + [bs.USB_SE0] * 2 + [bs.USB_K], body + [3] + eop,
                 bs.usb_line(ack + b"\x00"), bs.usb_line(bs.usb_token("IN", 0)),
                 bs.usb_line(bs.usb_data("DATA0", bytes(9)))):
        assert "error" in bs.usb_decode(bs.usb_rx_words(3, wire))
    data = bs.usb_data("DATA1", b"hello")
    bad = data[:-1] + bytes([data[-1] ^ 1])
    for packet, count in ((bad, 3), (data, 0), (data, 25)):
        reply = bs.usb_decode(bs.usb_rx_words(count, bs.usb_line(packet)))
        assert not bs._usb_ok(reply, "DATA1", b"hello")
    # A lone SE0 in either of the final slots cannot establish the full EOP.
    for slot in (14, 15):
        word = bs.usb_rx_words(3, [bs.USB_J] * slot + eop)[1]
        assert bs._has_se0(word) and not bs._has_se0(word, 2)


@pytest.mark.parametrize("divider", [1, 2, 8])
def test_spi_report_matches_sck_at_the_pads(divider):
    bus = DirectBus(lambda _: 0)
    d = DirectDriver(bus)
    bs._load(d, 0, fw.program("spi_master"), clkdiv=divider, in_base=2, sideset_pin=1)
    d.enable(0, restart=True)
    assert d.put(0, 0xA5)
    bus.step(80 * divider)
    rises = [i for i in range(1, len(bus.trace))
             if bus.trace[i][1] & 2 and not bus.trace[i - 1][1] & 2]
    assert len(rises) == 8
    assert {b - a for a, b in zip(rises, rises[1:])} == {8 * divider}
    assert bs.spi_hz(divider) == 5_000_000 // divider


@pytest.mark.parametrize("use_queue", [False, True])
def test_eth_late_boundary_and_rearm_in_lockstep(tmp_path, use_queue):
    board = IssBoard(record=True)
    board.rst_n = 0
    bench = board.bench()
    bench.reset()
    programs = {k: fw.program("eth_10baset_trx", k) for k in ("tx", "rx")}
    trx = pcd.Eth10BaseTTrx(bench.drv, programs, bs.ETH_DUT_MAC, bs.ETH_DUT_IP)
    trx.start(use_queue=use_queue)
    assert trx.queued == use_queue
    body = pcd.arp_request(bs.ETH_HOST_MAC, bs.ETH_HOST_IP, bs.ETH_DUT_IP)
    good = body + zlib.crc32(body).to_bytes(4, "little")
    bad = good[:-1] + bytes([good[-1] ^ 1])
    # At +100 ppm the edge at half-cell 162 slips one clock. The original
    # DPLL locked onto a boundary and returned only six bytes.
    cases = [(good, 100, "SM2 software CRC"), (bad, 0, None), (good, 0, "SM1 hardware CRC")]
    for index, (frame, ppm, source) in enumerate(cases):
        if index:
            trx.arm_rx()
        assert trx.poll_rx() is None
        board.clock(41)
        prev = 1
        for k, level in enumerate(bs.eth_halfcells(bs.ETH_PREAMBLE + frame) + [1] * 6, 1):
            end = math.ceil(0.9677 + 2 * k * (1 + ppm / 1e6))
            board.clock(end - prev, rd=level)
            prev = end
        board.clock(80)
        assert trx.poll_rx() == (frame, source is not None)
        assert trx.rx_source == ("MRX hardware CRC" if use_queue and source else source)
        assert not trx.tx_done(), "DMA-A RX completion is not a transmit completion"
        assert not bench.drv.read_reg(G["EVT_REG"]) & (1 << isa.EVENTS["DMA_A_DONE"])
        assert trx.poll_rx() is None
    # Tang 25K, 2026-12-11. RD run lengths in 40 MHz clocks starting at
    # the first rise. Both old DPLL windows lost this valid frame (10/0
    # bytes). The on-chip analyzer only held the prefix, so model the tail.
    measured = (
        "4444444444444435353535353535353535353535344445353535344535353522"
        "2213131322131322222222221313131313131313131313131313131313131313"
        "2222131313131313131313131313131335331313131313131313131313131313"
        "13131313131313131313131313131315131313133423131313342312431314"
    )
    captured = bytearray(body)
    captured[47] = 0xA5
    frame = bytes(captured) + bytes.fromhex("59a8e912")  # wire FCS from DL16
    ideal = bs.runs(bs.eth_halfcells(bs.ETH_PREAMBLE + frame) + [1] * 6)[1:]
    trx.arm_rx()
    board.clock(5, rd=1)  # isolated link pulse must not commit either DMA
    board.clock(42)
    assert trx.poll_rx() is None
    for i, (_, halves) in enumerate(ideal):
        ticks = int(measured[i]) if i < len(measured) else 2 * halves
        board.clock(ticks, rd=1 - i % 2)
    board.clock(80)
    assert trx.poll_rx() == (frame, True)

    trx.arm_rx()
    trx.send(body)
    board.clock(3000)
    assert trx.tx_done() and trx.poll_rx() is None
    _check_lockstep(board, tmp_path)


def test_eth_rx_length_and_drift():
    bus = DirectBus(lambda _: 0)
    programs = {k: fw.program("eth_10baset_trx", k) for k in ("tx", "rx")}
    trx = pcd.Eth10BaseTTrx(DirectDriver(bus), programs, bs.ETH_DUT_MAC, bs.ETH_DUT_IP)
    trx.start()
    for size, phase, ppm in ((65, 0.95, 100), (256, 0.35, -100), (256, 0.75, 100),
                             (63, 0.5, 0), (257, 0.5, 0)):
        body = bytes(range(size - 4))
        frame = body + zlib.crc32(body).to_bytes(4, "little")
        trx.arm_rx()
        levels = bs.eth_halfcells(bs.ETH_PREAMBLE + frame) + [1] * 6
        start = bus.clk + 10
        period = 2 * (1 + ppm / 1e6)

        def rd(clk):
            i = math.floor((clk - start - phase) / period)
            return levels[i] << pcd.ETH_RD if 0 <= i < len(levels) else 0

        bus.line = rd
        bus.step(math.ceil(len(levels) * period) + 100)
        result = trx.poll_rx()
        if 64 <= size <= 256:
            assert result == (frame, True)
        else:
            assert result is not None and not result[1]


def _rx_frame(size, seq):
    body = bytes((seq + i * 37) & 255 for i in range(size - 4))
    return body + zlib.crc32(body).to_bytes(4, "little")


def test_eth_queue_min_gap_wrap_and_overrun_in_lockstep(tmp_path):
    board = IssBoard(record=True)
    board.rst_n = 0
    bench = board.bench()
    bench.reset()
    programs = {k: fw.program("eth_10baset_trx", k) for k in ("tx", "rx")}
    trx = pcd.Eth10BaseTTrx(bench.drv, programs, bs.ETH_DUT_MAC, bs.ETH_DUT_IP)
    trx.start()
    assert trx.queued and bench.drv.read_reg(G["CTRL"]) == 1

    def burst(frames):
        for frame in frames:
            for level, count in bs.runs(bs.eth_halfcells(bs.ETH_PREAMBLE + frame)):
                board.clock(2 * count, rd=level)
            board.clock(12, rd=1)
            board.clock(372)  # 96 bit periods total, FCS to next preamble

    frames = [_rx_frame(64, i) for i in range(9)]
    burst(frames)
    assert trx.rx_stats() == (9, 0, 1)
    trx.arm_rx()  # idempotent even with unread frames
    for frame in frames[:7]:
        assert trx.poll_rx() == (frame, True)
    # Seven free blocks. The first three frames fit exactly. A long
    # fourth input must leave the oldest unread descriptor intact.
    mixed = [_rx_frame(n, i) for i, n in enumerate((65, 129, 127, 256))]
    burst(mixed)
    for frame in [frames[7], *mixed[:3]]:
        assert trx.poll_rx() == (frame, True)
    assert trx.poll_rx() is None
    assert trx.rx_stats() == (13, 0, 2)
    # Tail at block 7. This packet crosses the bank boundary.
    long = [_rx_frame(256, i) for i in (12, 13)]
    burst(long)
    assert [trx.poll_rx() for _ in long] == [(f, True) for f in long]
    # A valid 256-byte prefix must never pass as an intact oversized frame.
    burst([long[0] + b"X", frames[0]])
    assert trx.poll_rx() == (long[0], False)
    assert trx.poll_rx() == (frames[0], True)
    assert trx.rx_stats() == (16, 1, 2)
    trx.stop_rx()
    assert trx.rx_stats() == (0, 0, 0)
    _check_lockstep(board, tmp_path)


def test_eth_captured_early_transitions_in_lockstep(tmp_path):
    # Tang 25K, Pico at 140.4 MHz with PIO divider 1797/256. SM2 and SM3
    # sampled alternate clocks after WAIT detected the first rising edge.
    # Each line holds the trial, original rejected bytes and packed samples.
    lines = (ROOT / "tests_py/data/ethernet_140mhz.txt").read_text().splitlines()
    frame = bytes.fromhex(lines[0])
    assert zlib.crc32(frame) == 0x2144DF1C
    board = IssBoard(record=True)
    board.rst_n = 0
    bench = board.bench()
    bench.reset()
    programs = {k: fw.program("eth_10baset_trx", k) for k in ("tx", "rx")}
    trx = pcd.Eth10BaseTTrx(bench.drv, programs, bs.ETH_DUT_MAC, bs.ETH_DUT_IP)
    for early in (False, True):
        trx.start(prefer_early=early)
        for row in lines[1:]:
            trial, rejected, samples = row.split()
            board.clock(1, rd=1)
            for byte in bytes.fromhex(samples):
                for i in range(8):
                    board.clock(1, rd=byte >> i & 1)
            want = frame if early else bytes.fromhex(rejected)
            assert trx.poll_rx() == (want, early), trial
        assert trx.rx_stats() == ((5, 0, 0) if early else (0, 5, 0))
    _check_lockstep(board, tmp_path)


@pytest.mark.parametrize("wrapped", [False, True])
def test_ddr_failure_driver(wrapped):
    from unittest.mock import Mock

    drv = Mock()
    trx = pcd.Eth10BaseTTrx(drv, {}, b"", b"")
    regs = {0x77: 0}
    drv.read_reg.side_effect = regs.__getitem__
    with pytest.raises(RuntimeError, match="recorder unavailable"):
        trx.rx_failure()
    regs.update({0x77: 0xdd01, 0x70: 0xd000})
    assert trx.rx_failure() is None
    regs.update({0x70: 0xda68 | (0x400 if wrapped else 0), 0x71: 256,
                 0x72: 0x4567, 0x73: 0x89ab, 0x74: 123, 0x75: 77})
    start = 77 if wrapped else 0
    words = [(start + i) % 2048 for i in range(2048 if wrapped else 77)]
    stream = iter(words)
    drv.read_burst.side_effect = lambda addr, length: [next(stream) for _ in range(length)]
    result = trx.rx_failure()
    drv.write_reg.assert_called_once_with(0x75, start)
    assert all(call.args[0] == 0x76 for call in drv.read_burst.call_args_list)
    assert result.pop("samples") == bs.le_bytes(words, len(words) * 2)
    assert result == dict(length=256, crc=0x89ab4567, good_before=123, filtered=True,
                          missed=False, end_level=1, trailing_bits=1, errors=["crc"])


DDR_TB = r"""
`timescale 1ns / 1ps
module dual_edge;
  reg clk = 0, rst_n = 0, arm = 0;
  reg [1:0] samples [0:COUNT-1];
  reg [1:0] pair = 0;
  wire [7:0] octet;
  wire [15:0] good, bad, debug;
  wire [31:0] residue;
  reg [2:0] addr = 0;
  reg advance = 0;
  wire init, feed, match;
  integer i;
  manchester_rx rx(.clk(clk), .rst_n(rst_n), .en(1'b1),
      .pins({6'd0, pair[0], 1'b0}), .pins_fall({6'd0, pair[1], 1'b0}),
      .crc_value(residue), .debug_addr(addr), .debug_data(debug),
      .trace_seek(1'b0), .trace_next(advance),
      .wr_ctrl(arm), .wr_type(1'b0), .pop(1'b0), .wdata(16'hCONTROL),
      .init_crc(init), .feed_crc(feed), .octet(octet), .crc_match(match),
      .good(good), .bad(bad), .slot(1'b1));
  crc32_unit crc(.clk(clk), .rst_n(rst_n), .wr_ctrl(1'b0), .wr_poly_lo(1'b0),
      .wr_poly_hi(1'b0), .wr_res_lo(1'b0), .wr_res_hi(1'b0), .wdata(16'd0),
      .dma_init(init), .feed(feed), .feed_byte(octet), .match(match), .val(residue));
  always @(posedge clk) if (feed) $write("%02h", octet);
  task step; begin #1; clk=1; #1; clk=0; end endtask
  initial begin
    $readmemh("pairs.hex", samples);
    step; step; rst_n=1; arm=1; step; arm=0;
    for (i=0; i<COUNT; i=i+1) begin pair=samples[i]; step; end
    pair=0; repeat (64) step;
    $display(" %0d %0d PASS", good, bad);
    for (i=0; i<6; i=i+1) begin addr=i; #1; $write("%04h ",debug); end
    $display("");
    addr=6;
    for (i=0; i<2048; i=i+1) begin
      #1; $write("%04h",debug); advance=1; step; advance=0; step;
    end
    $display(""); addr=0; arm=1; step;
    if (debug !== 16'hd000) $display("FAIL rearm");
    $finish;
  end
endmodule
"""


@pytest.mark.parametrize("early", [False, True])
@pytest.mark.parametrize("phase", [0, 1])
def test_eth_dual_edge_captures(tmp_path, early, phase):
    # Each row is Pico Hz, the transmitted bytes, and a simultaneous capture
    # of rising/falling samples, LSB first. The last input has a bad FCS.
    rows = (ROOT / "tests_py/data/ethernet_ddr.txt").read_text().splitlines()
    expected = bytearray()
    # Offset by one half clock to exercise both midpoint paths with
    # identical transitions. Pad the final pair with idle if necessary.
    samples = [0] * phase
    for row in rows:
        hz, frame, packed = row.split()
        data = bytes.fromhex(frame)
        assert (zlib.crc32(data) == 0x2144DF1C) == (hz != "120000000")
        expected.extend(data)
        samples.extend(byte >> bit & 1 for byte in bytes.fromhex(packed) for bit in range(8))
        samples.extend([0] * 768)
    samples.extend([0] * phase)
    out = _run_ddr(tmp_path, samples, "d515" if early else "d511")
    assert out.splitlines()[0].split() == [expected.hex(), "2", "1", "PASS"]


def _run_ddr(tmp_path, samples, control):
    pairs = [r | (f << 1) for r, f in zip(samples[::2], samples[1::2])]
    (tmp_path / "pairs.hex").write_text("".join(f"{v}\n" for v in pairs))
    tb = tmp_path / "dual_edge.v"
    tb.write_text(DDR_TB.replace("COUNT", str(len(pairs))).replace("CONTROL", control))
    sources = [str(tb), str(ROOT / "src/manchester_rx.v"), str(ROOT / "src/crc32_unit.v")]
    return _vvp(tmp_path, "dual_edge", sources, defines=("PC_MRX_DDR",))


@pytest.mark.parametrize("size, error", [(64, 8), (63, 1), (257, 2), (64, 4)])
def test_ddr_first_invalid_even_when_filtered(tmp_path, size, error):
    def waveform(frame, end=1):
        return [level for level in bs.eth_halfcells(bs.ETH_PREAMBLE + frame) for _ in range(4)] + [end]*32

    first = bytearray(_rx_frame(size, 42))
    if error == 8:
        first[-1] ^= 1
    # Start late enough to wrap RAM. A second, different error must not
    # replace the original, and data reception continues after the trigger.
    bad = waveform(first, 0 if error == 4 else 1)
    samples = [0]*33000 + waveform(_rx_frame(64, 1)) + [0]*256 + bad + [0]*256
    end = len(samples) - 256
    samples += waveform(_rx_frame(60, 7)) + [0]*256 + waveform(_rx_frame(80, 2))
    lines = _run_ddr(tmp_path, samples, "d513").splitlines()
    assert lines[0].endswith(" 2 2 PASS")
    status, count, low, high, good, cursor = (int(x, 16) for x in lines[1].split())
    assert status & 0xfc2f == 0xdc20 | error
    assert count == min(size, 256) and good == 1
    assert low | high << 16 == zlib.crc32(first) ^ 0xffffffff
    words = bytes.fromhex(lines[2])
    assert len(words) == 4096
    words = words[cursor*2:] + words[:cursor*2]
    history = [byte >> bit & 1 for i in range(0, len(words), 2)
               for byte in words[i:i+2][::-1] for bit in range(8)]
    # Recording ends on the last complete word before the trigger.
    assert any(samples[i-len(history):i] == history for i in range(end-24, end+9, 2))


def test_ddr_replay_single_sample_error(tmp_path):
    # Tang 25K, GP17 -> G10. Last frame of the first-failure trace,
    # starting on a rising clock 29 samples before the first rising midpoint.
    ref, packed = (ROOT / "tests_py/data/ethernet_ddr_glitch.txt").read_text().split()
    frame = bytes.fromhex(ref)
    samples = [v >> n & 1 for v in bytes.fromhex(packed) for n in range(8)]
    ideal = [v for v in bs.eth_halfcells(bs.ETH_PREAMBLE + frame) for _ in range(4)]
    assert [i for i, v in enumerate(ideal) if samples[25 + i] != v] == [682]
    # Both timelines are identical except for one falling sample. Replay
    # the measured one first, then restore only that sample in the copy.
    lines = _run_ddr(tmp_path, samples, "d511").splitlines()
    actual = bytearray(frame)
    actual[2] ^= 0x20
    assert lines[0].split() == [actual.hex(), "0", "1", "PASS"]
    assert lines[1].split()[:4] == ["da08", "0040", "6b3c", "7108"]
    samples[25 + 682] = 0
    clean = _run_ddr(tmp_path, samples, "d511").splitlines()
    assert clean[0].split() == [ref, "1", "0", "PASS"]
    assert clean[1].startswith("d000 ")


def test_eth_soak_captures_never_deliver_corruption_in_lockstep(tmp_path):
    # Tang 25K diagnostic build, trigger on the first bad frame. Each row
    # holds Pico Hz, the transmitted frame and 40 MHz synchronized RD samples
    # (LSB first, starting 32 clocks before the first preamble edge).
    rows = (ROOT / "tests_py/data/ethernet_soak.txt").read_text().splitlines()
    assert [row.split()[0] for row in rows] == ["120000000", "99600000"]
    board = IssBoard(record=True)
    board.rst_n = 0
    bench = board.bench()
    bench.reset()
    programs = {k: fw.program("eth_10baset_trx", k) for k in ("tx", "rx")}
    trx = pcd.Eth10BaseTTrx(bench.drv, programs, bs.ETH_DUT_MAC, bs.ETH_DUT_IP)
    buf = bytearray(256)
    for early in (False, True):
        trx.start(prefer_early=early)
        for row in rows:
            hz, frame, samples = row.split()
            expected = bytes.fromhex(frame)
            assert zlib.crc32(expected) == 0x2144DF1C
            for byte in bytes.fromhex(samples):
                for bit in range(8):
                    board.clock(rd=byte >> bit & 1)
            board.clock(64)
            n = trx.poll_rx_into(buf)
            # Early sampling resolves the nominal capture. Allow future
            # decoders to recover either frame, but never accept a wrong bit.
            if buf == expected or (early and hz == "120000000"):
                assert n == 256 and buf == expected
            else:
                assert n == -256 and zlib.crc32(buf) != 0x2144DF1C
            assert trx.poll_rx_into(buf) is None
        good, bad, drops = trx.rx_stats()
        assert good + bad == 2 and drops == 0
    _check_lockstep(board, tmp_path)


def test_eth_filter_in_lockstep(tmp_path):
    board = IssBoard(record=True)
    board.rst_n = 0
    bench = board.bench()
    bench.reset()
    programs = {k: fw.program("eth_10baset_trx", k) for k in ("tx", "rx")}
    trx = pcd.Eth10BaseTTrx(bench.drv, programs, bs.ETH_DUT_MAC, bs.ETH_DUT_IP)
    trx.start(ethertype=0x0806)
    bench.drv.write_reg(G["MRX_TYPE"], 0x0800)  # frozen while receiving
    assert bench.drv.read_reg(G["MRX_TYPE"]) == 0x0806

    def send(size, kind, corrupt=False):
        body = bytearray(_rx_frame(size, kind & 255)[:-4])
        body[12:14] = kind.to_bytes(2, "big")
        frame = bytes(body) + (zlib.crc32(body) ^ corrupt).to_bytes(4, "little")
        for level, count in bs.runs(bs.eth_halfcells(bs.ETH_PREAMBLE + frame)):
            board.clock(2 * count, rd=level)
        board.clock(12, rd=1)
        board.clock(372)
        return frame

    send(256, 0x0800)
    assert trx.poll_rx() is None
    first = send(65, 0x0806)
    send(129, 0x8806)
    second = send(256, 0x0806)
    third = send(127, 0x0806, True)
    send(64, 0x8100)  # full queue, unrelated traffic still counts as filtered
    send(64, 0x0806)
    assert trx.rx_stats() == (6, 1, 1) and trx.rx_filtered() == 3
    assert [trx.poll_rx() for _ in range(4)] == [
        (first, True), (second, True), (third, False), None]
    trx.stop_rx()
    assert trx.rx_filtered() == 0
    trx.arm_rx()
    send(64, 0x0800)
    assert trx.poll_rx() is None and trx.rx_filtered() == 1
    _check_lockstep(board, tmp_path)


def test_eth_queue_into_mixed_sizes_and_retry():
    board = IssBoard()
    bench = board.bench()
    bench.reset()
    programs = {k: fw.program("eth_10baset_trx", k) for k in ("tx", "rx")}
    trx = pcd.Eth10BaseTTrx(bench.drv, programs, bs.ETH_DUT_MAC, bs.ETH_DUT_IP)
    buf = bytearray([0x53] * 256)
    assert trx.poll_rx_into(buf) is None
    trx.start()
    assert trx.poll_rx_into(buf) is None

    def send(frame):
        for level, count in bs.runs(bs.eth_halfcells(bs.ETH_PREAMBLE + frame)):
            board.clock(2 * count, rd=level)
        board.clock(12, rd=1)
        board.clock(372)

    first = _rx_frame(65, 0)
    send(first)
    with pytest.raises(TypeError):
        trx.poll_rx_into(bytes(256))
    with pytest.raises(ValueError, match="too small"):
        trx.poll_rx_into(bytearray(64))
    assert board.cs_level == 1
    assert trx.poll_rx_into(buf) == 65 and trx.rx_source == "MRX hardware CRC"
    assert buf[:65] == first and buf[65:] == bytes([0x53] * 191)
    views = trx._reader.views[67]
    second = _rx_frame(256, 1)
    send(second)
    snapshot = trx.poll_rx()
    bad = bytes(66)
    send(bad)
    assert trx.poll_rx_into(buf) == -66 and trx.rx_source is None
    assert buf[:66] == bad and trx._reader.views[67] is views
    send(second)
    assert trx.poll_rx_into(buf) == 256 and buf == second
    buf[0] ^= 1
    assert snapshot == (second, True)
    assert trx.poll_rx_into(buf) is None
    assert trx.rx_stats() == (3, 1, 0)


@pytest.mark.parametrize("into", [False, True])
def test_eth_queue_read_failure_preserves_descriptor(monkeypatch, into):
    board = IssBoard()
    driver = board.bench().drv
    reader = pcd._MRXReader(driver)
    commands = []

    def broken_transfer(tx, rx):
        commands.append(tx[0])
        if tx[0] == G["MRX_HEAD"]:
            rx[:] = bytes([0, 0xe0, 64])
        elif tx[0] == G["SRAM_DATA"]:
            raise OSError("SPI read failed")

    monkeypatch.setattr(reader, "transfer", broken_transfer)
    with pytest.raises(OSError, match="SPI read failed"):
        reader.read(bytearray(64) if into else None)
    assert board.cs_level == 1 and G["MRX_HEAD"] | 128 not in commands


def test_eth_queue_drain_during_arrival():
    bus = DirectBus(lambda _: 0)
    programs = {k: fw.program("eth_10baset_trx", k) for k in ("tx", "rx")}
    trx = pcd.Eth10BaseTTrx(DirectDriver(bus), programs, bs.ETH_DUT_MAC, bs.ETH_DUT_IP)
    trx.start()
    frames = [_rx_frame(64, i) for i in range(20)]
    line = []
    for frame in frames:
        line += bs.eth_halfcells(bs.ETH_PREAMBLE + frame) + [1] * 6 + [0] * 186
    start = bus.clk
    bus.line = lambda clk, t=start: line[(clk - t) // 2] << pcd.ETH_RD if clk - t < 2 * len(line) else 0
    buf = bytearray(64)
    for i, frame in enumerate(frames):
        # Begin each SRAM burst while the next frame is already on RD.
        bus.step(start + 2688 + 100 - bus.clk)
        if i % 2:
            assert trx.poll_rx_into(buf) == 64 and buf == frame
        else:
            assert trx.poll_rx() == (frame, True)
        start += 2688
    assert trx.rx_stats() == (20, 0, 0)


def test_tang_build_tracks_header_and_recipe_settings(tmp_path):
    # Replace the expensive tools with a recorder that creates their outputs.
    fake = tmp_path / 'tool'
    fake.write_text('''#!/bin/sh
set -eu
echo "$1" >> steps
case "$1" in
  synth) touch build/synth.json ;;
  pnr) echo "$*" > pnr.args; touch build/pnr.json ;;
  pack) touch build/protocore_tang25k.fs ;;
esac
''')
    fake.chmod(0o755)
    target = tmp_path / 'fpga/tang25k'
    shutil.copytree(FPGA, target, ignore=shutil.ignore_patterns('build'))
    shutil.copytree(ROOT / 'src', tmp_path / 'src')

    def steps(*args):
        log = target / 'steps'
        log.write_text('')
        subprocess.run(['make', 'build', f'YOSYS={fake} synth', f'NEXTPNR={fake} pnr',
                        f'GOWIN_PACK={fake} pack', f'PYTHON={fake} timing', *args], cwd=target, check=True)
        return log.read_text().splitlines()

    all_steps = ['synth', 'pnr', 'pack']
    assert steps() == all_steps
    assert steps() == []
    assert steps('SEED=99') == ['pnr', 'pack']
    assert steps('SEED=99', 'CRITEXP=4') == ['pnr', 'pack']
    assert steps('ABC9_W=500') == all_steps
    assert steps() == all_steps
    assert steps('MRX_DDR=1') == ['synth', 'pnr', 'timing', 'pack']
    args = (target / 'pnr.args').read_text()
    assert '--seed 5 ' in args and '--placer-heap-beta 0.82 --tmg-ripup' in args
    assert '--timing-allow-fail' not in args
    assert '--sdf build/route.sdf' in args and '--detailed-timing-report' in args
    assert steps('MRX_DDR=1') == []
    assert steps('MRX_DDR=1', 'SEED=11') == ['pnr', 'timing', 'pack']
    assert '--seed 11 ' in (target / 'pnr.args').read_text()
    assert steps() == all_steps
    args = (target / 'pnr.args').read_text()
    assert '--seed 7 ' in args and '--sdf' not in args
    assert steps('-W', '../../src/isa_defs.vh') == all_steps


@pytest.mark.parametrize('fault', [{'ovf': 1}, {'conflict': 1}, {'count': 257}])
def test_eth_bad_dma_status_cannot_pass_crc(fault, monkeypatch):
    d = DirectDriver(DirectBus(lambda _: 0))
    trx = pcd.Eth10BaseTTrx(d, {}, bs.ETH_DUT_MAC, bs.ETH_DUT_IP)
    trx._receiving = True
    status = dict(done=1, count=64, ovf=0, conflict=0)
    status.update(fault)
    monkeypatch.setattr(d, 'dma_status', lambda channel: status)
    monkeypatch.setattr(d, 'read_reg', lambda reg: 1 << isa.EVENTS['CRC32_OK'])
    monkeypatch.setattr(d, 'sram_read', lambda *args: pytest.fail('invalid DMA buffer read'))
    assert trx.poll_rx() == (b'', False)
    assert trx.rx_source is None


def test_uart_checks_tx_even_if_rx_loses_bytes(monkeypatch):
    from unittest.mock import Mock

    bench = Mock()
    result = bs.Results('UART', bench)
    peer = Mock()
    fifo = []
    peer.rx_fifo.side_effect = lambda: len(fifo)
    peer.get.side_effect = lambda: fifo.pop(0)

    def put(sm, byte):
        assert sm == 1 and len(fifo) < 8
        fifo.append(byte << 24)
        return True

    bench.drv.put.side_effect = put
    monkeypatch.setattr(bs, 'machine', Mock())
    monkeypatch.setattr(bs, '_pio_programs', lambda: {'uart_rx': 'rx'})
    monkeypatch.setattr(bs, '_sm', Mock(return_value=peer))
    monkeypatch.setattr(bs, '_pio_close', Mock())
    monkeypatch.setattr(bs, '_get_n', lambda *args: [])
    bs._s2_uart(result, bench)
    assert [(name, ok) for name, ok, _ in result.items] == [
        ('uart.rx.1mbps', False), ('uart.tx.1mbps', True)]
