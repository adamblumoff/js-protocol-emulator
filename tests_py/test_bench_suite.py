"""Pico 2 bench suite (tools/bench_suite.py, tools/bench_firmware.py) and the Tang
Primer 25K FPGA target (fpga/tang25k/): firmware image freshness, MicroPython-safe
imports, stages 1 and 3 end to end on ProtoCoreISS through pin-level SPI, the
USB / 10BASE-T host codecs against the real firmware on the ISS, RTL lint, the SRAM
shim against the IHP model, and the core + shim in lockstep with the ISS."""
import ast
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
        "dma_engine", "logic_analyzer", "mem_subsys", "protocore_top")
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
MICROPYTHON_IMPORTS = {"machine", "rp2", "time", "struct", "sys",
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

    def clock(self, n=1, sck=0, mosi=0):
        m = self.m
        ui = self.cs_level | sck << 1 | mosi << 2
        for _ in range(n):
            uio = m.uio_out & m.uio_oe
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
            if lv == bs.USB_SE0:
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
def test_fpga_rtl_lints_clean_with_verilator_and_icarus(tmp_path):
    sources = FPGA_SOURCES + CORE_SOURCES
    v = subprocess.run([tool("verilator"), "--lint-only", "-Wall", "-I" + str(ROOT / "src"),
                        "--top-module", "tang25k_top", *sources], capture_output=True, text=True)
    assert v.returncode == 0 and "%Warning" not in v.stderr and "%Error" not in v.stderr, v.stderr
    i = subprocess.run([tool("iverilog"), "-g2012", "-Wall", "-I", str(ROOT / "src"),
                        "-s", "tang25k_top", "-o", str(tmp_path / "top.vvp"), *sources],
                       capture_output=True, text=True)
    assert i.returncode == 0 and not i.stdout.strip() and not i.stderr.strip(), i.stderr
    v = subprocess.run([tool("verilator"), "--lint-only", "-Wall", "-I" + str(ROOT / "src"),
                        "--top-module", "tt_um_adamblumoff_protocore", str(SHIM), *CORE_SOURCES],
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


def test_core_with_sram_shim_runs_stage3_in_lockstep_with_iss(tmp_path):
    """tt_um_adamblumoff_protocore + sram_fpga_shim.v (the FPGA netlist's RTL) replays the
    whole of stage 3 (pin-level SPI, SRAM mailbox bursts on both banks, DMA-A/B, CRC-32
    append + residue, RLE logic analyzer on bank 1) cycle for cycle against the ISS."""
    board = IssBoard(record=True)
    board.rst_n = 0                                    # the RTL starts in reset, too
    res = bs.stage3_dma_crc_la(board.bench())
    assert res.passed
    (tmp_path / "vectors.mem").write_text("\n".join(board.vectors))
    (tmp_path / "tb.v").write_text(LOCKSTEP_TB.replace("COUNT", str(len(board.vectors))))
    out = _vvp(tmp_path, "lockstep", [str(tmp_path / "tb.v"), str(SHIM), *CORE_SOURCES])
    assert "PASS %d cycles" % len(board.vectors) in out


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
    run = subprocess.run([str(ROOT / "tools" / "deploy_pico2.sh"), "--stage", "3", "--port", "X"],
                         env=dict(os.environ, MPREMOTE=str(fake)), capture_output=True,
                         text=True, check=True)
    copy, copied, call = run.stdout.split("\n", 2)
    assert copied.startswith("copied ")
    files = ["isa_constants.py", "rp2350_driver.py", "bench_firmware.py", "bench_suite.py"]
    assert copy.split("|")[:2] == ["connect", "X"]
    assert [a for a in copy.split("|") if a.startswith(":")] == [":" + f for f in files]
    assert call.startswith("connect|X|soft-reset|+|exec|import bench_suite")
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
