"""firmware/can.pasm and CanController on a shared bus with independent CAN nodes.

The nodes in test/can_node.py come from the protocol definition. They record every form,
stuff and CRC error they see, so an early or late ACK or a badly aligned bit fails here.
"""
import random
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "test")]
from can_node import CanNode  # noqa: E402
from tools import rp2350_driver as host  # noqa: E402
from tools.asm import assemble_programs  # noqa: E402
from tools.iss import ProtoCoreCoreModel  # noqa: E402

PROGRAMS = assemble_programs(ROOT / "firmware" / "can.pasm")


class BusDriver(host.ProtoCoreDriver):
    """Register access that keeps the whole bus running. A fast host by default."""

    pace = 20

    def __init__(self, bus, model):
        self.bus, self.model = bus, model

    def read_reg(self, addr):
        value = self.bus.tick(self.model, lambda: self.model.read_reg(addr))
        self.bus.run(self.pace)
        return value

    def write_reg(self, addr, value):
        self.bus.tick(self.model, lambda: self.model.write_reg(addr, value))
        self.bus.run(self.pace)

    def write_burst(self, addr, values):
        for value in values:
            self.bus.tick(self.model, lambda: self.model.write_reg(addr, value))
            self.bus.run(8)

    def read_burst(self, addr, count):
        return [self.read_reg(addr) for _ in range(count)]


class Bus:
    """Wired-AND bus. `delay` is the TXD to RXD delay of every transceiver in clocks."""

    def __init__(self, nodes, bitrate=1000000, chips=1, delay=0):
        self.nodes, self.bit = [], 40000000 // bitrate
        self.line = [1] * (delay + 1)
        self.noise = None
        self.models = [ProtoCoreCoreModel() for _ in range(chips)]
        self.chips = [host.CanController(BusDriver(self, m), PROGRAMS) for m in self.models]
        for chip in self.chips:
            chip.start(bitrate)
        self.nodes = nodes    # they stay off the bus until the chips are configured

    def tick(self, model=None, access=None):
        level = all(node.tx for node in self.nodes)
        for m in self.models:
            _, out, oe = m.pads
            level = level and not (oe & 1 and not out & 1)
        self.line.append(int(level))
        level = self.line.pop(0)
        if self.noise:
            level ^= self.noise()
        result = None
        for m in self.models:
            m.uio_in = 1 | level << 1
            if m is model:
                result = access()
            else:
                m.step(m.ui_in, m.uio_in)
        for node in self.nodes:
            node.step(level)
        return result

    def run(self, clocks):
        for _ in range(clocks):
            self.tick()

    def settle(self, traffic, bits=1500):
        """Run until every node queue and every chip's (send arguments) list is empty.
        Returns what each chip received, its own frames included."""
        got = [[] for _ in self.chips]
        quiet = 0
        for _ in range(bits // 3):
            self.run(3 * self.bit)
            for chip, frames, seen in zip(self.chips, traffic, got):
                if chip.sending:
                    done = chip.poll_tx()
                    if done is not None:
                        assert done, chip.tx_results
                        frames.pop(0)
                elif frames:
                    chip.send(*frames[0])
                while True:
                    frame = chip.poll_rx(own=True)
                    if frame is None:
                        break
                    seen.append(frame)
            busy = any(traffic) or any(n.queue or n.busy for n in self.nodes)
            quiet = 0 if busy else quiet + 1
            if quiet == 6:
                return got
        raise AssertionError("bus never went quiet: %r %r" % (traffic, [n.queue for n in self.nodes]))


def test_can_formats_and_bad_crc():
    """Both identifier lengths, remote frames, the size limits and stuffing up to the last
    CRC bit, in both directions. Nobody acknowledges a frame with a bad CRC."""
    frames = [(0x000, bytes(8)), (0x7FF, b"\xff" * 8), (0x1FFFFFFF, b"", True),
              (0x0AAAAAAA, b"\x12\x34\x56", True), (0x123, b"", False, True, 5),
              (0x00000000, b"\x00", True)]
    # five equal bits at the end of the CRC put a stuffed bit in front of the delimiter
    tail = next((n, b"") for n in range(0x200, 0x7FF)
                if host.can_crc(host._can_header(n, 0, False, False)) & 31 in (0, 31))
    frames.append(tail)
    node = CanNode(40)
    bus = Bus([node])
    for frame in frames:
        node.send(*frame[:4], dlc=frame[4] if len(frame) > 4 else None)
    got = bus.settle([[]])[0] + bus.settle([list(frames)])[0]
    assert not node.errors and node.results == ["ack"] * len(frames)
    full = [(f + (False,) * (4 - len(f)))[:4] for f in frames]
    assert sorted(g[:4] for g in got if not g[5]) == sorted(full)
    assert sorted(g[:4] for g in got if g[5]) == sorted(full)
    assert {g[4] for g in got if g[3]} == {5}, "a remote frame keeps its DLC"
    assert sorted(node.received) == sorted(full * 2)

    node.results.clear()
    node.send(0x155, b"\x55", crc_error=1)
    bus.run(90 * bus.bit)
    assert node.results and set(node.results) == {"no ack"}
    assert bus.chips[0].poll_rx() is None


@pytest.mark.parametrize("bitrate", [500000, 250000, 125000])
def test_can_other_bit_rates(bitrate):
    """The ACK lands inside its slot although the request path has a fixed clock part."""
    node = CanNode(40000000 / bitrate)
    bus = Bus([node], bitrate)
    node.send(0x2A5, b"\x0f")
    got = bus.settle([[(0x15A5A5A5, b"\xf0", True)]])[0]
    assert not node.errors and node.results == ["ack"]
    assert [g[:2] for g in got] == [(0x2A5, b"\x0f"), (0x15A5A5A5, b"\xf0")]


@pytest.mark.parametrize("seed,ppm,delay,chips", [
    (1, 5000, 0, 1), (2, 3000, 8, 1), (7, 0, 10, 1), (8, 1000, 5, 1), (4, 100, 4, 2),
])
def test_can_arbitration(seed, ppm, delay, chips):
    """Everyone sends at once. Clock error and up to 250 ns of transceiver delay at
    1 Mb/s. Every frame reaches every station exactly once and nobody sees an error."""
    rng = random.Random(seed)
    nodes = [CanNode(40 * (1 + ppm * 1e-6)), CanNode(40 * (1 - ppm * 1e-6))]
    sent = []

    def frame(station):
        extended = rng.random() < 0.5
        ident = rng.getrandbits(29 if extended else 11) & ~7 | station
        sent.append((ident, rng.choice([rng.randbytes(rng.randrange(9)), bytes(8)]), extended, False))
        return sent[-1]

    for k, node in enumerate(nodes):
        for _ in range(3):
            node.send(*frame(k))
    bus = Bus(nodes, chips=chips, delay=delay)
    traffic = [[frame(4 + j) for _ in range(3 if chips == 1 else 2)] for j in range(chips)]
    got = bus.settle(traffic)
    assert [n.errors for n in nodes] == [[], []]
    for seen in got + [n.received for n in nodes]:
        assert sorted(s[:4] for s in seen) == sorted(sent)


@pytest.mark.parametrize("offsets,delay,sample", [
    (range(20), 0, 0.875), (range(18), 8, 0.8), (range(18, 36), 8, 0.8),
])
def test_can_start_of_frame_alignment(offsets, delay, sample):
    """Another node's SOF at every clock while the chip takes up its own frame.

    Twenty consecutive clocks cover every phase of the link's tick. One in the clock of
    the SOF edge used to put the ACK half a bit early, which a node sampling late sees in
    the CRC delimiter. A SOF during the lead-in used to be joined half a bit late, too much
    with 200 ns of transceiver delay."""
    node = CanNode(40, sample=sample)
    bus = Bus([node], delay=delay)
    chip = bus.chips[0]
    transmitter = bus.models[0].engines[0]
    bus.run(900)
    for offset in offsets:
        node.received.clear()
        chip.send(0x456, b"")
        for _ in range(2000):
            if (transmitter.pc, transmitter.x) == (PROGRAMS["tx"].labels["rec"], 4):
                break               # 19 clocks before it takes the frame
            bus.tick()
        else:
            raise AssertionError("the chip never picked up its frame")
        bus.run(offset)
        node.phase = node.length    # its next bit starts now
        node.send(0x423, b"")       # wins, and its first bit is recessive
        got = [g[0] for g in bus.settle([[()]])[0]]
        assert not node.errors, (offset, node.errors)
        assert sorted(got) == sorted(n[0] for n in node.received) == [0x423, 0x456], offset
        bus.run(500 + offset)


@pytest.mark.parametrize("seed", range(2))
def test_can_recovers_from_noise(seed):
    """Bus glitches cut frames short, change their length and hold the bus dominant. No
    altered frame may reach the host, and clean traffic must work again afterwards."""
    rng = random.Random(seed)
    node = CanNode(40)
    bus = Bus([node])
    chip = bus.chips[0]
    burst = [0]

    def noise():
        if not burst[0] and rng.random() < 1 / 900:
            burst[0] = rng.choice([1, 2, 10, 40, 90, 300])
        burst[0] = max(0, burst[0] - 1)
        return burst[0] > 0

    bus.noise = noise
    sent, received = set(), []
    for n in range(400):
        if not node.queue:
            frame = n * 37 & 0x7FF, rng.randbytes(n % 9)
            sent.add(frame)
            node.send(*frame)
        if not chip.sending:
            chip.send(0x7F0, b"chip", attempts=1000)
        bus.run(100)
        chip.poll_tx()
        received += [chip.poll_rx()]
    assert {f[:2] for f in received if f} <= sent
    bus.noise = None
    for _ in range(100):    # both sides finish what they were sending
        bus.run(120)
        chip.poll_tx()
        chip.poll_rx()
    assert not node.queue and not chip.sending
    node.errors.clear()
    node.received.clear()
    node.send(0x111, b"clean")
    got = bus.settle([[(0x222, b"after")]])[0]
    assert not node.errors
    assert [g[:2] for g in got] == [(0x111, b"clean"), (0x222, b"after")]


def test_can_slow_host_misses_nothing(monkeypatch):
    """Back-to-back frames while the host needs 12 us per register access. The receive count
    passes 1023 on the way and the DMA keeps running."""
    node = CanNode(40)
    bus = Bus([node])
    chip = bus.chips[0]
    dma = bus.models[0].dma[1]
    dma.cnt = chip._read = 900      # as after 900 received bytes
    chip.drv.write_reg(host.isa.GLOBAL_REGS["DMA_B_LEN"], (900 + host.CAN_RX_WINDOW) & 1023)
    monkeypatch.setattr(BusDriver, "pace", 500)
    frames = [(0x100 + n, bytes([n]) * 8) for n in range(26)]
    for frame in frames:
        node.send(*frame)
    got = bus.settle([[]], bits=6000)[0]
    assert [g[:2] for g in got] == frames
    assert node.results == ["ack"] * len(frames) and not node.errors


def test_can_full_window_holds_senders_back(monkeypatch):
    """When the host does not read, the chip stops acknowledging instead of losing frames,
    and carries on once there is room. A frame it is sending itself is not overwritten."""
    monkeypatch.setattr(host, "CAN_RX_WINDOW", 40)
    node = CanNode(40)
    bus = Bus([node])
    chip = bus.chips[0]
    frames = [(0x100 + n, bytes([n]) * 8) for n in range(8)]
    for frame in frames:
        node.send(*frame)
    bus.run(130 * 8 * bus.bit)
    assert "no ack" in node.results and node.queue
    chip.send(0x7F0, b"\x5a" * 8, attempts=1000)
    got = bus.settle([[()]], bits=6000)[0]
    assert [g[:2] for g in got if not g[5]] == frames
    assert [g[:2] for g in got if g[5]] == [(0x7F0, b"\x5a" * 8)]
    assert sorted(set(node.received)) == sorted((i, d, False, False) for i, d in
                                                frames + [(0x7F0, b"\x5a" * 8)])


def test_can_rejects_invalid_requests():
    for args in [(0x800, b""), (1 << 29, b"", True), (1, bytes(9)), (1, b"\0", False, True)]:
        with pytest.raises(ValueError):
            host.can_tx_bytes(*args)
    with pytest.raises(ValueError):
        host.can_start_plan(PROGRAMS, 800000)
