# SPDX-License-Identifier: GPL-3.0-only
"""ProtoCore CAN node on the FPGA bench against can2040. The Pico 2 is the host, the other
node and the bus, so the usual uio0/uio1 wires are enough. See docs/can.md.

    import canbench
    canbench.main()            # canbench.main(alt_pins=False) for the default wiring
"""
import machine, rp2, time, random, gc
from machine import Pin
import bench_suite as b, rp2350_driver as p, bench_firmware as fw, canpeer
TXD, RXD = 16, 17       # Pico pins of uio0 and uio1
PEER_TX = 22            # can2040's transmitter, not connected to anything

@rp2.asm_pio(set_init=rp2.PIO.OUT_HIGH, out_init=rp2.PIO.OUT_HIGH)
def wired_and():            # RXD = TXD and the peer's transmitter, one pass per 3 clocks
    wrap_target()
    label("top")
    jmp(pin, "copy")
    set(pins, 0)
    jmp("top")
    label("copy")
    mov(pins, pins)
    wrap()

def setup(rate):
    bench = b.Bench(); bench.reset()
    Pin(TXD, Pin.IN, Pin.PULL_UP)
    canpeer.start(machine.freq(), rate, RXD, PEER_TX)
    sm = rp2.StateMachine(4, wired_and, freq=machine.freq(), in_base=Pin(TXD), jmp_pin=Pin(PEER_TX), set_base=Pin(RXD), out_base=Pin(RXD))
    sm.active(1)
    can = p.CanController(bench.drv, fw.PROGRAM_SETS['can']); can.start(rate)
    time.sleep_ms(5)
    return bench, sm, can

def frame(rng, station):
    ext = rng.getrandbits(1); rem = rng.getrandbits(3) == 0
    i = (rng.getrandbits(29) if ext else rng.getrandbits(11)) & ~1 | station
    n = rng.getrandbits(4) % 9
    data = b'' if rem else bytes(rng.choice((0, 255, rng.getrandbits(8))) for _ in range(n))
    return i, data, bool(ext), bool(rem), n

def run(rate, count, seed=1, both=True):
    """`count` frames each way, or one way with both='peer' or both='chip'."""
    rng = random; rng.seed(seed)
    bench, sm, can = setup(rate)
    peer_out = [frame(rng, 0) for _ in range(count)]; chip_out = [frame(rng, 1) for _ in range(count)]
    if both == 'peer': chip_out = []
    if both == 'chip': peer_out = []
    got_chip, got_peer, res = [], [], {}
    a = c = 0; t0 = time.ticks_ms(); last = t0; bad = 0
    try:
        while time.ticks_diff(time.ticks_ms(), last) < 400:
            if a < len(peer_out):
                f = peer_out[a]
                if canpeer.send(f[0], f[2] | f[3] << 1, f[4], f[1]): a += 1; last = time.ticks_ms()
            r = can.poll_tx()
            if r is not None:
                last = time.ticks_ms()
                for k, v in can.tx_results.items(): res[k] = res.get(k, 0) + v
                bad += not r
            if not can.sending and c < len(chip_out):
                f = chip_out[c]; can.send(f[0], f[1], extended=f[2], remote=f[3], dlc=f[4]); c += 1; last = time.ticks_ms()
            f = can.poll_rx()
            if f: got_chip.append(f); last = time.ticks_ms()
            f = canpeer.recv()
            if f: got_peer.append(f); last = time.ticks_ms()
        ms = time.ticks_diff(last, t0)
        st = canpeer.stats()
        ok = got_chip == peer_out and got_peer == chip_out and not bad
        print(rate, 'OK' if ok else 'FAIL', 'peer->chip %d/%d' % (len(got_chip), len(peer_out)), 'chip->peer %d/%d' % (len(got_peer), len(chip_out)),
              'chip results', res, 'can2040 (rx,tx,attempts,parse_err,sent,irqs)', st, ms, 'ms')
        if not ok:
            for n, (x, y) in enumerate(zip(got_chip, peer_out)):
                if x != y: print(' chip rx', n, x, 'want', y); break
            for n, (x, y) in enumerate(zip(got_peer, chip_out)):
                if x != y: print(' peer rx', n, x, 'want', y); break
        return ok
    finally:
        canpeer.stop(); sm.active(0); rp2.PIO(1).remove_program(); bench.release_peers(); Pin(PEER_TX, Pin.IN); bench.reset()

def contend(rate, count, seed=9):
    """Fill can2040's queue, then hand the chip a frame while the bus is busy, so both
    wait for the same idle and arbitrate."""
    rng = random; rng.seed(seed); bench, sm, can = setup(rate)
    got_chip, got_peer, res = [], [], {}; want_chip, want_peer = [], []; bad = 0
    d = bench.drv; real = d.write_reg; IRQ = p.isa.GLOBAL_REGS['IRQ_REG']; hold = [False]
    d.write_reg = lambda a, v: None if hold[0] and a == IRQ else real(a, v)
    def pump():
        nonlocal bad
        r = can.poll_tx()
        if r is not None:
            bad += not r
            for k, v in can.tx_results.items(): res[k] = res.get(k, 0) + v
        f = can.poll_rx()
        if f: got_chip.append(f)
        f = canpeer.recv()
        if f: got_peer.append(f)
    try:
        for _ in range(count):
            f = frame(rng, 1); hold[0] = True
            can.send(f[0], f[1], extended=f[2], remote=f[3], dlc=f[4]); want_peer.append(f); hold[0] = False
            batch = [frame(rng, 0) for _ in range(4)]
            for f in batch:
                while not canpeer.send(f[0], f[2] | f[3] << 1, f[4], f[1]): pump()
            real(IRQ, 1 << 12)                 # GO while can2040 is sending
            want_chip += batch
            while can.sending: pump()
        for _ in range(300): pump(); time.sleep_us(200)
        ok = got_chip == want_chip and got_peer == want_peer and not bad
        print(rate, 'contend', 'OK' if ok else 'FAIL', 'peer->chip %d/%d chip->peer %d/%d' % (len(got_chip), len(want_chip), len(got_peer), len(want_peer)), 'chip results', res, 'can2040', canpeer.stats())
        return ok
    finally:
        canpeer.stop(); sm.active(0); rp2.PIO(1).remove_program(); bench.release_peers(); Pin(PEER_TX, Pin.IN); bench.reset()


def main(alt_pins=True, rates=(125000, 250000, 500000, 1000000), frames=150):
    """Traffic both ways, then forced arbitration, at every rate. True if all passed."""
    global TXD, RXD
    if alt_pins:
        b.use_alt_pins()
    TXD, RXD = b.PEER_PINS[:2]
    ok = [run(r, frames, seed=r // 1000) for r in rates] + [contend(r, frames // 3) for r in rates]
    print("CAN bench", "PASS" if all(ok) else "FAIL")
    return all(ok)
