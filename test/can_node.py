"""A CAN 2.0 node written from the protocol definition, one step per chip clock.

It shares no code with the firmware, the driver or the simulator. It samples at 80 % of
its own bit time, resynchronizes by at most `sjw`, arbitrates, acknowledges good frames
and records every form error it sees.
"""


def bits_of(value, width):
    return [value >> n & 1 for n in reversed(range(width))]


def value_of(bits):
    return int("".join(map(str, bits)) or "0", 2)


def crc15(bits):
    reg = 0
    for bit in bits:
        top = reg >> 14 ^ bit
        reg = reg << 1 & 0x7FFF
        if top:
            reg ^= 0x4599
    return reg


def frame_bits(ident, data=b"", extended=False, remote=False, dlc=None):
    """Unstuffed bits from SOF to the last data bit."""
    dlc = len(data) if dlc is None else dlc
    if extended:
        bits = [0] + bits_of(ident >> 18, 11) + [1, 1] + bits_of(ident & 0x3FFFF, 18)
    else:
        bits = [0] + bits_of(ident, 11)
    bits += [int(remote), 0, 0] + bits_of(dlc, 4)
    return bits + [b for byte in data for b in bits_of(byte, 8)]


def stuff(bits):
    out, run, last = [], 0, None
    for bit in bits:
        run = run + 1 if bit == last else 1
        last = bit
        out.append(bit)
        if run == 5:
            last, run = 1 - bit, 1
            out.append(last)
    return out


class CanNode:
    def __init__(self, bit_clocks, sjw=0.125, ack=True, sample=0.8):
        self.length, self.sjw, self.ack, self.sample = bit_clocks, sjw, ack, sample
        self.phase, self.sampled, self.prev, self.level = 0.0, False, 1, 1
        self.tx, self.next_tx = 1, 1
        self.quiet = 0              # recessive bits since the last dominant one
        self.busy = False
        self.queue = []             # (frame arguments, crc error mask)
        self.sending = None
        self.received = []          # (ident, data, extended, remote)
        self.results = []           # "ack", "no ack", "lost" per attempt
        self.errors = []

    def send(self, *args, crc_error=0, **kwargs):
        self.queue.append((frame_bits(*args, **kwargs), crc_error))

    # ---------------------------------------------------------------- bit timing
    def step(self, bus):
        """One chip clock. `bus` is the current level, the result is this node's output."""
        self.phase += 1
        if self.prev and not bus and self.level:            # recessive to dominant
            if not self.busy and self.quiet >= 3:
                self._start()
                self.phase, self.sampled = 0.0, False       # hard synchronization
            elif not self.sampled:
                if self.tx:                                 # late, unless it is our own edge
                    self.phase -= min(self.phase, self.sjw * self.length)
            else:
                self.phase += min(self.length - self.phase, self.sjw * self.length)
        self.prev = bus
        if not self.sampled and self.phase >= self.sample * self.length:
            self.sampled, self.level = True, bus
            self._bit(bus)
        if self.phase >= self.length:
            self.phase -= self.length
            self.sampled = False
            if not self.busy and self.quiet >= 11 and self.queue:
                self._start()
            self.tx = self.next_tx
        return self.tx

    def _start(self):
        self.busy, self.raw, self.run, self.last = True, [], 0, None
        self.stage, self.tail, self.index = "frame", [], 0
        self.next_tx = 1
        self.sending = None
        if self.queue:
            bits, error = self.queue[0]
            self.sending = stuff(bits + bits_of(crc15(bits) ^ error, 15))
            self.next_tx = 0
            self.tx = 0

    # ---------------------------------------------------------------- bit stream
    def _bit(self, bus):
        self.quiet = self.quiet + 1 if bus else 0
        if not self.busy:
            return
        if self.sending is not None and self.index < len(self.sending):
            sent = self.sending[self.index]
            if sent and not bus:
                self.results.append("lost")
                self.sending = None
            elif not sent and bus:
                self.errors.append("dominant bit read back recessive")
                self.sending = None
        self.index += 1
        self.next_tx = 1
        if self.sending is not None and self.index < len(self.sending):
            self.next_tx = self.sending[self.index]
        if self.stage == "frame":
            self._frame_bit(bus)
        else:
            self._tail_bit(bus)

    def _frame_bit(self, bus):
        if self.run == 5:
            if bus == self.last:
                return self._fail("stuff error")
            self.last, self.run = bus, 1
        else:
            self.run = self.run + 1 if bus == self.last else 1
            self.last = bus
            self.raw.append(bus)
        if self.run != 5 and len(self.raw) == self._total():
            self.stage = "tail"

    def _total(self):
        raw = self.raw
        if len(raw) < 14:
            return None
        head = 39 if raw[13] else 19
        if len(raw) < head:
            return None
        self.extended, self.head = bool(raw[13]), head
        self.remote = bool(raw[head - 7])
        size = 0 if self.remote else min(8, value_of(raw[head - 4:head]))
        return head + 8 * size + 15

    def _tail_bit(self, bus):
        tail = self.tail
        tail.append(bus)
        if len(tail) == 1:
            if not bus:
                return self._fail("dominant CRC delimiter")
            self.good = crc15(self.raw) == 0
            if self.ack and self.good and self.sending is None:
                self.next_tx = 0
        elif len(tail) == 2:
            if self.sending is not None:
                self.results.append("no ack" if bus else "ack")
                if not bus:
                    self.queue.pop(0)
        elif not bus:
            self._fail(f"dominant bit {len(tail)} after the CRC")
        elif len(tail) == 10:
            if self.good:
                raw = self.raw
                ident = value_of(raw[1:12])
                if self.extended:
                    ident = ident << 18 | value_of(raw[14:32])
                body = raw[self.head:-15]
                data = bytes(value_of(body[n:n + 8]) for n in range(0, len(body), 8))
                self.received.append((ident, data, self.extended, self.remote))
            else:
                self.errors.append("CRC error")
            self.busy = False

    def _fail(self, reason):
        self.errors.append(reason)
        self.busy, self.next_tx, self.sending = False, 1, None
