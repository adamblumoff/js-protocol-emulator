"""An I2C register target written from the bus specification, one step per chip clock.

It shares no code with the firmware or the driver. It checks the minimum low, high, setup,
hold and bus free times, and that SDA only moves while SCL is high for START and STOP.
"""

# seconds: SCL low, SCL high, START setup, START hold, STOP setup, bus free, data setup
LIMITS = {100000: (4.7e-6, 4.0e-6, 4.7e-6, 4.0e-6, 4.0e-6, 4.7e-6, 250e-9),
          400000: (1.3e-6, 0.6e-6, 0.6e-6, 0.6e-6, 0.6e-6, 1.3e-6, 100e-9)}


class I2CRegisterTarget:
    """256 registers behind an auto-incrementing pointer, like a common sensor or EEPROM."""

    def __init__(self, address, speed, stretch=0, clock_hz=40000000):
        self.address, self.stretch = address, stretch
        self.limits = [t * clock_hz for t in LIMITS[speed]]
        self.registers = {}
        self.pointer = 0
        self.sda = self.scl = 1     # what this target drives (0 = low)
        self.prev = (1, 1)
        self.now = 0
        self.changed = [-10**9, -10**9]     # last SDA and SCL edges
        self.start_at = self.stop_at = -10**9
        self.active = False
        self.events, self.errors = [], []
        self.hold = 0

    def step(self, sda, scl):
        """`sda` and `scl` are the bus levels, this target's own outputs included."""
        self.now += 1
        if self.hold:
            self.hold -= 1
            self.scl = 0 if self.hold else 1
        last_sda, last_scl = self.prev
        if scl != last_scl:
            (self._rise if scl else self._fall)(sda)
            self.changed[1] = self.now
        elif scl and sda != last_sda:
            (self._stop if sda else self._start)()
        if sda != last_sda:
            self.changed[0] = self.now
        self.prev = (sda, scl)

    def _minimum(self, index, since, what):
        if self.now - since < self.limits[index]:
            self.errors.append("%s %d clocks at %d" % (what, self.now - since, self.now))

    def _start(self):
        if self.active:
            self._minimum(2, self.changed[1], "START setup")
        else:
            self._minimum(5, self.stop_at, "bus free")
        self.events.append("START")
        self.active, self.bits, self.role, self.start_at = True, [], "address", self.now
        self.sda = 1

    def _stop(self):
        self._minimum(4, self.changed[1], "STOP setup")
        if self.active and len(self.bits) > 1:
            self.errors.append("STOP inside a byte")
        self.events.append("STOP")
        self.active, self.sda, self.stop_at = False, 1, self.now

    def _rise(self, sda):
        if not self.active:
            return
        self._minimum(0, self.changed[1], "SCL low")
        self._minimum(6, self.changed[0], "data setup")
        self.bits.append(sda)

    def _fall(self, sda):
        if not self.active:
            return
        if self.start_at > self.changed[1]:
            self._minimum(3, self.start_at, "START hold")
            return
        self._minimum(1, self.changed[1], "SCL high")
        count = len(self.bits)
        if count == 8:
            self._byte(int("".join(map(str, self.bits)), 2))
        elif count == 9:
            self._ninth(self.bits[8])
            self.bits = []
        if self.stretch and count in (8, 9):    # before the ninth bit and after it
            self.hold, self.scl = self.stretch, 0
        if self.role == "read" and len(self.bits) < 8:
            self.sda = self.out >> 7 - len(self.bits) & 1

    def _byte(self, value):
        self.sda = 1
        if self.role == "address":
            self.selected = value >> 1 == self.address
            self.next = ("read" if value & 1 else "pointer") if self.selected else "ignore"
            self.events.append(("address", value))
            self.sda = 0 if self.selected else 1
        elif self.role == "pointer":
            self.pointer, self.next, self.sda = value, "write", 0
        elif self.role == "write":
            self.registers[self.pointer] = value
            self.pointer = self.pointer + 1 & 255
            self.next, self.sda = "write", 0
        else:
            self.next = self.role

    def _ninth(self, bit):
        if self.role == "read" and bit:
            self.next = "ignore"        # the controller ends the read
            self.events.append("NACK")
        self.role, self.sda = self.next, 1
        if self.role == "read":
            self.out = self.registers.get(self.pointer, 0xFF)
            self.pointer = self.pointer + 1 & 255
