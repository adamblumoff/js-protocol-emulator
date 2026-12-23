"""firmware/i2c_transfer.pasm and I2cController against an independent register target."""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "test")]
from i2c_target import I2CRegisterTarget  # noqa: E402
from tools.asm import assemble  # noqa: E402
from tools.iss import ProtoCoreCoreModel  # noqa: E402
from tools.rp2350_driver import I2cController, ProtoCoreDriver  # noqa: E402


class BusDriver(ProtoCoreDriver):
    """Every register access lets the pulled-up bus run for `gap` more clocks. With no gap
    only the firmware keeps the minimum times between transfers."""

    def __init__(self, model, target, gap):
        self.model, self.target, self.gap = model, target, gap

    def _access(self, access):
        for n in range(self.gap + 1):
            m = self.model
            assert m.pads[1] & 3 == 0, "open-drain pad driven high"
            sda = self.target.sda & ~m.pads[2] & 1
            scl = self.target.scl & ~(m.pads[2] >> 1) & 1
            m.uio_in = sda | scl << 1
            if n:
                m.step(m.ui_in, m.uio_in)
            else:
                result = access()
            self.target.step(sda, scl)
        return result

    def read_reg(self, addr):
        return self._access(lambda: self.model.read_reg(addr))

    def write_reg(self, addr, value):
        self._access(lambda: self.model.write_reg(addr, value))

    def write_burst(self, addr, values):
        for value in values:
            self.write_reg(addr, value)


@pytest.mark.parametrize("speed,stretch,gap", [(400000, 0, 0), (400000, 700, 60), (100000, 0, 9)])
def test_i2c_write_then_read_back(speed, stretch, gap):
    """A register write, then pointer write, repeated START and read, within the timing
    limits of the bus specification. A missing target does not block the next transfer."""
    target = I2CRegisterTarget(0x52, speed, stretch)
    drv = BusDriver(ProtoCoreCoreModel(), target, gap)
    i2c = I2cController(drv, assemble(ROOT / "firmware" / "i2c_transfer.pasm"))
    i2c.start(speed)
    assert i2c.transfer(0x52, b"\x10\xa5\x00\xff") == b""
    assert i2c.transfer(0x31, b"\x10", read=2) is None
    assert i2c.transfer(0x52, b"\x10", read=3) == b"\xa5\x00\xff"
    assert i2c.transfer(0x52, read=1) == b"\xff"
    for _ in range(3000 // (gap + 1)):      # the last STOP
        drv.read_reg(0)
    assert target.errors == [], target.errors
    assert target.registers == {0x10: 0xA5, 0x11: 0x00, 0x12: 0xFF}
    assert target.events == [
        "START", ("address", 0xA4), "STOP",
        "START", ("address", 0x62), "STOP",
        "START", ("address", 0xA4), "START", ("address", 0xA5), "NACK", "STOP",
        "START", ("address", 0xA5), "NACK", "STOP"]
