"""Assemble the pulse protocol and inspect uio0 in the simulator."""
from itertools import groupby
from pathlib import Path

from tools import isa_constants as isa
from tools.asm import assemble
from tools.iss import ProtoCoreISS


def waveform(symbols):
    program = assemble(Path(__file__).with_suffix('.pasm'))
    model = ProtoCoreISS()
    model.load_program(program, bank=0)
    model.write_reg(isa.sm_reg(0, isa.SM_REGS['EXECCTRL']),
                    program.wrap_bot | program.wrap_top << 6 | 1 << 14)  # shift right
    model.write_reg(isa.GLOBAL_REGS['CTRL'], 0x11)  # restart and run SM0
    for symbol in symbols:
        model.write_reg(isa.sm_reg(0, isa.SM_REGS['TX_FIFO']), symbol)
    return ''.join('#' if out & oe & 1 else '.' for _, out, oe in
                   (model.step() for _ in range(16 * len(symbols))))


if __name__ == '__main__':
    trace = waveform([0, 1, 0])
    print(trace)
    print('High ticks', [len(list(run)) for level, run in groupby(trace) if level == '#'])
