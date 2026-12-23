"""AUTO-GENERATED from firmware/*.pasm by tools/gen_bench_firmware.py -- DO NOT EDIT.

Pre-assembled ProtoCore v2 programs for the MicroPython bench suite. PROGRAMS
holds single-program files, PROGRAM_SETS the multi-program (`.program`) files.
Each entry is a Program with the same fields as tools.asm.AssembledProgram.
"""


class Program:
    def __init__(self, words, origin, wrap_bot, wrap_top, labels):
        self.words = list(words)
        self.origin = origin
        self.wrap_bot = wrap_bot
        self.wrap_top = wrap_top
        self.labels = dict(labels)

    @property
    def wide(self):
        """True if the program reaches past 31 and therefore needs pair mode."""
        return self.origin + len(self.words) > 32 or self.wrap_top >= 32

    def image(self, size=32):
        """`size` words with the program at its origin and zeros elsewhere."""
        words = [0] * size
        for pc, word in enumerate(self.words, self.origin):
            words[pc] = word
        return words


def program(name, part=None):
    """PROGRAMS[name], or PROGRAM_SETS[name][part]."""
    return PROGRAMS[name] if part is None else PROGRAM_SETS[name][part]

PROGRAMS = {
    'bench_irq_pin': Program(
        [
            0x80A0, 0x6001,
        ],
        origin=0, wrap_bot=0, wrap_top=1,
        labels={},
    ),
    'bridge_sniffer': Program(
        [
            0x2080, 0x2700, 0xE347, 0x4601, 0x0203, 0x0507, 0x0000, 0x8020,
            0xF021, 0x80A0, 0xEF47, 0x6601, 0x020B, 0xE701, 0x2060, 0x8021,
            0x20E0, 0x8021,
        ],
        origin=0, wrap_bot=0, wrap_top=7,
        labels={'rx': 0, 'rxbit': 3, 'rxok': 7, 'snifend': 17, 'sniff': 14, 'tx': 8, 'txbit': 11, 'txend': 13},
    ),
    'eth_10baset_tx': Program(
        [
            0xE020, 0x000E, 0x6011, 0x6011, 0x6011, 0x6011, 0x88A0, 0x78A4,
            0x6011, 0x6011, 0x6011, 0x6011, 0x90A0, 0x78A4, 0x80A0, 0xF021,
            0x68A4,
        ],
        origin=0, wrap_bot=14, wrap_top=16,
        labels={'end': 0, 'one': 8, 'start': 14, 'zero': 2},
    ),
    'i2c_master': Program(
        [
            0xE003, 0x2081, 0x80A0, 0xA046, 0xE302, 0x88A0, 0xE047, 0x6A01,
            0xB021, 0x2381, 0x0A07, 0xE201, 0xB021, 0x2281, 0x4001, 0x8820,
            0x0405, 0xE200, 0xB021, 0x2281, 0xE303,
        ],
        origin=0, wrap_bot=0, wrap_top=20,
        labels={'bit': 7, 'byte': 5, 'start': 0},
    ),
    'i2c_transfer': Program(
        [
            0xE603, 0x80A0, 0xB021, 0x2481, 0xE402, 0x0807, 0x80A0, 0xE047,
            0x6C01, 0xB021, 0x2181, 0x4001, 0x0A08, 0x8020, 0x80A0, 0x6401,
            0xB021, 0x2181, 0x4001, 0xA821, 0x8020, 0x80A0, 0x60A0, 0xE401,
            0x80A0, 0x0002, 0xE400, 0xB021, 0x2481,
        ],
        origin=0, wrap_bot=0, wrap_top=28,
        labels={'again': 23, 'bit': 8, 'byte': 6, 'load': 7, 'start': 2, 'stop': 26},
    ),
    'ps2_rx': Program(
        [
            0x2081, 0x2001, 0x0500, 0xC010, 0xE047, 0x2081, 0x2001, 0x4011,
            0x0205, 0xA045, 0x2081, 0x2001, 0x4011, 0x2081, 0x2001, 0x0511,
            0x0000, 0xA027, 0x0100, 0xA0A2, 0x8020,
        ],
        origin=0, wrap_bot=0, wrap_top=20,
        labels={'data': 5, 'start': 0, 'valid': 17},
    ),
    'spi_master': Program(
        [
            0xE823, 0x80A0, 0xE047, 0x6B01, 0x5201, 0x0203, 0x8820, 0xE823,
            0x80A0, 0xE047, 0x7301, 0x4A01, 0x020A, 0x8820,
        ],
        origin=0, wrap_bot=0, wrap_top=6,
        labels={'cpha0': 0, 'cpha1': 7, 'end0': 6, 'end1': 13, 'mode0': 3, 'mode1': 10},
    ),
    'uart_rx': Program(
        [
            0x2080, 0x2700, 0xE347, 0x4601, 0x0203, 0x0507, 0x0000, 0x8020,
        ],
        origin=0, wrap_bot=0, wrap_top=7,
        labels={'bit': 3, 'idle': 0, 'start': 1, 'valid': 7},
    ),
    'uart_tx': Program(
        [
            0xF021, 0x80A0, 0xEF47, 0x6601, 0x0203, 0xE701,
        ],
        origin=0, wrap_bot=0, wrap_top=5,
        labels={'bit': 3, 'byte': 1, 'idle': 0},
    ),
    'usb_ls_tx': Program(
        [
            0x67E1, 0x67E1, 0x67E1, 0x65E1, 0x80A0, 0x60A4, 0xE7C0, 0xE7C0,
            0xE7C2, 0xE020, 0x80A0, 0xE0EF, 0xE0C2, 0xE023, 0x60A4, 0x80A0,
            0xC000, 0x60F1, 0x20C8, 0xA021, 0x4001, 0x4001, 0x8020,
        ],
        origin=0, wrap_bot=10, wrap_top=14,
        labels={'capend': 22, 'capture': 18, 'encend': 17, 'encode': 15, 'eop': 6, 'four': 0, 'one': 3, 'three': 1, 'two': 2, 'wire': 10},
    ),
}

PROGRAM_SETS = {
    'bench_dma_loopback': {
        'rx': Program(
            [
                0x20CB, 0x4000, 0x8020,
            ],
            origin=0, wrap_bot=0, wrap_top=2,
            labels={},
        ),
        'tx': Program(
            [
                0xA06B, 0xC002, 0x80A0, 0x6700, 0xC703, 0x0002,
            ],
            origin=0, wrap_bot=0, wrap_top=5,
            labels={'loop': 2},
        ),
    },
    'can': {
        'link': Program(
            [
                0x28AA, 0x4111, 0x2080, 0x1704, 0x4011, 0x4011, 0x0000,
            ],
            origin=0, wrap_bot=0, wrap_top=6,
            labels={'bit': 1, 'end': 3, 'idle': 0, 'wake': 4},
        ),
        'parse': Program(
            [
                0x0403, 0x000D, 0xE07E, 0xA04A, 0x4044, 0x4023, 0x4063, 0xE073,
                0x0017, 0xA045, 0x0217, 0xA000, 0xC001, 0x6881, 0x0510, 0x000D,
                0xC010, 0x8020, 0x3021, 0x6041, 0x0213, 0x4025, 0xE071, 0x40A1,
                0x6091, 0x050D, 0x0417, 0x060B, 0xA04D, 0xA0D5, 0x4001, 0x60A3,
            ],
            origin=0, wrap_bot=0, wrap_top=31,
            labels={'body': 9, 'check': 11, 'copy': 23, 'count': 3, 'hunt': 19, 'last': 5, 'over': 16, 'start': 13},
        ),
        'tx': Program(
            [
                0xE001, 0xE021, 0xE060, 0xE05E, 0xE082, 0x20D9, 0x070D, 0x20BA,
                0x0702, 0xA021, 0xE100, 0xE0E8, 0x0000, 0x050F, 0x0002, 0x0205,
                0x20D8, 0x071E, 0xC010, 0x6041, 0x0213, 0x7051, 0xE070, 0xE0A1,
                0x051A, 0x0038, 0x2010, 0xE06F, 0x0721, 0x0021, 0xE040, 0x0005,
                0x6551, 0xA001, 0xE0E6, 0x0126, 0x0527, 0x0038, 0x0535, 0x6052,
                0x0733, 0x0431, 0xA421, 0xE401, 0xE0EF, 0x4001, 0xC881, 0x4067,
                0x0002, 0x6053, 0x00E1, 0xA121, 0x00E1, 0xE001, 0xE044, 0x0039,
                0xE043, 0xE86B, 0x8780, 0x043A, 0xA0C3, 0x6080, 0x4020, 0x0002,
            ],
            origin=0, wrap_bot=32, wrap_top=40,
            labels={'ack': 9, 'berr': 53, 'crc': 49, 'dom': 38, 'drop': 58, 'drv': 33, 'fail': 57, 'init': 0, 'join': 26, 'lead': 19, 'lost': 56, 'noack': 13, 'nogo': 30, 'nxt': 32, 'ok': 39, 'poll': 5, 'rec': 15, 'rst': 2, 'stf': 51},
        ),
    },
    'eth_10baset_trx': {
        'rx': Program(
            [
                0x2080, 0x0506, 0x0700, 0x0506, 0x0501, 0x0000, 0x4001, 0xC001,
                0xA0A3, 0x0700, 0x0000, 0x27E0, 0x0010, 0x26E0, 0x0010, 0x05D1,
                0x05CF, 0x4201, 0x0011, 0xE069, 0x20E0, 0x20F0, 0x0713, 0x0517,
                0x0517, 0x0517, 0x0517, 0x0517, 0x0517, 0xC001, 0xC003, 0x001F,
            ],
            origin=0, wrap_bot=0, wrap_top=31,
            labels={'again': 16, 'bits': 17, 'c': 1, 'data': 6, 'early': 13, 'eof': 7, 'guard': 19, 'hunt': 15, 'late': 11, 'park': 31, 'w': 0, 'watch': 23},
        ),
        'tx': Program(
            [
                0xE07F, 0xE0A7, 0xA0A2, 0xE05F, 0xE087, 0xE07F, 0xE0A7, 0x20D8,
                0x070A, 0x0012, 0x0205, 0xA025, 0x0210, 0xE321, 0xE020, 0x0000,
                0xA0A1, 0x0003, 0xC002, 0xE05E, 0xE001, 0xE121, 0xE300, 0xE201,
                0x0216, 0xE100, 0xE101, 0xE100, 0x6111, 0xE700, 0xE300, 0xE020,
            ],
            origin=0, wrap_bot=0, wrap_top=31,
            labels={'frame': 18, 'idle': 0, 'mid': 3, 'nlp': 13, 'outer': 5, 'pay': 28, 'pre': 22, 'tmo': 10, 'zdec': 16},
        ),
    },
    'usb_ls_device': {
        'link': Program(
            [
                0x2000, 0x4011, 0xE14D, 0x4011, 0x0243, 0x4011, 0xC111, 0x4011,
                0x070F, 0x0007, 0x60F1, 0x044A, 0x60F1, 0x007A, 0x0000, 0x8023,
                0xA0B7, 0x8020, 0x20D1, 0xC000, 0x0700, 0x20DB, 0x071C, 0x20DD,
                0x0724, 0xE05A, 0xE082, 0x0021, 0x2041, 0x20DA, 0x0700, 0xE052,
                0xE086, 0xA0C1, 0xE040, 0x002B, 0x0528, 0xE043, 0xE086, 0x002A,
                0xE04B, 0xE082, 0xA0C1, 0xE2C2, 0xE2C1, 0xE2C2, 0xE2C1, 0xE2C2,
                0xE2C1, 0xE3C2, 0xE066, 0x010A, 0x60F1, 0x0474, 0x60F1, 0xC111,
                0x62F1, 0x62F4, 0xE4C0, 0xC010, 0xE2C1, 0xE020, 0xA0C3, 0xE060,
            ],
            origin=0, wrap_bot=0, wrap_top=63,
            labels={'d1': 40, 'dat': 36, 'data': 7, 'dpid': 52, 'dw': 42, 'eop': 15, 'eopx': 58, 'hpid': 10, 'hs': 33, 'nd': 28, 'pay': 56, 'sp': 3, 'sync': 43, 'wait0': 0},
        ),
        'proto': Program(
            [
                0x6080, 0x073F, 0x0004, 0xA080, 0x6080, 0x6040, 0xA0A9, 0x4024,
                0xA045, 0x061D, 0xA081, 0xA080, 0xC001, 0xE069, 0x40A0, 0x6080,
                0x040E, 0x0018, 0xD807, 0xE01D, 0x0034, 0xC001, 0x6080, 0x6080,
                0xE06F, 0x60C1, 0x0419, 0x0523, 0x0024, 0xC081, 0xE01D, 0x003E,
                0x001D, 0xE015, 0x002E, 0xD002, 0x20C8, 0xC011, 0xC081, 0xE01D,
                0x0004, 0xC001, 0xE01D, 0x002E, 0x001D, 0xE00C, 0x6040, 0xA047,
                0x061D, 0x6040, 0xA057, 0x061D, 0xE060, 0x20C8, 0x6080, 0x6080,
                0x20D1, 0x0704, 0xC005, 0xC003, 0xC081, 0x0004, 0xE060, 0x20D8,
            ],
            origin=0, wrap_bot=0, wrap_top=63,
            labels={'chk': 24, 'done': 36, 'dout': 21, 'dr': 0, 'drain': 62, 'dsetup': 12, 'fd': 25, 'fw': 63, 'fwd': 14, 'good': 35, 'junk': 29, 'pACK': 18, 'pD0': 3, 'pD1': 11, 'pIN': 41, 'pOUT': 33, 'pSETUP': 45, 'tok': 46, 'top': 4, 'tw': 52},
        ),
    },
}
