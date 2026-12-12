"""AUTO-GENERATED from spec/isa.yaml by tools/gen_isa.py — DO NOT EDIT."""

NUM_ENGINES = 4
IMEM_DEPTH = 32
IMEM_BANKS = 4
FIFO_DEPTH = 8
SRAM_BANKS = 2
SRAM_WORDS = 256
VERSION = 0x5044
CAPABILITY = 0x24FF

FEATURES = {'BTU': 0, 'SRAM': 1, 'DMA': 2, 'CRC32': 3, 'LA': 4, 'DPLL': 5, 'IMEM_PAIR': 6, 'BTU2': 7}
EVENTS = {'DMA_A_DONE': 0, 'DMA_B_DONE': 1, 'LA_DONE': 2, 'CRC32_OK': 3}
SIDESET = {'NONE': 0, 'LOW': 1, 'HIGH': 2, 'TOGGLE': 3}
OPCODES = {'JMP': 0, 'WAIT': 1, 'IN': 2, 'OUT': 3, 'FIFO': 4, 'MOV': 5, 'IRQ': 6, 'SET': 7}
JMP_CONDITIONS = {'ALWAYS': 0, 'NOT_X': 1, 'X_DEC': 2, 'NOT_Y': 3, 'Y_DEC': 4, 'PIN': 5, 'X_NE_Y': 6, 'FLAG': 7}
WAIT_SOURCES = {'REL_PIN': 0, 'ABS_PIN': 1, 'IRQ': 2, 'EDGE': 3}
IN_SOURCES = {'PINS': 0, 'X': 1, 'Y': 2, 'NULL': 3, 'ISR': 4, 'OSR': 5, 'CRC_LO': 6, 'TS_LO': 7}
OUT_DESTINATIONS = {'PINS': 0, 'PINDIRS': 1, 'X': 2, 'Y': 3, 'NULL': 4, 'PC': 5, 'CRC_FEED': 6, 'DIFF': 7}
OUT_BTU_SUBOPS = {'BIT': 1, 'STUFF_FLUSH': 2, 'CRC_BIT': 3, 'CRC_ALL': 4}
MOV_DESTINATIONS = {'PINS': 0, 'X': 1, 'Y': 2, 'PINDIRS': 3, 'PC': 4, 'ISR': 5, 'OSR': 6, 'CRC_RST': 7}
MOV_OPS = {'NONE': 0, 'INVERT': 1, 'BITREV': 2, 'HI_BYTE': 3}
MOV_SOURCES = {'PINS': 0, 'X': 1, 'Y': 2, 'NULL': 3, 'STATUS': 4, 'ISR': 5, 'OSR': 6, 'CRC_TS': 7}
IRQ_MODES = {'FLAG': 0, 'BTU_RST': 1, 'RESYNC': 2, 'STAMP': 3}
SET_DESTINATIONS = {'PINS': 0, 'PINDIRS': 1, 'X': 2, 'Y': 3, 'X_HI': 4, 'Y_HI': 5, 'SE0': 6, 'DELAY_EXT': 7}
GLOBAL_REGS = {'CTRL': 0, 'STATUS': 1, 'IRQ_REG': 2, 'IMEM_ADDR': 3, 'IMEM_DATA': 4, 'OD_MASK': 5, 'PIN_OWNER_LO': 6, 'PIN_OWNER_HI': 7, 'TS_CNT': 8, 'VERSION': 9, 'CAPABILITY': 10, 'EVT_REG': 11, 'SYS_CFG': 12, 'SRAM_ADDR': 80, 'SRAM_DATA': 81, 'SRAM_STATUS': 82, 'DMA_A_CTRL': 84, 'DMA_A_BASE': 85, 'DMA_A_LEN': 86, 'DMA_A_CUR': 87, 'DMA_B_CTRL': 88, 'DMA_B_BASE': 89, 'DMA_B_LEN': 90, 'DMA_B_CUR': 91, 'CRC32_CTRL': 92, 'CRC32_POLY_LO': 93, 'CRC32_POLY_HI': 94, 'CRC32_RES_LO': 95, 'CRC32_RES_HI': 96, 'CRC32_VAL_LO': 97, 'CRC32_VAL_HI': 98, 'MRX_CTRL': 99, 'MRX_HEAD': 100, 'MRX_GOOD': 101, 'MRX_BAD': 102, 'MRX_DROPS': 103, 'LA_CTRL': 104, 'LA_PRESC': 105, 'LA_TRIG': 106, 'LA_POST': 107, 'LA_STATUS': 108, 'MRX_TYPE': 109, 'MRX_FILTERED': 110}
SM_REG_BASE = 0x10
SM_REG_STRIDE = 0x10
SM_REGS = {'CLKDIV': 0, 'EXECCTRL': 1, 'PINCTRL': 2, 'TX_FIFO': 3, 'RX_FIFO': 4, 'PC_STATE': 5, 'BTU_CFG': 6, 'CRC_POLY': 7, 'CRC_INIT': 8, 'CRC_VAL': 9, 'CRC_RES': 10, 'SHIFTCTRL': 11, 'CLKFRAC': 12, 'BTU_CFG2': 13, 'SYNC_CFG': 14}
BITFIELDS = {'SYS_CFG': {'SRAM_EN': (0, 0), 'PAIR01': (1, 1), 'PAIR23': (2, 2), 'IMEM_BCAST': (3, 3)}, 'DMA_CTRL': {'SM': (1, 0), 'TX': (2, 2), 'CHUNK': (3, 3), 'TRIG_EN': (4, 4), 'TRIG_SEL': (7, 5), 'DONE_EN': (8, 8), 'DONE_SEL': (11, 9), 'GO': (13, 13), 'COMMIT': (14, 14), 'ABORT': (15, 15)}, 'DMA_LEN': {'LEN': (9, 0), 'CMT_EN': (12, 12), 'CMT_SEL': (15, 13)}, 'DMA_CUR': {'COUNT': (9, 0), 'ARMED': (10, 10), 'BUSY': (12, 12), 'DONE': (13, 13), 'OVF': (14, 14), 'CONFLICT': (15, 15)}, 'CRC32_CTRL': {'SRC': (1, 0), 'REFLECT': (2, 2), 'INIT_ONES': (3, 3), 'XOROUT_ONES': (4, 4), 'APPEND_FCS': (5, 5), 'INIT': (6, 6)}, 'LA_CTRL': {'ARM': (0, 0), 'SRC_SEL': (1, 1), 'TICK_SRC': (2, 2), 'TICK_SM': (4, 3), 'TRIG_MODE': (6, 5), 'TRIG_FLAG': (9, 7), 'STOP': (15, 15)}, 'SHIFTCTRL': {'AUTOPUSH': (0, 0), 'AUTOPULL': (1, 1), 'PUSH_THR': (4, 2), 'PULL_THR': (7, 5), 'WRAP_COND': (9, 8)}, 'BTU_CFG2': {'ONES_ONLY': (0, 0), 'RX_PAIR': (1, 1), 'CRC_TX_INV': (2, 2), 'BOTH_EDGE': (3, 3), 'DPLL_WIN': (6, 4), 'SYNC_EN': (7, 7), 'FLAG_MASK': (11, 8)}}


def sm_reg(sm: int, offset: int) -> int:
    return SM_REG_BASE + sm * SM_REG_STRIDE + offset


def field(reg: str, name: str, value: int) -> int:
    """Place value into bit field reg.name (raises if it does not fit)."""
    hi, lo = BITFIELDS[reg][name]
    if value >> (hi - lo + 1):
        raise ValueError(f"{reg}.{name} value {value} does not fit")
    return value << lo
