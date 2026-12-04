"""AUTO-GENERATED from spec/isa.yaml by tools/gen_isa.py — DO NOT EDIT."""

NUM_ENGINES = 4
IMEM_DEPTH = 32
FIFO_DEPTH = 4

SIDESET = {'NONE': 0, 'LOW': 1, 'HIGH': 2, 'TOGGLE': 3}
OPCODES = {'JMP': 0, 'WAIT': 1, 'IN': 2, 'OUT': 3, 'FIFO': 4, 'MOV': 5, 'IRQ': 6, 'SET': 7}
JMP_CONDITIONS = {'ALWAYS': 0, 'NOT_X': 1, 'X_DEC': 2, 'NOT_Y': 3, 'Y_DEC': 4, 'PIN': 5, 'NOT_OSRE': 6, 'FLAG': 7}
WAIT_SOURCES = {'REL_PIN': 0, 'ABS_PIN': 1, 'IRQ': 2, 'EDGE': 3}
IN_SOURCES = {'PINS': 0, 'X': 1, 'Y': 2, 'NULL': 3, 'ISR': 4, 'OSR': 5, 'CRC_LO': 6, 'TS_LO': 7}
OUT_DESTINATIONS = {'PINS': 0, 'PINDIRS': 1, 'X': 2, 'Y': 3, 'NULL': 4, 'PC': 5, 'CRC_FEED': 6, 'DIFF': 7}
MOV_DESTINATIONS = {'PINS': 0, 'X': 1, 'Y': 2, 'PINDIRS': 3, 'PC': 4, 'ISR': 5, 'OSR': 6, 'CRC_RST': 7}
MOV_OPS = {'NONE': 0, 'INVERT': 1, 'BITREV': 2, 'HI_BYTE': 3}
MOV_SOURCES = {'PINS': 0, 'X': 1, 'Y': 2, 'NULL': 3, 'STATUS': 4, 'ISR': 5, 'OSR': 6, 'CRC_TS': 7}
IRQ_MODES = {'FLAG': 0, 'BTU_RST': 1, 'RESYNC': 2, 'STAMP': 3}
SET_DESTINATIONS = {'PINS': 0, 'PINDIRS': 1, 'X': 2, 'Y': 3, 'X_HI': 4, 'Y_HI': 5, 'SE0': 6, 'DELAY_EXT': 7}
GLOBAL_REGS = {'CTRL': 0, 'STATUS': 1, 'IRQ_REG': 2, 'IMEM_ADDR': 3, 'IMEM_DATA': 4, 'OD_MASK': 5, 'PIN_OWNER_LO': 6, 'PIN_OWNER_HI': 7, 'TS_CNT': 8, 'VERSION': 9, 'CAPABILITY': 10}
SM_REG_BASE = 0x10
SM_REG_STRIDE = 0x10
SM_REGS = {'CLKDIV': 0, 'EXECCTRL': 1, 'PINCTRL': 2, 'TX_FIFO': 3, 'RX_FIFO': 4, 'PC_STATE': 5, 'BTU_CFG': 6, 'CRC_POLY': 7, 'CRC_INIT': 8, 'CRC_VAL': 9}

def sm_reg(sm: int, offset: int) -> int:
    return SM_REG_BASE + sm * SM_REG_STRIDE + offset
