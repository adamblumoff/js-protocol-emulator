// AUTO-GENERATED from spec/isa.yaml by tools/gen_isa.py — DO NOT EDIT
`ifndef PROTOCORE_ISA_DEFS_VH
`define PROTOCORE_ISA_DEFS_VH

`define PC_NUM_ENGINES  4
`define PC_IMEM_DEPTH   64
`define PC_FIFO_DEPTH   4

// Side-set modes (instr[12:11])
`define SS_NONE     2'd0
`define SS_LOW      2'd1
`define SS_HIGH     2'd2
`define SS_TOGGLE   2'd3

// Opcodes (instr[15:13])
`define OP_JMP      3'd0
`define OP_WAIT     3'd1
`define OP_IN       3'd2
`define OP_OUT      3'd3
`define OP_FIFO     3'd4
`define OP_MOV      3'd5
`define OP_IRQ      3'd6
`define OP_SET      3'd7

// JMP conditions
`define JMP_ALWAYS     3'd0
`define JMP_NOT_X      3'd1
`define JMP_X_DEC      3'd2
`define JMP_NOT_Y      3'd3
`define JMP_Y_DEC      3'd4
`define JMP_PIN        3'd5
`define JMP_NOT_OSRE   3'd6
`define JMP_FLAG       3'd7

// WAIT sources
`define WAIT_REL_PIN    2'd0
`define WAIT_ABS_PIN    2'd1
`define WAIT_IRQ        2'd2
`define WAIT_EDGE       2'd3

// IN sources
`define IN_PINS       3'd0
`define IN_X          3'd1
`define IN_Y          3'd2
`define IN_NULL       3'd3
`define IN_ISR        3'd4
`define IN_OSR        3'd5
`define IN_CRC_LO     3'd6
`define IN_TS_LO      3'd7

// OUT destinations
`define OUT_PINS       3'd0
`define OUT_PINDIRS    3'd1
`define OUT_X          3'd2
`define OUT_Y          3'd3
`define OUT_NULL       3'd4
`define OUT_PC         3'd5
`define OUT_CRC_FEED   3'd6
`define OUT_DIFF       3'd7

// MOV destinations
`define MOVD_PINS       3'd0
`define MOVD_X          3'd1
`define MOVD_Y          3'd2
`define MOVD_PINDIRS    3'd3
`define MOVD_PC         3'd4
`define MOVD_ISR        3'd5
`define MOVD_OSR        3'd6
`define MOVD_CRC_RST    3'd7

// MOV ops
`define MOVOP_NONE       2'd0
`define MOVOP_INVERT     2'd1
`define MOVOP_BITREV     2'd2
`define MOVOP_HI_BYTE    2'd3

// MOV sources
`define MOVS_PINS       3'd0
`define MOVS_X          3'd1
`define MOVS_Y          3'd2
`define MOVS_NULL       3'd3
`define MOVS_STATUS     3'd4
`define MOVS_ISR        3'd5
`define MOVS_OSR        3'd6
`define MOVS_CRC_TS     3'd7

// IRQ modes
`define IRQM_FLAG       2'd0
`define IRQM_BTU_RST    2'd1
`define IRQM_RESYNC     2'd2
`define IRQM_STAMP      2'd3

// SET destinations
`define SET_PINS       3'd0
`define SET_PINDIRS    3'd1
`define SET_X          3'd2
`define SET_Y          3'd3
`define SET_X_HI       3'd4
`define SET_Y_HI       3'd5
`define SET_SE0        3'd6
`define SET_DELAY_EXT  3'd7

// Global register addresses (7-bit)
`define REG_CTRL           7'h00
`define REG_STATUS         7'h01
`define REG_IRQ_REG        7'h02
`define REG_IMEM_ADDR      7'h03
`define REG_IMEM_DATA      7'h04
`define REG_OD_MASK        7'h05
`define REG_PIN_OWNER_LO   7'h06
`define REG_PIN_OWNER_HI   7'h07
`define REG_TS_CNT         7'h08
`define REG_VERSION        7'h09
`define REG_CAPABILITY     7'h0A

`define REG_SM_BASE     7'h10
`define REG_SM_STRIDE   7'h10
// Per-engine register offsets
`define SMREG_CLKDIV     4'h0
`define SMREG_EXECCTRL   4'h1
`define SMREG_PINCTRL    4'h2
`define SMREG_TX_FIFO    4'h3
`define SMREG_RX_FIFO    4'h4
`define SMREG_PC_STATE   4'h5
`define SMREG_BTU_CFG    4'h6
`define SMREG_CRC_POLY   4'h7
`define SMREG_CRC_INIT   4'h8
`define SMREG_CRC_VAL    4'h9

`endif
