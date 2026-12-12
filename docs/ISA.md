# ProtoCore v2 Instruction Set & Register Reference

*(Auto-generated from `spec/isa.yaml`; cycle-level behaviour is in `spec/semantics.md`)*

`VERSION` = `0x5044`, `CAPABILITY` = `0x24FF` (IMEM bank depth/16, engines, feature bits).

Feature bits: `[0] BTU`, `[1] SRAM`, `[2] DMA`, `[3] CRC32`, `[4] LA`, `[5] DPLL`, `[6] IMEM_PAIR`, `[7] BTU2`

## Instruction Encoding (16-bit, single-cycle)

| Bits | Field | Meaning |
|---|---|---|
| `[15:13]` | `opcode` | 3-bit operation (`JMP`, `WAIT`, `IN`, `OUT`, `FIFO`, `MOV`, `IRQ`, `SET`) |
| `[12:11]` | `sideset` | Parallel side-set pin update (`0=NONE`, `1=LOW`, `2=HIGH`, `3=TOGGLE`) |
| `[10:8]` | `delay` | Inline extra wait cycles `0..7` (for `JMP`, `[10:8]` is condition and `[7:6]` is delay `0..3`) |
| `[7:0]` | `operand` | Opcode-specific operand |

## Opcodes

### `JMP` (opcode `0`)
Conditional or unconditional jump to a 6-bit PC target (mod 32 unpaired, mod 64 paired).

**conditions:** `ALWAYS=0`, `NOT_X=1`, `X_DEC=2`, `NOT_Y=3`, `Y_DEC=4`, `PIN=5`, `X_NE_Y=6`, `FLAG=7`

### `WAIT` (opcode `1`)
Stall until pin, flag, or edge condition is met (optional timeout via Y).

**sources:** `REL_PIN=0`, `ABS_PIN=1`, `IRQ=2`, `EDGE=3`

### `IN` (opcode `2`)
Shift 1..8 bits from source into ISR (optionally via BTU decoder/CRC).

**sources:** `PINS=0`, `X=1`, `Y=2`, `NULL=3`, `ISR=4`, `OSR=5`, `CRC_LO=6`, `TS_LO=7`

### `OUT` (opcode `3`)
Shift 1..8 bits out of OSR to destination (optionally via BTU coder/CRC with sub-ops).

**destinations:** `PINS=0`, `PINDIRS=1`, `X=2`, `Y=3`, `NULL=4`, `PC=5`, `CRC_FEED=6`, `DIFF=7`

**btu_subops:** `BIT=1`, `STUFF_FLUSH=2`, `CRC_BIT=3`, `CRC_ALL=4`

### `FIFO` (opcode `4`)
PUSH ISR to RX FIFO or PULL TX FIFO (or linked peer RX FIFO) into OSR.

### `MOV` (opcode `5`)
Copy register/pins/status/CRC/timestamp with optional bit transform.

**destinations:** `PINS=0`, `X=1`, `Y=2`, `PINDIRS=3`, `PC=4`, `ISR=5`, `OSR=6`, `CRC_RST=7`

**ops:** `NONE=0`, `INVERT=1`, `BITREV=2`, `HI_BYTE=3`

**sources:** `PINS=0`, `X=1`, `Y=2`, `NULL=3`, `STATUS=4`, `ISR=5`, `OSR=6`, `CRC_TS=7`

### `IRQ` (opcode `6`)
Set/clear/wait shared IRQ/event flags, reset BTU, or hard-resync clock divider.

**modes:** `FLAG=0`, `BTU_RST=1`, `RESYNC=2`, `STAMP=3`

### `SET` (opcode `7`)
Write 5-bit immediate to pins, pindirs, X, Y, BTU control, or extended delay.

**destinations:** `PINS=0`, `PINDIRS=1`, `X=2`, `Y=3`, `X_HI=4`, `Y_HI=5`, `SE0=6`, `DELAY_EXT=7`

## Event Flags

Engines address `flags[7:0] = {evt_flags[3:0], irq_flags[3:0]}` with `index[2:0]` in `WAIT IRQ` and `IRQ`.

| Flag index | Event |
|---|---|
| `4` (evt `0`) | `DMA_A_DONE` |
| `5` (evt `1`) | `DMA_B_DONE` |
| `6` (evt `2`) | `LA_DONE` |
| `7` (evt `3`) | `CRC32_OK` |

## Register Map

| Address | Name |
|---|---|
| `0x00` | `CTRL` |
| `0x01` | `STATUS` |
| `0x02` | `IRQ_REG` |
| `0x03` | `IMEM_ADDR` |
| `0x04` | `IMEM_DATA` |
| `0x05` | `OD_MASK` |
| `0x06` | `PIN_OWNER_LO` |
| `0x07` | `PIN_OWNER_HI` |
| `0x08` | `TS_CNT` |
| `0x09` | `VERSION` |
| `0x0A` | `CAPABILITY` |
| `0x0B` | `EVT_REG` |
| `0x0C` | `SYS_CFG` |
| `0x50` | `SRAM_ADDR` |
| `0x51` | `SRAM_DATA` |
| `0x52` | `SRAM_STATUS` |
| `0x54` | `DMA_A_CTRL` |
| `0x55` | `DMA_A_BASE` |
| `0x56` | `DMA_A_LEN` |
| `0x57` | `DMA_A_CUR` |
| `0x58` | `DMA_B_CTRL` |
| `0x59` | `DMA_B_BASE` |
| `0x5A` | `DMA_B_LEN` |
| `0x5B` | `DMA_B_CUR` |
| `0x5C` | `CRC32_CTRL` |
| `0x5D` | `CRC32_POLY_LO` |
| `0x5E` | `CRC32_POLY_HI` |
| `0x5F` | `CRC32_RES_LO` |
| `0x60` | `CRC32_RES_HI` |
| `0x61` | `CRC32_VAL_LO` |
| `0x62` | `CRC32_VAL_HI` |
| `0x63` | `MRX_CTRL` |
| `0x64` | `MRX_HEAD` |
| `0x65` | `MRX_GOOD` |
| `0x66` | `MRX_BAD` |
| `0x67` | `MRX_DROPS` |
| `0x68` | `LA_CTRL` |
| `0x69` | `LA_PRESC` |
| `0x6A` | `LA_TRIG` |
| `0x6B` | `LA_POST` |
| `0x6C` | `LA_STATUS` |
| `0x6D` | `MRX_TYPE` |
| `0x6E` | `MRX_FILTERED` |

Per-engine registers live at `0x10 + sm * 0x10 + offset`:

| Offset | Name |
|---|---|
| `+0x00` | `CLKDIV` |
| `+0x01` | `EXECCTRL` |
| `+0x02` | `PINCTRL` |
| `+0x03` | `TX_FIFO` |
| `+0x04` | `RX_FIFO` |
| `+0x05` | `PC_STATE` |
| `+0x06` | `BTU_CFG` |
| `+0x07` | `CRC_POLY` |
| `+0x08` | `CRC_INIT` |
| `+0x09` | `CRC_VAL` |
| `+0x0A` | `CRC_RES` |
| `+0x0B` | `SHIFTCTRL` |
| `+0x0C` | `CLKFRAC` |
| `+0x0D` | `BTU_CFG2` |
| `+0x0E` | `SYNC_CFG` |

## Bit Fields

**`SYS_CFG`:** `SRAM_EN[0]`, `PAIR01[1]`, `PAIR23[2]`, `IMEM_BCAST[3]`

**`DMA_CTRL`:** `SM[1:0]`, `TX[2]`, `CHUNK[3]`, `TRIG_EN[4]`, `TRIG_SEL[7:5]`, `DONE_EN[8]`, `DONE_SEL[11:9]`, `GO[13]`, `COMMIT[14]`, `ABORT[15]`

**`DMA_LEN`:** `LEN[9:0]`, `CMT_EN[12]`, `CMT_SEL[15:13]`

**`DMA_CUR`:** `COUNT[9:0]`, `ARMED[10]`, `BUSY[12]`, `DONE[13]`, `OVF[14]`, `CONFLICT[15]`

**`CRC32_CTRL`:** `SRC[1:0]`, `REFLECT[2]`, `INIT_ONES[3]`, `XOROUT_ONES[4]`, `APPEND_FCS[5]`, `INIT[6]`

**`LA_CTRL`:** `ARM[0]`, `SRC_SEL[1]`, `TICK_SRC[2]`, `TICK_SM[4:3]`, `TRIG_MODE[6:5]`, `TRIG_FLAG[9:7]`, `STOP[15]`

**`SHIFTCTRL`:** `AUTOPUSH[0]`, `AUTOPULL[1]`, `PUSH_THR[4:2]`, `PULL_THR[7:5]`, `WRAP_COND[9:8]`

**`BTU_CFG2`:** `ONES_ONLY[0]`, `RX_PAIR[1]`, `CRC_TX_INV[2]`, `BOTH_EDGE[3]`, `DPLL_WIN[6:4]`, `SYNC_EN[7]`, `FLAG_MASK[11:8]`

