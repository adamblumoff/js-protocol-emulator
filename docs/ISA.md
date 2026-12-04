# ProtoCore Instruction Set & Register Reference

*(Auto-generated from `spec/isa.yaml`)*

## Instruction Encoding (16-bit, single-cycle)

| Bits | Field | Meaning |
|---|---|---|
| `[15:13]` | `opcode` | 3-bit operation (`JMP`, `WAIT`, `IN`, `OUT`, `FIFO`, `MOV`, `IRQ`, `SET`) |
| `[12:11]` | `sideset` | Parallel side-set pin update (`0=NONE`, `1=LOW`, `2=HIGH`, `3=TOGGLE`) |
| `[10:8]` | `delay` | Inline extra wait cycles `0..7` (for `JMP`, `[10:8]` is condition and `[7:6]` is delay `0..3`) |
| `[7:0]` | `operand` | Opcode-specific operand |

## Opcodes

### `JMP` (opcode `0`)
Conditional or unconditional jump to 6-bit PC target.

**conditions:** `ALWAYS=0`, `NOT_X=1`, `X_DEC=2`, `NOT_Y=3`, `Y_DEC=4`, `PIN=5`, `NOT_OSRE=6`, `FLAG=7`

### `WAIT` (opcode `1`)
Stall until pin, IRQ, or edge condition is met (optional timeout via Y).

**sources:** `REL_PIN=0`, `ABS_PIN=1`, `IRQ=2`, `EDGE=3`

### `IN` (opcode `2`)
Shift 1..8 bits from source into ISR (optionally via BTU decoder/CRC).

**sources:** `PINS=0`, `X=1`, `Y=2`, `NULL=3`, `ISR=4`, `OSR=5`, `CRC_LO=6`, `TS_LO=7`

### `OUT` (opcode `3`)
Shift 1..8 bits out of OSR to destination (optionally via BTU coder/CRC).

**destinations:** `PINS=0`, `PINDIRS=1`, `X=2`, `Y=3`, `NULL=4`, `PC=5`, `CRC_FEED=6`, `DIFF=7`

### `FIFO` (opcode `4`)
PUSH ISR to RX FIFO or PULL TX FIFO (or linked peer RX FIFO) into OSR.

### `MOV` (opcode `5`)
Copy register/pins/status/CRC/timestamp with optional bit transform.

**destinations:** `PINS=0`, `X=1`, `Y=2`, `PINDIRS=3`, `PC=4`, `ISR=5`, `OSR=6`, `CRC_RST=7`

**ops:** `NONE=0`, `INVERT=1`, `BITREV=2`, `HI_BYTE=3`

**sources:** `PINS=0`, `X=1`, `Y=2`, `NULL=3`, `STATUS=4`, `ISR=5`, `OSR=6`, `CRC_TS=7`

### `IRQ` (opcode `6`)
Set/clear/wait shared IRQ flags, reset BTU, or hard-resync clock divider.

**modes:** `FLAG=0`, `BTU_RST=1`, `RESYNC=2`, `STAMP=3`

### `SET` (opcode `7`)
Write 5-bit immediate to pins, pindirs, X, Y, BTU control, or extended delay.

**destinations:** `PINS=0`, `PINDIRS=1`, `X=2`, `Y=3`, `X_HI=4`, `Y_HI=5`, `SE0=6`, `DELAY_EXT=7`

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
