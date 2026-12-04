# ProtoCore Exact Cycle-by-Cycle Architecture & Semantics Contract

This document is the binding contract between the Verilog RTL (`src/`), the Python golden
Instruction Set Simulator (`tools/iss.py`), the assembler (`tools/asm.py`), and the formal proofs.

## 1. Pin Space & Single Clock Domain

All logic runs on `clk` (positive edge) with synchronous active-low reset `rst_n` (or async
assert / sync release — use **synchronous `if (!rst_n)`** inside `always @(posedge clk)` for
clean, uniform Tiny Tapeout IHP CMOS5L synthesis and formal verification).

### Host SPI Port (4 dedicated pins, 0 `uio` pins spent)
- `ui_in[0]` = `HOST_CS_N` (active low)
- `ui_in[1]` = `HOST_SCK`
- `ui_in[2]` = `HOST_MOSI`
- `uo_out[0]` = `HOST_MISO`
- `HOST_CS_N`, `HOST_SCK`, `HOST_MOSI` pass through 2-FF synchronizers into `clk`.
- SPI Mode 0, MSB-first, 24-bit frames:
  - Bit 0..7 (Byte 0): `{wr, addr[6:0]}` (`wr=1` write, `wr=0` read).
  - Bit 8..23 (Bytes 1..2): 16-bit data word `data[15:0]`, MSB first.
  - On **Read** (`wr=0`): on the rising edge of SCK for bit 7 (the 8th SCK rising edge),
    `host_spi` samples the combinational/registered read data for `addr` into its TX shift
    register, and shifts it out on `HOST_MISO` on each falling edge of SCK (starting with
    bit 15 after bit 7's falling edge, so bit 15 is valid before bit 8's rising edge!).
    Reading `RX_FIFO` pops the addressed SM's RX FIFO on that 8th SCK rising edge (once per
    frame, iff FIFO non-empty).
  - On **Write** (`wr=1`): on the rising edge of SCK for bit 23 (the 24th SCK rising edge),
    `host_spi` pulses `reg_wr_en = 1` for exactly 1 `clk` cycle with `reg_addr` and `reg_wdata`.
  - Burst convenience: if `CS_N` stays low past bit 23 on a `WR` to `IMEM_DATA` or `TX_FIFO`,
    each additional 16 SCK cycles emits another `reg_wr_en` pulse to the same `addr`
    (and `IMEM_DATA` auto-increments `imem_addr`!). When `CS_N` rises to `1`, the SPI bit
    counter resets immediately to 0.

### 16-Entry Virtual Input & Output Pin Spaces
- **Virtual output pins `0..14`** (`15` physical outputs; index `15` is a no-op sink):
  - `0..7`  → `uio[0..7]` (bidirectional protocol pads)
  - `8..14` → `uo_out[1..7]` (7 dedicated protocol outputs; `uo_out[0]` is `HOST_MISO`)
- **Virtual input pins `0..15`**:
  - When `tap_internal == 0`:
    - `0..7`  → `uio_sync[0..7]` (2-FF synchronized external `uio_in[7:0]`)
    - `8..12` → `gp_in_sync[4:0]` (2-FF synchronized external `ui_in[7:3]`)
    - `13..15`→ `3'b0`
  - When `tap_internal == 1` (passive internal sniffer / loopback mode):
    - `0..7`  → effective driven state of `uio[0..7]` (for open-drain pins where `oe=0`,
      reads `uio_sync[i]`; where `oe=1`, reads `uio_out[i]`, or simply `uio_oe[i] ? uio_out[i] : uio_sync[i]`!)
    - `8..14` → `uo_out[1..7]` (registered internal driven state of dedicated outputs!)
    - `15`    → `1'b0`

### Pin Ownership & Hardware Open-Drain Safety
- Each output pin `p in 0..14` has a 2-bit owner `pin_owner[p] in {0,1,2,3}` (reset to `0`).
  - `PIN_OWNER_LO` (`0x06`) holds owners for `uio[7:0]` (`p=0..7`).
  - `PIN_OWNER_HI` (`0x07`) holds owners for `uo_out[7:1]` (`p=8..14`).
- Only the owning engine `k == pin_owner[p]` drives physical pin `p`'s logic value (`out_val`)
  and output enable (`oe_val`).
- For `uio[i]` (`i in 0..7`):
  - Let `raw_val = sm_out[owner][i] ^ pin_invert_mask[i]`, `raw_oe = sm_oe[owner][i]`.
  - If `od_mask[i] == 1` (**Hardware Open-Drain**):
    - `uio_out_next[i] = 1'b0` (physically NEVER drives high!)
    - `uio_oe_next[i]  = sm_run[owner] ? (~raw_val) : 1'b0`
      (writing `0` asserts `oe=1` pulling low; writing `1` deasserts `oe=0` releasing to pull-up!).
  - If `od_mask[i] == 0` (**Push-Pull**):
    - `uio_out_next[i] = raw_val`
    - `uio_oe_next[i]  = raw_oe`
  - On `!rst_n`: `uio_out <= 8'b0`, `uio_oe <= 8'b0`, `uo_out[7:1] <= 7'b0`.
  - All outputs (`uio_out`, `uio_oe`, `uo_out`) are registered (zero combinational input→output paths).

## 2. Clock Divider & Engine Tick

- Each engine has a 12-bit divider `clkdiv` (reset to `1`).
- Let `div_eff = (clkdiv == 0) ? 12'd1 : clkdiv`.
- When `sm_run[k] == 1`:
  - A 12-bit counter `div_cnt` counts from `0` up to `div_eff - 1`.
  - When `div_cnt == 0`, `sm_tick = 1` (the engine advances by 1 engine cycle).
  - If `resync_en == 1` and the selected pin `(in_base + resync_pin_off) & 4'hF` has the
    configured edge (`resync_rising ? rising : falling`), `div_cnt` resets to `div_eff >> 1`
    (center-sampling alignment) or `0` on next cycle! Specifically: set `div_cnt <= 12'd0` so
    the very next `clk` generates an immediate aligned `sm_tick`.
- When `sm_run[k] == 0`: `sm_tick = 0`, state holds still.
- `sm_restart[k]` (write-1 pulse in `CTRL[7:4]`): sets `pc <= wrap_bot`, `delay_cnt <= 0`,
  `div_cnt <= 0`, `osr <= 0`, `osr_cnt <= 4'd8` (empty), `isr <= 0`, `isr_cnt <= 0`,
  `x_reg <= 0`, `y_reg <= 0`, clears TX/RX FIFOs, clears `timeout_flag`/`btu_flag`, resets BTU.

## 3. Exact Instruction Execution & Stall Semantics

On every `sm_tick == 1`:
1. **Delay countdown phase**: If `delay_cnt != 0`:
   - Decrement `delay_cnt <= delay_cnt - 1`.
   - Do NOT execute any instruction, do NOT apply side-set, do NOT advance `pc`.
   - Done for this engine tick.
2. **Instruction execution phase** (`delay_cnt == 0`):
   - Fetch `instr = imem[pc]`.
   - **Check if instruction stalls**:
     - `WAIT`: stalls while the wait condition is FALSE (unless `timeout=1` and `Y == 0`, in which case
       it does NOT stall, sets `timeout_flag <= 1`, and advances!). While stalling with `timeout=1` and
       `Y != 0`, `Y <= Y - 1`.
     - `FIFO PUSH` with `block=1` and `(!cond || isr_cnt >= 8)` and `rx_full`: stalls.
     - `FIFO PULL` with `block=1` and `(!cond || osr_cnt >= 8)` and `src_tx_empty`: stalls.
     - `IRQ` with `mode == FLAG`, `clear == 0`, `wait == 1`: sets `irq_flags[idx]` on first cycle
       (if not yet waiting), then stalls until `irq_flags[idx] == 0`.
     - `OUT` with `btu=1` and `auto_stuff=1` when BTU signals a stuff bit needs insertion:
       emits the stuffed bit to the pin (through line coder), resets BTU run counter, and **stalls**
       PC & OSR shift for 1 tick (so the data bit is emitted on the next tick!).
   - **Side-set rule (EXACTLY ONCE!)**:
     - Side-set (`instr[12:11]`) applies ONLY when the instruction **completes** (does NOT stall)!
       (Exception: `WAIT` and `FIFO` do NOT re-fire side-set on stall cycles; side-set fires once
       on the completion tick — cleanly provable by formal "exactly-once side effects across stalls"!)
   - **PC update on completion**:
     - If `JMP` taken → `pc <= instr[5:0]`.
     - Else if `MOV PC, src` or `OUT PC, n` → `pc <= new_pc[5:0]`.
     - Else if `pc == wrap_top` → `pc <= wrap_bot`.
     - Else → `pc <= (pc + 6'd1)`.
   - **Delay load on completion**:
     - For `JMP`: `delay_cnt <= {5'b0, instr[7:6]}` (0..3).
     - For `SET DELAY_EXT`: `delay_cnt <= ({2'b0, instr[4:0]} + 7'd1) << 2` - 1? To make it crystal
       clear: total cycles of `SET DELAY_EXT, imm` = `1 + (imm + 1) * 4` engine ticks, i.e.
       `delay_cnt <= ({2'b0, instr[4:0]} + 7'd1) * 7'd4` (plus inline delay ignored for `DELAY_EXT`).
     - For all other opcodes: `delay_cnt <= {4'b0, instr[10:8]}` (0..7).

## 4. Shift Register Conventions (`IN` / `OUT`)

- `OSR` is 8-bit, `osr_cnt` is 4-bit (`0` = full / 8 bits remaining, `8` = empty / 0 bits remaining).
  - `PULL` loads `osr <= tx_byte`, `osr_cnt <= 4'd0`.
  - `OUT dst, n` (`n = (count==0) ? 8 : count`):
    - If `out_shift_right == 1` (LSB-first: UART, USB, PS/2):
      - `out_bits = osr & ((1 << n) - 1)` (lowest `n` bits).
      - `osr <= osr >> n`.
    - If `out_shift_right == 0` (MSB-first: SPI, I2C, CAN):
      - `out_bits = (osr >> (8 - n)) & ((1 << n) - 1)` (highest `n` bits, right-aligned in `out_bits[n-1:0]`).
      - `osr <= osr << n`.
    - `osr_cnt <= (osr_cnt + n >= 8) ? 4'd8 : (osr_cnt + n)`.
- `ISR` is 8-bit, `isr_cnt` is 4-bit (`0` = empty, `8` = full).
  - `PUSH` writes `isr` to RX FIFO, then clears `isr <= 8'd0`, `isr_cnt <= 4'd0`.
  - `IN src, n` (`n = (count==0) ? 8 : count`):
    - Let `in_bits` be the low `n` bits from `src`.
    - If `in_shift_right == 1` (LSB-first: UART, USB, PS/2):
      - `isr <= (isr >> n) | (in_bits << (8 - n))`.
    - If `in_shift_right == 0` (MSB-first: SPI, I2C, CAN):
      - `isr <= (isr << n) | in_bits`.
    - `isr_cnt <= (isr_cnt + n >= 8) ? 4'd8 : (isr_cnt + n)`.

## 5. Bitstream Transform Unit (BTU) Exact Equations

Attached per engine (parameterized `ENABLE_BTU = 1`). Operates on 1-bit shifts (`n=1`) when `btu=1`:
1. **Programmable LFSR / CRC (up to 16-bit)**:
   - Register `crc_reg[15:0]`, masked by `crc_mask = (17'd1 << (crc_width_m1 + 1)) - 17'd1`.
   - Reset (on `CRC_INIT` write or `MOV CRC_RST` or `IRQ BTU_RST`): `crc_reg <= crc_init & crc_mask`.
   - Step with 1 bit `b` when `crc_en == 1`:
     - If `crc_lsb_first == 1` (reflected — USB CRC5 `poly=0x14`, USB CRC16 `poly=0xA001`):
       - `fb = crc_reg[0] ^ b;`
       - `crc_next = (crc_reg >> 1) ^ (fb ? (crc_poly & crc_mask) : 16'd0);`
     - If `crc_lsb_first == 0` (MSB-first — CAN CRC15 `poly=0x4599`, SD CRC7 `poly=0x09`, CCITT CRC16 `poly=0x1021`):
       - `fb = crc_reg[crc_width_m1] ^ b;`
       - `crc_next = ((crc_reg << 1) & crc_mask) ^ (fb ? (crc_poly & crc_mask) : 16'd0);`
2. **Run-Length Counter & Bit Stuffer/Destuffer (`stuff_len` = 1..7, `0` = off)**:
   - Tracks `run_cnt[2:0]` and `last_bit` (for TX) / `rx_run_cnt[2:0]` and `rx_last_bit` (for RX).
   - **TX (`OUT` with `btu=1`)**:
     - If `stuff_len != 0` and `run_cnt == stuff_len` and `auto_stuff == 1`:
       - Emit stuffed bit `~last_bit` through line coder (do NOT feed CRC!), reset `run_cnt <= 3'd1`,
         `last_bit <= ~last_bit`, set `btu_flag <= 1`, and **stall** OSR/PC so the real data bit
         goes out on the next tick!
     - Otherwise emit real data bit `b`: feed CRC (if `crc_en`), update `run_cnt <= (b == last_bit) ? min(run_cnt + 1, 7) : 1`,
       `last_bit <= b`. If `auto_stuff == 0` and new `run_cnt == stuff_len`, set `btu_flag <= 1`.
   - **RX (`IN` with `btu=1`)**:
     - First line-decode sampled pin bit `s` → raw bit `b`:
       - `NRZ (00)`: `b = s`.
       - `NRZI (01)`: `same = (s == nrzi_rx_prev)`; `b = nrzi_inv ? ~same : same`; `nrzi_rx_prev <= s`.
       - `Manchester (10)`: `b = s` (firmware samples first half-bit).
     - If `stuff_len != 0` and `rx_run_cnt == stuff_len` and `auto_stuff == 1`:
       - Discard this stuffed bit (do NOT shift into ISR, do NOT feed CRC!), if `b == rx_last_bit` set sticky `btu_flag <= 1` (stuff error!), `rx_run_cnt <= 1`, `rx_last_bit <= b`.
     - Else shift `b` into ISR, feed CRC (if `crc_en`), update `rx_run_cnt <= (b == rx_last_bit) ? min(rx_run_cnt + 1, 7) : 1`, `rx_last_bit <= b`.
3. **Line Coder (TX `OUT` with `btu=1`)**:
   - `line_mode == 00` (Raw NRZ): `pin_bit = tx_bit`.
   - `line_mode == 01` (NRZI):
     - Toggle `nrzi_tx_state` when `(nrzi_inv ? tx_bit : ~tx_bit)` is 1 (USB default `nrzi_inv=0`: toggle on `0`, hold on `1`!).
     - `pin_bit = nrzi_tx_state_next`.
     - If `OUT DIFF`, drives `out_base = pin_bit` and `out_base+1 = ~pin_bit`!
   - `line_mode == 10` (Manchester):
     - Emits 2 half-bits using a 1-bit `manch_phase` flag: phase 0 emits `tx_bit` and stalls 1 tick;
       phase 1 emits `~tx_bit` and completes (advancing OSR/PC)! (IEEE 802.3 10BASE-T: 0→10 or 1→01 via `pin_invert_mask`!)
   - `line_mode == 11` (Differential raw): `out_base = tx_bit`, `out_base+1 = ~tx_bit`.

## 6. Linked Inter-Engine FIFOs (`tx_src`)

- Each SM `k` has `tx_src = EXECCTRL[13:12]`:
  - `0`: reads from its own Host TX FIFO.
  - `1`: reads from SM `(k + 1) & 3`'s RX FIFO!
  - `2`: reads from SM `(k + 2) & 3`'s RX FIFO!
  - `3`: reads from SM `(k + 3) & 3`'s RX FIFO!
- When SM `k` executes `PULL` with `tx_src != 0`, it pops directly from the linked peer SM's RX FIFO (and stalls if that peer's RX FIFO is empty). Zero host involvement!
