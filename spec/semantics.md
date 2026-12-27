# ProtoCore v2 Exact Cycle-by-Cycle Architecture & Semantics Contract

This document is the binding contract between the Verilog RTL (`src/`), the Python golden
Instruction Set Simulator (`tools/iss.py`), the assembler (`tools/asm.py`), and the formal proofs.
Encodings, register addresses and bit fields come from `spec/isa.yaml` (generated into
`src/isa_defs.vh`, `tools/isa_constants.py`, `docs/ISA.md`); this file defines behaviour.

`VERSION` reads `0x5044` ("PD", v2; v1 was `0x5043`). `CAPABILITY` reads
`{IMEM_DEPTH/16 = 2, NUM_ENGINES = 4, features}` = `0x24FF` with feature bits
`[0] BTU, [1] SRAM, [2] DMA, [3] CRC32, [4] LA, [5] DPLL, [6] IMEM_PAIR, [7] BTU2`.

## 0. v1 Compatibility

With every v2 register at its reset value (`SYS_CFG = 0x8`, `SHIFTCTRL = 0`, `CLKFRAC = 0`,
`BTU_CFG2 = 0x100`, `CRC_RES = 0`, `SYNC_CFG = 0`, SRAM/DMA/LA idle), a v1 host and v1
programs see v1 behaviour, cycle for cycle, except for these deliberate changes:

| Change | v1 | v2 |
|---|---|---|
| `VERSION` / `CAPABILITY` | `0x5043` / `0x2401` | `0x5044` / `0x24FF` |
| `JMP` condition 6 | `NOT_OSRE` (unused by firmware) | `X_NE_Y` |
| `WAIT IRQ` / `IRQ` index | `index[1:0]` selects one of 4 IRQ flags | `index[2:0]` selects one of 8 flags (`4..7` = event flags) |
| `EXECCTRL` wrap fields | 5 significant bits (bit 5 / bit 11 read 0) | 6 bits stored and read back |
| FIFOs | 4 entries, 3-bit counts | 8 entries, 4-bit counts (`TX_FIFO` read `{4'b0, tx_cnt, 4'b0, rx_cnt}`) |
| Pad release | `uio_oe` of a stopped engine's push-pull pad held its value | every `uio` pad whose owner is not running is released (`uio_oe = 0`) |
| `restart` | kept `sm_oe` | clears the engine's `sm_oe` (all its pins become inputs) |
| Virtual input pin 15 | constant 0 | BTU `crc_ok` (0 while `crc_en = 0`) |
| Virtual input pin 14 (`tap_internal = 0`) | constant 0 | DPLL edge level `rs_lvl` while `dpll_win != 0` (§4), else 0 |
| Host IMEM readback | worked while engines ran | returns 0 while the bank's engine runs (§3) |
| MISO after the 24th SCK edge of a read | 0 | bit 15 of the read-ahead word (burst reads, §1) |

`IMEM_ADDR` is 7 bits, but `imem_bcast` resets to 1, so a v1 host that loads 32 words from
`IMEM_ADDR = 0` writes the same program into all four banks and sees the pointer wrap 31 → 0
exactly as before.

## 1. Pin Space, Clock, Reset and Host SPI

All logic runs on `clk` (positive edge) with synchronous active-low reset (`if (!rst_n)` inside
`always @(posedge clk)`). The SRAM macros share `clk`.

### Host SPI Port (4 dedicated pins, 0 `uio` pins spent)
- `ui_in[0]` = `HOST_CS_N`, `ui_in[1]` = `HOST_SCK`, `ui_in[2]` = `HOST_MOSI`, `uo_out[0]` = `HOST_MISO`.
- `CS_N`, `SCK`, `MOSI` pass through 2-FF synchronizers; SCK edges are detected in `clk`, so SCK
  must stay high and low for at least 2 `clk` periods each.
- SPI Mode 0, MSB-first, 24-bit frames: byte 0 = `{wr, addr[6:0]}`, bytes 1..2 = `data[15:0]`.
- **Read** (`wr = 0`): on the 8th SCK rising edge, `host_spi` latches `addr` and pulses both
  `reg_rd_en` (capture) and `reg_rd_fx` (side effect) for one `clk`. The read mux value is
  captured into the MISO shift register (an `RX_FIFO` read captures the pre-pop head and pops on
  that same clock). MISO shifts `rdata[15]` on the falling edge after bit 7, and so on.
- **Burst read (v2)**: on the 24th SCK rising edge of a read frame (and every 16 edges after),
  `reg_rd_en` pulses again for the *same* address and captures the next word **with no side
  effect**. The falling edge after it shifts that word's bit 15 onto MISO. Its side effect
  (`reg_rd_fx`: `RX_FIFO` pop, `SRAM_DATA` increment + prefetch) fires only on the next (25th,
  41st, ...) SCK rising edge, i.e. only if the host keeps clocking. A plain 24-bit read therefore
  has exactly one side effect, as in v1. For a burst `RX_FIFO` read, the deferred pop only happens
  if the FIFO was non-empty when the word was captured. Coherence with other consumers of the same
  FIFO (DMA, linked pull) between capture and pop is not guaranteed, so do not burst-read a FIFO
  that another consumer drains.
  - Simulation note: an SRAM word that was never written reads as X in the behavioural model. The
    read-ahead word's bit 15 appears on MISO after the 24th edge of every `SRAM_DATA` read, so
    test benches must initialize every SRAM word the mailbox pointer can reach.
- **Write** (`wr = 1`): on the 24th SCK rising edge `reg_wr_en` pulses for one `clk`. While CS_N
  stays low, every further 16 SCK rising edges produce another write to the same address (burst
  writes for `IMEM_DATA`, `TX_FIFO`, `SRAM_DATA`).
- CS_N high resets the frame state immediately.

### 16-Entry Virtual Input & Output Pin Spaces
- **Virtual output pins `0..14`** (`15` is a no-op sink): `0..7` → `uio[0..7]`, `8..14` → `uo_out[1..7]`.
- **Virtual input pins `0..15`**:
  - `tap_internal = 0`: `0..7` = `uio_sync`, `8..12` = `gp_sync[4:0]` (`ui_in[7:3]`), `13` = 0,
    `14` = DPLL edge level (`dpll_win != 0 ? rs_lvl : 0`, §4).
  - `tap_internal = 1`: `0..7` = `uio_eff = uio_oe ? uio_out : uio_sync` (registered pad state),
    `8..14` = registered `uo_out[1..7]`.
  - `15` = BTU `crc_ok` in both modes (§6.2).

### Pin Ownership, Open-Drain and Pad Release
- Each output pin `p` has a 2-bit owner (`PIN_OWNER_LO` for `uio[7:0]`, `PIN_OWNER_HI` for
  `uo_out[7:1]`). Let `run_eff[k] = sm_run[k] & ~(engine k is the stopped partner of a pair)`.
- For `uio[i]`, with `raw_val = sm_out[owner][i] ^ invert[i]`, `raw_oe = sm_oe[owner][i]`:
  - Open-drain (`od_mask[i] = 1`): `uio_out = 0`, `uio_oe = run_eff[owner] & ~raw_val`.
  - Push-pull: `uio_out = raw_val`, `uio_oe = run_eff[owner] & raw_oe` **(v2: gated by run)**.
- Stopping an engine (`CTRL`) or pairing it away (`SYS_CFG`) releases its pads to Hi-Z on the next
  clock, so a stopped engine can never hold a USB or I²C bus. Restarting it clears `sm_oe`, which
  releases its push-pull pads. An open-drain pad ignores `sm_oe`, so a running engine that was
  pulling it low keeps doing so until its program raises the pin.
  `uo_out[7:1]` have no enable and keep the owner's `sm_out`.
- All pad outputs are registered; reset clears `uio_out`, `uio_oe`, `uo_out[7:1]`.

## 2. Global Registers

- `CTRL` write: `[3:0]` `sm_run` (level), `[7:4]` restart, `[11:8]` clkdiv reset, `[12]` `TS_CNT`
  reset (pulses). Reads `{12'b0, sm_run}` (the written run bits, even for a held partner engine).
- `IRQ_REG` write: `[3:0]` W1C `irq_flags`, `[7:4]` W1C timeout flags, `[11:8]` W1C btu flags,
  `[15:12]` W1S `irq_flags`.
- `EVT_REG` (v2): reads `{12'b0, evt_flags}`; write `[3:0]` W1C, `[7:4]` W1S.
- `SYS_CFG` (v2): `[0] sram_en` (reset 0), `[1] pair01`, `[2] pair23`, `[3] imem_bcast` (reset 1).
- **Flags**: `flags[7:0] = {evt_flags[3:0], irq_flags[3:0]}`. Per clock,
  `flags <= (flags & ~clear) | set`, where set and clear are the OR of all engines, the DMA
  channels (trigger / stop / commit auto-clears, completion flags), the host registers, and the
  hardware events. Set wins over clear in the same clock. Hardware events:
  `evt[0] DMA_A_DONE`, `evt[1] DMA_B_DONE`, `evt[2] LA_DONE`, `evt[3] CRC32_OK`.

## 3. Banked Instruction Memory and Pair Mode

- Four private `32 x 16` flip-flop banks; bank `k` feeds engine `k` (not reset; engines see
  instruction 0 while stopped).
- `IMEM_ADDR = {bank[1:0], word[4:0]}`. An `IMEM_DATA` write stores `reg_wdata` at `word` of bank
  `bank`, or of all four banks when `imem_bcast = 1`. The pointer then increments: mod 128 when
  `imem_bcast = 0`, and inside `word` (mod 32, bank bits kept) when `imem_bcast = 1`.
- **Pair mode**: `pair01` (`pair23`) makes engine 0 (2) a 64-word engine. Its `pc[5] = 0` fetches
  `bank0[pc[4:0]]` (`bank2`), `pc[5] = 1` fetches `bank1[pc[4:0]]` (`bank3`). Engine 1 (3) is held
  stopped (`run_eff = 0`, pads released) while paired. Change pairing only while the pair is
  stopped.
- **pc width**: `pc`, `wrap_bot`, `wrap_top`, the `JMP` target, `OUT PC` and `MOV PC` are 6 bits.
  Every pc load is masked with `m6(v) = {wide & v[5], v[4:0]}` (`wide` = engine is a paired
  0 or 2), and `pc + 1` wraps mod 32 (unpaired) or mod 64 (paired). The wrap test compares
  `pc == m6(wrap_top)`; `restart` loads `m6(wrap_bot)`.
- **Host readback**: each bank has one read port whose address is `pc` while the engine using
  that bank runs, and `IMEM_ADDR[4:0]` otherwise (the select is a register computed from the
  next-cycle run/pair state, so it is exact). `IMEM_DATA` reads return bank `IMEM_ADDR[6:5]` while
  that bank is idle, and 0 while it is in use. There is no fifth global read mux.

## 4. Clock Divider, Engine Tick and DPLL

- Registers: `CLKDIV[11:0]` (reset 1), `CLKDIV[15] rs_en`, `[14] rs_rising`, `[13:12] rs_pin_off`,
  `CLKFRAC[7:0] div_frac`, `CLKFRAC[15:8] rs_phase`, `BTU_CFG2[3] both_edge`, `BTU_CFG2[6:4] dpll_win`.
- `lim = max(CLKDIV, 1) - 1`, held in `div_lim_q`. It is registered from the value `CLKDIV` takes
  at the same edge, so it always equals the combinational v1 limit.
- Each clock with `run_eff = 1`, in priority order:
  1. `restart` or clkdiv reset (`CTRL[11:8]`, any run state): `div_cnt <= 0`, `div_acc <= 0`, `div_ext <= 0`.
  2. `IRQ RESYNC` executed: `div_cnt <= 0`.
  3. Accepted resync edge (`rs_accept`, below): `div_cnt <= rs_phase` (`0` = v1 behaviour).
  4. `div_cnt >= lim` and `div_ext = 1` (**hold clock**): `div_ext <= 0`, `div_cnt` unchanged.
  5. `div_cnt >= lim`: `div_cnt <= 0`, `{div_ext, div_acc} <= div_acc + div_frac`.
  6. Otherwise `div_cnt <= div_cnt + 1`.
  While `run_eff = 0`, only rule 1 applies.
- **Tick**: `tick_q` is a register: `tick_q <= run_eff_next & (div_cnt_next == 0) & ~hold_clock`,
  so the engine ticks in exactly the clocks where v1's combinational `run & div_cnt == 0` was
  true (with `div_frac = 0`, `dpll_win = 0`). A fractional carry from period `n` stretches period
  `n+1` by one non-ticking clock: average period = `lim + 1 + div_frac/256` clocks.
- **Resync edge**: `rs_pin = in_rot[rs_pin_off]` (pin `(in_base + rs_pin_off) & 15`), sampled
  every clock against its previous-clock value: falling, rising (`rs_rising`), or either
  (`both_edge`). An edge on a pin the engine itself is driving (`sm_oe` bit of pin
  `(in_base + rs_pin_off) & 15` set) is never accepted, so a half-duplex engine that receives
  and transmits on the same line keeps its own tick phase while it transmits.
- **DPLL window** (`dpll_win != 0`): `exp = (rs_phase == 0) ? lim : rs_phase - 1` is the count
  at which an in-phase edge arrives, and `W = max(CLKDIV,1) >> (8 - dpll_win)` is the half-width.
  The window is `[exp - W, exp + W]` taken modulo the period `lim + 1`. An edge is accepted only
  while `div_cnt` is inside the window; edges outside (for example Manchester bit-boundary
  transitions with `dpll_win = 6`, `W = period/4`) are ignored. The window bounds are computed from
  the configuration registers through two register stages, so they take effect two clocks after a
  `CLKDIV`/`CLKFRAC`/`BTU_CFG2` write. `rs_phase` should be `<= CLKDIV`.
  `dpll_win = 0` accepts every edge (v1).
- **One edge per window, acquisition (stage B3 fixes)**: with `dpll_win != 0` an edge is
  accepted iff it is inside the window **and `win_hit = 0`**, or the DPLL is **unlocked**
  (`dp_lock = 0`). `dp_lock` sets on every accepted edge and clears on a carrier loss, restart
  or clkdiv reset (reset value 0). Two problems found bringing up 10BASE-T RX at 4 clocks per
  bit (`CLKDIV 4`, `dpll_win 6`, so `W = 1`):
  - The reload value `rs_phase = exp + 1` is itself inside the window, so the clock after an
    accepted edge was "in window" again. Under transmitter frequency offset a half bit
    quantizes to 1 clock, and the bit-boundary edge one clock after a mid-bit edge was
    accepted. That locked the DPLL onto boundary edges (garbled data, then a carrier loss).
    `win_hit` already marks an accepted edge until the count leaves the window, so it now
    blocks a second edge in the same window opening.
  - A window that covers `3/4` of the period never accepts an edge stream exactly half a
    period out of phase: the first preamble edges could be rejected forever. While unlocked
    (idle line, or after any carrier loss) the next edge is accepted wherever it falls.
- **Edge level, virtual input pin 14 (stage B3)**: `rs_lvl` is set to `rs_pin` on every
  accepted edge (while `run_eff`) and cleared by a carrier loss, restart or clkdiv reset.
  With `tap_internal = 0` and `dpll_win != 0`, virtual input pin 14 reads `rs_lvl` (otherwise
  0, as in v1). For Manchester with the window on the mid-bit edges, `rs_lvl` is the decoded
  bit (the level after the mid-bit transition) and 0 while there is no carrier. Sampling it
  rather than the raw line makes the bit independent of the half-bit lengths, so 1-clock and
  3-clock half bits (quantized frequency offset) decode correctly. `rs_lvl` is a register: a
  tick one clock or more after the edge sees it (with `rs_phase = 3` and `CLKDIV 4` the tick
  falls two clocks after an on-time mid-bit edge, and never in a window clock).
- **Carrier loss**: with `rs_en`, `dpll_win != 0` and `run_eff`, a register `win_in_q` tracks
  "count was inside the window last clock" and `win_hit` records an accepted edge. On the first
  clock after the count leaves the window (`win_in_q & ~in_window`) with `win_hit = 0`, a
  carrier-loss event is raised (BTU flag source `[3]`). `win_hit` clears at that window exit and
  sets on every accepted edge. Restart or clkdiv reset clears both.
- `sm_restart[k]` also sets `pc <= m6(wrap_bot)`, `delay_cnt <= 0`, `osr <= 0`, `osr_cnt <= 8`,
  `isr <= 0`, `isr_cnt <= 0`, `x <= 0`, `y <= 0`, clears TX/RX FIFOs, clears timeout/btu flags,
  resets the BTU, and **clears `sm_oe`** (v2).

## 5. Instruction Execution and Stall Semantics

`exec = tick_q & (delay_cnt == 0) & ~restart`. On every tick:
1. **Delay countdown**: if `delay_cnt != 0`, decrement it. Nothing else happens.
2. **Execution** (`exec`): the instruction `instr = imem[pc]` is evaluated.
   - **Stalls** (no side-set, no delay load, pc kept; side effects listed explicitly still happen):
     - `WAIT` while its condition is false (with `timeout = 1` and `Y != 0` it decrements `Y`;
       with `Y == 0` it sets `timeout_flag` and completes). `WAIT IRQ` tests `flags[index[2:0]]`
       and, when satisfied with `pol = 1` and `index[3] = 1`, clears that flag.
     - `PUSH` (`block = 1`) on a full RX FIFO, `PULL` (`block = 1`) on an empty source.
     - `IRQ WAIT` (sets `flags[index[2:0]]` on its first cycle, then waits for it to clear).
     - `OUT ... btu` while the BTU emits a stuffed bit or a Manchester first half (§6.1).
       This *symbol stall* is the one stall that **loads the instruction's delay** (pc kept, no
       side-set), so with `OUT ... btu [d]` every line symbol, stuffed or not, lasts `d + 1`
       ticks. (Before this fix a stuffed bit lasted one tick, which broke USB bit stuffing on an
       engine running several ticks per bit.)
     - **Autopush/autopull block** (§5.1): while an autopush is pending, an instruction that reads
       or writes the ISR or pushes the RX FIFO (`IN`, `PUSH`, `MOV ISR`/`MOV src ISR`,
       `IRQ STAMP`) stalls with no side effects. While an autopull is pending, an instruction that
       reads the OSR (`OUT` except the BTU sub-ops `STUFF_FLUSH`/`CRC_BIT`/`CRC_ALL`,
       `MOV src OSR`, `IN OSR`) stalls with no side effects. An instruction that only writes it
       (`PULL`, `MOV OSR, src` with `src != OSR`) stalls only while the autopull can actually
       fire, i.e. while the pull source is not empty. (Before this fix an engine whose OSR had
       drained with an empty pull source could never reload it explicitly.)
   - **Side-set** applies once, on the completing tick, and wins over the instruction's own
     write to the same pin. `TOGGLE` inverts the pre-instruction value.
   - **PC update on completion**:
     - Taken `JMP` → `m6(addr)`; `MOV PC` / `OUT PC` → `m6(value[5:0])`.
     - Else if `pc == m6(wrap_top)` and not *wrap exit* → `m6(wrap_bot)`.
     - Else → `pc + 1` (mod 32 or mod 64).
     - *Wrap exit* (`SHIFTCTRL[9:8] wrap_cond`): `0` never (v1), `1` when `btu_flag = 1`,
       `2` when the OSR is empty and the pull source (own TX FIFO, or the linked peer's RX FIFO as
       seen by the arbiter) is empty, `3` never. On a wrap exit the pc falls through to
       `wrap_top + 1`. For `wrap_cond = 2` "the OSR is empty" uses the count the completing
       instruction leaves (`osr_cnt_nv` if it writes the OSR, else `osr_cnt`, compared with
       `pull_thr`), so a one-instruction `OUT` loop exits right after its last bit.
     - *While loop* (`wrap_cond = 2` only): when the pc would advance sequentially into
       `wrap_bot` (from `wrap_bot - 1`, not by wrapping or jumping) while that same condition
       holds, it goes to `wrap_top + 1` instead, skipping the loop body. A zero-length USB data
       packet therefore goes straight from its PID to its CRC with no extra tick.
   - **Delay load on completion**: `JMP` → `instr[7:6]`; `SET DELAY_EXT` → `(imm + 1) * 4`;
     others → `instr[10:8]`.
   - `JMP X_NE_Y` (cond 6) jumps iff `X != Y`. `JMP PIN` tests `pins[jmp_pin]` (15 = `crc_ok`).
   - `IRQ` `FLAG` mode sets/clears/waits `flags[index[2:0]]`. Engines can set or clear event
     flags 4..7 like IRQ flags.

### 5.1 Background Autopush / Autopull (SHIFTCTRL)

`SHIFTCTRL[0]` autopush, `[1]` autopull, `[4:2]` push threshold, `[7:5]` pull threshold
(`0` means 8). Requests are pure functions of flops:
`push_req = autopush & (isr_cnt >= push_thr)`, `pull_req = autopull & (osr_cnt >= pull_thr)`.

- **Autopush** fires in every clock (not only on ticks) where `push_req & run_eff & ~restart &
  ~rx_full`: the RX FIFO receives `isr`, and `isr <= 0`, `isr_cnt <= 0` at the same edge.
- **Autopull** fires in every clock where `pull_req & run_eff & ~restart & ~source_empty`:
  `osr <= source head`, `osr_cnt <= 0`, the source pops (own TX FIFO, or the linked peer's RX
  FIFO through the arbiter, where the autopull request is a flop-only `link_req`).
- **Timing**: an `IN` that completes at clock `t` (ISR reaches the threshold) makes `push_req`
  true at `t+1`. The push happens at the `t+1` edge if the RX FIFO has room; a conflicting
  instruction executing at `t+1` stalls (§5). The next `IN` can complete no earlier than `t+2`.
  The same holds for `OUT` and autopull. So with `CLKDIV >= 2`, or a delay of at least 1 after
  the triggering `IN`/`OUT`, autopush and autopull add no stall cycles at all. With `CLKDIV = 1`
  and back-to-back conflicting instructions they add exactly one stall tick per refill. An
  `OUT` with an empty OSR and an empty pull source stalls until data arrives (PIO semantics).
- Do not mix explicit `PUSH`/`PULL` with autopush/autopull on the same register.

## 6. Shift Registers (unchanged from v1)

- `OSR` 8-bit, `osr_cnt` 4-bit (`0` full, `8` empty); `PULL` loads `osr`, `osr_cnt <= 0`.
- `OUT dst, n` (`n = count == 0 || count >= 8 ? 8 : count`): right shift takes the low `n` bits
  (`osr >>= n`), left shift takes the high `n` bits (`osr <<= n`); `osr_cnt` saturates at 8.
- `ISR` 8-bit, `isr_cnt` 4-bit (`0` empty, `8` full); `PUSH` pushes `isr` and clears it.
- `IN src, n`: right shift `isr = (isr >> n) | (bits << (8 - n))`, left shift `isr = (isr << n) | bits`.

## 7. Bitstream Transform Unit v2

Attached per engine. Configuration: `BTU_CFG`, `CRC_POLY`, `CRC_INIT`, `CRC_RES`, `BTU_CFG2`
(`[0] ones_only`, `[1] rx_pair`, `[2] crc_tx_inv`, `[7] sync_en`, `[11:8] flag_mask`), `SYNC_CFG`.

### 7.1 TX (`OUT dst, count` with `btu = 1`, `dst != CRC_FEED`)
Sub-op from `count`: `2` = `STUFF_FLUSH`, `3` = `CRC_BIT`, `4` = `CRC_ALL`, anything else =
`BIT` (v1; `count = 4` was `BIT` before v2 stage B2).
- `stuff_on = auto_stuff & stuff_len != 0`; `tx_stuff = stuff_on & tx_run == stuff_len`.
- Stuff bit: `~tx_last` (v1), or `0` when `ones_only` (USB).
- Data bit `d`: `BIT` → OSR bit (as v1); `CRC_BIT` → `crc_out ^ crc_tx_inv` where `crc_out` is
  `crc[0]` (reflected) or `crc[crc_w_m1]` (MSB-first).
- `BIT`/`CRC_BIT`: if `tx_stuff`, emit the stuff bit through the line coder, stall, and set
  `tx_run <= ones_only ? 0 : 1`, `tx_last <= stuff_bit`. Otherwise emit `d`, complete, and update
  `tx_run <= ones_only ? (d ? run+1 : 0) : (d == tx_last ? run+1 : 1)` (saturating at 7),
  `tx_last <= d`. `BIT` shifts the OSR and steps the CRC (if `crc_en`). `CRC_BIT` leaves the OSR
  alone and shifts the CRC register by one (`>> 1` reflected, `<< 1` masked) **without feedback**.
- `STUFF_FLUSH`: if `tx_stuff`, emit the stuff bit and complete (after both Manchester halves);
  otherwise complete in one tick without driving any pin or changing BTU state. (On an engine
  running several ticks per bit an idle `STUFF_FLUSH` still costs a tick; use `CRC_ALL`.)
- `CRC_ALL`: one instruction that shifts the whole CRC out: data bits are `CRC_BIT` bits; it
  stalls (a symbol stall, §5) after each of the first `crc_w_m1` CRC bits and after every stuffed
  bit, and completes on the last CRC bit, or, if that bit leaves a stuffed bit pending
  (`stuff_on & tx_run_next == stuff_len`), on that trailing stuffed bit. A BTU counter
  `crc_cnt` (0..`crc_w_m1`+1) counts the CRC bits sent; it is cleared on completion, by
  `MOV CRC_RST`/`IRQ BTU_RST`/`IRQ CRC_RST`, a `CRC_INIT` write and restart. With
  `OUT dst, CRC_ALL [d]` every symbol lasts `d + 1` ticks, and the EOP can follow immediately.
- Manchester (`line_mode = 2`): phase 0 emits the bit and stalls; phase 1 emits its complement.
  NRZI toggles on `0` (`nrzi_inv = 0`). `OUT DIFF` / `line_mode = 3` drive the pair.
- Pin-type destinations (`PINS`, `DIFF`, `PINDIRS`) are driven on every driving step, including
  stall steps. `X`/`Y`/`PC` receive the line bit on completion.

### 7.2 RX (`IN src, n` with `btu = 1`)
- `rx_discard = stuff_on & (rx_run == stuff_len)` (a pure flop function, as in v1).
- `se0 = rx_pair & ~sample & ~sample2`, where `sample2` is source bit 1 (`in_base + 1` for `PINS`).
- Line decode: NRZ `b = s`; NRZI `b = (s == prev) ^ nrzi_inv`; Manchester `b = s`.
- Non-SE0 sample: if discarded, the bit is not shifted, no CRC step, `rx_run <= (ones_only & ~b) ? 0 : 1`,
  and a stuff error is flagged when `b == rx_last`. Otherwise `b` shifts into the ISR, steps the
  CRC, updates `rx_run`/`rx_last` with the TX rule, and shifts into the SYNC matcher.
- SE0 sample: `b` is still shifted into the ISR (unless `rx_discard`), but the CRC, run counters,
  NRZI history and SYNC shifter are frozen and no stuff error is flagged. Two consecutive SE0
  samples raise the SE0/EOP event.
- SYNC matcher (`sync_en`): the last 8 data bits, LSB-first (newest in bit 7), match when
  `((bits ^ SYNC_CFG[7:0]) & SYNC_CFG[15:8]) == 0` (USB SYNC `0x80`, Ethernet SFD `0xD5`).

### 7.3 CRC, Residue Pin and Flags
- CRC step (`OUT CRC_FEED`, or a data bit with `crc_en`): `fb = crc_out ^ bit`;
  reflected `crc = (crc >> 1) ^ (fb ? poly & mask : 0)`, MSB-first `crc = ((crc << 1) & mask) ^ (fb ? poly & mask : 0)`.
  `CRC_INIT` write, `MOV CRC_RST`, `IRQ BTU_RST` and restart reload `crc_init & mask`.
  `IRQ CRC_RST` (`IRQ` mode `BTU_RST` with `index[0] = 1`) reloads only the CRC register and
  leaves the NRZI history, run counters, Manchester phase, SE0 history and SYNC shifter alone,
  so a USB receiver or transmitter can restart the CRC after the PID in the middle of a packet
  (USB CRC5/CRC16 exclude the PID). `MOV CRC_RST` and `IRQ BTU_RST` (`index[0] = 0`) still
  reset the whole BTU.
- `crc_ok` (virtual input pin 15) is a register: `crc_ok <= crc_en & ((crc ^ CRC_RES) & mask) == 0`.
  It reflects the CRC register as of the previous clock. With `CLKDIV >= 2` that is invisible to
  the program; with `CLKDIV = 1` place one instruction between the last CRC step and
  `JMP PIN`/`WAIT ABS_PIN 15`.
- `btu_flag` is set by any event enabled in `flag_mask`: `[0]` stuff/code error (v1 events: a
  stuffed TX bit, a non-auto run reaching `stuff_len`, an RX stuff error), `[1]` SE0/EOP, `[2]`
  SYNC match, `[3]` DPLL carrier loss. Reset mask `4'b0001` = v1.

## 8. FIFOs, Linked Pull and RX Pop Arbitration

- TX and RX FIFOs are 8 deep with 4-bit counts; a push into a full FIFO is dropped unless a pop
  happens in the same clock.
- `tx_src` (`EXECCTRL[13:12]`): `0` own TX FIFO, `n` the RX FIFO of engine `(k + n) & 3`.
- One pop per RX FIFO per clock, priority: host `RX_FIFO` read (`reg_rd_fx`), then a DMA RX
  channel, then the lowest-numbered linked engine. The host and DMA requests are flop-derived.
  Losers see "empty".
- The TX FIFO has a single push port. While a DMA TX channel owns it, host `TX_FIFO` writes are
  dropped and set that channel's `host_conflict`.

## 9. SRAM Subsystem (`SYS_CFG.sram_en`)

- Two `RM_IHPSG13_1P_256x16_c2_bm_bist` macros: `sram0` (bank 0, packets/descriptors) and
  `sram1` (bank 1, logic analyzer), instantiated in `tt_um_adamblumoff_protocore`. Every macro
  input comes from a flip-flop (`sram_port`). `A_DLY = 1`, BIST pins tied low.
- `sram_en = 0` (reset): no request ever reaches a macro (`A_MEN = 0`); DMA `GO` and LA `ARM` are
  ignored and running transfers abort; mailbox accesses are dropped (`SRAM_STATUS.dropped`).
- **Read pipeline**: a request presented in clock `t` is in the boundary flops in `t+1`, the
  macro samples at the end of `t+1`, and `A_DOUT` is captured into a resettable flop at the end of
  `t+2`. Data plus a 2-bit tag are valid in `t+3`. `A_DOUT` is never sampled at any other time.
- **Bank 0 arbiter**: static slots `slot = cyc[1:0]` (a free-running counter): `0` host, `1` DMA-A,
  `2` DMA-B, `3` host. Each requester may only issue in its own slots, so latency never depends on
  other traffic.
- **Bank 1**: the logic analyzer owns it while armed (one write per clock); otherwise the host
  mailbox may access it in any clock.

### 9.1 Host Mailbox (`0x50..0x52`)
- `SRAM_ADDR`: `[8]` bank, `[7:0]` word. Writing it sets the pointer and queues a prefetch.
- `SRAM_DATA` read returns `rd_buf` at once (the 24-bit frame captures it on the 8th edge). Its
  side effect increments the pointer (wrapping inside the bank) and queues a prefetch of the new
  address. Reading while a prefetch or write is outstanding sets `rd_underrun` (W1C) and returns
  the stale `rd_buf`.
- `SRAM_DATA` write queues `{addr, data}`, increments the pointer, and queues a prefetch. If a
  queued write was still pending, `dropped` is set.
- Queue service, one access per clock when the target bank allows (bank 0 slots 0/3, or bank 1
  unlocked): the pending write first, then the pending prefetch (only one prefetch in flight).
  Accesses to bank 1 while the analyzer is armed are dropped (`dropped`, `la_locked` reads 1).
  A prefetch completes 3–7 clocks after it is queued (bank 0) or 3 clocks after (bank 1), well
  inside the 64+ clocks between SPI words.
- `SRAM_STATUS`: `[0] busy`, `[1] rd_underrun` (W1C), `[2] la_locked`, `[3] dropped` (W1C).

### 9.2 DMA Channels (A `0x54..0x57`, B `0x58..0x5B`)
- Byte addresses `0..511` in bank 0, little-endian: byte `2w` = `word[w][7:0]`, byte `2w+1` =
  `word[w][15:8]`. Byte writes use `A_BM = 16'h00FF / 16'hFF00` and `A_DIN = {b, b}`. Addresses wrap mod 512.
- `CTRL`: `[1:0] sm`, `[2] tx`, `[3] chunk`, `[4] trig_en`, `[7:5] trig_sel`, `[8] done_en`,
  `[11:9] done_sel`; write-only pulses `[13] GO`, `[14] COMMIT`, `[15] ABORT`. The configuration
  bits are frozen while the channel is busy (unless `ABORT` is set in the same write). `BASE[8:0]`.
  `LEN[9:0]`, `LEN[12] cmt_en`, `LEN[15:13] cmt_sel`. `CUR`: `[9:0]` count (`committed` in chunk
  mode), `[10] armed`, `[12] busy`, `[13] done`, `[14] ovf`, `[15] host_conflict`; writing 1 to
  `[15:13]` clears them.
- `GO` arms the channel. An armed, idle channel starts on the next clock (`trig_en = 0`) or in
  the first clock where `flags[trig_sel] = 1` (`trig_en = 1`; that flag is cleared in the same
  clock). Start clears `done`/`ovf` and the count and, when the CRC-32 unit is attached (and not
  in chunk mode), initializes it.
- **TX**: while busy the channel owns the engine's TX push port. Per byte: in its slot it reads the
  word (3-clock latency), buffers the byte, then pushes it when the TX FIFO is not full
  (≈ 8 clocks per byte). After `LEN` payload bytes, with CRC-32 attached and `APPEND_FCS = 1`, it
  waits until the CRC unit is idle and pushes the 4 FCS bytes (§9.3). It then completes.
- **RX**: the pop request is `busy & ~buffered & ~rx_empty` (flops), granted unless the host reads
  that FIFO in the same clock. The byte is written in the channel's next slot. Without `cmt_en`
  the channel completes after `LEN` bytes. With `cmt_en` it keeps popping after `LEN` (discarding
  and setting `ovf`, so the engine never stalls) until `flags[cmt_sel]` is seen (auto-cleared,
  `stopping`), and completes once the RX FIFO is empty, nothing is buffered, and the CRC unit is
  idle. Every popped byte (including discarded ones) is fed to an attached CRC-32 unit. On
  completion, `CRC32_OK` is raised if the residue matches.
- **Chunk mode** (TX, `chunk = 1`): each start sends `min(8, LEN - committed)` bytes from
  `BASE + committed` (0 bytes once everything is committed) and completes. A commit (`COMMIT`
  pulse, or `flags[cmt_sel]` with `cmt_en`, auto-cleared) is applied while idle, before any
  pending start: `committed += last chunk length`, and a second commit without a new chunk is a
  no-op. Without a commit, the next start replays the same chunk. With `trig_en`, the channel
  re-arms itself after each chunk (send on every IN token; commit on ACK). Writing `BASE` or `LEN`
  rewinds `committed` to 0. CRC-32 is not used in chunk mode.
- Completion sets `done`, raises `DMA_x_DONE` (`evt[0]`/`evt[1]`), and, with `done_en`, sets
  `flags[done_sel]`.
- If both channels target the same engine FIFO in the same direction, DMA-A wins and DMA-B
  waits (inhibited) until A finishes.

### 9.3 CRC-32 Stream Unit (`0x5C..0x62`)
- `CTRL`: `[1:0] src` (0 off, 1 DMA-A, 2 DMA-B, 3 MRX), `[2] reflect`, `[3] init_ones`, `[4] xorout_ones`,
  `[5] append_fcs`, `[6]` W1 init pulse. Reset `0x1C` (IEEE 802.3 settings, detached).
  `POLY` resets to `0xEDB88320`, `RES` to `0xDEBB20E3`. `VAL` = live CRC register.
- Byte-parallel: a fed byte is registered (`in_q`, `busy = 1` during the next clock), then 8
  unrolled stages update the CRC: reflected `fb = c[0] ^ d[i]` for `i = 0..7`,
  `c = (c >> 1) ^ (fb ? POLY : 0)`; MSB-first `fb = c[31] ^ d[7-i]`, `c = (c << 1) ^ (fb ? POLY : 0)`.
  A byte fed in clock `t` is reflected in `VAL` at `t+2`.
- Init (attached DMA start, MRX sync or `CTRL[6]`): `crc <= init_ones ? 0xFFFFFFFF : 0`.
- FCS bytes for TX append: `x = crc ^ (xorout_ones ? ~0 : 0)`, sent LSB byte first when
  `reflect = 1` (Ethernet) and MSB byte first otherwise.
- RX check: `crc == RES` at DMA completion (for IEEE 802.3 the residue over data + FCS is
  `0xDEBB20E3`).

### 9.3.1 Queued Manchester receive (`0x63..0x67`, `0x6D..0x6E`)

- Enable SRAM and select CRC source 3 before writing `MRX_CTRL`: [15:8] sync byte
  (Ethernet 0xD5), [6:4] input in `uio_eff`, [2] prefer early transitions, [1] filter
  by EtherType, [0] enable. A write flushes the queue,
  decoder and counters. Disabling SRAM or changing CRC source also clears the configuration.
- Sample at four clocks per bit, acquire on a rising edge, and shift LSB first.
  Sync initializes CRC-32. Feed every complete byte after sync, including the FCS.
  Seven unchanged clocks end reception. A valid frame has 64–256 bytes, the configured
  residue, a high end pulse and at most two trailing decoded bits. Oversize frames
  report at most 256 bytes and are invalid. No descriptor is issued for zero bytes.
- With bit 2 set, after at least 63 stable bit cells a pair of transitions one tick
  ahead of the expected phase can select the earlier sample if the edges realign
  within two bits. The default leaves this ambiguous case on the original phase.
- Program `MRX_TYPE` while disabled. Writes while enabled are ignored. With bit 1
  set, compare bytes 12 and 13 to the high and low bytes of `MRX_TYPE` respectively.
  Missing or mismatched fields suppress publication, even if the queue is full.
  Matching frames still require a validity check. VLAN tags are not parsed.
- Reserve bank 0 for receive. The receiver uses idle DMA-B slots and allocates consecutive
  64-byte blocks, wrapping at 512 bytes. When storage runs out or a pending byte cannot
  be written in time, discard the frame and keep all unread descriptors. Publication
  occurs eight clocks after end detection so the last byte has two extra DMA-B slots.
- `MRX_HEAD` reads [15] present, [14] ready, [13] valid, [11:9] first block, [8:0] byte count.
  With ready set, read from word `block * 32` through the SRAM mailbox, then write 1
  to `MRX_HEAD` to free that frame. Popping an empty queue has no effect.
- `MRX_GOOD` and `MRX_BAD` count frames after sync, including dropped frames.
  `MRX_FILTERED` counts deliberate exclusions. `MRX_DROPS` counts storage losses
  among selected frames. Each counter wraps modulo 65536. These registers
  are read individually. MRX uses the descriptor validity bit instead of `CRC32_OK`.

### 9.4 RLE Logic Analyzer (`0x68..0x6C`, bank 1)
- `CTRL`: `[0]` ARM (W1; reads `armed`), `[1] src_sel`, `[2] tick_src`, `[4:3] tick_sm`,
  `[6:5] trig_mode`, `[9:7] trig_flag`, `[15]` STOP (W1). `PRESC`, `TRIG = {mask, value}`,
  `POST = {cap_mask (reset 0xFF), post[7:0] (0 = 256)}`. Configuration writes are ignored while armed.
- Tick: every `PRESC + 1` clocks (`tick_src = 0`) or the registered tick of engine `tick_sm`.
- Sample `s = (src_sel ? {irq_flags, uio_eff[3:0]} : uio_eff) & cap_mask`, where `uio_eff` is the
  registered pad state (`uio_oe ? uio_out : uio_sync`).
- Words: `VAL = {0, s[7:0], d[6:0]}`, `EXT = {1, n[14:0]}`. Elapsed ticks `e` (22 bits) since the
  previous VAL word. At each tick: the first tick after ARM writes `VAL(s, 0)`. On a change with
  `e >= 128`, write `EXT(e >> 7)` then `VAL(s, e & 127)`; on a change with `e < 128`, write
  `VAL(s, e)`; with no change, when `e` reaches `0x7FFF * 128`, write `EXT(0x7FFF)` and restart `e`.
  Decoding: `ticks = sum(EXT.n) * 128 + VAL.d`.
- A 2-entry skid buffer writes one word per clock to `wptr` (mod 256, `wrapped` once it passes 255).
  `overflow` is sticky (unreachable at one write per clock).
- Trigger (once per tick while untriggered): mode `0` immediate (at ARM), `1` `(s & mask) == (value & mask)`,
  `2` `flags[trig_flag]`, `3` pattern or flag. After the trigger, POST more words are written (the
  trigger sample's own VAL word, if any, is the first). The analyzer then disarms, sets `done`, and
  raises `LA_DONE`. The trigger word index is `(wptr - POST) mod 256`.
- `STATUS`: `[15] armed`, `[14] triggered`, `[13] done`, `[12] wrapped`, `[11] overflow`, `[7:0] wptr`.

## 10. Linked Inter-Engine FIFOs (unchanged)

With `tx_src != 0`, `PULL` (or autopull) pops the linked peer's RX FIFO through the §8
arbiter and stalls (blocking) while it is empty or claimed by a higher-priority consumer.
