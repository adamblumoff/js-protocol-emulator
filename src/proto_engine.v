/*
 * ProtoCore protocol engine v2: single-cycle PIO-style state machine.
 *
 * See spec/semantics.md for the binding cycle-level contract. Summary:
 *  - 12-bit clock divider with an 8-bit fractional accumulator and a windowed
 *    (optionally both-edge) resync DPLL. The engine tick is registered
 *    (tick_q = next-cycle "run & div_cnt == 0"), so the divider compare is not
 *    on the execute path; with CLKFRAC = 0 and dpll_win = 0 the tick sequence
 *    is cycle-identical to v1.
 *  - On a tick with delay_cnt != 0: count the delay down, nothing else.
 *  - On a tick with delay_cnt == 0 ("exec"): execute instr_i (= imem[pc]). A
 *    stalled instruction keeps pc, does not load delay (except an OUT btu
 *    symbol stall, which loads it so every line symbol lasts delay + 1 ticks) and does not apply
 *    side-set. Side-set, delay load and pc update happen exactly once.
 *  - 6-bit pc; wraps mod 32 unless `wide` (pair mode) makes it mod 64.
 *  - 8-entry 8-bit TX FIFO (host or DMA -> engine) and RX FIFO.
 *  - Background autopush / autopull (SHIFTCTRL), executed outside the
 *    instruction datapath; an instruction that touches the ISR (OSR) stalls
 *    while an autopush (autopull) is pending.
 *  - Per-engine Bitstream Transform Unit v2 (CRC / stuffing / line coding).
 *  - flags[7:0] = {evt_flags, irq_flags}; WAIT IRQ and IRQ use index[2:0].
 *
 * Interpretations of points the spec leaves open (mirrored by the ISS):
 *  - IN/OUT count field: 0 or >= 8 means 8 bits.
 *  - IN/OUT with btu=1, OUT DIFF and OUT CRC_FEED always move exactly 1 bit.
 *    OUT btu count 2/3 select the STUFF_FLUSH / CRC_BIT sub-ops (no OSR use).
 *  - OUT CRC_FEED steps the CRC unconditionally (ignores crc_en and btu).
 *  - IN btu=1 on a stuffed bit completes normally but does not touch ISR/CRC.
 *  - Non-blocking PUSH on a full RX FIFO / PULL on an empty source is a no-op.
 *  - PUSH special 1..4 pushes TS_LO/TS_HI/CRC_LO/CRC_HI and leaves ISR alone.
 *  - MOV src CRC_TS: op selects the byte (0 CRC_LO, 1 TS_LO, 2 CRC_HI,
 *    3 TS_HI); no bit transform is applied.
 *  - MOV ISR / MOV OSR reset the shift counter to 0 (ISR empty / OSR full).
 *  - SET SE0 drives out_base <= imm[0], out_base+1 <= imm[1] and forces both
 *    pindirs to output.
 *  - Side-set only writes the pin value (not pindir) and wins over a write to
 *    the same pin by the instruction itself; TOGGLE inverts the pre-instruction
 *    value. Virtual output pin 15 is a sink.
 *  - JMP X_DEC / Y_DEC always decrement (PIO style), jump iff value was != 0.
 *  - WAIT EDGE compares the pin with its value at the previous engine tick.
 *  - restart clears sm_oe (all pins of this engine become inputs).
 */

`default_nettype none
`timescale 1ns / 1ps
`include "isa_defs.vh"

module proto_engine #(
    parameter FIFO_DEPTH = 8,
    parameter ENABLE_BTU = 1
) (
    input  wire        clk,
    input  wire        rst_n,
    // global control
    input  wire        run,
    input  wire        run_nx,        // value `run` takes after this clock edge
    input  wire        restart,
    input  wire        clkdiv_rst,
    input  wire        wide,          // pair mode: 64-word program space
    // instruction fetch (imem[pc_o], forced to 0 by the parent while !run)
    output wire [5:0]  pc_o,
`ifdef PC_FPGA_IMEM
    output wire [4:0]  fetch_addr,
`endif
    input  wire [15:0] instr_i,
    output wire        tick_o,
    // pin sources for the virtual input space
    input  wire [7:0]  uio_sync,
    input  wire [4:0]  gp_sync,
    input  wire [7:0]  uio_out_q,
    input  wire [7:0]  uio_oe_q,
    input  wire [6:0]  uo_q,
    // virtual output pins 0..14
    output reg  [14:0] sm_out,
    output reg  [14:0] sm_oe,
    // timestamp
    input  wire [15:0] ts,
    // shared flags {evt_flags, irq_flags}
    input  wire [7:0]  flags,
    output reg  [7:0]  flag_set,
    output reg  [7:0]  flag_clr,
    output reg         timeout_flag,
    output reg         btu_flag,
    input  wire        host_clr_timeout,
    input  wire        host_clr_btu,
    // host register port (host_wr already qualified for this engine)
    input  wire        host_wr,
    input  wire [3:0]  host_addr,
    input  wire [15:0] host_wdata,
    output reg  [15:0] host_rdata,
    // RX FIFO export (pop from host read, DMA, or a linked peer)
    input  wire        rx_pop,
    output wire [7:0]  rx_head,
    output wire        rx_empty,
    output wire        rx_full,
    output wire        tx_empty,
    output wire        tx_full,
    // TX FIFO DMA port (owns the single push port while tx_dma_own)
    input  wire        tx_dma_own,
    input  wire        tx_dma_push,
    input  wire [7:0]  tx_dma_data,
    // linked pull (tx_src != 0)
    output wire [1:0]  tx_src_o,
    output wire        link_req,
    input  wire        link_empty,
    input  wire [7:0]  link_data
);

  // ------------------------------------------------------------------ helpers
  function [15:0] rotl16;
    input [15:0] rv;
    input [3:0]  rs;
    reg   [15:0] r1, r2, r4;
    begin
      r1     = rs[0] ? {rv[14:0], rv[15]}    : rv;
      r2     = rs[1] ? {r1[13:0], r1[15:14]} : r1;
      r4     = rs[2] ? {r2[11:0], r2[15:12]} : r2;
      rotl16 = rs[3] ? {r4[7:0],  r4[15:8]}  : r4;
    end
  endfunction

  function [15:0] rotr16;
    input [15:0] qv;
    input [3:0]  qs;
    reg   [15:0] q1, q2, q4;
    begin
      q1     = qs[0] ? {qv[0],    qv[15:1]}  : qv;
      q2     = qs[1] ? {q1[1:0],  q1[15:2]}  : q1;
      q4     = qs[2] ? {q2[3:0],  q2[15:4]}  : q2;
      rotr16 = qs[3] ? {q4[7:0],  q4[15:8]}  : q4;
    end
  endfunction

  function [7:0] nmask;
    input [3:0] mn;
    begin
      case (mn)
        4'd1:    nmask = 8'h01;
        4'd2:    nmask = 8'h03;
        4'd3:    nmask = 8'h07;
        4'd4:    nmask = 8'h0F;
        4'd5:    nmask = 8'h1F;
        4'd6:    nmask = 8'h3F;
        4'd7:    nmask = 8'h7F;
        default: nmask = 8'hFF;
      endcase
    end
  endfunction

  function [3:0] sat_add8;
    input [3:0] sa;
    input [3:0] sb;
    reg   [4:0] ssum;
    begin
      ssum     = {1'b0, sa} + {1'b0, sb};
      sat_add8 = (ssum >= 5'd8) ? 4'd8 : ssum[3:0];
    end
  endfunction

  function [7:0] rev8;
    input [7:0] bv;
    begin
      rev8 = {bv[0], bv[1], bv[2], bv[3], bv[4], bv[5], bv[6], bv[7]};
    end
  endfunction

  // threshold field: 0 means 8
  function [3:0] thr8;
    input [2:0] tv;
    begin
      thr8 = (tv == 3'd0) ? 4'd8 : {1'b0, tv};
    end
  endfunction

  // ------------------------------------------------------------------ config registers
  reg [11:0] clkdiv;
  reg        rs_en;
  reg        rs_rising;
  reg [1:0]  rs_off;
  reg [5:0]  wrap_bot;
  reg [5:0]  wrap_top;
  reg [1:0]  tx_src;
  reg        out_shr;
  reg        in_shr;
  reg [3:0]  out_base;
  reg [3:0]  in_base;
  reg [3:0]  ss_pin;
  reg [3:0]  jmp_pin;
  reg [13:0] btu_cfg;
  reg [15:0] crc_poly;
  reg [15:0] crc_init;
  reg [15:0] crc_res;
  reg [9:0]  shiftctrl;
  reg [7:0]  div_frac;
  reg [7:0]  rs_phase;
  reg [11:0] btu_cfg2;
  reg [15:0] sync_cfg;

  wire [1:0] line_mode    = btu_cfg[1:0];
  wire [2:0] stuff_len    = btu_cfg[4:2];
  wire       auto_stuff   = btu_cfg[5];
  wire       crc_en       = btu_cfg[6];
  wire       crc_lsb      = btu_cfg[7];
  wire [3:0] crc_w_m1     = btu_cfg[11:8];
  wire       nrzi_inv     = btu_cfg[12];
  wire       tap_internal = btu_cfg[13];

  wire       ones_only    = btu_cfg2[0];
  wire       rx_pair      = btu_cfg2[1];
  wire       crc_tx_inv   = btu_cfg2[2];
  wire       both_edge    = btu_cfg2[3];
  wire [2:0] dpll_win     = btu_cfg2[6:4];
  wire       sync_en      = btu_cfg2[7];
  wire [3:0] flag_mask    = btu_cfg2[11:8];

  wire       ap_push_en   = shiftctrl[0];
  wire       ap_pull_en   = shiftctrl[1];
  wire [3:0] push_thr     = thr8(shiftctrl[4:2]);
  wire [3:0] pull_thr     = thr8(shiftctrl[7:5]);
  wire [1:0] wrap_cond    = shiftctrl[9:8];

  wire host_wr_crc_init = host_wr & (host_addr == `SMREG_CRC_INIT);
  wire host_tx_push     = host_wr & (host_addr == `SMREG_TX_FIFO) & ~tx_dma_own;

  always @(posedge clk) begin
    if (!rst_n) begin
      clkdiv    <= 12'd1;
      rs_en     <= 1'b0;
      rs_rising <= 1'b0;
      rs_off    <= 2'd0;
      wrap_bot  <= 6'd0;
      wrap_top  <= 6'h1F;
      tx_src    <= 2'd0;
      out_shr   <= 1'b0;
      in_shr    <= 1'b0;
      out_base  <= 4'd0;
      in_base   <= 4'd0;
      ss_pin    <= 4'd0;
      jmp_pin   <= 4'd0;
      btu_cfg   <= 14'd0;
      crc_poly  <= 16'd0;
      crc_init  <= 16'd0;
      crc_res   <= 16'd0;
      shiftctrl <= 10'd0;
      div_frac  <= 8'd0;
      rs_phase  <= 8'd0;
      btu_cfg2  <= 12'h100;
      sync_cfg  <= 16'd0;
    end else if (host_wr) begin
      case (host_addr)
        `SMREG_CLKDIV: begin
          clkdiv    <= host_wdata[11:0];
          rs_off    <= host_wdata[13:12];
          rs_rising <= host_wdata[14];
          rs_en     <= host_wdata[15];
        end
        `SMREG_EXECCTRL: begin
          wrap_bot <= host_wdata[5:0];
          wrap_top <= host_wdata[11:6];
          tx_src   <= host_wdata[13:12];
          out_shr  <= host_wdata[14];
          in_shr   <= host_wdata[15];
        end
        `SMREG_PINCTRL: begin
          out_base <= host_wdata[3:0];
          in_base  <= host_wdata[7:4];
          ss_pin   <= host_wdata[11:8];
          jmp_pin  <= host_wdata[15:12];
        end
        `SMREG_BTU_CFG:   btu_cfg   <= host_wdata[13:0];
        `SMREG_CRC_POLY:  crc_poly  <= host_wdata;
        `SMREG_CRC_INIT:  crc_init  <= host_wdata;
        `SMREG_CRC_RES:   crc_res   <= host_wdata;
        `SMREG_SHIFTCTRL: shiftctrl <= host_wdata[9:0];
        `SMREG_CLKFRAC: begin
          div_frac <= host_wdata[7:0];
          rs_phase <= host_wdata[15:8];
        end
        `SMREG_BTU_CFG2:  btu_cfg2  <= host_wdata[11:0];
        `SMREG_SYNC_CFG:  sync_cfg  <= host_wdata;
        default: ;
      endcase
    end
  end

  assign tx_src_o = tx_src;

  // ------------------------------------------------------------------ execution state
  reg [5:0]  pc;
  reg [7:0]  x_reg;
  reg [7:0]  y_reg;
  reg [7:0]  osr;
  reg [3:0]  osr_cnt;
  reg [7:0]  isr;
  reg [3:0]  isr_cnt;
  reg [7:0]  delay_cnt;
  reg [11:0] div_cnt;
  reg [11:0] div_lim_q;
  reg [7:0]  div_acc;
  reg        div_ext;
  reg [11:0] dp_exp_q;
  reg [11:0] dp_w_q;
  reg [11:0] dp_eff_q;
  reg [11:0] dp_lo_q;
  reg [11:0] dp_hi_q;
  reg        dp_wrap_q;
  reg        tick_q;
  reg        win_hit;
  reg        win_in_q;
  reg        dp_lock;     // DPLL locked: an edge was accepted since the last carrier loss
  reg        rs_lvl;      // resync pin level after the last accepted edge (pin 14)
  reg        irq_waiting;
  reg [15:0] pins_prev;
  reg        rs_prev;

  assign pc_o   = pc;
  assign tick_o = tick_q;

  // pc masking: bit 5 only exists in pair (wide) mode
  function [5:0] m6;
    input [5:0] mv;
    input       mw;
    begin
      m6 = {mw & mv[5], mv[4:0]};
    end
  endfunction

  // ------------------------------------------------------------------ BTU outputs
  wire        btu_tx_pin;
  wire        btu_tx_drive;
  wire        btu_tx_consume;
  wire        btu_rx_bit;
  wire        btu_rx_discard;
  wire [15:0] crc_val;
  wire        btu_crc_ok;
  wire        btu_flag_set;

  // ------------------------------------------------------------------ virtual input pins
  wire [7:0]  uio_eff  = (uio_oe_q & uio_out_q) | (~uio_oe_q & uio_sync);
  // Virtual pin 14 (tap_internal = 0, dpll_win != 0) is the DPLL edge level: the
  // decoded Manchester bit, 0 after a carrier loss.
  wire        dp_lvl   = (dpll_win != 3'd0) & rs_lvl;
  wire [15:0] pins     = tap_internal ? {btu_crc_ok, uo_q, uio_eff}
                                      : {btu_crc_ok, dp_lvl, 1'b0, gp_sync, uio_sync};
  wire [15:0] in_rot   = rotr16(pins, in_base);
  wire [15:0] prev_rot = rotr16(pins_prev, in_base);

  wire rs_pin  = in_rot[{2'b00, rs_off}];
  wire rs_edge = both_edge ? (rs_pin ^ rs_prev)
                           : (rs_rising ? (rs_pin & ~rs_prev) : (~rs_pin & rs_prev));

  // ------------------------------------------------------------------ clock divider / DPLL
  // The period limit is registered from the value clkdiv takes at this edge, so
  // div_lim_q always equals the combinational v1 limit max(clkdiv, 1) - 1.
  function [11:0] lim_of;
    input [11:0] cd;
    begin
      lim_of = (cd == 12'd0) ? 12'd0 : (cd - 12'd1);
    end
  endfunction

  wire [11:0] clkdiv_nx = (host_wr & (host_addr == `SMREG_CLKDIV)) ? host_wdata[11:0] : clkdiv;
  wire        div_wrap  = (div_cnt >= div_lim_q);
  wire [8:0]  frac_sum  = {1'b0, div_acc} + {1'b0, div_frac};

  // DPLL window [dp_lo_q, dp_hi_q] (wrapping modulo the period when dp_wrap_q):
  // centred on the expected edge count exp (the count just before rs_phase is
  // reloaded), half-width W = max(clkdiv,1) >> (8 - dpll_win). The bounds are
  // computed from the configuration flops in two register stages, so they take
  // effect two clocks after a CLKDIV / CLKFRAC / BTU_CFG2 write.
  wire        dp_on    = (dpll_win != 3'd0);
  wire [11:0] dp_eff   = (clkdiv == 12'd0) ? 12'd1 : clkdiv;
  // stage 1 (div_lim_q already equals max(clkdiv, 1) - 1)
  wire [11:0] dp_exp_nx = (rs_phase == 8'd0) ? div_lim_q : ({4'd0, rs_phase} - 12'd1);
  wire [11:0] dp_w_nx   = dp_eff >> (4'd8 - {1'b0, dpll_win});
  // stage 2
  wire [12:0] dp_lo_r  = {1'b0, dp_exp_q} - {1'b0, dp_w_q};
  wire [12:0] dp_hi_r  = {1'b0, dp_exp_q} + {1'b0, dp_w_q};
  wire        dp_lo_wr = dp_lo_r[12];
  wire        dp_hi_wr = (dp_hi_r > {1'b0, div_lim_q});
  wire [11:0] dp_lo_nx = dp_lo_wr ? (dp_lo_r[11:0] + dp_eff_q) : dp_lo_r[11:0];
  wire [11:0] dp_hi_m  = dp_hi_r[11:0] - dp_eff_q;
  wire [11:0] dp_hi_nx = dp_hi_wr ? dp_hi_m : dp_hi_r[11:0];
  wire        dp_ge_lo = (div_cnt >= dp_lo_q);
  wire        dp_le_hi = (div_cnt <= dp_hi_q);
  wire        dp_in    = dp_wrap_q ? (dp_ge_lo | dp_le_hi) : (dp_ge_lo & dp_le_hi);
  // An edge on a pin this engine is driving itself (half-duplex TX) never resyncs it.
  wire [3:0]  rs_abs    = in_base + {2'b00, rs_off};
  wire [15:0] rs_oe16   = {1'b0, sm_oe};
  wire        rs_own    = rs_oe16[rs_abs];
  // Windowed: at most one edge per window opening (the count reloaded by an accepted
  // edge, rs_phase = exp + 1, is itself inside the window). Unlocked (after a carrier
  // loss, or before the first edge): any edge is accepted, so the DPLL always acquires.
  wire        rs_accept = rs_en & rs_edge & ~rs_own &
                          (~dp_on | (dp_in & ~win_hit) | ~dp_lock);
  wire        dp_track = dp_on & rs_en & run;
  wire        carrier_loss = dp_track & win_in_q & ~dp_in & ~win_hit;

  // ------------------------------------------------------------------ exec enables
  wire        exec  = tick_q & (delay_cnt == 8'd0) & ~restart;

  // ------------------------------------------------------------------ FIFOs
  wire [7:0] tx_head;
  wire [3:0] tx_cnt;
  wire [3:0] rx_cnt;
  reg        push_en;
  reg  [7:0] push_data;
  reg        pull_own;

  pc_fifo #(.DEPTH(FIFO_DEPTH)) u_txf (
      .clk  (clk),
      .rst_n(rst_n),
      .clr  (restart),
      .push (tx_dma_own ? tx_dma_push : host_tx_push),
      .din  (tx_dma_own ? tx_dma_data : host_wdata[7:0]),
      .pop  (pull_own),
      .dout (tx_head),
      .empty(tx_empty),
      .full (tx_full),
      .count(tx_cnt)
  );

  pc_fifo #(.DEPTH(FIFO_DEPTH)) u_rxf (
      .clk  (clk),
      .rst_n(rst_n),
      .clr  (restart),
      .push (push_en),
      .din  (push_data),
      .pop  (rx_pop),
      .dout (rx_head),
      .empty(rx_empty),
      .full (rx_full),
      .count(rx_cnt)
  );

  // ------------------------------------------------------------------ instruction fields
  wire [2:0] op      = instr_i[15:13];
  wire [1:0] ss_mode = instr_i[12:11];
  wire [2:0] f_sel   = instr_i[7:5];   // IN src / OUT dst / MOV dst / SET dst
  wire       f_btu   = instr_i[4];
  wire [3:0] f_cnt   = instr_i[3:0];
  wire [4:0] f_imm   = instr_i[4:0];
  wire [3:0] n_cnt   = ((f_cnt == 4'd0) || f_cnt[3]) ? 4'd8 : f_cnt;

  wire is_in   = (op == `OP_IN);
  wire is_out  = (op == `OP_OUT);
  wire is_fifo = (op == `OP_FIFO);
  wire is_mov  = (op == `OP_MOV);
  wire is_irq  = (op == `OP_IRQ);

  // ---- OUT datapath
  wire       out_btu   = f_btu & (f_sel != `OUT_CRC_FEED);
  wire [1:0] btu_txm   = (f_cnt == `BTUOP_STUFF_FLUSH) ? 2'd1 :
                         (f_cnt == `BTUOP_CRC_BIT)     ? 2'd2 :
                         (f_cnt == `BTUOP_CRC_ALL)     ? 2'd3 : 2'd0;
  wire       out_subop = is_out & out_btu & (btu_txm != 2'd0);
  wire       out_one   = f_btu | (f_sel == `OUT_CRC_FEED) | (f_sel == `OUT_DIFF);
  wire [3:0] n_out     = out_one ? 4'd1 : n_cnt;
  wire [7:0] out_mask  = nmask(n_out);
  wire [7:0] out_bits  = out_shr ? (osr & out_mask) : ((osr >> (4'd8 - n_out)) & out_mask);
  wire [7:0] osr_shift = out_shr ? (osr >> n_out) : (osr << n_out);

  // ---- IN datapath
  reg  [7:0] in_src;
  always @* begin
    case (f_sel)
      `IN_PINS:   in_src = in_rot[7:0];
      `IN_X:      in_src = x_reg;
      `IN_Y:      in_src = y_reg;
      `IN_NULL:   in_src = 8'd0;
      `IN_ISR:    in_src = isr;
      `IN_OSR:    in_src = osr;
      `IN_CRC_LO: in_src = crc_val[7:0];
      default:    in_src = ts[7:0];
    endcase
  end

  // ---- background autopush / autopull (requests are pure flop functions)
  wire pull_src_empty;
  wire ap_push_req = ap_push_en & (isr_cnt >= push_thr);
  wire ap_pull_req = ap_pull_en & (osr_cnt >= pull_thr);
  wire ap_push     = ap_push_req & run & ~restart & ~rx_full;
  wire ap_pull     = ap_pull_req & run & ~restart & ~pull_src_empty;

  wire uses_isr = is_in | (is_fifo & ~instr_i[7]) | (is_irq & (instr_i[5:4] == `IRQM_STAMP)) |
                  (is_mov & ((f_sel == `MOVD_ISR) | (instr_i[2:0] == `MOVS_ISR)));
  // OSR readers wait for a pending autopull. OSR writers (PULL, MOV OSR from another
  // source) only yield to an autopull that can actually happen this clock, so an engine
  // whose OSR drained with an empty pull source can still reload it explicitly.
  wire osr_wr   = (is_fifo & instr_i[7]) |
                  (is_mov & (f_sel == `MOVD_OSR) & (instr_i[2:0] != `MOVS_OSR));
  wire osr_rd   = (is_out & ~out_subop) | (is_in & (f_sel == `IN_OSR)) |
                  (is_mov & (instr_i[2:0] == `MOVS_OSR));
  wire uses_osr = osr_rd | (osr_wr & ~pull_src_empty);
  wire ap_block = (ap_push_req & uses_isr) | (ap_pull_req & uses_osr);
  wire exec_go  = exec & ~ap_block;

  // ---- BTU hookup
  wire btu_tx_step  = exec_go & is_out & out_btu;
  wire btu_rx_step  = exec_go & is_in & f_btu;
  wire btu_crc_feed = exec_go & is_out & (f_sel == `OUT_CRC_FEED);
  wire btu_soft_rst = restart
                    | (exec_go & is_mov & (f_sel == `MOVD_CRC_RST))
                    | (exec_go & is_irq & (instr_i[5:4] == `IRQM_BTU_RST) & ~instr_i[0]);
  // IRQ CRC_RST (BTU_RST with index[0] = 1): reload only the CRC from CRC_INIT and keep
  // the line coder, stuffer and SYNC state (USB CRCs exclude the PID).
  wire btu_crc_load = host_wr_crc_init
                    | (exec_go & is_irq & (instr_i[5:4] == `IRQM_BTU_RST) & instr_i[0]);
  wire [15:0] crc_seed = host_wr_crc_init ? host_wdata : crc_init;

  generate
    if (ENABLE_BTU != 0) begin : g_btu
      bitstream_unit u_btu (
          .clk         (clk),
          .rst_n       (rst_n),
          .line_mode   (line_mode),
          .stuff_len   (stuff_len),
          .auto_stuff  (auto_stuff),
          .crc_en      (crc_en),
          .crc_lsb     (crc_lsb),
          .crc_w_m1    (crc_w_m1),
          .nrzi_inv    (nrzi_inv),
          .crc_poly    (crc_poly),
          .crc_res     (crc_res),
          .ones_only   (ones_only),
          .rx_pair     (rx_pair),
          .crc_tx_inv  (crc_tx_inv),
          .sync_en     (sync_en),
          .sync_cfg    (sync_cfg),
          .flag_mask   (flag_mask),
          .soft_rst    (btu_soft_rst),
          .crc_load    (btu_crc_load),
          .crc_seed    (crc_seed),
          .tx_step     (btu_tx_step),
          .tx_mode     (btu_txm),
          .tx_bit      (out_bits[0]),
          .tx_pin      (btu_tx_pin),
          .tx_drive    (btu_tx_drive),
          .tx_consume  (btu_tx_consume),
          .rx_step     (btu_rx_step),
          .rx_sample   (in_src[0]),
          .rx_sample2  (in_src[1]),
          .rx_bit      (btu_rx_bit),
          .rx_discard  (btu_rx_discard),
          .crc_feed    (btu_crc_feed),
          .crc_feed_bit(out_bits[0]),
          .carrier_loss(carrier_loss),
          .crc_val     (crc_val),
          .crc_ok      (btu_crc_ok),
          .flag_set    (btu_flag_set)
      );
    end else begin : g_no_btu
      assign btu_tx_pin     = out_bits[0];
      assign btu_tx_drive   = 1'b1;
      assign btu_tx_consume = 1'b1;
      assign btu_rx_bit     = in_src[0];
      assign btu_rx_discard = 1'b0;
      assign crc_val        = 16'd0;
      assign btu_crc_ok     = 1'b0;
      assign btu_flag_set   = 1'b0;
      wire _unused_no_btu = &{1'b0, line_mode, stuff_len, auto_stuff, crc_en, crc_lsb,
                              crc_w_m1, nrzi_inv, crc_poly, crc_seed, btu_tx_step,
                              btu_rx_step, btu_crc_feed, btu_soft_rst, btu_crc_load, crc_res, ones_only,
                              rx_pair, crc_tx_inv, sync_en, sync_cfg, flag_mask, btu_txm,
                              carrier_loss};
    end
  endgenerate

  wire [3:0] n_in    = f_btu ? 4'd1 : n_cnt;
  wire [7:0] in_bits = f_btu ? {7'd0, btu_rx_bit} : (in_src & nmask(n_in));
  wire [7:0] isr_in  = in_shr ? ((isr >> n_in) | (in_bits << (4'd8 - n_in)))
                              : ((isr << n_in) | in_bits);

  // ---- MOV source
  reg [7:0] mov_raw;
  reg [7:0] mov_val;
  always @* begin
    case (instr_i[2:0])
      `MOVS_PINS:   mov_raw = in_rot[7:0];
      `MOVS_X:      mov_raw = x_reg;
      `MOVS_Y:      mov_raw = y_reg;
      `MOVS_NULL:   mov_raw = 8'd0;
      `MOVS_STATUS: mov_raw = {4'd0, btu_flag, timeout_flag, rx_empty, tx_empty};
      `MOVS_ISR:    mov_raw = isr;
      `MOVS_OSR:    mov_raw = osr;
      default: begin
        case (instr_i[4:3])
          2'd0:    mov_raw = crc_val[7:0];
          2'd1:    mov_raw = ts[7:0];
          2'd2:    mov_raw = crc_val[15:8];
          default: mov_raw = ts[15:8];
        endcase
      end
    endcase
    if (instr_i[2:0] == `MOVS_CRC_TS) begin
      mov_val = mov_raw;
    end else begin
      case (instr_i[4:3])
        `MOVOP_INVERT: mov_val = ~mov_raw;
        `MOVOP_BITREV: mov_val = rev8(mov_raw);
        default:       mov_val = mov_raw;
      endcase
    end
  end

  // ---- linked pull request (independent of link_empty: no comb loop through the arbiter)
  wire pull_do = ~instr_i[6] | osr_cnt[3];
  // (a PULL only ever blocks on a pending autopull, so exec_go reduces to ~ap_pull_req here)
  assign link_req = (tx_src != 2'd0) &
                    ((exec & ~ap_pull_req & is_fifo & instr_i[7] & pull_do) | (ap_pull_req & run & ~restart));
  assign pull_src_empty = (tx_src == 2'd0) ? tx_empty : link_empty;
  wire [7:0] pull_src_data  = (tx_src == 2'd0) ? tx_head  : link_data;

  // ------------------------------------------------------------------ main decode / execute
  reg       stall;
  reg       sym_stall;   // OUT btu stalled on a stuffed bit / Manchester first half
  reg       jt;
  reg       pc_jump;
  reg [5:0] pc_jump_val;
  reg       x_we;
  reg [7:0] x_nv;
  reg       y_we;
  reg [7:0] y_nv;
  reg       isr_we;
  reg [7:0] isr_nv;
  reg [3:0] isr_cnt_nv;
  reg       osr_we;
  reg [7:0] osr_nv;
  reg [3:0] osr_cnt_nv;
  reg       pw_en;
  reg       pd_en;
  reg [7:0] pw_mask8;
  reg [7:0] pw_val8;
  reg [7:0] pd_val8;
  reg       irq_wait_set;
  reg       irq_wait_clr;
  reg       set_timeout;
  reg       clr_flags;
  reg       resync_cmd;
  reg [7:0] new_delay;
  reg       wcond;
  reg       e_now;
  reg       e_prev;
  reg       ob;
  reg       pair;
  reg       instr_push;
  reg       instr_pull_own;

  wire [7:0] flag_onehot = 8'd1 << instr_i[2:0];

  always @* begin
    stall          = 1'b0;
    sym_stall      = 1'b0;
    jt             = 1'b0;
    pc_jump        = 1'b0;
    pc_jump_val    = instr_i[5:0];
    x_we           = 1'b0;
    x_nv           = x_reg;
    y_we           = 1'b0;
    y_nv           = y_reg;
    isr_we         = 1'b0;
    isr_nv         = isr;
    isr_cnt_nv     = isr_cnt;
    osr_we         = 1'b0;
    osr_nv         = osr;
    osr_cnt_nv     = osr_cnt;
    pw_en          = 1'b0;
    pd_en          = 1'b0;
    pw_mask8       = 8'd0;
    pw_val8        = 8'd0;
    pd_val8        = 8'd0;
    instr_push     = 1'b0;
    push_data      = isr;
    instr_pull_own = 1'b0;
    flag_set       = 8'd0;
    flag_clr       = 8'd0;
    irq_wait_set   = 1'b0;
    irq_wait_clr   = 1'b0;
    set_timeout    = 1'b0;
    clr_flags      = 1'b0;
    resync_cmd     = 1'b0;
    new_delay      = {5'd0, instr_i[10:8]};
    wcond          = 1'b0;
    e_now          = 1'b0;
    e_prev         = 1'b0;
    ob             = 1'b0;
    pair           = 1'b0;

    if (exec_go) begin
      case (op)
        // ------------------------------------------------------------ JMP
        `OP_JMP: begin
          new_delay = {6'd0, instr_i[7:6]};
          case (instr_i[10:8])
            `JMP_ALWAYS:   jt = 1'b1;
            `JMP_NOT_X:    jt = (x_reg == 8'd0);
            `JMP_X_DEC: begin
              jt   = (x_reg != 8'd0);
              x_we = 1'b1;
              x_nv = x_reg - 8'd1;
            end
            `JMP_NOT_Y:    jt = (y_reg == 8'd0);
            `JMP_Y_DEC: begin
              jt   = (y_reg != 8'd0);
              y_we = 1'b1;
              y_nv = y_reg - 8'd1;
            end
            `JMP_PIN:      jt = pins[jmp_pin];
            `JMP_X_NE_Y:   jt = (x_reg != y_reg);
            default: begin
              jt        = timeout_flag | btu_flag;
              clr_flags = jt;
            end
          endcase
          pc_jump = jt;
        end

        // ------------------------------------------------------------ WAIT
        `OP_WAIT: begin
          case (instr_i[6:5])
            `WAIT_REL_PIN: wcond = (in_rot[instr_i[3:0]] == instr_i[7]);
            `WAIT_ABS_PIN: wcond = (pins[instr_i[3:0]] == instr_i[7]);
            `WAIT_IRQ:     wcond = (flags[instr_i[2:0]] == instr_i[7]);
            default: begin
              e_now  = in_rot[{1'b0, instr_i[2:0]}];
              e_prev = prev_rot[{1'b0, instr_i[2:0]}];
              wcond  = instr_i[7] ? (e_now & ~e_prev) : (~e_now & e_prev);
            end
          endcase
          if (wcond) begin
            if ((instr_i[6:5] == `WAIT_IRQ) && instr_i[7] && instr_i[3]) flag_clr = flag_onehot;
          end else if (instr_i[4]) begin
            if (y_reg == 8'd0) begin
              set_timeout = 1'b1;
            end else begin
              y_we  = 1'b1;
              y_nv  = y_reg - 8'd1;
              stall = 1'b1;
            end
          end else begin
            stall = 1'b1;
          end
        end

        // ------------------------------------------------------------ IN
        `OP_IN: begin
          if (!(f_btu && btu_rx_discard)) begin
            isr_we     = 1'b1;
            isr_nv     = isr_in;
            isr_cnt_nv = sat_add8(isr_cnt, n_in);
          end
        end

        // ------------------------------------------------------------ OUT
        `OP_OUT: begin
          if (out_btu) begin
            ob   = btu_tx_pin;
            pair = (f_sel == `OUT_DIFF) || ((line_mode == 2'd3) && (f_sel == `OUT_PINS));
            // pin-type destinations are driven on every driving BTU step
            // (incl. stuff / half-bit stalls); STUFF_FLUSH with nothing pending drives nothing
            if (btu_tx_drive) begin
              case (f_sel)
                `OUT_PINS, `OUT_DIFF: begin
                  pw_en    = 1'b1;
                  pw_mask8 = pair ? 8'h03 : 8'h01;
                  pw_val8  = {6'd0, ~ob, ob};
                end
                `OUT_PINDIRS: begin
                  pd_en    = 1'b1;
                  pw_mask8 = 8'h01;
                  pd_val8  = {7'd0, ob};
                end
                default: ;
              endcase
            end
            if (!btu_tx_consume) begin
              stall     = 1'b1;
              sym_stall = 1'b1;   // the symbol lasts delay + 1 ticks like a data bit
            end else begin
              if (btu_txm == 2'd0) begin
                osr_we     = 1'b1;
                osr_nv     = osr_shift;
                osr_cnt_nv = sat_add8(osr_cnt, n_out);
              end
              if (btu_tx_drive) begin
                case (f_sel)
                  `OUT_X: begin
                    x_we = 1'b1;
                    x_nv = {7'd0, ob};
                  end
                  `OUT_Y: begin
                    y_we = 1'b1;
                    y_nv = {7'd0, ob};
                  end
                  `OUT_PC: begin
                    pc_jump     = 1'b1;
                    pc_jump_val = {5'd0, ob};
                  end
                  default: ;
                endcase
              end
            end
          end else begin
            osr_we     = 1'b1;
            osr_nv     = osr_shift;
            osr_cnt_nv = sat_add8(osr_cnt, n_out);
            case (f_sel)
              `OUT_PINS: begin
                pw_en    = 1'b1;
                pw_mask8 = out_mask;
                pw_val8  = out_bits;
              end
              `OUT_PINDIRS: begin
                pd_en    = 1'b1;
                pw_mask8 = out_mask;
                pd_val8  = out_bits;
              end
              `OUT_X: begin
                x_we = 1'b1;
                x_nv = out_bits;
              end
              `OUT_Y: begin
                y_we = 1'b1;
                y_nv = out_bits;
              end
              `OUT_PC: begin
                pc_jump     = 1'b1;
                pc_jump_val = out_bits[5:0];
              end
              `OUT_DIFF: begin
                pw_en    = 1'b1;
                pw_mask8 = 8'h03;
                pw_val8  = {6'd0, ~out_bits[0], out_bits[0]};
              end
              default: ;  // NULL, CRC_FEED (CRC step is strobed via btu_crc_feed)
            endcase
          end
        end

        // ------------------------------------------------------------ FIFO
        `OP_FIFO: begin
          if (!instr_i[7]) begin
            // PUSH
            if (!instr_i[6] || isr_cnt[3]) begin
              if (rx_full) begin
                if (instr_i[5]) stall = 1'b1;
              end else begin
                instr_push = 1'b1;
                case (instr_i[4:0])
                  5'd1: push_data = ts[7:0];
                  5'd2: push_data = ts[15:8];
                  5'd3: push_data = crc_val[7:0];
                  5'd4: push_data = crc_val[15:8];
                  default: begin
                    push_data  = isr;
                    isr_we     = 1'b1;
                    isr_nv     = 8'd0;
                    isr_cnt_nv = 4'd0;
                  end
                endcase
              end
            end
          end else begin
            // PULL
            if (pull_do) begin
              if (pull_src_empty) begin
                if (instr_i[5]) stall = 1'b1;
              end else begin
                osr_we         = 1'b1;
                osr_nv         = pull_src_data;
                osr_cnt_nv     = 4'd0;
                instr_pull_own = (tx_src == 2'd0);
              end
            end
          end
        end

        // ------------------------------------------------------------ MOV
        `OP_MOV: begin
          case (f_sel)
            `MOVD_PINS: begin
              pw_en    = 1'b1;
              pw_mask8 = 8'hFF;
              pw_val8  = mov_val;
            end
            `MOVD_X: begin
              x_we = 1'b1;
              x_nv = mov_val;
            end
            `MOVD_Y: begin
              y_we = 1'b1;
              y_nv = mov_val;
            end
            `MOVD_PINDIRS: begin
              pd_en    = 1'b1;
              pw_mask8 = 8'hFF;
              pd_val8  = mov_val;
            end
            `MOVD_PC: begin
              pc_jump     = 1'b1;
              pc_jump_val = mov_val[5:0];
            end
            `MOVD_ISR: begin
              isr_we     = 1'b1;
              isr_nv     = mov_val;
              isr_cnt_nv = 4'd0;
            end
            `MOVD_OSR: begin
              osr_we     = 1'b1;
              osr_nv     = mov_val;
              osr_cnt_nv = 4'd0;
            end
            default: ;  // CRC_RST strobed via btu_soft_rst
          endcase
        end

        // ------------------------------------------------------------ IRQ
        `OP_IRQ: begin
          case (instr_i[5:4])
            `IRQM_FLAG: begin
              if (instr_i[7]) begin
                flag_clr = flag_onehot;
              end else if (instr_i[6]) begin
                if (!irq_waiting) begin
                  flag_set     = flag_onehot;
                  irq_wait_set = 1'b1;
                  stall        = 1'b1;
                end else if (flags[instr_i[2:0]]) begin
                  stall = 1'b1;
                end else begin
                  irq_wait_clr = 1'b1;
                end
              end else begin
                flag_set = flag_onehot;
              end
            end
            `IRQM_RESYNC: resync_cmd = 1'b1;
            `IRQM_STAMP: begin
              isr_we     = 1'b1;
              isr_nv     = instr_i[0] ? ts[15:8] : ts[7:0];
              isr_cnt_nv = 4'd8;
            end
            default: ;  // BTU_RST strobed via btu_soft_rst
          endcase
        end

        // ------------------------------------------------------------ SET
        default: begin
          case (f_sel)
            `SET_PINS: begin
              pw_en    = 1'b1;
              pw_mask8 = 8'h1F;
              pw_val8  = {3'd0, f_imm};
            end
            `SET_PINDIRS: begin
              pd_en    = 1'b1;
              pw_mask8 = 8'h1F;
              pd_val8  = {3'd0, f_imm};
            end
            `SET_X: begin
              x_we = 1'b1;
              x_nv = {3'd0, f_imm};
            end
            `SET_Y: begin
              y_we = 1'b1;
              y_nv = {3'd0, f_imm};
            end
            `SET_X_HI: begin
              x_we = 1'b1;
              x_nv = {f_imm[2:0], x_reg[4:0]};
            end
            `SET_Y_HI: begin
              y_we = 1'b1;
              y_nv = {f_imm[2:0], y_reg[4:0]};
            end
            `SET_SE0: begin
              pw_en    = 1'b1;
              pd_en    = 1'b1;
              pw_mask8 = 8'h03;
              pw_val8  = {6'd0, f_imm[1:0]};
              pd_val8  = 8'h03;
            end
            default: begin
              new_delay = ({3'd0, f_imm} + 8'd1) << 2;
            end
          endcase
        end
      endcase
    end
  end

  // FIFO ports: an autopush/autopull never coincides with the conflicting instruction
  always @* begin
    push_en  = instr_push | ap_push;
    pull_own = instr_pull_own | (ap_pull & (tx_src == 2'd0));
  end

  wire stall_all = stall | ap_block;
  wire complete  = exec & ~stall_all;

  // ------------------------------------------------------------------ pc sequencing
  wire [5:0] pc_inc    = wide ? (pc + 6'd1) : {1'b0, pc[4:0] + 5'd1};
  wire       at_top    = (pc == m6(wrap_top, wide));
  // wrap_cond 2 looks at the OSR as this instruction leaves it, so a one-instruction
  // OUT loop exits right after shifting out its last bit.
  wire [3:0] osr_cnt_after = (exec_go & osr_we) ? osr_cnt_nv : osr_cnt;
  wire       osr_empty = (osr_cnt_after >= pull_thr);
  wire       data_gone = (wrap_cond == 2'd2) & osr_empty & pull_src_empty;
  wire       wrap_exit = ((wrap_cond == 2'd1) & btu_flag) | data_gone;
  // wrap_cond 2 is a while loop: falling into wrap_bot with nothing left to shift skips
  // the loop body entirely (a zero-length USB packet goes straight to its CRC).
  wire [5:0] top_m     = m6(wrap_top, wide);
  wire [5:0] top_inc   = wide ? (top_m + 6'd1) : {1'b0, top_m[4:0] + 5'd1};
  wire       skip_loop = data_gone & ~at_top & (pc_inc == m6(wrap_bot, wide));
  wire [5:0] pc_nx     = pc_jump               ? m6(pc_jump_val, wide) :
                         skip_loop             ? top_inc               :
                         (at_top & ~wrap_exit) ? m6(wrap_bot, wide)    : pc_inc;

`ifdef PC_FPGA_IMEM
  // Synchronous block RAM samples the same low bits the PC will have
  // after this edge, including holds, restarts and branches.
  assign fetch_addr = !rst_n ? 5'd0 : restart ? wrap_bot[4:0] :
                      complete ? pc_nx[4:0] : pc[4:0];
`endif

  // ------------------------------------------------------------------ pin write + side-set
  wire [15:0] pmask16  = rotl16({8'd0, pw_mask8}, out_base);
  wire [15:0] pval16   = rotl16({8'd0, pw_val8}, out_base);
  wire [15:0] dval16   = rotl16({8'd0, pd_val8}, out_base);
  wire [15:0] out_cur  = {1'b0, sm_out};
  wire [15:0] oe_cur   = {1'b0, sm_oe};
  wire [15:0] out_w    = pw_en ? ((out_cur & ~pmask16) | (pval16 & pmask16)) : out_cur;
  wire [15:0] oe_w     = pd_en ? ((oe_cur & ~pmask16) | (dval16 & pmask16)) : oe_cur;
  wire        ss_apply = complete & (ss_mode != `SS_NONE);
  wire [15:0] ss_mask  = 16'd1 << ss_pin;
  wire        ss_bit   = (ss_mode == `SS_TOGGLE) ? ~out_cur[ss_pin] : (ss_mode == `SS_HIGH);
  wire [15:0] out_nx   = ss_apply ? ((out_w & ~ss_mask) | (ss_bit ? ss_mask : 16'd0)) : out_w;

  // ------------------------------------------------------------------ sequential state
  always @(posedge clk) begin
    if (!rst_n) begin
      pc          <= 6'd0;
      x_reg       <= 8'd0;
      y_reg       <= 8'd0;
      osr         <= 8'd0;
      osr_cnt     <= 4'd8;
      isr         <= 8'd0;
      isr_cnt     <= 4'd0;
      delay_cnt   <= 8'd0;
      irq_waiting <= 1'b0;
    end else if (restart) begin
      pc          <= m6(wrap_bot, wide);
      x_reg       <= 8'd0;
      y_reg       <= 8'd0;
      osr         <= 8'd0;
      osr_cnt     <= 4'd8;
      isr         <= 8'd0;
      isr_cnt     <= 4'd0;
      delay_cnt   <= 8'd0;
      irq_waiting <= 1'b0;
    end else begin
      if (exec_go) begin
        if (x_we) x_reg <= x_nv;
        if (y_we) y_reg <= y_nv;
        if (irq_wait_set) irq_waiting <= 1'b1;
        else if (irq_wait_clr) irq_waiting <= 1'b0;
      end
      if (ap_push) begin
        isr     <= 8'd0;
        isr_cnt <= 4'd0;
      end else if (exec_go & isr_we) begin
        isr     <= isr_nv;
        isr_cnt <= isr_cnt_nv;
      end
      if (ap_pull) begin
        osr     <= pull_src_data;
        osr_cnt <= 4'd0;
      end else if (exec_go & osr_we) begin
        osr     <= osr_nv;
        osr_cnt <= osr_cnt_nv;
      end
      if (complete) begin
        delay_cnt <= new_delay;
        pc        <= pc_nx;
      end else if (exec_go & sym_stall) begin
        delay_cnt <= new_delay;
      end else if (tick_q & ~exec) begin
        delay_cnt <= delay_cnt - 8'd1;   // tick & ~exec & ~restart => delay_cnt != 0
      end
    end
  end

  // ------------------------------------------------------------------ divider next state
  // A fractional carry (div_ext) stretches the following period by holding the
  // counter at its limit for one extra clock; that clock never ticks.
  reg [11:0] div_cnt_nx;
  reg [7:0]  div_acc_nx;
  reg        div_ext_nx;
  reg        div_zero_nx;   // div_cnt_nx == 0 and the clock is not a hold clock
  wire       div_zero = (div_cnt == 12'd0);
  always @* begin
    div_cnt_nx  = div_cnt;
    div_acc_nx  = div_acc;
    div_ext_nx  = div_ext;
    div_zero_nx = div_zero;
    if (restart | clkdiv_rst) begin
      div_cnt_nx  = 12'd0;
      div_acc_nx  = 8'd0;
      div_ext_nx  = 1'b0;
      div_zero_nx = 1'b1;
    end else if (run) begin
      if (resync_cmd) begin
        div_cnt_nx  = 12'd0;
        div_zero_nx = 1'b1;
      end else if (rs_accept) begin
        div_cnt_nx  = {4'd0, rs_phase};
        div_zero_nx = (rs_phase == 8'd0);
      end else if (div_wrap & div_ext) begin
        div_ext_nx  = 1'b0;
        div_zero_nx = 1'b0;   // hold clock: the counter stays put and does not tick
      end else if (div_wrap) begin
        div_cnt_nx  = 12'd0;
        div_acc_nx  = frac_sum[7:0];
        div_ext_nx  = frac_sum[8];
        div_zero_nx = 1'b1;
      end else begin
        div_cnt_nx  = div_cnt + 12'd1;
        div_zero_nx = 1'b0;   // div_cnt < div_lim_q <= 4094, so div_cnt + 1 != 0
      end
    end
  end

  // pins, flags, divider
  always @(posedge clk) begin
    if (!rst_n) begin
      sm_out       <= 15'd0;
      sm_oe        <= 15'd0;
      timeout_flag <= 1'b0;
      btu_flag     <= 1'b0;
      div_cnt      <= 12'd0;
      div_lim_q    <= 12'd0;
      div_acc      <= 8'd0;
      div_ext      <= 1'b0;
      dp_exp_q     <= 12'd0;
      dp_w_q       <= 12'd0;
      dp_eff_q     <= 12'd1;
      dp_lo_q      <= 12'd0;
      dp_hi_q      <= 12'd0;
      dp_wrap_q    <= 1'b0;
      tick_q       <= 1'b0;
      win_hit      <= 1'b0;
      win_in_q     <= 1'b0;
      dp_lock      <= 1'b0;
      rs_lvl       <= 1'b0;
      pins_prev    <= 16'd0;
      rs_prev      <= 1'b0;
    end else begin
      sm_out <= out_nx[14:0];
      sm_oe  <= restart ? 15'd0 : oe_w[14:0];

      if (restart)                                timeout_flag <= 1'b0;
      else if (set_timeout)                       timeout_flag <= 1'b1;
      else if (clr_flags | host_clr_timeout)      timeout_flag <= 1'b0;

      if (restart)                                btu_flag <= 1'b0;
      else if (btu_flag_set)                      btu_flag <= 1'b1;
      else if (clr_flags | host_clr_btu)          btu_flag <= 1'b0;

      div_cnt   <= div_cnt_nx;
      div_lim_q <= lim_of(clkdiv_nx);
      div_acc   <= div_acc_nx;
      div_ext   <= div_ext_nx;
      dp_exp_q  <= dp_exp_nx;
      dp_w_q    <= dp_w_nx;
      dp_eff_q  <= dp_eff;
      dp_lo_q   <= dp_lo_nx;
      dp_hi_q   <= dp_hi_nx;
      dp_wrap_q <= dp_lo_wr | dp_hi_wr;
      tick_q    <= run_nx & div_zero_nx;

      if (restart | clkdiv_rst) begin
        win_hit  <= 1'b0;
        win_in_q <= 1'b0;
      end else if (run) begin
        win_in_q <= dp_in;
        if (rs_accept)                    win_hit <= 1'b1;
        else if (win_in_q & ~dp_in)       win_hit <= 1'b0;
      end

      if (restart | clkdiv_rst) begin
        dp_lock <= 1'b0;
        rs_lvl  <= 1'b0;
      end else if (run & rs_accept) begin
        dp_lock <= 1'b1;
        rs_lvl  <= rs_pin;
      end else if (carrier_loss) begin
        dp_lock <= 1'b0;
        rs_lvl  <= 1'b0;
      end

      if (tick_q | ~run) pins_prev <= pins;
      rs_prev <= rs_pin;
    end
  end

  // ------------------------------------------------------------------ host read port
  always @* begin
    case (host_addr)
      `SMREG_CLKDIV:    host_rdata = {rs_en, rs_rising, rs_off, clkdiv};
      `SMREG_EXECCTRL:  host_rdata = {in_shr, out_shr, tx_src, wrap_top, wrap_bot};
      `SMREG_PINCTRL:   host_rdata = {jmp_pin, ss_pin, in_base, out_base};
      `SMREG_TX_FIFO:   host_rdata = {4'd0, tx_cnt, 4'd0, rx_cnt};
      `SMREG_RX_FIFO:   host_rdata = {7'd0, ~rx_empty, (rx_empty ? 8'd0 : rx_head)};
      `SMREG_PC_STATE:  host_rdata = {2'd0, pc, x_reg};
      `SMREG_BTU_CFG:   host_rdata = {2'd0, btu_cfg};
      `SMREG_CRC_POLY:  host_rdata = crc_poly;
      `SMREG_CRC_INIT:  host_rdata = crc_init;
      `SMREG_CRC_VAL:   host_rdata = crc_val;
      `SMREG_CRC_RES:   host_rdata = crc_res;
      `SMREG_SHIFTCTRL: host_rdata = {6'd0, shiftctrl};
      `SMREG_CLKFRAC:   host_rdata = {rs_phase, div_frac};
      `SMREG_BTU_CFG2:  host_rdata = {4'd0, btu_cfg2};
      `SMREG_SYNC_CFG:  host_rdata = sync_cfg;
      default:          host_rdata = 16'd0;
    endcase
  end

  wire _unused_engine = &{1'b0, out_nx[15], oe_w[15]};

endmodule

// ============================================================================
// Shift-register FIFO, 8-bit wide, DEPTH entries (2..15). Head is always mem[7:0].
// A push into a full FIFO is dropped unless a pop happens in the same cycle.
// The 4-bit count holds DEPTH = 8 without wrapping.
// ============================================================================
/* verilator lint_off DECLFILENAME */
module pc_fifo #(
    parameter DEPTH = 8
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       clr,
    input  wire       push,
    input  wire [7:0] din,
    input  wire       pop,
    output wire [7:0] dout,
    output wire       empty,
    output wire       full,
    output wire [3:0] count
);
/* verilator lint_on DECLFILENAME */

  localparam [3:0] DCNT = DEPTH[3:0];

  reg [8*DEPTH-1:0] mem;
  reg [3:0]         cnt;

  wire               do_pop  = pop & (cnt != 4'd0);
  wire               do_push = push & ((cnt != DCNT) | do_pop);
  wire [3:0]         wpos    = do_pop ? (cnt - 4'd1) : cnt;
  wire [8*DEPTH-1:0] shifted = do_pop ? {8'd0, mem[8*DEPTH-1:8]} : mem;

  reg [8*DEPTH-1:0] mem_nx;
  integer i;
  always @* begin
    mem_nx = shifted;
    for (i = 0; i < DEPTH; i = i + 1) begin
      if (do_push && (wpos == i[3:0])) mem_nx[8*i +: 8] = din;
    end
  end

  always @(posedge clk) begin
    if (!rst_n) begin
      mem <= {8*DEPTH{1'b0}};
      cnt <= 4'd0;
    end else if (clr) begin
      cnt <= 4'd0;
    end else begin
      mem <= mem_nx;
      cnt <= cnt + (do_push ? 4'd1 : 4'd0) - (do_pop ? 4'd1 : 4'd0);
    end
  end

  assign dout  = mem[7:0];
  assign empty = (cnt == 4'd0);
  assign full  = (cnt == DCNT);
  assign count = cnt;

endmodule

`default_nettype wire
