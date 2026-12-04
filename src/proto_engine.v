/*
 * ProtoCore protocol engine: single-cycle PIO-style state machine.
 *
 * See spec/semantics.md for the binding cycle-level contract. Summary:
 *  - 12-bit clock divider; sm_tick when div_cnt == 0 (and run).
 *  - On a tick with delay_cnt != 0: count the delay down, nothing else.
 *  - On a tick with delay_cnt == 0 ("exec"): execute imem[pc]. A stalled
 *    instruction keeps pc, does not load delay and does not apply side-set.
 *    Side-set, delay load and pc update happen exactly once, on completion.
 *  - 4-entry 8-bit TX FIFO (host -> engine) and RX FIFO (engine -> host/peer).
 *  - Per-engine Bitstream Transform Unit (CRC / bit stuffing / line coding).
 *
 * Interpretations of points the spec leaves open (mirrored by the ISS):
 *  - IN/OUT count field: 0 or >= 8 means 8 bits.
 *  - IN/OUT with btu=1, OUT DIFF and OUT CRC_FEED always move exactly 1 bit.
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
 *    value. Virtual pin 15 is a sink.
 *  - JMP X_DEC / Y_DEC always decrement (PIO style), jump iff value was != 0.
 *  - WAIT EDGE compares the pin with its value at the previous engine tick.
 */

`default_nettype none
`timescale 1ns / 1ps
`include "isa_defs.vh"

module proto_engine #(
    parameter FIFO_DEPTH = 4,
    parameter ENABLE_BTU = 1
) (
    input  wire        clk,
    input  wire        rst_n,
    // global control
    input  wire        run,
    input  wire        restart,
    input  wire        clkdiv_rst,
    // instruction fetch (imem[pc_o], forced to 0 by the parent while !run)
    output wire [5:0]  pc_o,
    input  wire [15:0] instr_i,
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
    // shared IRQ flags
    input  wire [3:0]  irq_flags,
    output reg  [3:0]  irq_set,
    output reg  [3:0]  irq_clr,
    output reg         timeout_flag,
    output reg         btu_flag,
    input  wire        host_clr_timeout,
    input  wire        host_clr_btu,
    // host register port (host_wr already qualified for this engine)
    input  wire        host_wr,
    input  wire [3:0]  host_addr,
    input  wire [15:0] host_wdata,
    output reg  [15:0] host_rdata,
    // RX FIFO export (pop from host read or a linked peer)
    input  wire        rx_pop,
    output wire [7:0]  rx_head,
    output wire        rx_empty,
    output wire        rx_full,
    output wire        tx_empty,
    output wire        tx_full,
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

  wire [1:0] line_mode    = btu_cfg[1:0];
  wire [2:0] stuff_len    = btu_cfg[4:2];
  wire       auto_stuff   = btu_cfg[5];
  wire       crc_en       = btu_cfg[6];
  wire       crc_lsb      = btu_cfg[7];
  wire [3:0] crc_w_m1     = btu_cfg[11:8];
  wire       nrzi_inv     = btu_cfg[12];
  wire       tap_internal = btu_cfg[13];

  wire host_wr_crc_init = host_wr & (host_addr == `SMREG_CRC_INIT);
  wire host_wr_tx_fifo  = host_wr & (host_addr == `SMREG_TX_FIFO);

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
    end else if (host_wr) begin
      case (host_addr)
        `SMREG_CLKDIV: begin
          clkdiv    <= host_wdata[11:0];
          rs_off    <= host_wdata[13:12];
          rs_rising <= host_wdata[14];
          rs_en     <= host_wdata[15];
        end
        `SMREG_EXECCTRL: begin
          wrap_bot <= {1'b0, host_wdata[4:0]};
          wrap_top <= {1'b0, host_wdata[10:6]};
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
        `SMREG_BTU_CFG:  btu_cfg  <= host_wdata[13:0];
        `SMREG_CRC_POLY: crc_poly <= host_wdata;
        `SMREG_CRC_INIT: crc_init <= host_wdata;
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
  reg        irq_waiting;
  reg [15:0] pins_prev;
  reg        rs_prev;

  assign pc_o = pc;

  // ------------------------------------------------------------------ clock divider / tick
  wire [11:0] div_eff = (clkdiv == 12'd0) ? 12'd1 : clkdiv;
  wire        tick    = run & (div_cnt == 12'd0);
  wire        exec    = tick & (delay_cnt == 8'd0) & ~restart;

  // ------------------------------------------------------------------ virtual input pins
  wire [7:0]  uio_eff  = (uio_oe_q & uio_out_q) | (~uio_oe_q & uio_sync);
  wire [15:0] pins     = tap_internal ? {1'b0, uo_q, uio_eff} : {3'b000, gp_sync, uio_sync};
  wire [15:0] in_rot   = rotr16(pins, in_base);
  wire [15:0] prev_rot = rotr16(pins_prev, in_base);

  wire rs_pin  = in_rot[{2'b00, rs_off}];
  wire rs_edge = rs_rising ? (rs_pin & ~rs_prev) : (~rs_pin & rs_prev);

  // ------------------------------------------------------------------ FIFOs
  wire [7:0] tx_head;
  wire [2:0] tx_cnt;
  wire [2:0] rx_cnt;
  reg        push_en;
  reg  [7:0] push_data;
  reg        pull_own;

  pc_fifo #(.DEPTH(FIFO_DEPTH)) u_txf (
      .clk  (clk),
      .rst_n(rst_n),
      .clr  (restart),
      .push (host_wr_tx_fifo),
      .din  (host_wdata[7:0]),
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

  // ---- OUT datapath
  wire       out_one   = f_btu | (f_sel == `OUT_CRC_FEED) | (f_sel == `OUT_DIFF);
  wire [3:0] n_out     = out_one ? 4'd1 : n_cnt;
  wire [7:0] out_mask  = nmask(n_out);
  wire [7:0] out_bits  = out_shr ? (osr & out_mask) : ((osr >> (4'd8 - n_out)) & out_mask);
  wire [7:0] osr_shift = out_shr ? (osr >> n_out) : (osr << n_out);

  // ---- BTU outputs
  wire        btu_tx_pin;
  wire        btu_tx_consume;
  wire        btu_rx_bit;
  wire        btu_rx_discard;
  wire [15:0] crc_val;
  wire        btu_flag_set;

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

  // ---- BTU hookup
  wire btu_tx_step  = exec & is_out & f_btu & (f_sel != `OUT_CRC_FEED);
  wire btu_rx_step  = exec & is_in & f_btu;
  wire btu_crc_feed = exec & is_out & (f_sel == `OUT_CRC_FEED);
  wire btu_soft_rst = restart
                    | (exec & (op == `OP_MOV) & (f_sel == `MOVD_CRC_RST))
                    | (exec & (op == `OP_IRQ) & (instr_i[5:4] == `IRQM_BTU_RST));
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
          .soft_rst    (btu_soft_rst),
          .crc_load    (host_wr_crc_init),
          .crc_seed    (crc_seed),
          .tx_step     (btu_tx_step),
          .tx_bit      (out_bits[0]),
          .tx_pin      (btu_tx_pin),
          .tx_consume  (btu_tx_consume),
          .rx_step     (btu_rx_step),
          .rx_sample   (in_src[0]),
          .rx_bit      (btu_rx_bit),
          .rx_discard  (btu_rx_discard),
          .crc_feed    (btu_crc_feed),
          .crc_feed_bit(out_bits[0]),
          .crc_val     (crc_val),
          .flag_set    (btu_flag_set)
      );
    end else begin : g_no_btu
      assign btu_tx_pin     = out_bits[0];
      assign btu_tx_consume = 1'b1;
      assign btu_rx_bit     = in_src[0];
      assign btu_rx_discard = 1'b0;
      assign crc_val        = 16'd0;
      assign btu_flag_set   = 1'b0;
      wire _unused_no_btu = &{1'b0, line_mode, stuff_len, auto_stuff, crc_en, crc_lsb,
                              crc_w_m1, nrzi_inv, crc_poly, crc_seed, btu_tx_step,
                              btu_rx_step, btu_crc_feed, btu_soft_rst};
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
  assign link_req = exec & (op == `OP_FIFO) & instr_i[7] & pull_do & (tx_src != 2'd0);
  wire       pull_src_empty = (tx_src == 2'd0) ? tx_empty : link_empty;
  wire [7:0] pull_src_data  = (tx_src == 2'd0) ? tx_head  : link_data;

  // ------------------------------------------------------------------ main decode / execute
  reg       stall;
  reg       jt;
  reg       pc_jump;
  reg [4:0] pc_jump_val;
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

  wire [3:0] irq_onehot = 4'b0001 << instr_i[1:0];

  always @* begin
    stall        = 1'b0;
    jt           = 1'b0;
    pc_jump      = 1'b0;
    pc_jump_val  = instr_i[4:0];
    x_we         = 1'b0;
    x_nv         = x_reg;
    y_we         = 1'b0;
    y_nv         = y_reg;
    isr_we       = 1'b0;
    isr_nv       = isr;
    isr_cnt_nv   = isr_cnt;
    osr_we       = 1'b0;
    osr_nv       = osr;
    osr_cnt_nv   = osr_cnt;
    pw_en        = 1'b0;
    pd_en        = 1'b0;
    pw_mask8     = 8'd0;
    pw_val8      = 8'd0;
    pd_val8      = 8'd0;
    push_en      = 1'b0;
    push_data    = isr;
    pull_own     = 1'b0;
    irq_set      = 4'd0;
    irq_clr      = 4'd0;
    irq_wait_set = 1'b0;
    irq_wait_clr = 1'b0;
    set_timeout  = 1'b0;
    clr_flags    = 1'b0;
    resync_cmd   = 1'b0;
    new_delay    = {5'd0, instr_i[10:8]};
    wcond        = 1'b0;
    e_now        = 1'b0;
    e_prev       = 1'b0;
    ob           = 1'b0;
    pair         = 1'b0;

    if (exec) begin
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
            `JMP_NOT_OSRE: jt = ~osr_cnt[3];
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
            `WAIT_IRQ:     wcond = (irq_flags[instr_i[1:0]] == instr_i[7]);
            default: begin
              e_now  = in_rot[{1'b0, instr_i[2:0]}];
              e_prev = prev_rot[{1'b0, instr_i[2:0]}];
              wcond  = instr_i[7] ? (e_now & ~e_prev) : (~e_now & e_prev);
            end
          endcase
          if (wcond) begin
            if ((instr_i[6:5] == `WAIT_IRQ) && instr_i[7] && instr_i[3]) irq_clr = irq_onehot;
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
          if (f_btu && (f_sel != `OUT_CRC_FEED)) begin
            ob   = btu_tx_pin;
            pair = (f_sel == `OUT_DIFF) || ((line_mode == 2'd3) && (f_sel == `OUT_PINS));
            // pin-type destinations are driven on every BTU step (incl. stuff / half-bit stalls)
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
            if (!btu_tx_consume) begin
              stall = 1'b1;
            end else begin
              osr_we     = 1'b1;
              osr_nv     = osr_shift;
              osr_cnt_nv = sat_add8(osr_cnt, n_out);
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
                  pc_jump_val = {4'd0, ob};
                end
                default: ;
              endcase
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
                pc_jump_val = out_bits[4:0];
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
                push_en = 1'b1;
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
                osr_we     = 1'b1;
                osr_nv     = pull_src_data;
                osr_cnt_nv = 4'd0;
                pull_own   = (tx_src == 2'd0);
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
              pc_jump_val = mov_val[4:0];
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
                irq_clr = irq_onehot;
              end else if (instr_i[6]) begin
                if (!irq_waiting) begin
                  irq_set      = irq_onehot;
                  irq_wait_set = 1'b1;
                  stall        = 1'b1;
                end else if (irq_flags[instr_i[1:0]]) begin
                  stall = 1'b1;
                end else begin
                  irq_wait_clr = 1'b1;
                end
              end else begin
                irq_set = irq_onehot;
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

  // ------------------------------------------------------------------ pin write + side-set
  wire [15:0] pmask16  = rotl16({8'd0, pw_mask8}, out_base);
  wire [15:0] pval16   = rotl16({8'd0, pw_val8}, out_base);
  wire [15:0] dval16   = rotl16({8'd0, pd_val8}, out_base);
  wire [15:0] out_cur  = {1'b0, sm_out};
  wire [15:0] oe_cur   = {1'b0, sm_oe};
  wire [15:0] out_w    = pw_en ? ((out_cur & ~pmask16) | (pval16 & pmask16)) : out_cur;
  wire [15:0] oe_w     = pd_en ? ((oe_cur & ~pmask16) | (dval16 & pmask16)) : oe_cur;
  wire        ss_apply = exec & ~stall & (ss_mode != `SS_NONE);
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
      pc          <= wrap_bot;
      x_reg       <= 8'd0;
      y_reg       <= 8'd0;
      osr         <= 8'd0;
      osr_cnt     <= 4'd8;
      isr         <= 8'd0;
      isr_cnt     <= 4'd0;
      delay_cnt   <= 8'd0;
      irq_waiting <= 1'b0;
    end else if (exec) begin
      if (x_we) x_reg <= x_nv;
      if (y_we) y_reg <= y_nv;
      if (isr_we) begin
        isr     <= isr_nv;
        isr_cnt <= isr_cnt_nv;
      end
      if (osr_we) begin
        osr     <= osr_nv;
        osr_cnt <= osr_cnt_nv;
      end
      if (irq_wait_set) irq_waiting <= 1'b1;
      else if (irq_wait_clr) irq_waiting <= 1'b0;
      if (!stall) begin
        delay_cnt <= new_delay;
        if (pc_jump)              pc <= {1'b0, pc_jump_val[4:0]};
        else if (pc == wrap_top)  pc <= wrap_bot;
        else                      pc <= {1'b0, pc[4:0] + 5'd1};
      end
    end else if (tick) begin
      delay_cnt <= delay_cnt - 8'd1;   // tick & ~exec & ~restart => delay_cnt != 0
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
      pins_prev    <= 16'd0;
      rs_prev      <= 1'b0;
    end else begin
      sm_out <= out_nx[14:0];
      sm_oe  <= oe_w[14:0];

      if (restart)                                timeout_flag <= 1'b0;
      else if (set_timeout)                       timeout_flag <= 1'b1;
      else if (clr_flags | host_clr_timeout)      timeout_flag <= 1'b0;

      if (restart)                                btu_flag <= 1'b0;
      else if (btu_flag_set)                      btu_flag <= 1'b1;
      else if (clr_flags | host_clr_btu)          btu_flag <= 1'b0;

      if (restart | clkdiv_rst)                   div_cnt <= 12'd0;
      else if (run) begin
        if ((rs_en & rs_edge) | resync_cmd)       div_cnt <= 12'd0;
        else if (div_cnt >= (div_eff - 12'd1))    div_cnt <= 12'd0;
        else                                      div_cnt <= div_cnt + 12'd1;
      end

      if (tick | ~run) pins_prev <= pins;
      rs_prev <= rs_pin;
    end
  end

  // ------------------------------------------------------------------ host read port
  always @* begin
    case (host_addr)
      `SMREG_CLKDIV:   host_rdata = {rs_en, rs_rising, rs_off, clkdiv};
      `SMREG_EXECCTRL: host_rdata = {in_shr, out_shr, tx_src, wrap_top, wrap_bot};
      `SMREG_PINCTRL:  host_rdata = {jmp_pin, ss_pin, in_base, out_base};
      `SMREG_TX_FIFO:  host_rdata = {5'd0, tx_cnt, 5'd0, rx_cnt};
      `SMREG_RX_FIFO:  host_rdata = {7'd0, ~rx_empty, (rx_empty ? 8'd0 : rx_head)};
      `SMREG_PC_STATE: host_rdata = {2'd0, pc, x_reg};
      `SMREG_BTU_CFG:  host_rdata = {2'd0, btu_cfg};
      `SMREG_CRC_POLY: host_rdata = crc_poly;
      `SMREG_CRC_INIT: host_rdata = crc_init;
      `SMREG_CRC_VAL:  host_rdata = crc_val;
      default:         host_rdata = 16'd0;
    endcase
  end

  wire _unused_engine = &{1'b0, out_nx[15], oe_w[15]};

endmodule

// ============================================================================
// Shift-register FIFO, 8-bit wide, DEPTH entries (2..7). Head is always mem[7:0].
// A push into a full FIFO is dropped unless a pop happens in the same cycle.
// ============================================================================
/* verilator lint_off DECLFILENAME */
module pc_fifo #(
    parameter DEPTH = 4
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
    output wire [2:0] count
);
/* verilator lint_on DECLFILENAME */

  localparam [2:0] DCNT = DEPTH[2:0];

  reg [8*DEPTH-1:0] mem;
  reg [2:0]         cnt;

  wire             do_pop   = pop & (cnt != 3'd0);
  wire             do_push  = push & ((cnt != DCNT) | do_pop);
  wire [2:0]       wpos     = do_pop ? (cnt - 3'd1) : cnt;
  wire [8*DEPTH-1:0] shifted = do_pop ? {8'd0, mem[8*DEPTH-1:8]} : mem;

  reg [8*DEPTH-1:0] mem_nx;
  integer i;
  always @* begin
    mem_nx = shifted;
    for (i = 0; i < DEPTH; i = i + 1) begin
      if (do_push && (wpos == i[2:0])) mem_nx[8*i +: 8] = din;
    end
  end

  always @(posedge clk) begin
    if (!rst_n) begin
      mem <= {8*DEPTH{1'b0}};
      cnt <= 3'd0;
    end else if (clr) begin
      cnt <= 3'd0;
    end else begin
      mem <= mem_nx;
      cnt <= cnt + (do_push ? 3'd1 : 3'd0) - (do_pop ? 3'd1 : 3'd0);
    end
  end

  assign dout  = mem[7:0];
  assign empty = (cnt == 3'd0);
  assign full  = (cnt == DCNT);
  assign count = cnt;

endmodule

`default_nettype wire
