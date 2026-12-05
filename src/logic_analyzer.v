/*
 * ProtoCore RLE logic analyzer (registers 0x68..0x6C), capturing into SRAM
 * bank 1 (256 x 16-bit ring). While armed it owns bank 1 exclusively and can
 * write one word per clock, so capture is lossless.
 *
 * Sampling: one sample per tick. TICK_SRC = 0: every PRESC + 1 clocks;
 * TICK_SRC = 1: the registered engine tick of engine TICK_SM.
 * Sample value s = (SRC_SEL ? {irq_flags, uio_eff[3:0]} : uio_eff) & CAP_MASK.
 *
 * Word format (written to wptr, wptr increments mod 256):
 *   VAL: 0 vvvvvvvv ddddddd   value s, d = ticks since the previous VAL word
 *                             (the first word after ARM has d = 0)
 *   EXT: 1 nnnnnnnnnnnnnnn    n * 128 ticks that precede the next VAL word
 * Elapsed ticks e (22 bits) at a value change: if e >= 128, EXT(e >> 7) then
 * VAL(s, e & 127), else VAL(s, e). After 0x7FFF * 128 ticks without a change
 * an EXT 0x7FFF word is written and e restarts from 0, so long idle periods
 * are never lost. A 2-entry skid buffer holds the words; it drains one word
 * per clock (an overflow, impossible at one write per clock, is sticky).
 *
 * Trigger (evaluated every sample while armed and not yet triggered):
 * TRIG_MODE 0 immediate (at ARM), 1 ((s & mask) == value), 2 flags[TRIG_FLAG],
 * 3 pattern or flag. After the trigger, POST more words are written
 * (POST = 0 means 256); then the analyzer disarms, sets DONE and pulses
 * done_pulse (event flag LA_DONE). The trigger word index is (wptr - POST).
 */

`default_nettype none
`timescale 1ns / 1ps

module logic_analyzer (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        en,
    // host registers
    input  wire        wr_ctrl,
    input  wire        wr_presc,
    input  wire        wr_trig,
    input  wire        wr_post,
    input  wire [15:0] wdata,
    output wire [15:0] ctrl_rd,
    output wire [15:0] presc_rd,
    output wire [15:0] trig_rd,
    output wire [15:0] post_rd,
    output wire [15:0] status_rd,
    // sources
    input  wire [3:0]  ticks,
    input  wire [7:0]  uio_eff,
    input  wire [3:0]  irq_flags,
    input  wire [7:0]  flags,
    // bank 1 write port
    output wire        armed_o,
    output wire        wreq,
    output wire [7:0]  waddr,
    output wire [15:0] wword,
    output wire        done_pulse
);

  reg [8:0]  cfg;      // [0] -, [1] src_sel, [2] tick_src, [4:3] tick_sm, [6:5] trig_mode, [9:7] trig_flag -> stored as cfg[8:0] = ctrl[9:1]
  reg [15:0] presc;
  reg [15:0] trig;
  reg [15:0] post;

  reg        armed;
  reg        triggered;
  reg        done;
  reg        wrapped;
  reg        ovf;
  reg [7:0]  wptr;
  reg [8:0]  post_cnt;
  reg [15:0] p_cnt;
  reg        first;
  reg [21:0] e_cnt;
  reg [7:0]  last;
  reg [15:0] sk0;
  reg [15:0] sk1;
  reg [1:0]  sk_n;

  wire       src_sel   = cfg[0];
  wire       tick_src  = cfg[1];
  wire [1:0] tick_sm   = cfg[3:2];
  wire [1:0] trig_mode = cfg[5:4];
  wire [2:0] trig_flag = cfg[8:6];
  wire [8:0] post_n    = (post[7:0] == 8'd0) ? 9'd256 : {1'b0, post[7:0]};

  wire cmd_arm  = wr_ctrl & wdata[0] & en;
  wire cmd_stop = (wr_ctrl & wdata[15]) | ~en;

  // ---------------------------------------------------------------- sampling
  wire       p_hit  = (p_cnt == presc);
  wire       tick   = armed & (tick_src ? ticks[tick_sm] : p_hit);
  wire [7:0] s      = (src_sel ? {irq_flags, uio_eff[3:0]} : uio_eff) & post[15:8];
  wire [21:0] e_nx  = e_cnt + 22'd1;
  wire       change = first | (s != last);
  wire       e_big  = (e_nx[21:7] != 15'd0);
  wire       e_sat  = (e_nx == {15'h7FFF, 7'd0});

  // words produced this tick (0, 1 or 2), in order w_a then w_b
  wire [15:0] w_val = {1'b0, s, (first ? 7'd0 : e_nx[6:0])};
  wire [15:0] w_ext = {1'b1, e_nx[21:7]};
  reg  [1:0]  n_new;
  reg  [15:0] w_a;
  reg  [15:0] w_b;
  always @* begin
    n_new = 2'd0;
    w_a   = w_val;
    w_b   = w_val;
    if (tick) begin
      if (change) begin
        if (!first && e_big) begin
          n_new = 2'd2;
          w_a   = w_ext;
        end else begin
          n_new = 2'd1;
        end
      end else if (e_sat) begin
        n_new = 2'd1;
        w_a   = w_ext;
      end
    end
  end

  // ---------------------------------------------------------------- trigger
  wire pat_hit  = ((s & trig[15:8]) == (trig[7:0] & trig[15:8]));
  wire flag_hit = flags[trig_flag];
  reg  trig_now;
  always @* begin
    case (trig_mode)
      2'd0:    trig_now = 1'b1;
      2'd1:    trig_now = pat_hit;
      2'd2:    trig_now = flag_hit;
      default: trig_now = pat_hit | flag_hit;
    endcase
  end

  // ---------------------------------------------------------------- skid buffer + write
  wire        wr_go   = armed & ~cmd_stop & (sk_n != 2'd0);
  wire        last_wr = wr_go & triggered & (post_cnt + 9'd1 == post_n);
  wire [1:0]  sk_left = sk_n - (wr_go ? 2'd1 : 2'd0);
  wire [2:0]  sk_tot  = {1'b0, sk_left} + {1'b0, n_new};

  assign wreq       = wr_go;
  assign waddr      = wptr;
  assign wword      = sk0;
  assign armed_o    = armed;
  assign done_pulse = last_wr;

  always @(posedge clk) begin
    if (!rst_n) begin
      cfg       <= 9'd0;
      presc     <= 16'd0;
      trig      <= 16'd0;
      post      <= 16'hFF00;
      armed     <= 1'b0;
      triggered <= 1'b0;
      done      <= 1'b0;
      wrapped   <= 1'b0;
      ovf       <= 1'b0;
      wptr      <= 8'd0;
      post_cnt  <= 9'd0;
      p_cnt     <= 16'd0;
      first     <= 1'b0;
      e_cnt     <= 22'd0;
      last      <= 8'd0;
      sk0       <= 16'd0;
      sk1       <= 16'd0;
      sk_n      <= 2'd0;
    end else begin
      if (wr_ctrl & ~armed) cfg <= wdata[9:1];
      if (wr_presc & ~armed) presc <= wdata;
      if (wr_trig & ~armed)  trig  <= wdata;
      if (wr_post & ~armed)  post  <= wdata;

      if (cmd_stop) begin
        armed <= 1'b0;
        sk_n  <= 2'd0;
      end else if (cmd_arm & ~armed) begin
        armed     <= 1'b1;
        triggered <= (wdata[6:5] == 2'd0);
        done      <= 1'b0;
        wrapped   <= 1'b0;
        ovf       <= 1'b0;
        wptr      <= 8'd0;
        post_cnt  <= 9'd0;
        p_cnt     <= 16'd0;
        first     <= 1'b1;
        e_cnt     <= 22'd0;
        sk_n      <= 2'd0;
      end else if (armed) begin
        p_cnt <= p_hit ? 16'd0 : (p_cnt + 16'd1);
        if (tick) begin
          first <= 1'b0;
          if (change) begin
            last  <= s;
            e_cnt <= 22'd0;
          end else if (e_sat) begin
            e_cnt <= 22'd0;
          end else begin
            e_cnt <= e_nx;
          end
          if (!triggered && trig_now) triggered <= 1'b1;
        end

        // skid buffer: pop head (written this clock), then append new words
        if (sk_tot > 3'd2) ovf <= 1'b1;
        case ({wr_go, n_new})
          {1'b0, 2'd1}: begin
            if (sk_n == 2'd0) sk0 <= w_a;
            else              sk1 <= w_a;
          end
          {1'b0, 2'd2}: begin
            if (sk_n == 2'd0) begin
              sk0 <= w_a;
              sk1 <= w_b;
            end else begin
              sk1 <= w_a;
            end
          end
          {1'b1, 2'd0}: sk0 <= sk1;
          {1'b1, 2'd1}: begin
            if (sk_n == 2'd1) begin
              sk0 <= w_a;
            end else begin
              sk0 <= sk1;
              sk1 <= w_a;
            end
          end
          {1'b1, 2'd2}: begin
            if (sk_n == 2'd1) begin
              sk0 <= w_a;
              sk1 <= w_b;
            end else begin
              sk0 <= sk1;
              sk1 <= w_a;
            end
          end
          default: ;
        endcase
        sk_n <= (sk_tot > 3'd2) ? 2'd2 : sk_tot[1:0];

        if (wr_go) begin
          wptr <= wptr + 8'd1;
          if (wptr == 8'hFF) wrapped <= 1'b1;
          if (triggered) post_cnt <= post_cnt + 9'd1;
        end
        if (last_wr) begin
          armed <= 1'b0;
          done  <= 1'b1;
          sk_n  <= 2'd0;
        end
      end
    end
  end

  assign ctrl_rd   = {6'd0, cfg, armed};
  assign presc_rd  = presc;
  assign trig_rd   = trig;
  assign post_rd   = post;
  assign status_rd = {armed, triggered, done, wrapped, ovf, 3'd0, wptr};

endmodule

`default_nettype wire
