/*
 * ProtoCore Bitstream Transform Unit (BTU) v2, one per engine.
 *
 *  - Programmable 1..16-bit LFSR/CRC (MSB-first or reflected/LSB-first) with a
 *    hardware residue comparator (crc_ok, virtual input pin 15).
 *  - TX run-length counter with automatic bit stuffing (stalls the engine for
 *    the stuffed bit) and RX run-length counter with destuffing + stuff-error
 *    detection. ones_only switches both to USB rules (count runs of 1s only,
 *    stuffed bit is always 0).
 *  - Line coder: 00 NRZ, 01 NRZI, 10 Manchester (2 half-bits, phase 0 stalls),
 *    11 differential raw (pair driving is done by the engine).
 *  - TX sub-ops (tx_mode): DATA (v1 bit), STUFF_FLUSH (emit a pending stuffed
 *    bit, else complete without driving), CRC_BIT (shift the frozen CRC out,
 *    optionally inverted, through stuffer + coder without re-stepping it).
 *  - RX pair sampling (rx_pair): both samples low = SE0. SE0 samples freeze the
 *    CRC, stuff counters, NRZI history and sync shifter and never flag a stuff
 *    error; two consecutive SE0 samples raise the SE0/EOP event. (rx_discard
 *    stays a pure flop function, so an SE0 sample at a stuff position is
 *    discarded like any other.)
 *  - 8-bit SYNC matcher over received data bits (LSB-first, like the ISR).
 *  - btu_flag sources selected by flag_mask: [0] stuff/code error (v1),
 *    [1] SE0/EOP, [2] sync match, [3] carrier loss (from the engine DPLL).
 *
 * All step inputs are one-cycle strobes from the engine (already gated by the
 * engine's execute enable). The engine consumes tx_pin / tx_drive / tx_consume
 * / rx_bit / rx_discard combinationally in the same cycle it asserts the step.
 */

`default_nettype none
`timescale 1ns / 1ps
`include "isa_defs.vh"

module bitstream_unit (
    input  wire        clk,
    input  wire        rst_n,
    // configuration (BTU_CFG / CRC_POLY / CRC_RES / BTU_CFG2 / SYNC_CFG)
    input  wire [1:0]  line_mode,
    input  wire [2:0]  stuff_len,
    input  wire        auto_stuff,
    input  wire        crc_en,
    input  wire        crc_lsb,
    input  wire [3:0]  crc_w_m1,
    input  wire        nrzi_inv,
    input  wire [15:0] crc_poly,
    input  wire [15:0] crc_res,
    input  wire        ones_only,
    input  wire        rx_pair,
    input  wire        crc_tx_inv,
    input  wire        sync_en,
    input  wire [15:0] sync_cfg,     // {mask[7:0], pattern[7:0]}
    input  wire [3:0]  flag_mask,
    // control
    input  wire        soft_rst,     // reload CRC from crc_seed, clear coder + stuffer state
    input  wire        crc_load,     // reload CRC from crc_seed only (host CRC_INIT write)
    input  wire [15:0] crc_seed,
    // TX path (OUT ... btu)
    input  wire        tx_step,
    input  wire [1:0]  tx_mode,      // 0 DATA, 1 STUFF_FLUSH, 2 CRC_BIT, 3 CRC_ALL
    input  wire        tx_bit,
    output wire        tx_pin,
    output wire        tx_drive,     // 1 = the pin destination is driven with tx_pin
    output wire        tx_consume,   // 1 = sub-op complete (OSR/PC may advance)
    // RX path (IN ... btu)
    input  wire        rx_step,
    input  wire        rx_sample,
    input  wire        rx_sample2,   // in_base + 1 (rx_pair)
    output wire        rx_bit,
    output wire        rx_discard,   // 1 = this sample is a stuffed bit (not shifted into ISR)
    // direct CRC feed (OUT CRC_FEED)
    input  wire        crc_feed,
    input  wire        crc_feed_bit,
    // DPLL carrier-loss event (engine clock divider)
    input  wire        carrier_loss,
    // status
    output wire [15:0] crc_val,
    output wire        crc_ok,
    output wire        flag_set
);

  localparam [1:0] LM_NRZI  = 2'd1;
  localparam [1:0] LM_MANCH = 2'd2;
  localparam [1:0] TXM_FLUSH = 2'd1;
  localparam [1:0] TXM_CRC   = 2'd2;
  localparam [1:0] TXM_CRCA  = 2'd3;

  reg [15:0] crc_reg;
  reg [2:0]  tx_run;
  reg        tx_last;
  reg        nrzi_tx;
  reg        manch_ph;
  reg [2:0]  rx_run;
  reg        rx_last;
  reg        nrzi_rx_prev;
  reg        se0_prev;
  reg [6:0]  sync_sr;    // last 7 data bits (newest in [6])
  reg        crc_ok_q;   // registered residue match of crc_reg (one clock behind it)
  reg [4:0]  crc_cnt;    // CRC_ALL: CRC bits already shifted out

  // ---------------------------------------------------------------- CRC
  wire [15:0] crc_mask  = 16'hFFFF >> (4'd15 - crc_w_m1);
  wire [15:0] poly_m    = crc_poly & crc_mask;
  wire        crc_top   = crc_reg[crc_w_m1];
  wire        crc_out   = crc_lsb ? crc_reg[0] : crc_top;
  wire [15:0] crc_shift = crc_lsb ? (crc_reg >> 1) : ((crc_reg << 1) & crc_mask);


  // ---------------------------------------------------------------- TX
  wire       stuff_on   = (stuff_len != 3'd0) & auto_stuff;
  wire       is_manch   = (line_mode == LM_MANCH);
  wire       is_nrzi    = (line_mode == LM_NRZI);
  wire       is_flush   = (tx_mode == TXM_FLUSH);
  wire       is_crca    = (tx_mode == TXM_CRCA);
  wire       is_crcb    = (tx_mode == TXM_CRC) | is_crca;   // CRC register shifted out
  wire       tx_stuff   = stuff_on & (tx_run == stuff_len);
  wire       stuff_bit  = ones_only ? 1'b0 : ~tx_last;
  wire       dbit       = is_crcb ? (crc_out ^ crc_tx_inv) : tx_bit;
  wire       cbit       = tx_stuff ? stuff_bit : dbit;
  wire       tx_commit  = ~is_manch | manch_ph;   // Manchester phase 0 only emits a half-bit
  wire       nrzi_tx_nx = nrzi_tx ^ (nrzi_inv ? cbit : ~cbit);
  wire       flush_idle = is_flush & ~tx_stuff;   // nothing pending: complete, drive nothing

  wire [2:0] tx_run_inc  = (tx_run == 3'd7) ? 3'd7 : (tx_run + 3'd1);
  wire [2:0] tx_run_data = ones_only ? (dbit ? tx_run_inc : 3'd0)
                                     : ((dbit == tx_last) ? tx_run_inc : 3'd1);

  // CRC_ALL: one instruction shifts out all crc_w_m1 + 1 CRC bits (stuffing as needed) and
  // completes after the last one, or after the stuffed bit that last bit leaves pending.
  wire       crca_done  = (crc_cnt > {1'b0, crc_w_m1});
  wire       crca_last  = (crc_cnt == {1'b0, crc_w_m1});
  wire       stuff_next = stuff_on & (tx_run_data == stuff_len);
  wire       crca_cons  = tx_stuff ? crca_done : (crca_done | (crca_last & ~stuff_next));

  assign tx_pin     = is_nrzi ? nrzi_tx_nx : ((is_manch & manch_ph) ? ~cbit : cbit);
  assign tx_drive   = ~flush_idle;
  assign tx_consume = flush_idle | (tx_commit & (is_crca ? crca_cons : (is_flush | ~tx_stuff)));
  wire       tx_emit     = tx_step & ~flush_idle & tx_commit;   // a full bit leaves the coder
  wire       tx_data_cm  = tx_emit & ~tx_stuff & ~is_flush;     // a data/CRC bit was emitted
  wire       tx_stuff_cm = tx_emit & tx_stuff;

  // ---------------------------------------------------------------- RX
  wire       se0         = rx_pair & ~rx_sample & ~rx_sample2;
  wire       rx_same     = (rx_sample == nrzi_rx_prev);
  assign rx_bit     = is_nrzi ? (nrzi_inv ? ~rx_same : rx_same) : rx_sample;
  assign rx_discard = stuff_on & (rx_run == stuff_len);   // flop-only, as in v1

  wire [2:0] rx_run_inc  = (rx_run == 3'd7) ? 3'd7 : (rx_run + 3'd1);
  wire [2:0] rx_run_data = ones_only ? (rx_bit ? rx_run_inc : 3'd0)
                                     : ((rx_bit == rx_last) ? rx_run_inc : 3'd1);
  wire [2:0] rx_run_stuf = (ones_only & ~rx_bit) ? 3'd0 : 3'd1;
  wire       rx_live     = rx_step & ~se0;
  wire       rx_data_cm  = rx_live & ~rx_discard;

  // ---------------------------------------------------------------- CRC step
  wire        crc_step  = crc_feed | (crc_en & ((tx_data_cm & ~is_crcb) | rx_data_cm));
  wire        crc_in    = crc_feed ? crc_feed_bit : (tx_step ? dbit : rx_bit);
  wire        crc_fb    = crc_out ^ crc_in;
  wire [15:0] crc_next  = crc_shift ^ (crc_fb ? poly_m : 16'd0);
  wire        crc_shout = tx_data_cm & is_crcb;

  // ---------------------------------------------------------------- events
  wire [7:0] sync_nx   = {rx_bit, sync_sr};
  wire       sync_hit  = sync_en & rx_data_cm & (((sync_nx ^ sync_cfg[7:0]) & sync_cfg[15:8]) == 8'd0);
  wire       se0_evt   = rx_step & se0 & se0_prev;
  wire       err_evt   = tx_stuff_cm
                       | (tx_data_cm & ~auto_stuff & (stuff_len != 3'd0) & (tx_run_data == stuff_len))
                       | (rx_live & rx_discard & (rx_bit == rx_last));

  // crc_ok is registered (no comparator in front of the engine's pin muxes), so
  // it reflects crc_reg as of the previous clock.
  wire [15:0] crc_d = (soft_rst | crc_load) ? (crc_seed & crc_mask) :
                      crc_step              ? crc_next :
                      crc_shout             ? crc_shift : crc_reg;

  assign crc_val  = crc_reg;
  assign crc_ok   = crc_ok_q;
  assign flag_set = |(flag_mask & {carrier_loss, sync_hit, se0_evt, err_evt});

  always @(posedge clk) begin
    if (!rst_n) begin
      crc_reg      <= 16'd0;
      tx_run       <= 3'd0;
      tx_last      <= 1'b0;
      nrzi_tx      <= 1'b0;
      manch_ph     <= 1'b0;
      rx_run       <= 3'd0;
      rx_last      <= 1'b0;
      nrzi_rx_prev <= 1'b0;
      se0_prev     <= 1'b0;
      sync_sr      <= 7'd0;
      crc_ok_q     <= 1'b0;
      crc_cnt      <= 5'd0;
    end else begin
      if (soft_rst | crc_load)
        crc_cnt <= 5'd0;
      else if (tx_emit & is_crca)
        crc_cnt <= crca_cons ? 5'd0 : (tx_stuff ? crc_cnt : crc_cnt + 5'd1);
      if (soft_rst) begin
        tx_run       <= 3'd0;
        tx_last      <= 1'b0;
        nrzi_tx      <= 1'b0;
        manch_ph     <= 1'b0;
        rx_run       <= 3'd0;
        rx_last      <= 1'b0;
        nrzi_rx_prev <= 1'b0;
        se0_prev     <= 1'b0;
        sync_sr      <= 7'd0;
      end else begin
        if (tx_step & ~flush_idle) begin
          if (is_manch & ~manch_ph) begin
            manch_ph <= 1'b1;
          end else begin
            manch_ph <= 1'b0;
            if (is_nrzi) nrzi_tx <= nrzi_tx_nx;
            if (tx_stuff) begin
              tx_run  <= ones_only ? 3'd0 : 3'd1;
              tx_last <= stuff_bit;
            end else begin
              tx_run  <= tx_run_data;
              tx_last <= dbit;
            end
          end
        end
        if (rx_step) se0_prev <= se0;
        if (rx_live) begin
          if (is_nrzi) nrzi_rx_prev <= rx_sample;
          rx_run  <= rx_discard ? rx_run_stuf : rx_run_data;
          rx_last <= rx_bit;
        end
        if (rx_data_cm) sync_sr <= sync_nx[7:1];
      end

      crc_reg  <= crc_d;
      crc_ok_q <= crc_en & (((crc_reg ^ crc_res) & crc_mask) == 16'd0);
    end
  end

endmodule

`default_nettype wire
