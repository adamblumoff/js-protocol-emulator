/*
 * ProtoCore Bitstream Transform Unit (BTU), one per engine.
 *
 *  - Programmable 1..16-bit LFSR/CRC (MSB-first or reflected/LSB-first).
 *  - TX run-length counter with automatic bit stuffing (stalls the engine for
 *    the stuffed bit) and RX run-length counter with destuffing + stuff-error
 *    detection.
 *  - Line coder: 00 NRZ, 01 NRZI, 10 Manchester (2 half-bits, phase 0 stalls),
 *    11 differential raw (pair driving is done by the engine).
 *
 * All step inputs are one-cycle strobes from the engine (already gated by the
 * engine's execute enable). The engine consumes tx_pin / tx_consume / rx_bit /
 * rx_discard combinationally in the same cycle it asserts the step.
 */

`default_nettype none
`timescale 1ns / 1ps
`include "isa_defs.vh"

module bitstream_unit (
    input  wire        clk,
    input  wire        rst_n,
    // configuration (BTU_CFG / CRC_POLY)
    input  wire [1:0]  line_mode,
    input  wire [2:0]  stuff_len,
    input  wire        auto_stuff,
    input  wire        crc_en,
    input  wire        crc_lsb,
    input  wire [3:0]  crc_w_m1,
    input  wire        nrzi_inv,
    input  wire [15:0] crc_poly,
    // control
    input  wire        soft_rst,    // reload CRC from crc_seed, clear coder + stuffer state
    input  wire        crc_load,    // reload CRC from crc_seed only (host CRC_INIT write)
    input  wire [15:0] crc_seed,
    // TX path (OUT ... btu)
    input  wire        tx_step,
    input  wire        tx_bit,
    output wire        tx_pin,
    output wire        tx_consume,  // 1 = data bit consumed (OSR/PC may advance)
    // RX path (IN ... btu)
    input  wire        rx_step,
    input  wire        rx_sample,
    output wire        rx_bit,
    output wire        rx_discard,  // 1 = this sample is a stuffed bit (not shifted into ISR)
    // direct CRC feed (OUT CRC_FEED)
    input  wire        crc_feed,
    input  wire        crc_feed_bit,
    // status
    output wire [15:0] crc_val,
    output wire        flag_set
);

  localparam [1:0] LM_NRZI  = 2'd1;
  localparam [1:0] LM_MANCH = 2'd2;

  reg [15:0] crc_reg;
  reg [2:0]  tx_run;
  reg        tx_last;
  reg        nrzi_tx;
  reg        manch_ph;
  reg [2:0]  rx_run;
  reg        rx_last;
  reg        nrzi_rx_prev;

  // ---------------------------------------------------------------- CRC
  wire [15:0] crc_mask  = 16'hFFFF >> (4'd15 - crc_w_m1);
  wire [15:0] poly_m    = crc_poly & crc_mask;
  wire        crc_top   = crc_reg[crc_w_m1];

  // ---------------------------------------------------------------- TX
  wire       stuff_on   = (stuff_len != 3'd0) & auto_stuff;
  wire       is_manch   = (line_mode == LM_MANCH);
  wire       is_nrzi    = (line_mode == LM_NRZI);
  wire       tx_stuff   = stuff_on & (tx_run == stuff_len);
  wire       cbit       = tx_stuff ? ~tx_last : tx_bit;
  wire       tx_commit  = ~is_manch | manch_ph;   // Manchester phase 0 only emits a half-bit
  wire       nrzi_tx_nx = nrzi_tx ^ (nrzi_inv ? cbit : ~cbit);

  assign tx_pin     = is_nrzi ? nrzi_tx_nx : ((is_manch & manch_ph) ? ~cbit : cbit);
  assign tx_consume = tx_commit & ~tx_stuff;

  wire [2:0] tx_run_inc  = (tx_run == 3'd7) ? 3'd7 : (tx_run + 3'd1);
  wire [2:0] tx_run_data = (tx_bit == tx_last) ? tx_run_inc : 3'd1;
  wire       tx_data_cm  = tx_step & tx_commit & ~tx_stuff;
  wire       tx_stuff_cm = tx_step & tx_commit & tx_stuff;

  // ---------------------------------------------------------------- RX
  wire       rx_same     = (rx_sample == nrzi_rx_prev);
  assign rx_bit     = is_nrzi ? (nrzi_inv ? ~rx_same : rx_same) : rx_sample;
  assign rx_discard = stuff_on & (rx_run == stuff_len);

  wire [2:0] rx_run_inc  = (rx_run == 3'd7) ? 3'd7 : (rx_run + 3'd1);
  wire [2:0] rx_run_data = (rx_bit == rx_last) ? rx_run_inc : 3'd1;
  wire       rx_data_cm  = rx_step & ~rx_discard;

  // ---------------------------------------------------------------- CRC step
  wire        crc_step  = crc_feed | (crc_en & (tx_data_cm | rx_data_cm));
  wire        crc_in    = crc_feed ? crc_feed_bit : (tx_step ? tx_bit : rx_bit);
  wire        crc_fb    = (crc_lsb ? crc_reg[0] : crc_top) ^ crc_in;
  wire [15:0] crc_shift = crc_lsb ? (crc_reg >> 1) : ((crc_reg << 1) & crc_mask);
  wire [15:0] crc_next  = crc_shift ^ (crc_fb ? poly_m : 16'd0);

  assign crc_val  = crc_reg;
  assign flag_set = tx_stuff_cm
                  | (tx_data_cm & ~auto_stuff & (stuff_len != 3'd0) & (tx_run_data == stuff_len))
                  | (rx_step & rx_discard & (rx_bit == rx_last));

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
    end else begin
      if (soft_rst) begin
        tx_run       <= 3'd0;
        tx_last      <= 1'b0;
        nrzi_tx      <= 1'b0;
        manch_ph     <= 1'b0;
        rx_run       <= 3'd0;
        rx_last      <= 1'b0;
        nrzi_rx_prev <= 1'b0;
      end else begin
        if (tx_step) begin
          if (is_manch & ~manch_ph) begin
            manch_ph <= 1'b1;
          end else begin
            manch_ph <= 1'b0;
            if (is_nrzi) nrzi_tx <= nrzi_tx_nx;
            if (tx_stuff) begin
              tx_run  <= 3'd1;
              tx_last <= ~tx_last;
            end else begin
              tx_run  <= tx_run_data;
              tx_last <= tx_bit;
            end
          end
        end
        if (rx_step) begin
          if (is_nrzi) nrzi_rx_prev <= rx_sample;
          rx_run  <= rx_discard ? 3'd1 : rx_run_data;
          rx_last <= rx_bit;
        end
      end

      if (soft_rst | crc_load) crc_reg <= crc_seed & crc_mask;
      else if (crc_step)       crc_reg <= crc_next;
    end
  end

endmodule

`default_nettype wire
