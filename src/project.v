/*
 * Copyright (c) 2026 Adam Blumoff
 * SPDX-License-Identifier: Apache-2.0
 *
 * Tiny Tapeout wrapper for ProtoCore v2, a 4-engine programmable protocol
 * emulator with two hardened IHP SRAM banks.
 *
 * The two RM_IHPSG13_1P_256x16_c2_bm_bist macros are instantiated here, at
 * the top of the hierarchy, so their instance names are exactly "sram0" and
 * "sram1" after flattening; MACROS and PDN_MACRO_CONNECTIONS in
 * src/config.json refer to those names. Every macro input is driven by a
 * flip-flop inside protocore_top (sram_port), A_DLY is tied high as the macro
 * datasheet requires, and the BIST port is tied off.
 */

`default_nettype none
`include "isa_defs.vh"
`timescale 1ns / 1ps

/* verilator lint_off DECLFILENAME */
module tt_um_adamblumoff_protocore (
    input  wire [7:0] ui_in,    // [0] HOST_CS_N, [1] HOST_SCK, [2] HOST_MOSI, [7:3] GP_IN[4:0]
    output wire [7:0] uo_out,   // [0] HOST_MISO, [7:1] GP_OUT[6:0]
    input  wire [7:0] uio_in,   // protocol pads (input path)
    output wire [7:0] uio_out,  // protocol pads (output path)
    output wire [7:0] uio_oe,   // protocol pads (enable path, 1 = drive)
    input  wire       ena,      // always 1 when the design is powered, so we ignore it
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);
/* verilator lint_on DECLFILENAME */

  wire        s0_men, s0_wen, s0_ren;
  wire [7:0]  s0_addr;
  wire [15:0] s0_din, s0_bm, s0_dout;
  wire        s1_men, s1_wen, s1_ren;
  wire [7:0]  s1_addr;
  wire [15:0] s1_din, s1_bm, s1_dout;

  protocore_top #(
      .NUM_ENGINES(4),
      .BANK_DEPTH (`PC_IMEM_DEPTH),
      .FIFO_DEPTH (`PC_FIFO_DEPTH),
      .ENABLE_BTU (1)
  ) u_top (
      .clk    (clk),
      .rst_n  (rst_n),
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .s0_men (s0_men),
      .s0_wen (s0_wen),
      .s0_ren (s0_ren),
      .s0_addr(s0_addr),
      .s0_din (s0_din),
      .s0_bm  (s0_bm),
      .s0_dout(s0_dout),
      .s1_men (s1_men),
      .s1_wen (s1_wen),
      .s1_ren (s1_ren),
      .s1_addr(s1_addr),
      .s1_din (s1_din),
      .s1_bm  (s1_bm),
      .s1_dout(s1_dout)
  );

  // Bank 0: packets / DMA descriptors (host mailbox + DMA-A + DMA-B slots).
  RM_IHPSG13_1P_256x16_c2_bm_bist sram0 (
      .A_CLK      (clk),
      .A_MEN      (s0_men),
      .A_WEN      (s0_wen),
      .A_REN      (s0_ren),
      .A_ADDR     (s0_addr),
      .A_DIN      (s0_din),
      .A_DLY      (1'b1),               // must be tied high (see the macro datasheet)
      .A_DOUT     (s0_dout),
      .A_BM       (s0_bm),
      .A_BIST_CLK (1'b0),
      .A_BIST_EN  (1'b0),
      .A_BIST_MEN (1'b0),
      .A_BIST_WEN (1'b0),
      .A_BIST_REN (1'b0),
      .A_BIST_ADDR(8'd0),
      .A_BIST_DIN (16'd0),
      .A_BIST_BM  (16'd0)
  );

  // Bank 1: logic analyzer capture (host mailbox while the analyzer is disarmed).
  RM_IHPSG13_1P_256x16_c2_bm_bist sram1 (
      .A_CLK      (clk),
      .A_MEN      (s1_men),
      .A_WEN      (s1_wen),
      .A_REN      (s1_ren),
      .A_ADDR     (s1_addr),
      .A_DIN      (s1_din),
      .A_DLY      (1'b1),
      .A_DOUT     (s1_dout),
      .A_BM       (s1_bm),
      .A_BIST_CLK (1'b0),
      .A_BIST_EN  (1'b0),
      .A_BIST_MEN (1'b0),
      .A_BIST_WEN (1'b0),
      .A_BIST_REN (1'b0),
      .A_BIST_ADDR(8'd0),
      .A_BIST_DIN (16'd0),
      .A_BIST_BM  (16'd0)
  );

  wire _unused = &{ena, 1'b0};

endmodule

`default_nettype wire
