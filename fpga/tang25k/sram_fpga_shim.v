/*
 * Copyright (c) 2026 Adam Blumoff
 * SPDX-License-Identifier: Apache-2.0
 *
 * FPGA stand-in for the IHP RM_IHPSG13_1P_256x16_c2_bm_bist SRAM macro
 * (Tang Primer 25K target only; the ASIC uses the hard macro via src/sram_bb.v).
 *
 * Same module name and port list as src/sram_bb.v, so src/project.v is used
 * unchanged. Single port, synchronous, 256 x 16, bit-masked writes, matching
 * the macro's behaviour for every access src/sram_port.v can issue:
 *
 *   posedge A_CLK, A_MEN = 1:
 *     A_WEN = 1             mem[A_ADDR] <= (mem & ~A_BM) | (A_DIN & A_BM);
 *                           A_DOUT holds
 *     A_WEN = 0, A_REN = 1  A_DOUT <= mem[A_ADDR]
 *   otherwise               mem and A_DOUT hold
 *
 * The macro's write-through case (A_WEN = A_REN = 1 updates A_DOUT with the
 * merged word) is not modelled: sram_port drives a_wen = go & we and
 * a_ren = go & ~we, so the two are never high together, and the GW5A BSRAM
 * has no read-before-write mode to build it from.
 *
 * Memory and A_DOUT start at zero (FPGA power-up state); the macro powers up
 * with unknown contents, and sram_port never samples A_DOUT before a read.
 * Each of the 16 bit lanes is its own 256 x 1 array with its own write enable
 * (A_BM[i]), which is how yosys maps a per-bit mask onto Gowin BSRAM. A_DLY
 * and the BIST port are ignored (the wrapper ties them off).
 */

`default_nettype none
`timescale 1ns / 1ps

/* verilator lint_off DECLFILENAME */
/* verilator lint_off UNUSEDSIGNAL */
module RM_IHPSG13_1P_256x16_c2_bm_bist (
    input  wire        A_CLK,
    input  wire        A_MEN,
    input  wire        A_WEN,
    input  wire        A_REN,
    input  wire [7:0]  A_ADDR,
    input  wire [15:0] A_DIN,
    input  wire        A_DLY,
    output reg  [15:0] A_DOUT,
    input  wire [15:0] A_BM,
    input  wire        A_BIST_CLK,
    input  wire        A_BIST_EN,
    input  wire        A_BIST_MEN,
    input  wire        A_BIST_WEN,
    input  wire        A_BIST_REN,
    input  wire [7:0]  A_BIST_ADDR,
    input  wire [15:0] A_BIST_DIN,
    input  wire [15:0] A_BIST_BM
);
/* verilator lint_on UNUSEDSIGNAL */
/* verilator lint_on DECLFILENAME */

  wire wr = A_MEN & A_WEN;
  wire rd = A_MEN & ~A_WEN & A_REN;

  initial A_DOUT = 16'd0;

  genvar i;
  generate
    for (i = 0; i < 16; i = i + 1) begin : g_lane
      reg mem [0:255];
      integer n;
      initial for (n = 0; n < 256; n = n + 1) mem[n] = 1'b0;
      always @(posedge A_CLK) begin
        if (wr && A_BM[i]) mem[A_ADDR] <= A_DIN[i];
        if (rd) A_DOUT[i] <= mem[A_ADDR];
      end
    end
  endgenerate

endmodule

`default_nettype wire
