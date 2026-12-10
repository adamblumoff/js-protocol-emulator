/*
 * Copyright (c) 2026 Adam Blumoff
 * SPDX-License-Identifier: Apache-2.0
 *
 * Behavioural stand-in for the Gowin GW5A PLLA primitive, for simulation and
 * linting of fpga/tang25k only (synthesis uses the vendor cell). Same ports
 * as yosys' cells_xtra_gw5a.v PLLA. Icarus: CLKOUT0 is a free-running clock
 * of period 1000 / (FCLKIN * FBDIV * MDIV / (IDIV * ODIV0)) ns, LOCK rises
 * after LOCK_NS. Verilator (no timing): CLKOUT0 follows CLKIN, LOCK = 1.
 */

`default_nettype none
`timescale 1ns / 1ps

/* verilator lint_off DECLFILENAME */
/* verilator lint_off UNUSEDSIGNAL */
/* verilator lint_off UNUSEDPARAM */
module PLLA #(
    parameter FCLKIN         = "100.0",
    parameter IDIV_SEL       = 1,
    parameter FBDIV_SEL      = 1,
    parameter MDIV_SEL       = 8,
    parameter MDIV_FRAC_SEL  = 0,
    parameter ODIV0_SEL      = 8,
    parameter ODIV0_FRAC_SEL = 0,
    parameter CLKOUT0_EN     = "TRUE",
    parameter CLKOUT1_EN     = "FALSE",
    parameter CLKOUT2_EN     = "FALSE",
    parameter CLKOUT3_EN     = "FALSE",
    parameter CLKOUT4_EN     = "FALSE",
    parameter CLKOUT5_EN     = "FALSE",
    parameter CLKOUT6_EN     = "FALSE",
    parameter CLKFB_SEL      = "INTERNAL",
    parameter DYN_DPA_EN     = "FALSE",
    parameter RESET_I_EN     = "FALSE",
    parameter RESET_O_EN     = "FALSE",
    parameter SSC_EN         = "FALSE",
    parameter real FCLKIN_MHZ = 50.0,    // model only: numeric copy of FCLKIN
    parameter integer LOCK_NS = 1000     // model only
) (
    input  wire       CLKIN,
    input  wire       CLKFB,
    input  wire       RESET,
    input  wire       PLLPWD,
    input  wire       RESET_I,
    input  wire       RESET_O,
    input  wire [2:0] PSSEL,
    input  wire       PSDIR,
    input  wire       PSPULSE,
    input  wire       SSCPOL,
    input  wire       SSCON,
    input  wire [6:0] SSCMDSEL,
    input  wire [2:0] SSCMDSEL_FRAC,
    input  wire       MDCLK,
    input  wire [1:0] MDOPC,
    input  wire       MDAINC,
    input  wire [7:0] MDWDI,
    output wire [7:0] MDRDO,
    output wire       LOCK,
    output wire       CLKOUT0,
    output wire       CLKOUT1,
    output wire       CLKOUT2,
    output wire       CLKOUT3,
    output wire       CLKOUT4,
    output wire       CLKOUT5,
    output wire       CLKOUT6,
    output wire       CLKFBOUT
);
/* verilator lint_on UNUSEDPARAM */
/* verilator lint_on UNUSEDSIGNAL */
/* verilator lint_on DECLFILENAME */

  assign MDRDO    = 8'd0;
  assign CLKOUT1  = 1'b0;
  assign CLKOUT2  = 1'b0;
  assign CLKOUT3  = 1'b0;
  assign CLKOUT4  = 1'b0;
  assign CLKOUT5  = 1'b0;
  assign CLKOUT6  = 1'b0;
  assign CLKFBOUT = 1'b0;

`ifdef VERILATOR
  assign CLKOUT0 = CLKIN;
  assign LOCK    = 1'b1;
`else
  localparam real HALF_NS = 500.0 * IDIV_SEL * ODIV0_SEL / (FCLKIN_MHZ * FBDIV_SEL * MDIV_SEL);
  reg clk_r  = 1'b0;
  reg lock_r = 1'b0;
  always #(HALF_NS) clk_r = ~clk_r;
  initial #(LOCK_NS) lock_r = 1'b1;
  assign CLKOUT0 = clk_r;
  assign LOCK    = lock_r;
`endif

endmodule

`default_nettype wire
