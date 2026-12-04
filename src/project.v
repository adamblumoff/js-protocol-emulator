/*
 * Copyright (c) 2026 Adam Blumoff
 * SPDX-License-Identifier: Apache-2.0
 *
 * Tiny Tapeout wrapper for ProtoCore, a 4-engine programmable protocol emulator.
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

  protocore_top #(
      .NUM_ENGINES(4),
      .IMEM_DEPTH (`PC_IMEM_DEPTH),
      .FIFO_DEPTH (4),
      .ENABLE_BTU (1)
  ) u_top (
      .clk    (clk),
      .rst_n  (rst_n),
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe)
  );

  wire _unused = &{ena, 1'b0};

endmodule

`default_nettype wire
