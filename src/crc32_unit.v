/*
 * ProtoCore CRC-32 stream unit (registers 0x5C..0x62).
 *
 * Byte-parallel programmable 32-bit CRC: the selected stream's byte
 * strobe is registered (in_q / in_v), then 8 unrolled shift/XOR stages update
 * the registered CRC. A byte fed in cycle t is reflected in crc at t+2, and
 * `busy` is high during t+1.
 *
 *  - reflect = 1: LSB-first (IEEE 802.3: POLY = 0xEDB88320, RES = 0xDEBB20E3).
 *  - reflect = 0: MSB-first (POLY in normal form, e.g. 0x04C11DB7).
 *  - init (DMA start, MRX sync or host CTRL[6]) loads 0xFFFFFFFF if init_ones else 0.
 *  - match = (crc == RES): residue check over data + received FCS.
 *  - fcs = crc ^ (xorout_ones ? ~0 : 0) arranged in transmit byte order in
 *    fcs[7:0], fcs[15:8], ...: LSB byte first when reflect = 1, MSB byte first
 *    when reflect = 0.
 */

`default_nettype none
`timescale 1ns / 1ps

module crc32_unit (
    input  wire        clk,
    input  wire        rst_n,
    // host registers
    input  wire        wr_ctrl,
    input  wire        wr_poly_lo,
    input  wire        wr_poly_hi,
    input  wire        wr_res_lo,
    input  wire        wr_res_hi,
    input  wire [15:0] wdata,
    output wire [15:0] ctrl_rd,
    output wire [31:0] poly,
    output wire [31:0] res,
    output wire [31:0] val,
    // configuration taps
    output wire [1:0]  src,          // 0 off, 1 DMA-A, 2 DMA-B, 3 MRX
    output wire        append_fcs,
    // stream
    input  wire        dma_init,     // attached DMA started
    input  wire        feed,
    input  wire [7:0]  feed_byte,
    output wire        busy,
    output wire        match,
    output wire [31:0] fcs
);

  reg [5:0]  ctrl;    // [1:0] src, [2] reflect, [3] init_ones, [4] xorout_ones, [5] append_fcs
  reg [31:0] poly_r;
  reg [31:0] res_r;
  reg [31:0] crc;
  reg [7:0]  in_q;
  reg        in_v;

  wire reflect     = ctrl[2];
  wire init_ones   = ctrl[3];
  wire xorout_ones = ctrl[4];

  function [31:0] step8;
    input [31:0] c;
    input [7:0]  d;
    input [31:0] p;
    input        r;
    integer      b;
    reg   [31:0] t;
    reg          fb;
    begin
      t = c;
      for (b = 0; b < 8; b = b + 1) begin
        if (r) begin
          fb = t[0] ^ d[b];
          t  = {1'b0, t[31:1]} ^ (fb ? p : 32'd0);
        end else begin
          fb = t[31] ^ d[7-b];
          t  = {t[30:0], 1'b0} ^ (fb ? p : 32'd0);
        end
      end
      step8 = t;
    end
  endfunction

  wire do_init = dma_init | (wr_ctrl & wdata[6]);

  always @(posedge clk) begin
    if (!rst_n) begin
      ctrl   <= 6'b011100;
      poly_r <= 32'hEDB88320;
      res_r  <= 32'hDEBB20E3;
      crc    <= 32'hFFFFFFFF;
      in_q   <= 8'd0;
      in_v   <= 1'b0;
    end else begin
      if (wr_ctrl)    ctrl          <= wdata[5:0];
      if (wr_poly_lo) poly_r[15:0]  <= wdata;
      if (wr_poly_hi) poly_r[31:16] <= wdata;
      if (wr_res_lo)  res_r[15:0]   <= wdata;
      if (wr_res_hi)  res_r[31:16]  <= wdata;
      in_v <= feed & ~do_init;
      if (feed) in_q <= feed_byte;
      if (do_init)   crc <= init_ones ? 32'hFFFFFFFF : 32'd0;
      else if (in_v) crc <= step8(crc, in_q, poly_r, reflect);
    end
  end

  wire [31:0] x = crc ^ (xorout_ones ? 32'hFFFFFFFF : 32'd0);

  assign ctrl_rd    = {10'd0, ctrl};
  assign poly       = poly_r;
  assign res        = res_r;
  assign val        = crc;
  assign src        = ctrl[1:0];
  assign append_fcs = ctrl[5];
  assign busy       = in_v;
  assign match      = (crc == res_r);
  assign fcs        = reflect ? x : {x[7:0], x[15:8], x[23:16], x[31:24]};

endmodule

`default_nettype wire
