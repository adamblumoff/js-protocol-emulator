/*
 * ProtoCore SRAM port: boundary flip-flops for one IHP
 * RM_IHPSG13_1P_256x16_c2_bm_bist macro instance.
 *
 *  - Every macro input (A_MEN, A_WEN, A_REN, A_ADDR, A_DIN, A_BM) comes
 *    straight from a flip-flop in this module; A_DLY and the BIST pins are tied
 *    in the wrapper (src/project.v), where the macro is instantiated.
 *  - `en` (SYS_CFG.sram_en) gates every request, so with en = 0 the macro sees
 *    A_MEN = 0 forever and never returns data.
 *  - Read pipeline (request in cycle t):
 *      t   : req/we/addr/wdata/bm/tag presented (combinational from requesters)
 *      t+1 : boundary flops drive the macro; it samples at the end of t+1
 *      t+2 : A_DOUT valid; captured into the resettable rd_data flop
 *      t+3 : rd_valid = 1, rd_tag = tag, rd_data = word
 *    The macro output is only ever sampled on that pipelined strobe, so its
 *    power-up X never reaches the rest of the design.
 */

`default_nettype none
`timescale 1ns / 1ps

module sram_port (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        en,
    // request (one per clock)
    input  wire        req,
    input  wire        we,
    input  wire [7:0]  addr,
    input  wire [15:0] wdata,
    input  wire [15:0] bm,
    input  wire [1:0]  tag,
    // read return
    output reg         rd_valid,
    output reg  [1:0]  rd_tag,
    output reg  [15:0] rd_data,
    // macro pins (registered)
    output reg         a_men,
    output reg         a_wen,
    output reg         a_ren,
    output reg  [7:0]  a_addr,
    output reg  [15:0] a_din,
    output reg  [15:0] a_bm,
    input  wire [15:0] a_dout
);

  wire       go = en & req;
  reg        rd_p1;
  reg        rd_p2;
  reg  [1:0] tag_p1;
  reg  [1:0] tag_p2;

  always @(posedge clk) begin
    if (!rst_n) begin
      a_men    <= 1'b0;
      a_wen    <= 1'b0;
      a_ren    <= 1'b0;
      a_addr   <= 8'd0;
      a_din    <= 16'd0;
      a_bm     <= 16'd0;
      rd_p1    <= 1'b0;
      rd_p2    <= 1'b0;
      tag_p1   <= 2'd0;
      tag_p2   <= 2'd0;
      rd_valid <= 1'b0;
      rd_tag   <= 2'd0;
      rd_data  <= 16'd0;
    end else begin
      a_men <= go;
      a_wen <= go & we;
      a_ren <= go & ~we;
      if (go) begin
        a_addr <= addr;
        a_din  <= wdata;
        a_bm   <= we ? bm : 16'd0;
      end
      rd_p1    <= go & ~we;
      tag_p1   <= tag;
      rd_p2    <= rd_p1;
      tag_p2   <= tag_p1;
      rd_valid <= rd_p2;
      rd_tag   <= tag_p2;
      if (rd_p2) rd_data <= a_dout;
    end
  end

endmodule

`default_nettype wire
