/*
 * Copyright (c) 2026 Adam Blumoff
 * SPDX-License-Identifier: Apache-2.0
 *
 * ProtoCore v2 on the Sipeed Tang Primer 25K Dock (GW5A-LV25MG121).
 *
 * The unmodified Tiny Tapeout wrapper (src/project.v) runs at 40 MHz from the
 * PLLA; its two IHP SRAM macros are replaced by sram_fpga_shim.v. Host SPI,
 * reset and IRQ go to PMOD J6, the protocol bus uio[7:0] to PMOD J4, and the
 * GP outputs/inputs to PMOD J5 (pinout in tang25k.cst and README.md).
 *
 * Reset: the core is held in reset while the PLL is unlocked, while the Pico 2
 * holds ext_rst_n (J6, internal pull-up) low, or while Dock button S2
 * (btn_rst, active high, internal pull-down) is pressed. The two pins are
 * synchronised to clk_40m and the release is stretched by 16 clocks.
 */

`default_nettype none
`timescale 1ns / 1ps

module tang25k_top #(
    parameter integer HEARTBEAT_HALF = 20_000_000,   // clk_40m cycles per LED half period (1 Hz)
    parameter         LED_ON         = 1'b1          // Primer 25K READY/DONE LEDs: high = on
) (
    input  wire       clk_50m,    // E2, 50 MHz oscillator
    input  wire       btn_rst,    // H10, Dock S2, high while pressed
    output wire       led_done,   // D7, PLL locked and core out of reset
    output wire       led_ready,  // E8, 1 Hz heartbeat from clk_40m
    // PMOD J6: host SPI + control (Pico 2 GP2..GP7)
    input  wire       host_cs_n,  // ui_in[0]
    input  wire       host_sck,   // ui_in[1]
    input  wire       host_mosi,  // ui_in[2]
    output wire       host_miso,  // uo_out[0]
    input  wire       ext_rst_n,  // core reset, low = reset
    output wire       host_irq,   // uo_out[1]
    output wire       dbg_clk_div,// clk_40m / 4 = 10 MHz
    output wire       dbg_lock,   // PLL lock
    // PMOD J4: protocol bus (Pico 2 GP8..GP15)
    inout  wire [7:0] uio,
    // PMOD J5: GP outputs uo_out[7:2] and GP inputs ui_in[4:3]
    output wire [5:0] gp_out,     // uo_out[7:2]
    input  wire [1:0] gp_in       // ui_in[4:3]
);

  // ------------------------------------------------------------------ clock
  wire clk_40m;
  wire pll_lock;

  tang25k_pll_40m u_pll (
      .clk_50m(clk_50m),
      .clk_40m(clk_40m),
      .lock   (pll_lock)
  );

  // ------------------------------------------------------------------ reset
  // Everything in the clk_40m domain is cleared asynchronously while the PLL is
  // unlocked (also at configuration: LOCK starts low), so no power-up values are
  // needed.
  reg [1:0] ext_rst_sync;
  reg [1:0] btn_sync;
  reg [4:0] rst_cnt;
  reg       rst_n;

  wire rst_req = ~ext_rst_sync[1] | btn_sync[1];

  always @(posedge clk_40m or negedge pll_lock) begin
    if (!pll_lock) begin
      ext_rst_sync <= 2'b00;
      btn_sync     <= 2'b11;
      rst_cnt      <= 5'd0;
      rst_n        <= 1'b0;
    end else begin
      ext_rst_sync <= {ext_rst_sync[0], ext_rst_n};
      btn_sync     <= {btn_sync[0], btn_rst};
      if (rst_req) begin
        rst_cnt <= 5'd0;
        rst_n   <= 1'b0;
      end else if (!rst_cnt[4]) begin
        rst_cnt <= rst_cnt + 5'd1;
      end else begin
        rst_n <= 1'b1;
      end
    end
  end

  // ------------------------------------------------------------------ core
  wire [7:0] ui_in = {3'b000, gp_in, host_mosi, host_sck, host_cs_n};
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;
  wire [7:0] uio_in;

  tt_um_adamblumoff_protocore u_core (
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .ena    (1'b1),
      .clk    (clk_40m),
      .rst_n  (rst_n)
  );

  genvar i;
  generate
    for (i = 0; i < 8; i = i + 1) begin : g_uio
      assign uio[i] = uio_oe[i] ? uio_out[i] : 1'bz;
    end
  endgenerate
  assign uio_in = uio;

  assign host_miso = uo_out[0];
  assign host_irq  = uo_out[1];
  assign gp_out    = uo_out[7:2];

  // ------------------------------------------------------------------ status
  localparam integer BEAT_LAST_I = HEARTBEAT_HALF - 1;
  localparam [24:0]  BEAT_LAST   = BEAT_LAST_I[24:0];

  reg [24:0] beat_cnt;
  reg        beat;
  reg [1:0]  div4;

  always @(posedge clk_40m or negedge pll_lock) begin
    if (!pll_lock) begin
      beat_cnt <= 25'd0;
      beat     <= 1'b0;
      div4     <= 2'd0;
    end else begin
      div4 <= div4 + 2'd1;
      if (beat_cnt == BEAT_LAST) begin
        beat_cnt <= 25'd0;
        beat     <= ~beat;
      end else begin
        beat_cnt <= beat_cnt + 25'd1;
      end
    end
  end

  assign led_ready   = beat ? LED_ON : ~LED_ON;
  assign led_done    = (pll_lock & rst_n) ? LED_ON : ~LED_ON;
  assign dbg_clk_div = div4[1];
  assign dbg_lock    = pll_lock;

endmodule

`default_nettype wire
