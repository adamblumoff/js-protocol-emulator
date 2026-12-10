/*
 * Copyright (c) 2026 Adam Blumoff
 * SPDX-License-Identifier: Apache-2.0
 *
 * 50 MHz (Tang Primer 25K Dock oscillator, pin E2) -> exactly 40.000 MHz with
 * the GW5A PLLA (internal feedback):
 *
 *   PFD  = FCLKIN / IDIV            = 50 / 1       =   50 MHz  (19..800)
 *   VCO  = PFD * FBDIV * MDIV       = 50 * 1 * 24  = 1200 MHz  (800..1600)
 *   OUT0 = VCO / ODIV0              = 1200 / 30    =   40 MHz
 *
 * Integer dividers only (no fractional MDIV/ODIV0), VCO mid-range. Apicula's
 * gowin_pack reads these parameters in PLLA (GW5A_25A.get_pll_attrvals) and
 * computes the charge pump / loop filter from PFD and VCO itself, so ICP_SEL
 * and LPF_RES stay unset here. Simulation and linting use the behavioural
 * PLLA in sim/gw5a_plla_model.v instead of the vendor primitive.
 */

`default_nettype none
`timescale 1ns / 1ps

module tang25k_pll_40m (
    input  wire clk_50m,
    output wire clk_40m,
    output wire lock
);

  wire [7:0] unused_mdrdo;
  wire [6:1] unused_clkout;
  wire       unused_clkfbout;

  PLLA #(
      .FCLKIN        ("50"),
      .IDIV_SEL      (1),
      .FBDIV_SEL     (1),
      .MDIV_SEL      (24),
      .MDIV_FRAC_SEL (0),
      .ODIV0_SEL     (30),
      .ODIV0_FRAC_SEL(0),
      .CLKOUT0_EN    ("TRUE"),
      .CLKOUT1_EN    ("FALSE"),
      .CLKOUT2_EN    ("FALSE"),
      .CLKOUT3_EN    ("FALSE"),
      .CLKOUT4_EN    ("FALSE"),
      .CLKOUT5_EN    ("FALSE"),
      .CLKOUT6_EN    ("FALSE"),
      .CLKFB_SEL     ("INTERNAL"),
      .DYN_DPA_EN    ("FALSE"),
      .RESET_I_EN    ("FALSE"),
      .RESET_O_EN    ("FALSE"),
      .SSC_EN        ("FALSE")
  ) u_plla (
      .CLKIN        (clk_50m),
      .CLKFB        (1'b0),
      .RESET        (1'b0),
      .PLLPWD       (1'b0),
      .RESET_I      (1'b0),
      .RESET_O      (1'b0),
      .PSSEL        (3'b000),
      .PSDIR        (1'b0),
      .PSPULSE      (1'b0),
      .SSCPOL       (1'b0),
      .SSCON        (1'b0),
      .SSCMDSEL     (7'd0),
      .SSCMDSEL_FRAC(3'd0),
      .MDCLK        (1'b0),
      .MDOPC        (2'b00),
      .MDAINC       (1'b0),
      .MDWDI        (8'd0),
      .MDRDO        (unused_mdrdo),
      .LOCK         (lock),
      .CLKOUT0      (clk_40m),
      .CLKOUT1      (unused_clkout[1]),
      .CLKOUT2      (unused_clkout[2]),
      .CLKOUT3      (unused_clkout[3]),
      .CLKOUT4      (unused_clkout[4]),
      .CLKOUT5      (unused_clkout[5]),
      .CLKOUT6      (unused_clkout[6]),
      .CLKFBOUT     (unused_clkfbout)
  );

endmodule

`default_nettype wire
