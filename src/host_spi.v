/*
 * ProtoCore host SPI slave (SPI Mode 0, MSB-first, 24-bit frames).
 *
 * Frame: byte 0 = {wr, addr[6:0]}, bytes 1..2 = data[15:0] (MSB first).
 *
 * All three SPI inputs are 2-FF synchronized into clk; SCK edges are detected
 * in the clk domain, so SCK must stay high and low for at least 2 clk periods
 * each (f_SCK <= f_clk / 6 is a comfortable margin).
 *
 * Read  (wr=0): on the 8th SCK rising edge reg_addr is latched and both
 *               reg_rd_en (capture) and reg_rd_fx (side effect) pulse for
 *               exactly one clk. During that clk the parent's combinational
 *               read mux drives reg_rdata, which is captured into the MISO
 *               shift register (RX_FIFO pops on the same edge, so the captured
 *               byte is the pre-pop head). MISO then shifts out rdata[15] on
 *               the falling edge after bit 7, rdata[14] after bit 8, and so on.
 *               Burst read (v2): on the 24th SCK rising edge (and every 16th
 *               after it) reg_rd_en pulses again to capture the next word with
 *               NO side effect; its side effect (reg_rd_fx: RX_FIFO pop,
 *               SRAM_DATA increment + prefetch) fires only on the next SCK
 *               rising edge, i.e. only if the host keeps clocking. A plain
 *               24-bit read therefore has exactly one side effect, as in v1.
 * Write (wr=1): on the 24th SCK rising edge reg_wr_en pulses for one clk with
 *               reg_addr / reg_wdata. While CS_N stays low, every further 16
 *               SCK rising edges produce another write to the same address
 *               (burst writes, used for IMEM_DATA, TX_FIFO and SRAM_DATA).
 * CS_N high resets the frame state immediately.
 */

`default_nettype none
`timescale 1ns / 1ps
`include "isa_defs.vh"

module host_spi (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        cs_n_in,
    input  wire        sck_in,
    input  wire        mosi_in,
    output reg         miso,
    output reg  [6:0]  reg_addr,
    output reg  [15:0] reg_wdata,
    output reg         reg_wr_en,
    output reg         reg_rd_en,   // capture strobe: reg_rdata is sampled this clk
    output reg         reg_rd_fx,   // side-effect strobe for the captured read
    input  wire [15:0] reg_rdata
);

  // 2-FF synchronizers (+1 history stage on SCK for edge detection).
  reg [1:0] cs_sync;
  reg [2:0] sck_sync;
  reg [1:0] mosi_sync;

  always @(posedge clk) begin
    if (!rst_n) begin
      cs_sync   <= 2'b11;
      sck_sync  <= 3'b000;
      mosi_sync <= 2'b00;
    end else begin
      cs_sync   <= {cs_sync[0], cs_n_in};
      sck_sync  <= {sck_sync[1:0], sck_in};
      mosi_sync <= {mosi_sync[0], mosi_in};
    end
  end

  wire cs_n     = cs_sync[1];
  wire sck      = sck_sync[1];
  wire sck_prev = sck_sync[2];
  wire mosi     = mosi_sync[1];
  wire sck_rise = ~cs_n & sck & ~sck_prev;
  wire sck_fall = ~cs_n & ~sck & sck_prev;

  // Number of SCK rising edges seen in this frame. 24 marks "read word captured,
  // side effect pending on the next rising edge" (or a finished write frame).
  reg [4:0]  bit_cnt;
  reg        is_wr;
  reg [14:0] rx_sr;     // MOSI shift register
  reg [15:0] tx_sr;     // MISO shift register

  always @(posedge clk) begin
    if (!rst_n) begin
      bit_cnt   <= 5'd0;
      is_wr     <= 1'b0;
      rx_sr     <= 15'd0;
      tx_sr     <= 16'd0;
      miso      <= 1'b0;
      reg_addr  <= 7'd0;
      reg_wdata <= 16'd0;
      reg_wr_en <= 1'b0;
      reg_rd_en <= 1'b0;
      reg_rd_fx <= 1'b0;
    end else begin
      reg_wr_en <= 1'b0;
      reg_rd_en <= 1'b0;
      reg_rd_fx <= 1'b0;

      // Capture read data during the single reg_rd_en cycle.
      if (reg_rd_en) tx_sr <= reg_rdata;

      if (cs_n) begin
        bit_cnt <= 5'd0;
        is_wr   <= 1'b0;
        miso    <= 1'b0;
      end else begin
        if (sck_rise) begin
          rx_sr <= {rx_sr[13:0], mosi};
          if (bit_cnt == 5'd7) begin
            // Command byte complete: {wr, addr[6:0]} = {rx_sr[6:0], mosi}
            is_wr    <= rx_sr[6];
            reg_addr <= {rx_sr[5:0], mosi};
            if (!rx_sr[6]) begin
              reg_rd_en <= 1'b1;
              reg_rd_fx <= 1'b1;
            end
            bit_cnt  <= 5'd8;
          end else if (bit_cnt == 5'd23) begin
            if (is_wr) begin
              reg_wdata <= {rx_sr[14:0], mosi};
              reg_wr_en <= 1'b1;
              bit_cnt   <= 5'd8;   // burst: next 16 bits target the same address
            end else begin
              reg_rd_en <= 1'b1;   // burst: capture the next word (no side effect yet)
              bit_cnt   <= 5'd24;
            end
          end else if (bit_cnt == 5'd24) begin
            if (!is_wr) begin
              reg_rd_fx <= 1'b1;   // host kept clocking: commit the captured read
              bit_cnt   <= 5'd9;   // this edge sampled bit 15 of the burst word
            end
          end else begin
            bit_cnt <= bit_cnt + 5'd1;
          end
        end

        if (sck_fall) begin
          if (!is_wr && (bit_cnt >= 5'd8)) begin
            miso  <= tx_sr[15];
            tx_sr <= {tx_sr[14:0], 1'b0};
          end else begin
            miso  <= 1'b0;
          end
        end
      end
    end
  end

endmodule

`default_nettype wire
