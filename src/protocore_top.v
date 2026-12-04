/*
 * ProtoCore top level: host SPI, global registers, shared instruction memory,
 * NUM_ENGINES protocol engines, input synchronizers, pin ownership muxes,
 * hardware open-drain enforcement and registered pad outputs.
 *
 * The parameters document the configuration; the register map (2-bit pin
 * owners, 6-bit IMEM pointer, 4 IRQ flags, 3-bit FIFO counts) fixes them at
 * NUM_ENGINES = 4, IMEM_DEPTH = 64, FIFO_DEPTH <= 7.
 *
 * IRQ_REG write semantics: [3:0] W1C irq_flags, [7:4] W1C timeout_flags,
 * [11:8] W1C btu_flags, [15:12] W1S irq_flags.
 * CTRL write: [3:0] sm_run (level), [7:4] sm_restart, [11:8] sm_clkdiv_rst,
 * [12] ts_rst (all pulses). CTRL reads back {12'b0, sm_run}.
 */

`default_nettype none
`timescale 1ns / 1ps
`include "isa_defs.vh"

module protocore_top #(
    parameter NUM_ENGINES = 4,
    parameter IMEM_DEPTH  = 64,
    parameter FIFO_DEPTH  = 4,
    parameter ENABLE_BTU  = 1
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe
);

  localparam integer CAP_INT    = ((IMEM_DEPTH / 16) * 4096) + (NUM_ENGINES * 256) + 1;
  localparam [15:0]  CAPABILITY = CAP_INT[15:0];
  localparam [15:0]  VERSION    = 16'h5043;

  // ------------------------------------------------------------------ input synchronizers
  reg [7:0] uio_s1;
  reg [7:0] uio_sync;
  reg [4:0] gp_s1;
  reg [4:0] gp_sync;

  always @(posedge clk) begin
    if (!rst_n) begin
      uio_s1   <= 8'd0;
      uio_sync <= 8'd0;
      gp_s1    <= 5'd0;
      gp_sync  <= 5'd0;
    end else begin
      uio_s1   <= uio_in;
      uio_sync <= uio_s1;
      gp_s1    <= ui_in[7:3];
      gp_sync  <= gp_s1;
    end
  end

  // ------------------------------------------------------------------ host SPI
  wire        miso;
  wire [6:0]  reg_addr;
  wire [15:0] reg_wdata;
  wire        reg_wr_en;
  wire        reg_rd_en;
  reg  [15:0] reg_rdata;

  host_spi u_spi (
      .clk      (clk),
      .rst_n    (rst_n),
      .cs_n_in  (ui_in[0]),
      .sck_in   (ui_in[1]),
      .mosi_in  (ui_in[2]),
      .miso     (miso),
      .reg_addr (reg_addr),
      .reg_wdata(reg_wdata),
      .reg_wr_en(reg_wr_en),
      .reg_rd_en(reg_rd_en),
      .reg_rdata(reg_rdata)
  );

  wire wr_ctrl  = reg_wr_en & (reg_addr == `REG_CTRL);
  wire wr_irq   = reg_wr_en & (reg_addr == `REG_IRQ_REG);
  wire wr_iaddr = reg_wr_en & (reg_addr == `REG_IMEM_ADDR);
  wire wr_idata = reg_wr_en & (reg_addr == `REG_IMEM_DATA);
  wire wr_od    = reg_wr_en & (reg_addr == `REG_OD_MASK);
  wire wr_own_l = reg_wr_en & (reg_addr == `REG_PIN_OWNER_LO);
  wire wr_own_h = reg_wr_en & (reg_addr == `REG_PIN_OWNER_HI);

  wire [3:0] sm_restart = wr_ctrl ? reg_wdata[7:4]  : 4'd0;
  wire [3:0] sm_cdrst   = wr_ctrl ? reg_wdata[11:8] : 4'd0;
  wire       ts_rst     = wr_ctrl & reg_wdata[12];
  wire [3:0] host_irq_clr = wr_irq ? reg_wdata[3:0]   : 4'd0;
  wire [3:0] host_irq_set = wr_irq ? reg_wdata[15:12] : 4'd0;
  wire [3:0] host_to_clr  = wr_irq ? reg_wdata[7:4]   : 4'd0;
  wire [3:0] host_btu_clr = wr_irq ? reg_wdata[11:8]  : 4'd0;

  // ------------------------------------------------------------------ global registers
  reg [3:0]  sm_run;
  reg [3:0]  irq_flags;
  reg [5:0]  imem_addr;
  reg [15:0] od_reg;      // [7:0] open-drain mask, [15:8] output invert mask (uio)
  reg [15:0] owner_lo;
  reg [13:0] owner_hi;
  reg [15:0] ts_cnt;

  wire [3:0] eng_irq_set;
  wire [3:0] eng_irq_clr;

  always @(posedge clk) begin
    if (!rst_n) begin
      sm_run    <= 4'd0;
      irq_flags <= 4'd0;
      imem_addr <= 6'd0;
      od_reg    <= 16'd0;
      owner_lo  <= 16'd0;
      owner_hi  <= 14'd0;
      ts_cnt    <= 16'd0;
    end else begin
      if (wr_ctrl)  sm_run   <= reg_wdata[3:0];
      if (wr_od)    od_reg   <= reg_wdata;
      if (wr_own_l) owner_lo <= reg_wdata;
      if (wr_own_h) owner_hi <= reg_wdata[13:0];
      if (wr_iaddr)      imem_addr <= reg_wdata[5:0];
      else if (wr_idata) imem_addr <= imem_addr + 6'd1;
      irq_flags <= (irq_flags & ~(eng_irq_clr | host_irq_clr)) | eng_irq_set | host_irq_set;
      ts_cnt    <= ts_rst ? 16'd0 : (ts_cnt + 16'd1);
    end
  end

  // ------------------------------------------------------------------ instruction memory
  // Not reset (area); the host loads it before setting sm_run. Engines see 0
  // instead of imem[pc] while stopped so unloaded words never propagate.
  // Host IMEM_DATA readback shares engine 0's read port (active when SM0 is
  // halted), eliminating a fifth 64:1x16-bit read mux tree and cutting routing
  // congestion on 5-metal-layer IHP CMOS5L.
  reg [15:0] imem [0:IMEM_DEPTH-1];

  always @(posedge clk) begin
    if (wr_idata) imem[imem_addr] <= reg_wdata;
  end

  wire [15:0] imem_host_rd;

  // ------------------------------------------------------------------ engines
  reg  [7:0]  uio_out_r;
  reg  [7:0]  uio_oe_r;
  reg  [6:0]  uo_r;

  wire [59:0] sm_out_all;     // engine k: [15*k +: 15]
  wire [59:0] sm_oe_all;
  wire [63:0] eng_rdata_all;  // engine k: [16*k +: 16]
  wire [31:0] rx_head_all;    // engine k: [8*k +: 8]
  wire [3:0]  rx_empty;
  wire [3:0]  rx_full;
  wire [3:0]  tx_empty;
  wire [3:0]  tx_full;
  wire [3:0]  timeout_flags;
  wire [3:0]  btu_flags;
  wire [3:0]  link_req;
  wire [7:0]  tgt_all;        // linked pull target of engine k: [2*k +: 2]
  wire [15:0] irq_set_all;
  wire [15:0] irq_clr_all;
  reg  [3:0]  link_empty;
  reg  [3:0]  rx_pop;
  wire [3:0]  host_rx_rd;

  genvar k;
  generate
    for (k = 0; k < 4; k = k + 1) begin : g_eng
      localparam [2:0] SEL = k + 1;
      localparam [1:0] KID = k;

      wire [5:0]  pc_k;
      wire [1:0]  tx_src_k;
      wire [5:0]  rd_addr_k = (k == 0 && !sm_run[0]) ? imem_addr : pc_k;
      wire [15:0] rd_word_k = imem[rd_addr_k];
      wire [15:0] instr_k   = sm_run[k] ? rd_word_k : 16'd0;
      if (k == 0) begin : g_host_imem_rd
        assign imem_host_rd = rd_word_k;
      end
      wire        sel_k   = (reg_addr[6:4] == SEL);
      wire [1:0]  tgt_k   = KID + tx_src_k;
      wire [7:0]  link_data_k = rx_head_all[8*tgt_k +: 8];

      assign host_rx_rd[k] = reg_rd_en & sel_k & (reg_addr[3:0] == `SMREG_RX_FIFO);
      assign tgt_all[2*k +: 2] = tgt_k;

      proto_engine #(
          .FIFO_DEPTH(FIFO_DEPTH),
          .ENABLE_BTU(ENABLE_BTU)
      ) u_eng (
          .clk             (clk),
          .rst_n           (rst_n),
          .run             (sm_run[k]),
          .restart         (sm_restart[k]),
          .clkdiv_rst      (sm_cdrst[k]),
          .pc_o            (pc_k),
          .instr_i         (instr_k),
          .uio_sync        (uio_sync),
          .gp_sync         (gp_sync),
          .uio_out_q       (uio_out_r),
          .uio_oe_q        (uio_oe_r),
          .uo_q            (uo_r),
          .sm_out          (sm_out_all[15*k +: 15]),
          .sm_oe           (sm_oe_all[15*k +: 15]),
          .ts              (ts_cnt),
          .irq_flags       (irq_flags),
          .irq_set         (irq_set_all[4*k +: 4]),
          .irq_clr         (irq_clr_all[4*k +: 4]),
          .timeout_flag    (timeout_flags[k]),
          .btu_flag        (btu_flags[k]),
          .host_clr_timeout(host_to_clr[k]),
          .host_clr_btu    (host_btu_clr[k]),
          .host_wr         (reg_wr_en & sel_k),
          .host_addr       (reg_addr[3:0]),
          .host_wdata      (reg_wdata),
          .host_rdata      (eng_rdata_all[16*k +: 16]),
          .rx_pop          (rx_pop[k]),
          .rx_head         (rx_head_all[8*k +: 8]),
          .rx_empty        (rx_empty[k]),
          .rx_full         (rx_full[k]),
          .tx_empty        (tx_empty[k]),
          .tx_full         (tx_full[k]),
          .tx_src_o        (tx_src_k),
          .link_req        (link_req[k]),
          .link_empty      (link_empty[k]),
          .link_data       (link_data_k)
      );
    end
  endgenerate

  assign eng_irq_set = irq_set_all[3:0] | irq_set_all[7:4] | irq_set_all[11:8] | irq_set_all[15:12];
  assign eng_irq_clr = irq_clr_all[3:0] | irq_clr_all[7:4] | irq_clr_all[11:8] | irq_clr_all[15:12];

  // ------------------------------------------------------------------ linked FIFO arbitration
  // One pop per RX FIFO per cycle: host read first, then the lowest-numbered
  // requesting engine. Losers see "empty" (blocking PULL stalls and retries).
  reg [3:0] claimed;
  integer   a;
  always @* begin
    claimed = host_rx_rd;
    rx_pop  = host_rx_rd & ~rx_empty;
    for (a = 0; a < 4; a = a + 1) begin
      link_empty[a] = rx_empty[tgt_all[2*a +: 2]] | claimed[tgt_all[2*a +: 2]];
      if (link_req[a]) begin
        if (!link_empty[a]) rx_pop[tgt_all[2*a +: 2]] = 1'b1;
        claimed[tgt_all[2*a +: 2]] = 1'b1;
      end
    end
  end

  // ------------------------------------------------------------------ host read mux
  always @* begin
    case (reg_addr[6:4])
      3'd0: begin
        case (reg_addr)
          `REG_CTRL:         reg_rdata = {12'd0, sm_run};
          `REG_STATUS:       reg_rdata = {rx_empty, rx_full, tx_empty, tx_full};
          `REG_IRQ_REG:      reg_rdata = {4'd0, btu_flags, timeout_flags, irq_flags};
          `REG_IMEM_ADDR:    reg_rdata = {10'd0, imem_addr};
          `REG_IMEM_DATA:    reg_rdata = imem_host_rd;
          `REG_OD_MASK:      reg_rdata = od_reg;
          `REG_PIN_OWNER_LO: reg_rdata = owner_lo;
          `REG_PIN_OWNER_HI: reg_rdata = {2'd0, owner_hi};
          `REG_TS_CNT:       reg_rdata = ts_cnt;
          `REG_VERSION:      reg_rdata = VERSION;
          `REG_CAPABILITY:   reg_rdata = CAPABILITY;
          default:           reg_rdata = 16'd0;
        endcase
      end
      3'd1:    reg_rdata = eng_rdata_all[15:0];
      3'd2:    reg_rdata = eng_rdata_all[31:16];
      3'd3:    reg_rdata = eng_rdata_all[47:32];
      3'd4:    reg_rdata = eng_rdata_all[63:48];
      default: reg_rdata = 16'd0;
    endcase
  end

  // ------------------------------------------------------------------ pin ownership + open drain
  wire [7:0] uio_out_nx;
  wire [7:0] uio_oe_nx;
  wire [6:0] uo_nx;

  genvar p;
  generate
    for (p = 0; p < 8; p = p + 1) begin : g_uio
      wire [1:0] own    = owner_lo[2*p+1:2*p];
      wire [3:0] vals   = {sm_out_all[45+p], sm_out_all[30+p], sm_out_all[15+p], sm_out_all[p]};
      wire [3:0] oes    = {sm_oe_all[45+p],  sm_oe_all[30+p],  sm_oe_all[15+p],  sm_oe_all[p]};
      wire       raw_v  = vals[own] ^ od_reg[8+p];
      wire       raw_oe = oes[own];
      assign uio_out_nx[p] = od_reg[p] ? 1'b0 : raw_v;
      assign uio_oe_nx[p]  = od_reg[p] ? (sm_run[own] & ~raw_v) : raw_oe;
    end
    for (p = 0; p < 7; p = p + 1) begin : g_uo
      wire [1:0] own  = owner_hi[2*p+1:2*p];
      wire [3:0] vals = {sm_out_all[53+p], sm_out_all[38+p], sm_out_all[23+p], sm_out_all[8+p]};
      assign uo_nx[p] = vals[own];
    end
  endgenerate

  always @(posedge clk) begin
    if (!rst_n) begin
      uio_out_r <= 8'd0;
      uio_oe_r  <= 8'd0;
      uo_r      <= 7'd0;
    end else begin
      uio_out_r <= uio_out_nx;
      uio_oe_r  <= uio_oe_nx;
      uo_r      <= uo_nx;
    end
  end

  assign uo_out  = {uo_r, miso};
  assign uio_out = uio_out_r;
  assign uio_oe  = uio_oe_r;

  // pindirs of the dedicated outputs (virtual pins 8..14) have no pad to drive
  wire _unused_top = &{1'b0, sm_oe_all[59:53], sm_oe_all[44:38], sm_oe_all[29:23], sm_oe_all[14:8]};

endmodule

`default_nettype wire
