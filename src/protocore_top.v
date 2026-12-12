/*
 * ProtoCore v2 top level: host SPI, global registers, banked instruction
 * memory, NUM_ENGINES protocol engines, input synchronizers, pin ownership
 * muxes, hardware open-drain enforcement, registered pad outputs and the
 * SRAM / DMA / CRC-32 / logic-analyzer memory subsystem.
 *
 * The register map (2-bit pin owners, 7-bit IMEM pointer, 4+4 flags, 4-bit
 * FIFO counts) fixes NUM_ENGINES = 4, BANK_DEPTH = 32, FIFO_DEPTH <= 15.
 *
 * IRQ_REG write semantics: [3:0] W1C irq_flags, [7:4] W1C timeout_flags,
 * [11:8] W1C btu_flags, [15:12] W1S irq_flags.
 * EVT_REG write semantics: [3:0] W1C evt_flags, [7:4] W1S evt_flags.
 * CTRL write: [3:0] sm_run (level), [7:4] sm_restart, [11:8] sm_clkdiv_rst,
 * [12] ts_rst (all pulses). CTRL reads back {12'b0, sm_run}.
 * SYS_CFG: [0] sram_en, [1] pair01, [2] pair23, [3] imem_bcast (reset 4'b1000).
 *
 * IMEM: four private 32 x 16 flip-flop banks, bank k feeds engine k. pair01
 * (pair23) lets engine 0 (2) run a 64-word program from banks 0+1 (2+3):
 * pc[5] selects the bank. The partner engine 1 (3) is held stopped while
 * paired. IMEM_ADDR = {bank, word}; IMEM_DATA writes go to that bank, or to
 * the same word of all four banks when imem_bcast = 1 (the pointer then
 * wraps inside 0..31, exactly like the v1 shared memory). Host readback uses
 * the addressed bank's own fetch-address mux, so it returns the word only
 * while that bank's engine is stopped (0 while it runs).
 */

`default_nettype none
`timescale 1ns / 1ps
`include "isa_defs.vh"

module protocore_top #(
    parameter NUM_ENGINES = 4,
    parameter BANK_DEPTH  = `PC_IMEM_DEPTH,
    parameter FIFO_DEPTH  = `PC_FIFO_DEPTH,
    parameter ENABLE_BTU  = 1
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [7:0]  ui_in,
    output wire [7:0]  uo_out,
    input  wire [7:0]  uio_in,
    output wire [7:0]  uio_out,
    output wire [7:0]  uio_oe,
    // SRAM bank 0 / bank 1 macro ports (all outputs are flip-flops)
    output wire        s0_men,
    output wire        s0_wen,
    output wire        s0_ren,
    output wire [7:0]  s0_addr,
    output wire [15:0] s0_din,
    output wire [15:0] s0_bm,
    input  wire [15:0] s0_dout,
    output wire        s1_men,
    output wire        s1_wen,
    output wire        s1_ren,
    output wire [7:0]  s1_addr,
    output wire [15:0] s1_din,
    output wire [15:0] s1_bm,
    input  wire [15:0] s1_dout
);

  localparam [15:0] CAPABILITY = `PC_CAPABILITY;

  // The register map hard-wires four engines; any other value fails elaboration.
  generate
    if (NUM_ENGINES != 4) begin : g_num_engines_must_be_4
      protocore_unsupported_num_engines u_bad ();
    end
  endgenerate
  localparam [15:0] VERSION    = `PC_VERSION;

  // ------------------------------------------------------------------ input synchronizers
  reg [7:0] uio_s1;
  reg [7:0] uio_sync;
`ifdef PC_MRX_DDR
  // Same pad, two sampling phases. Each path has its own two flops.
  // Cross the half-cycle before any output override or pin selection.
  reg [7:0] fall_s1, fall_sync;
  always @(negedge clk) begin
    fall_s1 <= uio_in;
    fall_sync <= fall_s1;
  end
`endif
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
  wire        reg_rd_fx;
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
      .reg_rd_fx(reg_rd_fx),
      .reg_rdata(reg_rdata)
  );

  wire wr_ctrl  = reg_wr_en & (reg_addr == `REG_CTRL);
  wire wr_irq   = reg_wr_en & (reg_addr == `REG_IRQ_REG);
  wire wr_evt   = reg_wr_en & (reg_addr == `REG_EVT_REG);
  wire wr_iaddr = reg_wr_en & (reg_addr == `REG_IMEM_ADDR);
  wire wr_idata = reg_wr_en & (reg_addr == `REG_IMEM_DATA);
  wire wr_od    = reg_wr_en & (reg_addr == `REG_OD_MASK);
  wire wr_own_l = reg_wr_en & (reg_addr == `REG_PIN_OWNER_LO);
  wire wr_own_h = reg_wr_en & (reg_addr == `REG_PIN_OWNER_HI);
  wire wr_sys   = reg_wr_en & (reg_addr == `REG_SYS_CFG);

  wire [3:0] sm_restart   = wr_ctrl ? reg_wdata[7:4]  : 4'd0;
  wire [3:0] sm_cdrst     = wr_ctrl ? reg_wdata[11:8] : 4'd0;
  wire       ts_rst       = wr_ctrl & reg_wdata[12];
  wire [3:0] host_irq_clr = wr_irq ? reg_wdata[3:0]   : 4'd0;
  wire [3:0] host_irq_set = wr_irq ? reg_wdata[15:12] : 4'd0;
  wire [3:0] host_to_clr  = wr_irq ? reg_wdata[7:4]   : 4'd0;
  wire [3:0] host_btu_clr = wr_irq ? reg_wdata[11:8]  : 4'd0;
  wire [3:0] host_evt_clr = wr_evt ? reg_wdata[3:0]   : 4'd0;
  wire [3:0] host_evt_set = wr_evt ? reg_wdata[7:4]   : 4'd0;

  // ------------------------------------------------------------------ global registers
  reg [3:0]  sm_run;
  reg [3:0]  irq_flags;
  reg [3:0]  evt_flags;
  reg [6:0]  imem_addr;
  reg [15:0] od_reg;      // [7:0] open-drain mask, [15:8] output invert mask (uio)
  reg [15:0] owner_lo;
  reg [13:0] owner_hi;
  reg [15:0] ts_cnt;
  reg [3:0]  sys_cfg;
  reg [3:0]  bank_busy;       // bank k is fetched by a running engine (registered, exact)

  wire       sram_en    = sys_cfg[0];
  wire       pair01     = sys_cfg[1];
  wire       pair23     = sys_cfg[2];
  wire       imem_bcast = sys_cfg[3];

  // next-cycle values (engines register their tick one cycle ahead)
  wire [3:0] sm_run_nx  = wr_ctrl ? reg_wdata[3:0] : sm_run;
  wire [1:0] pair_nx    = wr_sys  ? reg_wdata[2:1] : sys_cfg[2:1];
  wire [3:0] run_eff    = sm_run    & ~{sys_cfg[2], 1'b0, sys_cfg[1], 1'b0};
  wire [3:0] run_eff_nx = sm_run_nx & ~{pair_nx[1], 1'b0, pair_nx[0], 1'b0};
  // bank k is busy while the engine fetching from it runs (engine k-1 borrows
  // odd bank k in pair mode). Registered from next-cycle values: always exact.
  wire [3:0] bank_busy_nx = {pair_nx[1] ? run_eff_nx[2] : run_eff_nx[3], run_eff_nx[2],
                             pair_nx[0] ? run_eff_nx[0] : run_eff_nx[1], run_eff_nx[0]};

  wire [7:0] eng_flag_set;
  wire [7:0] eng_flag_clr;
  wire [7:0] mem_flag_set;
  wire [7:0] mem_flag_clr;
  wire [3:0] mem_evt_set;
  wire [7:0] flags = {evt_flags, irq_flags};

  wire [6:0] imem_addr_inc = imem_bcast ? {imem_addr[6:5], imem_addr[4:0] + 5'd1}
                                        : (imem_addr + 7'd1);

  always @(posedge clk) begin
    if (!rst_n) begin
      sm_run    <= 4'd0;
      irq_flags <= 4'd0;
      evt_flags <= 4'd0;
      imem_addr <= 7'd0;
      od_reg    <= 16'd0;
      owner_lo  <= 16'd0;
      owner_hi  <= 14'd0;
      ts_cnt    <= 16'd0;
      sys_cfg   <= 4'b1000;
      bank_busy <= 4'd0;
    end else begin
      bank_busy <= bank_busy_nx;
      if (wr_ctrl)  sm_run   <= reg_wdata[3:0];
      if (wr_sys)   sys_cfg  <= reg_wdata[3:0];
      if (wr_od)    od_reg   <= reg_wdata;
      if (wr_own_l) owner_lo <= reg_wdata;
      if (wr_own_h) owner_hi <= reg_wdata[13:0];
      if (wr_iaddr)      imem_addr <= reg_wdata[6:0];
      else if (wr_idata) imem_addr <= imem_addr_inc;
      irq_flags <= (irq_flags & ~(eng_flag_clr[3:0] | mem_flag_clr[3:0] | host_irq_clr))
                 | eng_flag_set[3:0] | mem_flag_set[3:0] | host_irq_set;
      evt_flags <= (evt_flags & ~(eng_flag_clr[7:4] | mem_flag_clr[7:4] | host_evt_clr))
                 | eng_flag_set[7:4] | mem_flag_set[7:4] | host_evt_set | mem_evt_set;
      ts_cnt    <= ts_rst ? 16'd0 : (ts_cnt + 16'd1);
    end
  end

  // ------------------------------------------------------------------ engines + IMEM banks
  reg  [7:0]  uio_out_r;
  reg  [7:0]  uio_oe_r;
  reg  [6:0]  uo_r;

  wire [59:0] sm_out_all;     // engine k: [15*k +: 15]
  wire [59:0] sm_oe_all;
  wire [63:0] eng_rdata_all;  // engine k: [16*k +: 16]
  wire [31:0] rx_head_all;    // engine k: [8*k +: 8]
  wire [23:0] pc_all;         // engine k: [6*k +: 6]
`ifdef PC_FPGA_IMEM
  wire [19:0] fetch_all;
  wire [4:0] host_next = !rst_n ? 5'd0 : wr_iaddr ? reg_wdata[4:0] :
                         wr_idata ? imem_addr_inc[4:0] : imem_addr[4:0];
`endif
  wire [63:0] bank_q_all;     // bank k read data: [16*k +: 16]
  wire [3:0]  rx_empty;
  wire [3:0]  rx_full;
  wire [3:0]  tx_empty;
  wire [3:0]  tx_full;
  wire [3:0]  timeout_flags;
  wire [3:0]  btu_flags;
  wire [3:0]  link_req;
  wire [3:0]  ticks;
  wire [7:0]  tgt_all;        // linked pull target of engine k: [2*k +: 2]
  wire [31:0] flag_set_all;
  wire [31:0] flag_clr_all;
  wire [3:0]  dma_rx_pop;
  wire [3:0]  dma_tx_own;
  wire [3:0]  dma_tx_push;
  wire [31:0] dma_tx_data;
  reg  [3:0]  link_empty;
  reg  [3:0]  rx_pop;
  wire [3:0]  host_rx_rd;
  wire [3:0]  host_tx_wr;
  reg         rx_peek_ne;     // RX FIFO was non-empty when a burst word was captured

  wire        rd_rxfifo = (reg_addr[3:0] == `SMREG_RX_FIFO);
  wire [1:0]  rd_sm     = reg_addr[5:4] - 2'd1;   // engine of a 0x10..0x4F address

  always @(posedge clk) begin
    if (!rst_n)         rx_peek_ne <= 1'b0;
    else if (reg_rd_en) rx_peek_ne <= ~rx_empty[rd_sm];
  end

  genvar k;
  generate
    for (k = 0; k < 4; k = k + 1) begin : g_eng
      localparam [2:0] SEL = k + 1;
      localparam [1:0] KID = k;

      // ---- IMEM bank k
`ifdef PC_FPGA_IMEM
      (* ram_style = "block", no_rw_check *)
`endif
      reg  [15:0] mem [0:BANK_DEPTH-1];
      wire        we_k = wr_idata & (imem_bcast | (imem_addr[6:5] == KID));
      always @(posedge clk) begin
        if (we_k) mem[imem_addr[4:0]] <= reg_wdata;
      end

`ifdef PC_FPGA_IMEM
      // Use the next owner and address so a synchronous read has the
      // same cycle semantics as the ASIC's asynchronous bank. Forward a
      // concurrent write explicitly, independent of RAM collision mode.
      wire [4:0] fetch_k;
      if (k % 2 == 1) begin : g_odd
        assign fetch_k = pair_nx[k/2] ? fetch_all[5*(k-1) +: 5] : fetch_all[5*k +: 5];
      end else begin : g_even
        assign fetch_k = fetch_all[5*k +: 5];
      end
      wire [4:0] raddr_k = bank_busy_nx[k] ? fetch_k : host_next;
      reg [15:0] ram_q, write_q;
      reg forward;
      always @(posedge clk) begin
        ram_q <= mem[raddr_k];
        forward <= we_k && (raddr_k == imem_addr[4:0]);
        write_q <= reg_wdata;
      end
      assign bank_q_all[16*k +: 16] = forward ? write_q : ram_q;
`else
      wire [4:0]  fetch_k;
      if (k % 2 == 1) begin : g_odd
        // odd bank k is borrowed by engine k-1 in pair mode
        wire paired_k = (k == 1) ? pair01 : pair23;
        assign fetch_k  = paired_k ? pc_all[6*(k-1) +: 5] : pc_all[6*k +: 5];
      end else begin : g_even
        assign fetch_k  = pc_all[6*k +: 5];
      end
      wire [4:0]  raddr_k = bank_busy[k] ? fetch_k : imem_addr[4:0];
      assign bank_q_all[16*k +: 16] = mem[raddr_k];
`endif

      // ---- instruction for engine k
      wire        wide_k  = (k == 0) ? pair01 : ((k == 2) ? pair23 : 1'b0);
      wire [15:0] fetch_q;
      if (k % 2 == 0) begin : g_fe
        assign fetch_q = (wide_k & pc_all[6*k+5]) ? bank_q_all[16*(k+1) +: 16]
                                                  : bank_q_all[16*k +: 16];
      end else begin : g_fo
        assign fetch_q = bank_q_all[16*k +: 16];
        wire _unused_pc5 = &{1'b0, pc_all[6*k+5]};
      end
      wire [15:0] instr_k = run_eff[k] ? fetch_q : 16'd0;

      wire        sel_k   = (reg_addr[6:4] == SEL);
      wire [1:0]  tx_src_k;
      wire [1:0]  tgt_k   = KID + tx_src_k;
      wire [7:0]  link_data_k = rx_head_all[8*tgt_k +: 8];

      assign host_rx_rd[k] = reg_rd_fx & sel_k & rd_rxfifo & (reg_rd_en | rx_peek_ne);
      assign host_tx_wr[k] = reg_wr_en & sel_k & (reg_addr[3:0] == `SMREG_TX_FIFO);
      assign tgt_all[2*k +: 2] = tgt_k;

      proto_engine #(
          .FIFO_DEPTH(FIFO_DEPTH),
          .ENABLE_BTU(ENABLE_BTU)
      ) u_eng (
          .clk             (clk),
          .rst_n           (rst_n),
          .run             (run_eff[k]),
          .run_nx          (run_eff_nx[k]),
          .restart         (sm_restart[k]),
          .clkdiv_rst      (sm_cdrst[k]),
          .wide            (wide_k),
          .pc_o            (pc_all[6*k +: 6]),
`ifdef PC_FPGA_IMEM
          .fetch_addr      (fetch_all[5*k +: 5]),
`endif
          .instr_i         (instr_k),
          .tick_o          (ticks[k]),
          .uio_sync        (uio_sync),
          .gp_sync         (gp_sync),
          .uio_out_q       (uio_out_r),
          .uio_oe_q        (uio_oe_r),
          .uo_q            (uo_r),
          .sm_out          (sm_out_all[15*k +: 15]),
          .sm_oe           (sm_oe_all[15*k +: 15]),
          .ts              (ts_cnt),
          .flags           (flags),
          .flag_set        (flag_set_all[8*k +: 8]),
          .flag_clr        (flag_clr_all[8*k +: 8]),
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
          .tx_dma_own      (dma_tx_own[k]),
          .tx_dma_push     (dma_tx_push[k]),
          .tx_dma_data     (dma_tx_data[8*k +: 8]),
          .tx_src_o        (tx_src_k),
          .link_req        (link_req[k]),
          .link_empty      (link_empty[k]),
          .link_data       (link_data_k)
      );
    end
  endgenerate

  assign eng_flag_set = flag_set_all[7:0] | flag_set_all[15:8] | flag_set_all[23:16] | flag_set_all[31:24];
  assign eng_flag_clr = flag_clr_all[7:0] | flag_clr_all[15:8] | flag_clr_all[23:16] | flag_clr_all[31:24];

  // host IMEM readback through the addressed bank's own read mux
  wire [1:0]  rb_bank    = imem_addr[6:5];
  wire [15:0] imem_host_rd = bank_busy[rb_bank] ? 16'd0 : bank_q_all[16*rb_bank +: 16];

  // ------------------------------------------------------------------ RX FIFO pop arbitration
  // One pop per RX FIFO per cycle: host read first, then a DMA channel, then the
  // lowest-numbered linked engine. The seed is a pure flop function (host_spi
  // strobes, DMA state, FIFO counts). Losers see "empty" (blocking PULL stalls).
  // Compare targets in parallel. A request blocks all later users of the
  // same FIFO even if it lost to the host or DMA. The FIFO pops only once.
  wire [3:0] unavailable = rx_empty | host_rx_rd | dma_rx_pop;
  integer a, b;
  always @* begin
    rx_pop = host_rx_rd;
    for (a = 0; a < 4; a = a + 1) begin
      link_empty[a] = unavailable[tgt_all[2*a +: 2]];
      for (b = 0; b < a; b = b + 1)
        if (link_req[b] && tgt_all[2*b +: 2] == tgt_all[2*a +: 2])
          link_empty[a] = 1'b1;
      if (link_req[a]) rx_pop[tgt_all[2*a +: 2]] = 1'b1;
    end
    rx_pop = (rx_pop & ~rx_empty) | dma_rx_pop;
  end

  // ------------------------------------------------------------------ memory subsystem
  wire [15:0] mem_rdata;
  wire [7:0]  uio_eff = (uio_oe_r & uio_out_r) | (~uio_oe_r & uio_sync);
`ifdef PC_MRX_DDR
  // Delay both halves of each pair identically. Only fall_sync -> fall_q
  // has a half-period budget. All subsequent muxes have a full period.
  reg [7:0] fall_q, rise_q, oe_q, out_q;
  always @(posedge clk) begin
    fall_q <= fall_sync;
    rise_q <= uio_eff;
    oe_q <= uio_oe_r;
    out_q <= uio_out_r;
  end
`endif

  mem_subsys u_mem (
      .clk        (clk),
      .rst_n      (rst_n),
      .sram_en    (sram_en),
      .reg_addr   (reg_addr),
      .reg_wdata  (reg_wdata),
      .reg_wr_en  (reg_wr_en),
      .reg_rd_en  (reg_rd_en),
      .reg_rd_fx  (reg_rd_fx),
      .rdata      (mem_rdata),
      .flags      (flags),
      .flag_set   (mem_flag_set),
      .flag_clr   (mem_flag_clr),
      .evt_set    (mem_evt_set),
      .rx_empty   (rx_empty),
      .rx_head_all(rx_head_all),
      .tx_full    (tx_full),
      .host_rx_rd (host_rx_rd),
      .host_tx_wr (host_tx_wr),
      .dma_rx_pop (dma_rx_pop),
      .dma_tx_own (dma_tx_own),
      .dma_tx_push(dma_tx_push),
      .dma_tx_data(dma_tx_data),
      .ticks      (ticks),
      .uio_eff    (uio_eff),
`ifdef PC_MRX_DDR
      .mrx_rise   (rise_q),
      .mrx_fall   ((oe_q & out_q) | (~oe_q & fall_q)),
`endif
      .s0_men     (s0_men),
      .s0_wen     (s0_wen),
      .s0_ren     (s0_ren),
      .s0_addr    (s0_addr),
      .s0_din     (s0_din),
      .s0_bm      (s0_bm),
      .s0_dout    (s0_dout),
      .s1_men     (s1_men),
      .s1_wen     (s1_wen),
      .s1_ren     (s1_ren),
      .s1_addr    (s1_addr),
      .s1_din     (s1_din),
      .s1_bm      (s1_bm),
      .s1_dout    (s1_dout)
  );

  // ------------------------------------------------------------------ host read mux
  always @* begin
    case (reg_addr[6:4])
      3'd0: begin
        case (reg_addr)
          `REG_CTRL:         reg_rdata = {12'd0, sm_run};
          `REG_STATUS:       reg_rdata = {rx_empty, rx_full, tx_empty, tx_full};
          `REG_IRQ_REG:      reg_rdata = {4'd0, btu_flags, timeout_flags, irq_flags};
          `REG_IMEM_ADDR:    reg_rdata = {9'd0, imem_addr};
          `REG_IMEM_DATA:    reg_rdata = imem_host_rd;
          `REG_OD_MASK:      reg_rdata = od_reg;
          `REG_PIN_OWNER_LO: reg_rdata = owner_lo;
          `REG_PIN_OWNER_HI: reg_rdata = {2'd0, owner_hi};
          `REG_TS_CNT:       reg_rdata = ts_cnt;
          `REG_VERSION:      reg_rdata = VERSION;
          `REG_CAPABILITY:   reg_rdata = CAPABILITY;
          `REG_EVT_REG:      reg_rdata = {12'd0, evt_flags};
          `REG_SYS_CFG:      reg_rdata = {12'd0, sys_cfg};
          default:           reg_rdata = 16'd0;
        endcase
      end
      3'd1:    reg_rdata = eng_rdata_all[15:0];
      3'd2:    reg_rdata = eng_rdata_all[31:16];
      3'd3:    reg_rdata = eng_rdata_all[47:32];
      3'd4:    reg_rdata = eng_rdata_all[63:48];
`ifdef PC_MRX_DDR
      3'd7,
`endif
      3'd5,
      3'd6:    reg_rdata = mem_rdata;
      default: reg_rdata = 16'd0;
    endcase
  end

  // ------------------------------------------------------------------ pin ownership + open drain
  // A pad is only driven while its owning engine runs: stopping (or pairing
  // away) an engine releases its uio pads to Hi-Z on the next clock.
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
      assign uio_oe_nx[p]  = run_eff[own] & (od_reg[p] ? ~raw_v : raw_oe);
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
  wire _unused_top = &{1'b0, pc_all, sm_oe_all[59:53], sm_oe_all[44:38], sm_oe_all[29:23], sm_oe_all[14:8]};

endmodule

`default_nettype wire
