/*
 * ProtoCore v2 memory subsystem (registers 0x50..0x6F).
 *
 *  - Two sram_port boundary-flop wrappers driving the hardened macros
 *    instantiated in the Tiny Tapeout wrapper (sram0 = bank 0, sram1 = bank 1).
 *  - Bank 0 (packets / descriptors): static 4-slot arbiter, slot = cyc[1:0]:
 *      slot 0: host mailbox, slot 1: DMA-A, slot 2: DMA-B, slot 3: host mailbox.
 *    Each requester sees its own slots only, so latency is fixed and
 *    independent of other traffic. A read issued in cycle t returns in t+3.
 *  - Bank 1 (logic analyzer): owned by the analyzer while it is armed (one
 *    write per clock), otherwise by the host mailbox (every clock).
 *  - Host mailbox: SRAM_ADDR ([8] bank, [7:0] word) sets the pointer and
 *    prefetches into rd_buf; SRAM_DATA reads return rd_buf at once (so the
 *    24-bit SPI frame works), then increment the pointer and prefetch; SRAM_DATA
 *    writes queue one word, increment and prefetch. The pointer wraps inside
 *    its bank. SRAM_STATUS: [0] busy (write or prefetch outstanding),
 *    [1] rd_underrun (SRAM_DATA read while busy, W1C), [2] la_locked,
 *    [3] dropped (access lost: queued write overwritten, bank 1 locked, or
 *    sram_en = 0; W1C).
 *  - SYS_CFG.sram_en = 0 keeps both macros at A_MEN = 0 and holds the DMA
 *    channels and the analyzer idle, so v1 behaviour cannot be disturbed.
 */

`default_nettype none
`timescale 1ns / 1ps
`include "isa_defs.vh"

module mem_subsys (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        sram_en,
    // host register port
    input  wire [6:0]  reg_addr,
    input  wire [15:0] reg_wdata,
    input  wire        reg_wr_en,
    input  wire        reg_rd_en,
    input  wire        reg_rd_fx,
    output reg  [15:0] rdata,
    // flags {evt, irq}
    input  wire [7:0]  flags,
    output wire [7:0]  flag_set,
    output wire [7:0]  flag_clr,
    output wire [3:0]  evt_set,      // DMA_A_DONE, DMA_B_DONE, LA_DONE, CRC32_OK
    // engine FIFOs
    input  wire [3:0]  rx_empty,
    input  wire [31:0] rx_head_all,
    input  wire [3:0]  tx_full,
    input  wire [3:0]  host_rx_rd,
    input  wire [3:0]  host_tx_wr,
    output wire [3:0]  dma_rx_pop,
    output wire [3:0]  dma_tx_own,
    output wire [3:0]  dma_tx_push,
    output wire [31:0] dma_tx_data,
    // logic analyzer sources
    input  wire [3:0]  ticks,
    input  wire [7:0]  uio_eff,
`ifdef PC_MRX_DDR
    input  wire [7:0]  mrx_rise, mrx_fall,
`endif
    // SRAM macro pins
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

  // ---------------------------------------------------------------- register strobes
  function wr_at;
    input       we;
    input [6:0] ra;
    input [6:0] a;
    begin
      wr_at = we & (ra == a);
    end
  endfunction

  wire wr_saddr  = wr_at(reg_wr_en, reg_addr, `REG_SRAM_ADDR);
  wire wr_sdata  = wr_at(reg_wr_en, reg_addr, `REG_SRAM_DATA);
  wire wr_sstat  = wr_at(reg_wr_en, reg_addr, `REG_SRAM_STATUS);
  wire cap_sdata = reg_rd_en & (reg_addr == `REG_SRAM_DATA);
  wire fx_sdata  = reg_rd_fx & (reg_addr == `REG_SRAM_DATA);

  // ---------------------------------------------------------------- slot counter
  reg [1:0] cyc;
  always @(posedge clk) begin
    if (!rst_n) cyc <= 2'd0;
    else        cyc <= cyc + 2'd1;
  end
  wire host_slot0 = (cyc == 2'd0) | (cyc == 2'd3);

  // ---------------------------------------------------------------- CRC-32 unit
  wire [15:0] crc_ctrl_rd;
  wire [31:0] crc_poly;
  wire [31:0] crc_res;
  wire [31:0] crc_val;
  wire [1:0]  crc_src;
  wire        crc_append;
  wire        crc_busy;
  wire        crc_match;
  wire [31:0] crc_fcs;
  wire        a_crc_init;
  wire        a_crc_feed;
  wire [7:0]  a_crc_byte;
  wire        b_crc_init;
  wire        b_crc_feed;
  wire [7:0]  b_crc_byte;
  wire        crc_a = (crc_src == 2'd1);
  wire        crc_b = (crc_src == 2'd2);

  wire        crc_rx = (crc_src == 2'd3);
  wire        rx_init, rx_feed, rx_store;
  wire [7:0]  rx_octet, rx_payload;
  wire [8:0]  rx_addr;
  wire [15:0] rx_ctrl, rx_head, rx_good, rx_bad, rx_drops, rx_type, rx_filtered;

  crc32_unit u_crc (
      .clk       (clk),
      .rst_n     (rst_n),
      .wr_ctrl   (wr_at(reg_wr_en, reg_addr, `REG_CRC32_CTRL)),
      .wr_poly_lo(wr_at(reg_wr_en, reg_addr, `REG_CRC32_POLY_LO)),
      .wr_poly_hi(wr_at(reg_wr_en, reg_addr, `REG_CRC32_POLY_HI)),
      .wr_res_lo (wr_at(reg_wr_en, reg_addr, `REG_CRC32_RES_LO)),
      .wr_res_hi (wr_at(reg_wr_en, reg_addr, `REG_CRC32_RES_HI)),
      .wdata     (reg_wdata),
      .ctrl_rd   (crc_ctrl_rd),
      .poly      (crc_poly),
      .res       (crc_res),
      .val       (crc_val),
      .src       (crc_src),
      .append_fcs(crc_append),
      .dma_init  ((crc_a & a_crc_init) | (crc_b & b_crc_init) | (crc_rx & rx_init)),
      .feed      ((crc_a & a_crc_feed) | (crc_b & b_crc_feed) | (crc_rx & rx_feed)),
      .feed_byte (crc_rx ? rx_octet : crc_b ? b_crc_byte : a_crc_byte),
      .busy      (crc_busy),
      .match     (crc_match),
      .fcs       (crc_fcs)
  );

  // ---------------------------------------------------------------- bank 0 read return
  wire        b0_rd_valid;
  wire [1:0]  b0_rd_tag;
  wire [15:0] b0_rd_data;

  // ---------------------------------------------------------------- DMA channels
  wire [15:0] a_ctrl_rd, a_base_rd, a_len_rd, a_cur_rd;
  wire [15:0] b_ctrl_rd, b_base_rd, b_len_rd, b_cur_rd;
  wire [7:0]  a_flag_clr, a_flag_set, b_flag_clr, b_flag_set;
  wire        a_done, a_crc_ok, b_done, b_crc_ok;
  wire [3:0]  a_rx_pop, a_tx_own, b_rx_pop, b_tx_own;
  wire        a_tx_push, b_tx_push;
  wire [7:0]  a_tx_data, b_tx_data;
  wire [1:0]  a_sm, b_sm;
  wire        a_busy, b_busy, a_tx, b_tx;
  wire        a_sreq, a_swe, b_sreq, b_swe;
  wire [7:0]  a_saddr, b_saddr;
  wire [15:0] a_swdata, a_sbm, b_swdata, b_sbm;
  wire        b_inhibit = a_busy & (a_sm == b_sm) & (a_tx == b_tx);

  dma_engine u_dma_a (
      .clk         (clk),
      .rst_n       (rst_n),
      .en          (sram_en),
      .wr_ctrl     (wr_at(reg_wr_en, reg_addr, `REG_DMA_A_CTRL)),
      .wr_base     (wr_at(reg_wr_en, reg_addr, `REG_DMA_A_BASE)),
      .wr_len      (wr_at(reg_wr_en, reg_addr, `REG_DMA_A_LEN)),
      .wr_cur      (wr_at(reg_wr_en, reg_addr, `REG_DMA_A_CUR)),
      .wdata       (reg_wdata),
      .ctrl_rd     (a_ctrl_rd),
      .base_rd     (a_base_rd),
      .len_rd      (a_len_rd),
      .cur_rd      (a_cur_rd),
      .flags       (flags),
      .flag_clr    (a_flag_clr),
      .flag_set    (a_flag_set),
      .done_pulse  (a_done),
      .crc_ok_pulse(a_crc_ok),
      .rx_empty    (rx_empty),
      .rx_head_all (rx_head_all),
      .tx_full     (tx_full),
      .host_rx_rd  (host_rx_rd),
      .host_tx_wr  (host_tx_wr),
      .inhibit     (1'b0),
      .rx_pop      (a_rx_pop),
      .tx_own      (a_tx_own),
      .tx_push     (a_tx_push),
      .tx_data     (a_tx_data),
      .sm_o        (a_sm),
      .busy_o      (a_busy),
      .tx_o        (a_tx),
      .slot        (cyc == 2'd1),
      .sreq        (a_sreq),
      .swe         (a_swe),
      .saddr       (a_saddr),
      .swdata      (a_swdata),
      .sbm         (a_sbm),
      .rd_valid    (b0_rd_valid & (b0_rd_tag == 2'd1)),
      .rd_data     (b0_rd_data),
      .crc_attached(crc_a),
      .crc_append  (crc_append),
      .crc_busy    (crc_busy),
      .crc_match   (crc_match),
      .crc_fcs     (crc_fcs),
      .crc_init    (a_crc_init),
      .crc_feed    (a_crc_feed),
      .crc_byte    (a_crc_byte)
  );

  dma_engine u_dma_b (
      .clk         (clk),
      .rst_n       (rst_n),
      .en          (sram_en),
      .wr_ctrl     (wr_at(reg_wr_en, reg_addr, `REG_DMA_B_CTRL)),
      .wr_base     (wr_at(reg_wr_en, reg_addr, `REG_DMA_B_BASE)),
      .wr_len      (wr_at(reg_wr_en, reg_addr, `REG_DMA_B_LEN)),
      .wr_cur      (wr_at(reg_wr_en, reg_addr, `REG_DMA_B_CUR)),
      .wdata       (reg_wdata),
      .ctrl_rd     (b_ctrl_rd),
      .base_rd     (b_base_rd),
      .len_rd      (b_len_rd),
      .cur_rd      (b_cur_rd),
      .flags       (flags),
      .flag_clr    (b_flag_clr),
      .flag_set    (b_flag_set),
      .done_pulse  (b_done),
      .crc_ok_pulse(b_crc_ok),
      .rx_empty    (rx_empty),
      .rx_head_all (rx_head_all),
      .tx_full     (tx_full),
      .host_rx_rd  (host_rx_rd),
      .host_tx_wr  (host_tx_wr),
      .inhibit     (b_inhibit),
      .rx_pop      (b_rx_pop),
      .tx_own      (b_tx_own),
      .tx_push     (b_tx_push),
      .tx_data     (b_tx_data),
      .sm_o        (b_sm),
      .busy_o      (b_busy),
      .tx_o        (b_tx),
      .slot        (cyc == 2'd2),
      .sreq        (b_sreq),
      .swe         (b_swe),
      .saddr       (b_saddr),
      .swdata      (b_swdata),
      .sbm         (b_sbm),
      .rd_valid    (b0_rd_valid & (b0_rd_tag == 2'd2)),
      .rd_data     (b0_rd_data),
      .crc_attached(crc_b),
      .crc_append  (crc_append),
      .crc_busy    (crc_busy),
      .crc_match   (crc_match),
      .crc_fcs     (crc_fcs),
      .crc_init    (b_crc_init),
      .crc_feed    (b_crc_feed),
      .crc_byte    (b_crc_byte)
  );

  // DMA-A wins a FIFO both channels target in the same direction (B is inhibited).
  wire [3:0] b_tx_own_eff = b_tx_own & ~a_tx_own;
  assign dma_rx_pop  = a_rx_pop | b_rx_pop;
  assign dma_tx_own  = a_tx_own | b_tx_own_eff;

  genvar k;
  generate
    for (k = 0; k < 4; k = k + 1) begin : g_txp
      assign dma_tx_push[k]         = a_tx_own[k] ? a_tx_push : (b_tx_own_eff[k] & b_tx_push);
      assign dma_tx_data[8*k +: 8]  = a_tx_own[k] ? a_tx_data : b_tx_data;
    end
  endgenerate

  // ---------------------------------------------------------------- logic analyzer
  wire [15:0] la_ctrl_rd, la_presc_rd, la_trig_rd, la_post_rd, la_status_rd;
  wire        la_armed;
  wire        la_wreq;
  wire [7:0]  la_waddr;
  wire [15:0] la_wword;
  wire        la_done;

  logic_analyzer u_la (
      .clk       (clk),
      .rst_n     (rst_n),
      .en        (sram_en),
      .wr_ctrl   (wr_at(reg_wr_en, reg_addr, `REG_LA_CTRL)),
      .wr_presc  (wr_at(reg_wr_en, reg_addr, `REG_LA_PRESC)),
      .wr_trig   (wr_at(reg_wr_en, reg_addr, `REG_LA_TRIG)),
      .wr_post   (wr_at(reg_wr_en, reg_addr, `REG_LA_POST)),
      .wdata     (reg_wdata),
      .ctrl_rd   (la_ctrl_rd),
      .presc_rd  (la_presc_rd),
      .trig_rd   (la_trig_rd),
      .post_rd   (la_post_rd),
      .status_rd (la_status_rd),
      .ticks     (ticks),
      .uio_eff   (uio_eff),
      .irq_flags (flags[3:0]),
      .flags     (flags),
      .armed_o   (la_armed),
      .wreq      (la_wreq),
      .waddr     (la_waddr),
      .wword     (la_wword),
      .done_pulse(la_done)
  );

  // ---------------------------------------------------------------- host mailbox
  reg [8:0]  h_addr;
  reg        h_wpend;
  reg [8:0]  h_waddr;
  reg [15:0] h_wdata;
  reg        h_rpend;
  reg [8:0]  h_raddr;
  reg        h_rinfl;
  reg        h_rbank;
  reg [15:0] rd_buf;
  reg        underrun;
  reg        dropped;
  reg        cap_busy;

  wire       h_busy   = h_wpend | h_rpend | h_rinfl;
  wire [8:0] h_inc    = {h_addr[8], h_addr[7:0] + 8'd1};

  // which access the host mailbox presents this cycle (writes first, in order)
  wire       h_do_w   = h_wpend;
  wire       h_bank   = h_do_w ? h_waddr[8] : h_raddr[8];
  wire       h_want   = h_wpend | (h_rpend & ~h_rinfl);
  wire       h_lock   = h_bank & la_armed;
  wire       h_can    = sram_en & ~h_lock & (h_bank ? 1'b1 : host_slot0);
  wire       h_issue  = h_want & h_can;
  wire       h_drop   = h_want & (~sram_en | h_lock);
  wire [7:0] h_saddr  = h_do_w ? h_waddr[7:0] : h_raddr[7:0];

  // bank 1 read return
  wire        b1_rd_valid;
  wire [1:0]  b1_rd_tag;
  wire [15:0] b1_rd_data;
  wire        h_ret = h_rinfl & (h_rbank ? b1_rd_valid
                                         : (b0_rd_valid & ((b0_rd_tag == 2'd0) | (b0_rd_tag == 2'd3))));

  always @(posedge clk) begin
    if (!rst_n) begin
      h_addr   <= 9'd0;
      h_wpend  <= 1'b0;
      h_waddr  <= 9'd0;
      h_wdata  <= 16'd0;
      h_rpend  <= 1'b0;
      h_raddr  <= 9'd0;
      h_rinfl  <= 1'b0;
      h_rbank  <= 1'b0;
      rd_buf   <= 16'd0;
      underrun <= 1'b0;
      dropped  <= 1'b0;
      cap_busy <= 1'b0;
    end else begin
      // service the queue (one access per clock)
      if (h_issue) begin
        if (h_do_w) begin
          h_wpend <= 1'b0;
        end else begin
          h_rpend <= 1'b0;
          h_rinfl <= 1'b1;
          h_rbank <= h_raddr[8];
        end
      end else if (h_drop) begin
        dropped <= 1'b1;
        if (h_do_w) h_wpend <= 1'b0;
        else        h_rpend <= 1'b0;
      end
      if (h_ret) begin
        rd_buf  <= h_rbank ? b1_rd_data : b0_rd_data;
        h_rinfl <= 1'b0;
      end

      // host commands (override the queue updates above)
      if (cap_sdata) cap_busy <= h_busy;
      if (wr_saddr) begin
        h_addr  <= reg_wdata[8:0];
        h_raddr <= reg_wdata[8:0];
        h_rpend <= 1'b1;
      end else if (fx_sdata) begin
        if (cap_sdata ? h_busy : cap_busy) underrun <= 1'b1;
        h_addr  <= h_inc;
        h_raddr <= h_inc;
        h_rpend <= 1'b1;
      end else if (wr_sdata) begin
        if (h_wpend & ~(h_issue & h_do_w)) dropped <= 1'b1;
        h_wpend <= 1'b1;
        h_waddr <= h_addr;
        h_wdata <= reg_wdata;
        h_addr  <= h_inc;
        h_raddr <= h_inc;
        h_rpend <= 1'b1;
      end
      if (wr_sstat) begin
        if (reg_wdata[1]) underrun <= 1'b0;
        if (reg_wdata[3]) dropped  <= 1'b0;
      end
    end
  end

  // A queued Manchester byte can use an unused DMA-B slot. No other
  // requester ever waits for the receiver, including on host readback.
`ifdef PC_MRX_DDR
  wire [15:0] rx_debug;
`endif
  manchester_rx u_mrx (
`ifdef PC_MRX_DDR
      .pins(mrx_rise), .pins_fall(mrx_fall), .crc_value(crc_val),
      .debug_addr(reg_addr[2:0]), .debug_data(rx_debug),
      .trace_seek(wr_at(reg_wr_en, reg_addr, 7'h75)),
      .trace_next(reg_rd_fx && reg_addr == 7'h76),
`else
      .pins(uio_eff),
`endif
      .clk(clk), .rst_n(rst_n), .en(sram_en && crc_rx),
      .wr_ctrl(wr_at(reg_wr_en, reg_addr, `REG_MRX_CTRL)),
      .wr_type(wr_at(reg_wr_en, reg_addr, `REG_MRX_TYPE)),
      .ethertype(rx_type), .filtered(rx_filtered),
      .pop(wr_at(reg_wr_en, reg_addr, `REG_MRX_HEAD) && reg_wdata[0]),
      .wdata(reg_wdata), .ctrl_rd(rx_ctrl), .head_rd(rx_head),
      .good(rx_good), .bad(rx_bad), .drops(rx_drops),
      .crc_match(crc_match), .init_crc(rx_init), .feed_crc(rx_feed), .octet(rx_octet),
      .slot(cyc == 2 && !b_sreq), .store(rx_store), .byte_addr(rx_addr), .payload(rx_payload)
  );

  // ---------------------------------------------------------------- bank 0 arbiter
  reg        b0_req;
  reg        b0_we;
  reg [7:0]  b0_addr;
  reg [15:0] b0_wdata;
  reg [15:0] b0_bm;
  wire       h_b0 = h_issue & ~h_bank;

  always @* begin
    b0_req   = 1'b0;
    b0_we    = 1'b0;
    b0_addr  = h_saddr;
    b0_wdata = h_wdata;
    b0_bm    = 16'hFFFF;
    case (cyc)
      2'd1: begin
        b0_req   = a_sreq;
        b0_we    = a_swe;
        b0_addr  = a_saddr;
        b0_wdata = a_swdata;
        b0_bm    = a_sbm;
      end
      2'd2: begin
        b0_req   = b_sreq | rx_store;
        b0_we    = b_swe | rx_store;
        b0_addr  = rx_store ? rx_addr[8:1] : b_saddr;
        b0_wdata = rx_store ? {2{rx_payload}} : b_swdata;
        b0_bm    = rx_store ? (rx_addr[0] ? 16'hFF00 : 16'h00FF) : b_sbm;
      end
      default: begin
        b0_req = h_b0;
        b0_we  = h_do_w;
      end
    endcase
  end

  sram_port u_port0 (
      .clk     (clk),
      .rst_n   (rst_n),
      .en      (sram_en),
      .req     (b0_req),
      .we      (b0_we),
      .addr    (b0_addr),
      .wdata   (b0_wdata),
      .bm      (b0_bm),
      .tag     (cyc),
      .rd_valid(b0_rd_valid),
      .rd_tag  (b0_rd_tag),
      .rd_data (b0_rd_data),
      .a_men   (s0_men),
      .a_wen   (s0_wen),
      .a_ren   (s0_ren),
      .a_addr  (s0_addr),
      .a_din   (s0_din),
      .a_bm    (s0_bm),
      .a_dout  (s0_dout)
  );

  // ---------------------------------------------------------------- bank 1 owner mux
  wire       h_b1   = h_issue & h_bank;
  wire       b1_req = la_armed ? la_wreq : h_b1;

  sram_port u_port1 (
      .clk     (clk),
      .rst_n   (rst_n),
      .en      (sram_en),
      .req     (b1_req),
      .we      (la_armed | h_do_w),
      .addr    (la_armed ? la_waddr : h_saddr),
      .wdata   (la_armed ? la_wword : h_wdata),
      .bm      (16'hFFFF),
      .tag     (2'd0),
      .rd_valid(b1_rd_valid),
      .rd_tag  (b1_rd_tag),
      .rd_data (b1_rd_data),
      .a_men   (s1_men),
      .a_wen   (s1_wen),
      .a_ren   (s1_ren),
      .a_addr  (s1_addr),
      .a_din   (s1_din),
      .a_bm    (s1_bm),
      .a_dout  (s1_dout)
  );

  // ---------------------------------------------------------------- outputs
  assign flag_set = a_flag_set | b_flag_set;
  assign flag_clr = a_flag_clr | b_flag_clr;
  assign evt_set  = {(a_crc_ok | b_crc_ok), la_done, b_done, a_done};

  always @* begin
    case (reg_addr)
      `REG_SRAM_ADDR:     rdata = {7'd0, h_addr};
      `REG_SRAM_DATA:     rdata = rd_buf;
      `REG_SRAM_STATUS:   rdata = {12'd0, dropped, la_armed, underrun, h_busy};
      `REG_DMA_A_CTRL:    rdata = a_ctrl_rd;
      `REG_DMA_A_BASE:    rdata = a_base_rd;
      `REG_DMA_A_LEN:     rdata = a_len_rd;
      `REG_DMA_A_CUR:     rdata = a_cur_rd;
      `REG_DMA_B_CTRL:    rdata = b_ctrl_rd;
      `REG_DMA_B_BASE:    rdata = b_base_rd;
      `REG_DMA_B_LEN:     rdata = b_len_rd;
      `REG_DMA_B_CUR:     rdata = b_cur_rd;
      `REG_CRC32_CTRL:    rdata = crc_ctrl_rd;
      `REG_CRC32_POLY_LO: rdata = crc_poly[15:0];
      `REG_CRC32_POLY_HI: rdata = crc_poly[31:16];
      `REG_CRC32_RES_LO:  rdata = crc_res[15:0];
      `REG_CRC32_RES_HI:  rdata = crc_res[31:16];
      `REG_CRC32_VAL_LO:  rdata = crc_val[15:0];
      `REG_CRC32_VAL_HI:  rdata = crc_val[31:16];
`ifdef PC_MRX_DDR
      7'h70, 7'h71, 7'h72, 7'h73, 7'h74, 7'h75, 7'h76, 7'h77: rdata = rx_debug;
`endif
      `REG_MRX_CTRL:      rdata = rx_ctrl;
      `REG_MRX_HEAD:      rdata = rx_head;
      `REG_MRX_GOOD:      rdata = rx_good;
      `REG_MRX_BAD:       rdata = rx_bad;
      `REG_MRX_DROPS:     rdata = rx_drops;
      `REG_MRX_TYPE:      rdata = rx_type;
      `REG_MRX_FILTERED:  rdata = rx_filtered;
      `REG_LA_CTRL:       rdata = la_ctrl_rd;
      `REG_LA_PRESC:      rdata = la_presc_rd;
      `REG_LA_TRIG:       rdata = la_trig_rd;
      `REG_LA_POST:       rdata = la_post_rd;
      `REG_LA_STATUS:     rdata = la_status_rd;
      default:            rdata = 16'd0;
    endcase
  end

  wire _unused_mem = &{1'b0, b1_rd_tag, b_busy};

endmodule

`default_nettype wire
