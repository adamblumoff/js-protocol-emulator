`include "isa_defs.vh"

module sram_port_formal(input wire clk);
  (* anyseq *) reg rst_n, en, req, we;
  (* anyseq *) reg [7:0] addr;
  (* anyseq *) reg [15:0] wdata, bm, a_dout;
  (* anyseq *) reg [1:0] tag;
  wire rd_valid, a_men, a_wen, a_ren;
  wire [1:0] rd_tag;
  wire [7:0] a_addr;
  wire [15:0] rd_data, a_din, a_bm;
  sram_port dut (.*);

  reg [2:0] valid = 0;
  wire accepted = rst_n && en && req;
  always @(posedge clk) begin
    valid <= {valid[1:0], 1'b1};
    if (!valid[0]) assume (!rst_n);
    if (valid[0]) begin
      disabled_macro_idle: assert ($past(en) || !a_men);
      registered_macro_controls: assert (
          a_men == $past(accepted) &&
          a_wen == $past(accepted && we) && a_ren == $past(accepted && !we));
      if (!$past(rst_n))
        reset_macro_payload: assert ({a_addr, a_din, a_bm} == 0);
      else if ($past(accepted))
        registered_macro_payload: assert (
            {a_addr, a_din, a_bm} == $past({addr, wdata, we ? bm : 16'd0}));
      else
        inactive_macro_payload_holds: assert ($stable({a_addr, a_din, a_bm}));
    end
    if (valid[2]) begin
      registered_read_strobe: assert (
          rd_valid == ($past(accepted && !we, 3) && $past(rst_n, 2) && $past(rst_n)));
      if (rd_valid)
        registered_read_payload: assert (rd_tag == $past(tag, 3) && rd_data == $past(a_dout));
    end
  end
endmodule

module mem_subsys_formal(input wire clk);
  (* anyseq *) reg rst_n;
  (* anyseq *) reg [15:0] s0_dout, s1_dout;
  wire sram_en, reg_wr_en, reg_rd_en, reg_rd_fx;
  wire [6:0] reg_addr;
  wire [15:0] reg_wdata;
  wire [7:0] flags, uio_eff;
  wire [3:0] rx_empty, tx_full, host_rx_rd, host_tx_wr, ticks;
  wire [31:0] rx_head_all;
  wire [15:0] rdata, rd_buf, b0_rd_data;
  wire [7:0] flag_set, flag_clr;
  wire [3:0] evt_set, dma_rx_pop, dma_tx_own, dma_tx_push;
  wire [31:0] dma_tx_data;

  wire s0_men, s0_wen, s0_ren, s1_men, s1_wen, s1_ren;
  wire [7:0] s0_addr, s1_addr;
  wire [15:0] s0_din, s0_bm, s1_din, s1_bm;
  wire [1:0] cyc;
  wire h_busy, h_ret, h_b0, h_b1, h_do_w, b0_req;
  wire rx_store, a_sreq, a_swe, b_sreq, b_swe, a_tx_push, b_tx_push;
  wire [3:0] a_tx_own, b_tx_own, a_rx_pop, b_rx_pop;
  wire [8:0] a_byte_addr, b_byte_addr;
  wire [15:0] a_cur_rd, b_cur_rd;
  wire a_busy, b_busy, a_inflight, b_inflight, a_stale, b_stale;
  wire la_armed, la_done, la_wreq;
  wire [7:0] la_waddr;
  wire [15:0] la_wword;
  mem_subsys dut (
      .\u_dma_a.byte_a (a_byte_addr), .\u_dma_b.byte_a (b_byte_addr),
      .\u_dma_a.rd_infl (a_inflight), .\u_dma_b.rd_infl (b_inflight),
      .\u_dma_a.rd_stale (a_stale), .\u_dma_b.rd_stale (b_stale),
      .*
  );

  reg past_valid = 0;
  always @(posedge clk) begin
    past_valid <= 1;
    if (!past_valid) assume (!rst_n);
  end

`ifndef DMA_RESTART
  (* anyseq *) reg enable_input, host_write, host_read, host_read_effect;
  (* anyseq *) reg [6:0] host_address;
  (* anyseq *) reg [15:0] host_data;
  (* anyseq *) reg [7:0] engine_flags, samples;
  (* anyseq *) reg [3:0] empty_fifos, full_fifos, host_pops, host_pushes, engine_ticks;
  (* anyseq *) reg [31:0] fifo_bytes;
  assign sram_en = enable_input;
  assign {reg_wr_en, reg_rd_en, reg_rd_fx} = {host_write, host_read, host_read_effect};
  assign {reg_addr, reg_wdata} = {host_address, host_data};
  assign {flags, uio_eff} = {engine_flags, samples};
  assign {rx_empty, tx_full, host_rx_rd, host_tx_wr, ticks} =
         {empty_fifos, full_fifos, host_pops, host_pushes, engine_ticks};
  assign rx_head_all = fifo_bytes;

  // Check one arbitrary FIFO against the actual engine's host-push gate.
  // Its full flag remains arbitrary up at the DMA interface.
  (* anyconst *) reg [1:0] fifo;
  wire host_tx_push;
  proto_engine tx_endpoint (
      .clk(clk), .rst_n(rst_n), .run(1'b0), .run_nx(1'b0), .restart(1'b0),
      .clkdiv_rst(1'b0), .wide(1'b0), .instr_i(16'd0), .uio_sync(8'd0),
      .gp_sync(5'd0), .uio_out_q(8'd0), .uio_oe_q(8'd0), .uo_q(7'd0),
      .ts(16'd0), .flags(8'd0), .host_clr_timeout(1'b0), .host_clr_btu(1'b0),
      .host_wr(host_tx_wr[fifo]), .host_addr(`SMREG_TX_FIFO), .host_wdata(reg_wdata),
      .rx_pop(1'b0), .tx_dma_own(dma_tx_own[fifo]), .tx_dma_push(dma_tx_push[fifo]),
      .tx_dma_data(dma_tx_data[8*fifo +: 8]), .link_empty(1'b1), .link_data(8'd0),
      .host_tx_push(host_tx_push)
  );

  wire abort_a = !sram_en || (reg_wr_en && reg_addr == `REG_DMA_A_CTRL && reg_wdata[15]);
  wire abort_b = !sram_en || (reg_wr_en && reg_addr == `REG_DMA_B_CTRL && reg_wdata[15]);
  wire stop_la = !sram_en || (reg_wr_en && reg_addr == `REG_LA_CTRL && reg_wdata[15]);
  wire [3:0] a_push = a_tx_push ? a_tx_own : 4'b0;
  wire [3:0] b_push = b_tx_push ? b_tx_own : 4'b0;

  // An isolated SRAM_ADDR write starts a Bank 0 prefetch from an idle
  // mailbox. Clock zero is the queued state, after that write's edge.
  wire idle_prefetch = reg_wr_en && reg_addr == `REG_SRAM_ADDR && !reg_wdata[8] && !h_busy;
  wire mailbox_command = (reg_wr_en && reg_addr == `REG_SRAM_ADDR) ||
                         ((reg_wr_en || reg_rd_fx) && reg_addr == `REG_SRAM_DATA);
  reg [2:0] prefetch_age;
  always @(posedge clk) begin
    if (!rst_n || !sram_en) prefetch_age <= 0;
    else if (idle_prefetch) prefetch_age <= 1;
    else if (mailbox_command) prefetch_age <= 0;
    else if (prefetch_age != 0 && prefetch_age != 7) prefetch_age <= prefetch_age + 1'b1;

    if (past_valid) begin
      bank0_slot_rotation: assert (cyc == ($past(rst_n) ? $past(cyc) + 2'd1 : 2'd0));
      bank0_requests_exclusive: assert ($onehot0({h_b0, a_sreq, b_sreq, rx_store}));
      bank0_host_slots: assert (!h_b0 || cyc == 0 || cyc == 3);
      bank0_dma_a_slot: assert (!a_sreq || cyc == 1);
      bank0_dma_b_slot: assert (!b_sreq || cyc == 2);
      bank0_grants_issued: assert (b0_req == (h_b0 || a_sreq || b_sreq || rx_store));
      dma_never_pushes_full: assert (((dma_tx_push | a_push | b_push) & tx_full) == 0);
      dma_owns_fifo_on_push: assert ((dma_tx_push & ~dma_tx_own) == 0);
      dma_channels_never_double_push: assert ((a_push & b_push) == 0);
      host_and_dma_never_double_push: assert (!(dma_tx_push[fifo] && host_tx_push));
      if (abort_a)
        dma_a_abort_suppresses_actions: assert (!a_sreq && !a_tx_push && a_rx_pop == 0 && !evt_set[0]);
      if (abort_b)
        dma_b_abort_suppresses_actions: assert (!b_sreq && !b_tx_push && b_rx_pop == 0 && !evt_set[1]);
      if (stop_la)
        la_stop_suppresses_write_and_done: assert (!la_wreq && !la_done);
      if (la_armed)
        la_excludes_host_bank1: assert (!h_b1);
      if ($past(rst_n && sram_en && la_armed)) begin
        la_exclusive_macro_access: assert (!s1_ren && s1_men == $past(la_wreq));
        if (s1_men)
          la_macro_write_payload: assert (s1_wen && s1_bm == 16'hffff &&
                                          {s1_addr, s1_din} == $past({la_waddr, la_wword}));
      end
      if ($past(rst_n && sram_en && a_sreq && a_swe))
        dma_a_write_mask: assert (s0_men && s0_wen && !s0_ren &&
            s0_addr == $past(a_byte_addr[8:1]) &&
            s0_bm == ($past(a_byte_addr[0]) ? 16'hff00 : 16'h00ff));
      if ($past(rst_n && sram_en && b_sreq && b_swe))
        dma_b_write_mask: assert (s0_men && s0_wen && !s0_ren &&
            s0_addr == $past(b_byte_addr[8:1]) &&
            s0_bm == ($past(b_byte_addr[0]) ? 16'hff00 : 16'h00ff));
      if (prefetch_age == 7)
        bank0_prefetch_within_six: assert (!h_busy);
      if ($past(rst_n && h_ret && prefetch_age != 0))
        bank0_prefetch_captures_word: assert (rd_buf == $past(b0_rd_data));

      bank0_prefetch_worst_phase: cover (prefetch_age == 7 && $past(h_ret) && !h_busy);
      dma_writes_low_byte: cover (s0_wen && s0_bm == 16'h00ff);
      dma_writes_high_byte: cover (s0_wen && s0_bm == 16'hff00);
      dma_push_while_host_requests_same_fifo: cover (dma_tx_push[fifo] && host_tx_wr[fifo] && !host_tx_push);
      la_writes_exclusively_bank1: cover (s1_wen && $past(la_armed) && !s1_ren);
      host_bank1_rejected_while_la_armed: cover (
          la_armed && !h_b1 && reg_addr == `REG_SRAM_STATUS && rdata[3] &&
          $past(reg_wr_en && la_armed && reg_addr == `REG_SRAM_ADDR && reg_wdata[8], 2));
    end
  end
`else
  (* anyconst *) reg channel_b, abort_inflight, explicit_abort;
  localparam [3:0] BASE = 0, LEN = 1, START = 2, WAIT_SLOT = 3, INFLIGHT = 4,
                   RESTART = 5, CHECK_DONE = 6;
  reg [3:0] phase, age;
  reg [4:0] elapsed, pushes;
  wire [1:0] target_slot = channel_b ? 2'd2 : 2'd1;
  wire [6:0] ctrl_addr = channel_b ? `REG_DMA_B_CTRL : `REG_DMA_A_CTRL;
  wire busy = channel_b ? b_busy : a_busy;
  wire inflight = channel_b ? b_inflight : a_inflight;
  wire stale = channel_b ? b_stale : a_stale;
  wire [15:0] dma_cur = channel_b ? b_cur_rd : a_cur_rd;
  wire stop_now = (phase == WAIT_SLOT && cyc == target_slot && !abort_inflight) ||
                  phase == INFLIGHT;

  assign sram_en = !stop_now || explicit_abort;
  assign reg_wr_en = phase <= START || phase == RESTART || (stop_now && explicit_abort);
  assign reg_addr = ctrl_addr + (phase == BASE ? 7'd1 : (phase == LEN ? 7'd2 : 7'd0));
  assign reg_wdata = phase == BASE ? 16'd1 : (phase == LEN ? 16'd1 :
                     (stop_now ? 16'h8004 : 16'h2004));
  assign {reg_rd_en, reg_rd_fx, flags, uio_eff, tx_full, host_rx_rd, host_tx_wr, ticks} = 0;
  assign {rx_empty, rx_head_all} = {4'hf, 32'd0};

  always @(posedge clk) begin
    if (past_valid) assume (rst_n);

    if (!rst_n) begin
      phase <= BASE;
      age <= 0;
      pushes <= 0;
      elapsed <= 0;
    end else begin
      elapsed <= elapsed + 5'd1;
      case (phase)
        BASE, LEN, START, INFLIGHT, RESTART: phase <= phase + 4'd1;
        WAIT_SLOT: if (busy && cyc == target_slot)
          phase <= abort_inflight ? INFLIGHT : RESTART;
        CHECK_DONE: if (age != 15) age <= age + 4'd1;
        default: ;
      endcase
      if (phase == CHECK_DONE && dma_tx_push[0]) pushes <= pushes + 5'd1;
    end

    if (past_valid) begin
      if (stop_now && busy) begin
        abort_is_on_intended_cycle: assert (inflight == abort_inflight);
        abort_sends_no_request: assert (!a_sreq && !b_sreq);
      end
      if (phase == RESTART) begin
        dma_clears_busy_after_abort: assert (!busy);
        dma_no_phantom_inflight: assert (abort_inflight || (!inflight && !stale));
      end
      if (elapsed == 25)
        dma_restart_completes: assert (phase == CHECK_DONE && dma_cur == 16'h2001 &&
                                       pushes == 1 && !inflight && !stale);

      dma_disable_in_request_slot: cover (stop_now && !explicit_abort && !abort_inflight && busy);
      dma_disable_with_read_inflight: cover (stop_now && !explicit_abort && inflight);
      dma_a_restarts_after_slot_disable: cover (
          phase == CHECK_DONE && age == 13 && !channel_b && !explicit_abort && !abort_inflight &&
          dma_cur == 16'h2001 && pushes == 1);
      dma_b_restarts_after_slot_disable: cover (
          phase == CHECK_DONE && age == 13 && channel_b && !explicit_abort && !abort_inflight &&
          dma_cur == 16'h2001 && pushes == 1);
      dma_restarts_after_inflight_disable: cover (
          phase == CHECK_DONE && age == 13 && !explicit_abort && abort_inflight &&
          dma_cur == 16'h2001 && pushes == 1);
      dma_restarts_after_explicit_abort: cover (
          phase == CHECK_DONE && age == 13 && explicit_abort &&
          dma_cur == 16'h2001 && pushes == 1);
    end
  end
`endif
endmodule
