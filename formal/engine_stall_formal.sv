`include "isa_defs.vh"

module engine_stall_formal(input wire clk);
  (* anyseq *) reg rst_n, run, run_nx, restart, clkdiv_rst, wide;
  (* anyseq *) reg [15:0] instr_i, ts, host_wdata;
  (* anyseq *) reg [7:0] uio_sync, uio_out_q, uio_oe_q, link_data;
  (* anyseq *) reg [4:0] gp_sync;
  (* anyseq *) reg [6:0] uo_q;
  (* anyseq *) reg [7:0] flags, tx_dma_data;
  (* anyseq *) reg [3:0] host_addr;
  (* anyseq *) reg host_clr_timeout, host_clr_btu, host_wr, rx_pop, link_empty;
  (* anyseq *) reg tx_dma_own, tx_dma_push;

  wire [5:0] pc_o;
  wire [14:0] sm_out, sm_oe;
  wire [7:0] flag_set, flag_clr;
  wire tick_o;
  wire timeout_flag, btu_flag;
  wire [15:0] host_rdata;
  wire [7:0] rx_head;
  wire rx_empty, rx_full, tx_empty, tx_full, link_req;
  wire [1:0] tx_src_o;

  wire [7:0] delay_cnt, y_reg;
  wire [11:0] div_cnt;
  wire [3:0] ss_pin, isr_cnt, osr_cnt;
  wire [15:0] pins, in_rot, prev_rot;
  wire tick_q;
  wire [9:0] shiftctrl;
  wire dp_on, dp_in, dp_lock, win_hit, rs_en, rs_edge, rs_own, rs_accept;
  proto_engine dut (.*);

  // v2: the engine tick is the registered tick_q (next-cycle run & div_cnt == 0).
  wire issue = tick_q && !restart && delay_cnt == 0;
  wire wait_inst = instr_i[15:13] == `OP_WAIT;
  wire fifo_inst = instr_i[15:13] == `OP_FIFO;
  wire polarity = instr_i[7];
  wire edge_now = in_rot[instr_i[2:0]];
  wire edge_prev = prev_rot[instr_i[2:0]];
  reg wait_condition;
  always @* begin
    case (instr_i[6:5])
      `WAIT_REL_PIN: wait_condition = in_rot[instr_i[3:0]] == polarity;
      `WAIT_ABS_PIN: wait_condition = pins[instr_i[3:0]] == polarity;
      `WAIT_IRQ:     wait_condition = flags[instr_i[2:0]] == polarity;
      `WAIT_EDGE:    wait_condition = edge_now == polarity && edge_prev != polarity;
    endcase
  end
  wire wait_stalled = issue && wait_inst && !wait_condition && (!instr_i[4] || y_reg != 0);

  wire pull = instr_i[7];
  wire threshold_met = !instr_i[6] || (pull ? osr_cnt >= 8 : isr_cnt >= 8);
  wire source_empty = (tx_src_o == 0) ? tx_empty : link_empty;
  wire fifo_stalled = issue && fifo_inst && instr_i[5] && threshold_met &&
                     (pull ? source_empty : rx_full);

  wire [1:0] ss_mode = instr_i[12:11];
  wire [15:0] ss_mask = 16'd1 << ss_pin;
  wire [15:0] pin_values = {1'b0, sm_out};
  wire [15:0] side_set_values =
      (ss_mode == `SS_TOGGLE) ? pin_values ^ ss_mask :
      (ss_mode == `SS_HIGH)   ? pin_values | ss_mask :
      (ss_mode == `SS_LOW)    ? pin_values & ~ss_mask : pin_values;
  wire completes = issue && ((wait_inst && !wait_stalled) || (fifo_inst && !fifo_stalled));
  wire toggle_wait = rst_n && issue && wait_inst && instr_i[6:5] == `WAIT_ABS_PIN &&
                     !instr_i[4] && ss_mode == `SS_TOGGLE && ss_pin < 15;

  reg [2:0] valid = 0;
  always @(posedge clk) begin
    valid <= {valid[1:0], 1'b1};
    if (!valid[0]) assume (!rst_n);
    // run follows the value announced one cycle earlier; autopush/autopull stay
    // off (they add stalls this reference does not model).
    if (valid[0] && $past(rst_n)) assume (run == $past(run_nx));
    assume (shiftctrl[1:0] == 2'b00);

    if (valid[0]) begin
      if (rst_n && dp_on && dp_lock && dp_in && win_hit)
        dpll_second_edge_ignored: assert (!rs_accept);
      if (!$past(rst_n)) begin
        reset_engine_state: assert (pc_o == 0 && sm_out == 0 && sm_oe == 0);
        reset_fifos: assert (tx_empty && rx_empty);
      end
      if ($past(rst_n && wait_stalled)) begin
        wait_holds_pc: assert (pc_o == $past(pc_o));
        wait_holds_pins: assert (sm_out == $past(sm_out) && sm_oe == $past(sm_oe));
      end
      if ($past(rst_n && fifo_stalled)) begin
        fifo_holds_pc: assert (pc_o == $past(pc_o));
        fifo_holds_pins: assert (sm_out == $past(sm_out) && sm_oe == $past(sm_oe));
      end
      if ($past(rst_n) && $past(restart))
        restart_releases_pindirs: assert (sm_oe == 0);
      if ($past(rst_n && completes))
        completion_applies_side_set: assert (sm_out == $past(side_set_values[14:0]));
    end

    if (valid[2]) begin
      dpll_rejects_second_edge: cover (rst_n && dp_on && dp_in && dp_lock && win_hit &&
                                       rs_en && rs_edge && !rs_own && !rs_accept);
      wait_stalls_then_toggles: cover (
          $past(toggle_wait && wait_stalled, 3) &&
          $past(toggle_wait && wait_stalled, 2) &&
          $past(toggle_wait && !wait_stalled) &&
          $past(instr_i, 3) == $past(instr_i, 2) && $past(instr_i, 2) == $past(instr_i) &&
          $past(ss_pin, 3) == $past(ss_pin, 2) && $past(ss_pin, 2) == $past(ss_pin) &&
          $past(pc_o, 3) == $past(pc_o, 2) && $past(pc_o, 2) == $past(pc_o) &&
          $past(sm_out, 3) == $past(sm_out, 2) && $past(sm_out, 2) == $past(sm_out) &&
          pc_o != $past(pc_o) && sm_out == $past(side_set_values[14:0]));
      blocking_push_stalls: cover (rst_n && fifo_stalled && !pull && ss_mode != `SS_NONE);
      blocking_pull_stalls: cover (rst_n && fifo_stalled && pull && ss_mode != `SS_NONE);
    end
  end
endmodule
