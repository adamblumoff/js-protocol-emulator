`include "isa_defs.vh"

module protocore_safety_formal(input wire clk);
  (* anyseq *) reg rst_n;
  (* anyseq *) reg [7:0] ui_in, uio_in;
  (* anyseq *) reg [15:0] s0_dout, s1_dout;

  wire [7:0] uo_out, uio_out, uio_oe;
  wire [15:0] od_reg, owner_lo;
  wire [3:0] sm_run, sys_cfg, run_eff, bank_busy, bank_we;
  wire [6:0] reg_addr, imem_addr;
  wire [15:0] reg_wdata, imem_host_rd;
  wire reg_wr_en, reg_rd_en, reg_rd_fx;
  wire [63:0] bank_q_all, instr;
  wire [23:0] pc_all;
  wire [59:0] sm_oe_all;
  wire [19:0] bank_addr;
  wire s0_men, s0_wen, s0_ren, s1_men, s1_wen, s1_ren;
  wire [7:0] s0_addr, s1_addr;
  wire [15:0] s0_din, s0_bm, s1_din, s1_bm;

  protocore_top dut (
      .\g_eng[0].we_k (bank_we[0]), .\g_eng[1].we_k (bank_we[1]),
      .\g_eng[2].we_k (bank_we[2]), .\g_eng[3].we_k (bank_we[3]),
      .\g_eng[0].raddr_k (bank_addr[4:0]), .\g_eng[1].raddr_k (bank_addr[9:5]),
      .\g_eng[2].raddr_k (bank_addr[14:10]), .\g_eng[3].raddr_k (bank_addr[19:15]),
      .\g_eng[0].instr_k (instr[15:0]), .\g_eng[1].instr_k (instr[31:16]),
      .\g_eng[2].instr_k (instr[47:32]), .\g_eng[3].instr_k (instr[63:48]),
      .*
  );

  wire [3:0] expected_run = sm_run & ~{sys_cfg[2], 1'b0, sys_cfg[1], 1'b0};
  wire [1:0] host_bank = imem_addr[6:5];
  wire host_imem_write = reg_wr_en && reg_addr == `REG_IMEM_DATA;

  reg past_valid = 0;
  always @(posedge clk) begin
    past_valid <= 1;
    if (!past_valid) assume (!rst_n);
    if (past_valid) begin
      if (!$past(rst_n)) begin
        reset_pad_enable: assert (uio_oe == 0);
        reset_pad_value: assert (uio_out == 0);
        reset_dedicated_outputs: assert (uo_out[7:1] == 0);
      end
      if (!$past(sys_cfg[0])) begin
        sram_off_bank0_idle: assert (!s0_men && !s0_wen && !s0_ren);
        sram_off_bank1_idle: assert (!s1_men && !s1_wen && !s1_ren);
      end
      paired_partners_disabled: assert (run_eff == expected_run);
      host_reads_only_target_idle_bank: assert (imem_host_rd ==
          (bank_busy[host_bank] ? 16'd0 : bank_q_all[16*host_bank +: 16]));
    end
  end

  for (genvar pin = 0; pin < 8; pin = pin + 1) begin : g_pad
    wire owner_running = expected_run[owner_lo[2*pin +: 2]];
    always @(posedge clk) begin
      // Pad outputs reflect the configuration sampled at their register edge.
      if (past_valid && $past(rst_n && od_reg[pin]))
        open_drain_never_high: assert (!uio_out[pin]);
      if (past_valid && $past(rst_n && !owner_running))
        stopped_or_paired_away_pad_released: assert (!uio_oe[pin]);
    end
  end

  for (genvar bank = 0; bank < 4; bank = bank + 1) begin : g_bank
    localparam integer PAIR_BASE = bank & ~1;
    wire paired = sys_cfg[1+bank/2];
    wire [5:0] own_pc = pc_all[6*bank +: 6];
    wire [5:0] even_pc = pc_all[6*PAIR_BASE +: 6];
    wire borrower_running = (bank % 2 == 1 && paired) ?
                            expected_run[PAIR_BASE] : expected_run[bank];
    wire [4:0] fetch_addr = (bank % 2 == 1 && paired) ? even_pc[4:0] : own_pc[4:0];
    wire [15:0] own_word = bank_q_all[16*bank +: 16];
    wire [15:0] paired_word = bank_q_all[16*(PAIR_BASE+1) +: 16];
    wire [15:0] expected_instr = (bank % 2 == 0 && paired && own_pc[5]) ?
                                 paired_word : own_word;

    always @(posedge clk) begin
      if (past_valid) begin
        bank_write_isolation: assert (bank_we[bank] ==
            (host_imem_write && (sys_cfg[3] || host_bank == bank)));
        bank_borrower_tracking: assert (bank_busy[bank] == borrower_running);
        bank_address_isolation: assert (bank_addr[5*bank +: 5] ==
            (borrower_running ? fetch_addr : imem_addr[4:0]));
        pair_fetch_bank_select: assert (instr[16*bank +: 16] ==
            (expected_run[bank] ? expected_instr : 16'd0));
      end
    end
  end

`ifdef COVER_PROGRAM
  // Run a broadcast open-drain program or distinct lower/upper pair words
  // through the real fetch and execution datapaths.
  (* anyconst *) reg paired_program;
  reg [3:0] phase;
  reg hold_phase, cover_write;
  reg [6:0] cover_addr;
  reg [15:0] cover_data;
  always @* begin
    hold_phase = 0;
    cover_write = 1;
    cover_addr = `REG_CTRL;
    cover_data = 1;
    if (paired_program) begin
      case (phase)
        0: begin cover_addr = `REG_SYS_CFG; cover_data = 0; end
        1: begin cover_addr = `REG_IMEM_DATA; cover_data = 16'h0020; end // JMP 32
        2: begin cover_addr = `REG_IMEM_ADDR; cover_data = 32; end
        3: begin cover_addr = `REG_IMEM_DATA; cover_data = 16'he022; end // SET PINDIRS, 2
        4: begin cover_addr = `REG_IMEM_DATA; cover_data = 16'h0000; end // JMP 0
        5: begin cover_addr = `REG_PIN_OWNER_LO; cover_data = 4; end
        6: cover_data = 2;
        7: begin cover_write = 0; hold_phase = !uio_oe[1]; end
        8: begin cover_addr = `REG_SYS_CFG; cover_data = 2; end
        9: cover_data = 3;
        default: begin cover_write = 0; hold_phase = 1; end
      endcase
    end else begin
      case (phase)
        0: begin cover_addr = `REG_IMEM_DATA; cover_data = 16'he000; end // SET PINS, 0
        1: begin cover_addr = `REG_IMEM_DATA; cover_data = 16'he001; end // SET PINS, 1
        2: begin cover_addr = `REG_IMEM_DATA; cover_data = 16'h0002; end // JMP 2
        3: begin cover_addr = `REG_OD_MASK; cover_data = 1; end
        4: cover_data = 1;
        default: begin cover_write = 0; hold_phase = 1; end
      endcase
    end
  end

  always @(posedge clk) begin
    if (!rst_n) phase <= 0;
    else if (!hold_phase) phase <= phase + 1'b1;
    if (past_valid) begin
      assume (rst_n && !reg_rd_en && !reg_rd_fx);
      assume ({ui_in, uio_in, s0_dout, s1_dout} == 0);
      assume (reg_wr_en == cover_write && reg_addr == cover_addr && reg_wdata == cover_data);

      drives_low_then_releases: cover (
          !paired_program && $past(rst_n && run_eff[0] && uio_oe[0] && !uio_out[0]) &&
          run_eff[0] && !uio_oe[0] && !uio_out[0] && pc_all[5:0] == 2);
      paired_away_owner_releases: cover (
          paired_program && $past(rst_n && !sys_cfg[1] && sm_run[1] && uio_oe[1], 2) &&
          sys_cfg[1] && sm_run[1] && !run_eff[1] && !uio_oe[1]);
      paired_upper_bank_executes: cover (
          paired_program &&
          $past(rst_n && run_eff[0] && sys_cfg[1] && pc_all[5:0] == 32 &&
                instr[15:0] == 16'he022 && bank_q_all[15:0] == 16'h0020) &&
          pc_all[5:0] == 33 && sm_oe_all[1]);
    end
  end
`endif
endmodule
