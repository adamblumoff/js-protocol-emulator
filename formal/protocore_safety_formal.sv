`include "isa_defs.vh"

module protocore_safety_formal(input wire clk);
  (* anyseq *) reg rst_n;
  (* anyseq *) reg [7:0] ui_in, uio_in;

  wire [7:0] uo_out, uio_out, uio_oe;
  wire [15:0] od_reg, owner_lo;
  wire [3:0] sm_run;
`ifdef COVER_PROGRAM
  wire [6:0] reg_addr;
  wire [15:0] reg_wdata;
  wire reg_wr_en, reg_rd_en;
`endif
  protocore_top dut (.*);

  reg past_valid = 0;
  always @(posedge clk) begin
    past_valid <= 1;
    if (!past_valid) assume (!rst_n);
    if (past_valid && !$past(rst_n)) begin
      reset_pad_enable: assert (uio_oe == 0);
      reset_pad_value: assert (uio_out == 0);
      reset_dedicated_outputs: assert (uo_out[7:1] == 0);
    end
  end

  genvar pin;
  for (pin = 0; pin < 8; pin = pin + 1) begin : g_pad
    wire owner_running = sm_run[owner_lo[2*pin +: 2]];
    always @(posedge clk) begin
      // Pads register the configuration and engine outputs present at the edge.
      if (past_valid && $past(rst_n && od_reg[pin])) begin
        open_drain_never_high: assert (!uio_out[pin]);
        if (!$past(owner_running))
          stopped_open_drain_released: assert (!uio_oe[pin]);
      end
    end
  end

`ifdef COVER_PROGRAM
  // Use legal decoded host writes to load SET PINS 0 and SET PINS 1 before
  // starting engine 0. The witness uses the actual IMEM and engine outputs.
  reg [2:0] phase;
  reg [6:0] cover_addr;
  reg [15:0] cover_data;
  always @* begin
    case (phase)
      0: begin cover_addr = `REG_IMEM_ADDR; cover_data = 0; end
      1: begin cover_addr = `REG_IMEM_DATA; cover_data = {`OP_SET, 13'd0}; end
      2: begin cover_addr = `REG_IMEM_DATA; cover_data = {`OP_SET, 13'd1}; end
      3: begin cover_addr = `REG_OD_MASK;   cover_data = 1; end
      default: begin cover_addr = `REG_CTRL; cover_data = 1; end
    endcase
  end

  wire pin0_open_and_running = rst_n && od_reg[0] && sm_run[owner_lo[1:0]];
  reg [1:0] valid = 0;
  always @(posedge clk) begin
    valid <= {valid[0], 1'b1};
    if (!rst_n) phase <= 0;
    else if (phase < 5) phase <= phase + 1'b1;

    if (past_valid && rst_n) begin
      assume (!reg_rd_en);
      assume (reg_wr_en == (phase < 5));
      if (phase < 5) assume (reg_addr == cover_addr && reg_wdata == cover_data);
    end

    if (valid[1]) begin
      drives_low_then_releases: cover (
          rst_n && $past(pin0_open_and_running, 2) && $past(pin0_open_and_running) &&
          $past(uio_oe[0] && !uio_out[0]) && !uio_oe[0] && !uio_out[0]);
    end
  end
`endif
endmodule
