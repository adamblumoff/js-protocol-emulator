module crc32_formal(input wire clk);
  (* anyseq *) reg rst_n;
  wire feed, dma_init;
  wire [7:0] feed_byte;
  wire [31:0] val, poly, res, fcs;
  wire [15:0] ctrl_rd;
  wire busy, match;

  crc32_unit dut (
      .clk(clk), .rst_n(rst_n),
      .wr_ctrl(1'b0), .wr_poly_lo(1'b0), .wr_poly_hi(1'b0),
      .wr_res_lo(1'b0), .wr_res_hi(1'b0), .wdata(16'd0),
      .ctrl_rd(ctrl_rd), .poly(poly), .res(res), .val(val), .src(), .append_fcs(),
      .dma_init(dma_init), .feed(feed), .feed_byte(feed_byte),
      .busy(busy), .match(match), .fcs(fcs)
  );

  // Represent the remainder in normal polynomial order. Divide x^8 * r
  // plus the byte's contribution by the full degree-32 generator.
  localparam [32:0] IEEE_GENERATOR = 33'h104C11DB7;
  function automatic [31:0] reverse_bits(input [31:0] value);
    for (integer i = 0; i < 32; i = i + 1)
      reverse_bits[i] = value[31-i];
  endfunction

  function automatic [31:0] divide_byte(input [31:0] remainder, input [7:0] data);
    reg [39:0] dividend;
    begin
      dividend = {remainder, 8'd0};
      for (integer bit_pos = 0; bit_pos < 8; bit_pos = bit_pos + 1)
        dividend[39-bit_pos] = dividend[39-bit_pos] ^ data[bit_pos];
      for (integer degree = 39; degree >= 32; degree = degree - 1)
        if (dividend[degree])
          dividend = dividend ^ ({7'd0, IEEE_GENERATOR} << (degree - 32));
      divide_byte = dividend[31:0];
    end
  endfunction

  reg past_valid = 0;
  reg pending;
  reg [7:0] serial_byte;
  reg [31:0] remainder;
  always @(posedge clk) begin
    past_valid <= 1;
    if (!past_valid) assume (!rst_n);

    if (!rst_n || dma_init) begin
      pending <= 0;
      remainder <= 32'hFFFFFFFF;
    end else begin
      pending <= feed;
      if (pending) remainder <= divide_byte(remainder, serial_byte);
    end
    if (feed) serial_byte <= feed_byte;

    if (past_valid) begin
      ieee_mode: assert (ctrl_rd == 16'h001c);
      ieee_polynomial_and_residue: assert (poly == 32'hEDB88320 && res == 32'hDEBB20E3);
      byte_valid_alignment: assert (busy == pending);
      reflected_bit_serial_equivalence: assert (val == reverse_bits(remainder));
      ieee_fcs_byte_order: assert (fcs == ~reverse_bits(remainder));
      ieee_residue_match: assert (match == (reverse_bits(remainder) == 32'hDEBB20E3));
    end
  end

`ifdef IEEE_VECTOR
  // ASCII "123456789", followed by the wire-order FCS for 0xCBF43926.
  localparam [103:0] VECTOR = {72'h313233343536373839, 32'h2639F4CB};
  reg [4:0] phase;
  assign dma_init = 0;
  assign feed = phase < 9 || (phase >= 10 && phase < 14);
  assign feed_byte = phase < 9 ? VECTOR[103-8*phase -: 8] :
                                 VECTOR[31-8*(phase-10) -: 8];

  always @(posedge clk) begin
    if (past_valid) assume (rst_n);
    if (!rst_n) phase <= 0;
    else if (phase < 15) phase <= phase + 5'd1;

    if (past_valid && phase == 10) begin
      ieee_check_value: assert (fcs == 32'hCBF43926 && !busy);
      ieee_123456789: cover (fcs == 32'hCBF43926 && !busy);
    end
    if (past_valid && phase == 15) begin
      ieee_appended_fcs_residue: assert (val == 32'hDEBB20E3 && match && !busy);
      ieee_123456789_with_fcs: cover (val == 32'hDEBB20E3 && match && !busy);
    end
  end
`else
  (* anyseq *) reg feed_request, init_request;
  (* anyseq *) reg [7:0] stream_byte;
  assign feed = feed_request;
  assign dma_init = init_request;
  assign feed_byte = stream_byte;
`endif
endmodule
