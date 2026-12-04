module btu_formal(input wire clk);
  (* anyseq *) reg rst_n, soft_rst, crc_load;
  (* anyseq *) reg [1:0] line_mode;
  (* anyseq *) reg [2:0] stuff_len;
  (* anyseq *) reg auto_stuff, crc_en, crc_lsb, nrzi_inv;
  (* anyseq *) reg [3:0] crc_w_m1;
  (* anyseq *) reg [15:0] crc_poly, crc_seed;
  (* anyseq *) reg tx_step, tx_bit, rx_step, rx_sample, crc_feed, crc_feed_bit;

  wire tx_pin, tx_consume, rx_bit, rx_discard, flag_set;
  wire [15:0] crc_val;
  wire [2:0] tx_run, rx_run;
  wire tx_last, rx_last, manch_ph, nrzi_tx;
  bitstream_unit dut (.*);

  wire stuffing = auto_stuff && stuff_len != 0;
  wire tx_stuff = stuffing && tx_run == stuff_len;
  wire rx_stuff = stuffing && rx_run == stuff_len;
  wire tx_commit = line_mode != 2 || manch_ph;
  wire tx_data = tx_step && tx_commit && !tx_stuff;
  wire rx_data = rx_step && !rx_stuff;
  wire update_crc = crc_feed || (crc_en && (tx_data || rx_data));
  wire [15:0] mask = (17'd1 << ({1'b0, crc_w_m1} + 5'd1)) - 17'd1;
  wire feed_bit = crc_feed ? crc_feed_bit : (tx_data ? tx_bit : rx_bit);
  wire crc_msb = crc_val[crc_w_m1];
  wire feedback = feed_bit != (crc_lsb ? crc_val[0] : crc_msb);
  wire [15:0] shifted_crc = crc_lsb ? crc_val >> 1 : (crc_val << 1) & mask;
  wire [15:0] next_crc = shifted_crc ^ ((feedback ? crc_poly : 16'd0) & mask);
  wire emit_bit = tx_stuff ? !tx_last : tx_bit;

  reg past_valid = 0;
  always @(posedge clk) begin
    past_valid <= 1;
    if (!past_valid) assume (!rst_n);
    // One engine instruction supplies either an IN or an OUT strobe.
    assume (!(tx_step && rx_step));

    if (past_valid && rst_n && !soft_rst) begin
      if (tx_step && tx_stuff)
        stuffed_tx_holds_data: assert (!tx_consume);
      if (tx_step && line_mode == 2 && !manch_ph)
        manchester_first_half_holds_data: assert (!tx_consume);
      if (tx_step && line_mode == 2)
        manchester_half_value: assert (tx_pin == (emit_bit ^ manch_ph));
      if (tx_step && line_mode == 1)
        nrzi_polarity: assert (tx_pin == ((emit_bit == nrzi_inv) ? !nrzi_tx : nrzi_tx));
      rx_stuff_decision: assert (rx_discard == rx_stuff);
      if (rx_step && rx_stuff && rx_bit == rx_last)
        rx_stuff_error_flag: assert (flag_set);

      tx_auto_stuff: cover (tx_step && tx_commit && tx_stuff && !tx_consume && flag_set);
      rx_good_destuff: cover (rx_step && rx_discard && rx_bit != rx_last && !flag_set);
      rx_stuff_error: cover (rx_step && rx_discard && rx_bit == rx_last && flag_set);
      manchester_two_halves: cover (
          $past(rst_n && !soft_rst && tx_step && line_mode == 2 && !manch_ph &&
                !tx_stuff && !tx_consume) &&
          tx_step && line_mode == 2 && manch_ph && !tx_stuff && tx_consume &&
          tx_bit == $past(tx_bit) && tx_pin != $past(tx_pin));
    end

    if (past_valid && $past(rst_n && !soft_rst)) begin
      if ($past(tx_step && tx_commit && tx_stuff))
        tx_stuff_resets_run: assert (tx_run == 1);
      if ($past(rx_step && rx_stuff))
        rx_discard_resets_run: assert (rx_run == 1);
      if ($past(tx_data && tx_run == 7 && tx_bit == tx_last))
        tx_run_saturates: assert (tx_run == 7);
      if ($past(rx_data && rx_run == 7 && rx_bit == rx_last))
        rx_run_saturates: assert (rx_run == 7);
    end

    if (past_valid && $past(rst_n && !soft_rst && !crc_load)) begin
      if ($past(tx_step && tx_stuff && !crc_feed))
        stuffed_tx_holds_crc: assert (crc_val == $past(crc_val));
      if ($past(rx_step && rx_stuff && !crc_feed))
        discarded_rx_holds_crc: assert (crc_val == $past(crc_val));
      if ($past(update_crc))
        crc_feedback: assert (crc_val == $past(next_crc));
      else
        crc_holds_without_data: assert (crc_val == $past(crc_val));
    end
  end
endmodule
