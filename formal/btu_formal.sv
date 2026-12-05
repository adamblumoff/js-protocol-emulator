module btu_formal(input wire clk);
  (* anyseq *) reg rst_n, soft_rst, crc_load;
  (* anyseq *) reg [1:0] line_mode, tx_mode;
  (* anyseq *) reg [2:0] stuff_len;
  (* anyseq *) reg auto_stuff, crc_en, crc_lsb, nrzi_inv;
  (* anyseq *) reg [3:0] crc_w_m1;
  (* anyseq *) reg [15:0] crc_poly, crc_seed, crc_res, sync_cfg;
  (* anyseq *) reg tx_step, tx_bit, rx_step, rx_sample, crc_feed, crc_feed_bit;
  (* anyseq *) reg crc_tx_inv, sync_en, rx_sample2, carrier_loss;
  (* anyconst *) reg ones_only, rx_pair;
  wire [3:0] flag_mask = 4'b0001;

  wire tx_pin, tx_drive, tx_consume, rx_bit, rx_discard, flag_set, crc_ok;
  wire [15:0] crc_val;
  wire [2:0] tx_run, rx_run;
  wire [4:0] crc_cnt;
  wire [6:0] sync_sr;
  wire tx_last, rx_last, manch_ph, nrzi_tx, nrzi_rx_prev;
  bitstream_unit dut (.*);

  wire stuffing = auto_stuff && stuff_len != 0;
  wire tx_stuff = stuffing && tx_run == stuff_len;
  wire rx_stuff = stuffing && rx_run == stuff_len;
  wire tx_commit = line_mode != 2 || manch_ph;
  wire crc_all = tx_mode == 3;
  wire se0 = rx_pair && !rx_sample && !rx_sample2;
  wire tx_data = tx_step && tx_commit && !tx_stuff;
  wire rx_data = rx_step && !rx_stuff && !se0;
  wire update_crc = crc_feed || (crc_en && ((tx_data && !crc_all) || rx_data));
  wire [15:0] mask = (17'd1 << ({1'b0, crc_w_m1} + 5'd1)) - 17'd1;
  wire feed_bit = crc_feed ? crc_feed_bit : (tx_data ? tx_bit : rx_bit);
  wire crc_msb = crc_val[crc_w_m1];
  wire crc_output = crc_lsb ? crc_val[0] : crc_msb;
  wire feedback = feed_bit != crc_output;
  wire [15:0] shifted_crc = crc_lsb ? crc_val >> 1 : (crc_val << 1) & mask;
  wire [15:0] next_crc = shifted_crc ^ ((feedback ? crc_poly : 16'd0) & mask);
  wire data_bit = crc_all ? (crc_output != crc_tx_inv) : tx_bit;
  wire emit_bit = tx_stuff ? (!ones_only && !tx_last) : data_bit;
  wire [2:0] tx_inc = tx_run == 7 ? 3'd7 : tx_run + 3'd1;
  wire [2:0] run_after_data = ones_only ? (data_bit ? tx_inc : 3'd0) :
                                            (data_bit == tx_last ? tx_inc : 3'd1);
  wire more_stuff = stuffing && run_after_data == stuff_len;
  wire [4:0] crc_width = {1'b0, crc_w_m1} + 5'd1;
  wire crc_complete = crc_cnt >= crc_width ||
                      (!tx_stuff && crc_cnt + 5'd1 == crc_width && !more_stuff);
  wire usb_raw = ones_only && stuffing && stuff_len == 6 && line_mode == 0;

  // Count consecutive *accepted* raw zeros for the USB negative witness.
  reg [2:0] usb_zeros;
  always @(posedge clk) begin
    if (!rst_n || soft_rst || !usb_raw || crc_all)
      usb_zeros <= 0;
    else if (tx_step) begin
      if (tx_bit || !tx_consume) usb_zeros <= 0;
      else if (usb_zeros != 7) usb_zeros <= usb_zeros + 3'd1;
    end
  end

  reg past_valid = 0;
  always @(posedge clk) begin
    past_valid <= 1;
    if (!past_valid) assume (!rst_n);
    // An engine instruction issues an IN or an OUT strobe.
    assume (!(tx_step && rx_step));
    assume (tx_mode == 0 || tx_mode == 3);

    if (past_valid && rst_n && !soft_rst) begin
      if (tx_step && tx_stuff && !crc_all)
        stuffed_tx_holds_data: assert (!tx_consume);
      if (tx_step && line_mode == 2 && !manch_ph)
        manchester_first_half_holds_data: assert (!tx_consume);
      if (tx_step && line_mode == 2)
        manchester_half_value: assert (tx_pin == (emit_bit ^ manch_ph));
      if (tx_step && line_mode == 1)
        nrzi_polarity: assert (tx_pin == ((emit_bit == nrzi_inv) ? !nrzi_tx : nrzi_tx));
      if (tx_step && line_mode != 1 && line_mode != 2)
        raw_bit_value: assert (tx_pin == emit_bit);
      nrzi_rx_decode: assert (rx_bit ==
          (line_mode == 1 ? ((rx_sample == nrzi_rx_prev) != nrzi_inv) : rx_sample));
      rx_stuff_decision: assert (rx_discard == rx_stuff);
      data_and_crc_always_drive: assert (tx_drive);
      if (tx_step)
        tx_error_source: assert (flag_set == (tx_commit &&
            (tx_stuff || (!auto_stuff && stuff_len != 0 && run_after_data == stuff_len))));
      if (rx_step)
        rx_error_source: assert (flag_set == (!se0 && rx_stuff && rx_bit == rx_last));
      if (tx_step && crc_all)
        crc_all_completion: assert (tx_consume == (tx_commit && crc_complete));
      if (usb_raw && tx_step && !crc_all)
        usb_tx_stuffs_at_six: assert (tx_consume == (tx_run != 6) &&
                                      tx_pin == (tx_run == 6 ? 1'b0 : tx_bit));
      if (usb_raw && usb_zeros != 0)
        usb_zeros_never_stuff: assert (tx_run == 0);

      can_tx_auto_stuff: cover (!ones_only && !crc_all && tx_step && tx_commit &&
                                tx_stuff && !tx_consume && flag_set);
      can_rx_good_destuff: cover (!ones_only && rx_step && !se0 && rx_discard &&
                                  rx_bit != rx_last && !flag_set);
      can_rx_stuff_error: cover (!ones_only && rx_step && !se0 && rx_discard && flag_set);
      usb_tx_six_ones_then_zero: cover (usb_raw && !crc_all && tx_step && tx_run == 6 &&
                                       !tx_consume && !tx_pin);
      usb_tx_seventh_zero_is_data: cover (usb_raw && !crc_all && tx_step && usb_zeros == 6 &&
                                         tx_consume && !tx_bit && !tx_pin);
      usb_rx_destuff_holds_crc: cover (
          $past(rst_n && !soft_rst && !crc_load && !crc_feed && ones_only && crc_en &&
                auto_stuff && stuff_len == 6 && rx_step && !se0 &&
                rx_discard && !rx_bit && !flag_set) &&
          rx_run == 0 && crc_val == $past(crc_val) && crc_val != 0);
      se0_at_stuff_position: cover (
          $past(rst_n && !soft_rst && !crc_load && !crc_feed && crc_en &&
                rx_step && se0 && rx_discard && !flag_set) &&
          rx_run == $past(rx_run) && crc_val == $past(crc_val) && crc_val != 0);
      crc_all_finishes_on_trailing_stuff: cover (
          usb_raw && crc_all && tx_step && tx_stuff && tx_consume &&
          $past(rst_n && !soft_rst && !crc_load && !crc_feed && usb_raw && crc_all &&
                tx_data && crc_cnt == 5 && crc_width == 6 && !tx_consume && crc_val != 0) &&
          crc_width == 6 && crc_val == $past(shifted_crc));
      manchester_two_halves: cover (
          $past(rst_n && !soft_rst && !crc_all && tx_step && line_mode == 2 && !manch_ph &&
                !tx_stuff && !tx_consume) &&
          !crc_all && tx_step && line_mode == 2 && manch_ph && !tx_stuff && tx_consume &&
          tx_bit == $past(tx_bit) && tx_pin != $past(tx_pin));
    end

    if (past_valid && $past(rst_n && !soft_rst)) begin
      if ($past(tx_step && tx_commit && tx_stuff))
        tx_stuff_resets_run: assert (tx_run == (ones_only ? 0 : 1));
      if ($past(tx_data)) begin
        if (ones_only && !$past(data_bit))
          usb_tx_zero_resets_run: assert (tx_run == 0);
        else
          tx_counts_data_run: assert (tx_run == $past(run_after_data));
      end
      if ($past(rx_step && rx_stuff && !se0))
        rx_discard_resets_run: assert (rx_run == ((ones_only && !$past(rx_bit)) ? 0 : 1));
      if ($past(rx_data)) begin
        if (ones_only && !$past(rx_bit))
          usb_rx_zero_resets_run: assert (rx_run == 0);
        else if (ones_only || $past(rx_bit == rx_last))
          rx_counts_matching_bit: assert (rx_run == ($past(rx_run) == 7 ? 3'd7 : $past(rx_run) + 3'd1));
        else
          can_rx_counts_new_run: assert (rx_run == 1);
      end
      if ($past(rx_step && se0))
        se0_holds_decoder: assert ($stable({rx_run, rx_last, nrzi_rx_prev, sync_sr}));
    end

    if (past_valid && $past(rst_n && !soft_rst && !crc_load)) begin
      if ($past(update_crc))
        crc_feedback: assert (crc_val == $past(next_crc));
      else if ($past(tx_data && crc_all))
        crc_all_shifts_without_feedback: assert (crc_val == $past(shifted_crc));
      else
        crc_holds_without_data: assert (crc_val == $past(crc_val));

      if ($past(tx_step && tx_commit && crc_all))
        crc_all_counts_only_crc_bits: assert (crc_cnt ==
            ($past(tx_consume) ? 5'd0 : $past(crc_cnt) + (!$past(tx_stuff) ? 5'd1 : 5'd0)));
    end
  end
endmodule
