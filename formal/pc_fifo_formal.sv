module pc_fifo_formal(input wire clk);
  (* anyseq *) reg rst_n, clr, push, pop;
  (* anyseq *) reg [7:0] din;
  (* anyseq *) reg select_first, select_second;

  // v2: DEPTH = 8 with a 4-bit count (a 3-bit count would wrap to 0 when full).
  localparam integer D = 8;
  wire [7:0] dout;
  wire empty, full;
  wire [3:0] count;
  wire [8*D-1:0] mem;
  pc_fifo dut (.*);  // default DEPTH = 8 (keeps the module name for `expose`)

  // The reference decides which requests are accepted from the interface contract.
  wire active = rst_n && !clr;
  wire take_pop = pop && count != 0;
  wire take_push = push && (count < D || take_pop);
  wire [3:0] insert_pos = count - take_pop;

  localparam IDLE = 2'd0, PENDING = 2'd1, POPPED = 2'd2;
  reg [1:0] first_state, second_state;
  reg [3:0] first_pos, second_pos;
  reg [7:0] first_byte, second_byte;

  // Track an arbitrary pair of accepted writes in one reset/clear epoch.
  // Positions are distances from the head, so even equal-valued writes are distinct.
  always @(posedge clk) begin
    if (!active) begin
      first_state <= IDLE;
      second_state <= IDLE;
    end else begin
      if (first_state == IDLE && take_push && select_first) begin
        first_state <= PENDING;
        first_pos <= insert_pos;
        first_byte <= din;
      end else if (first_state == PENDING && take_pop) begin
        if (first_pos == 0) first_state <= POPPED;
        else first_pos <= first_pos - 1'b1;
      end

      if (first_state != IDLE && second_state == IDLE && take_push && select_second) begin
        second_state <= PENDING;
        second_pos <= insert_pos;
        second_byte <= din;
      end else if (second_state == PENDING && take_pop) begin
        if (second_pos == 0) second_state <= POPPED;
        else second_pos <= second_pos - 1'b1;
      end
    end
  end

  // The DUT shifts its storage. This modulo-eight reference cursor witnesses
  // wrap-around through a continued stream of accepted writes.
  reg [2:0] write_index;
  reg wrapped;
  always @(posedge clk) begin
    if (!active) begin
      write_index <= 0;
      wrapped <= 0;
    end else if (take_push) begin
      write_index <= write_index + 1'b1;
      if (write_index == 7) wrapped <= 1;
    end
  end

  reg past_valid = 0;
  always @(posedge clk) begin
    past_valid <= 1;
    if (!past_valid) assume (!rst_n);

    if (past_valid) begin
      bounded_count: assert (count <= D);
      empty_matches_count: assert (empty == (count == 0));
      full_matches_count: assert (full == (count == D));
      if (!$past(active)) begin
        count_clears: assert (count == 0);
      end else begin
        count_step: assert (count == $past(count + take_push - take_pop));
        if ($past(full && push && !pop))
          full_push_holds: assert (count == D);
        if ($past(empty && pop && !push))
          empty_pop_holds: assert (count == 0);
      end

      // These invariants connect both tracked writes to live storage at every
      // step, so induction works even when a selected write waits indefinitely.
      track_states_valid: assert (first_state <= POPPED && second_state <= POPPED);
      if (second_state != IDLE)
        first_was_selected: assert (first_state != IDLE);
      if (second_state == POPPED)
        first_already_popped: assert (first_state == POPPED);
      if (first_state == PENDING) begin
        first_live_slot: assert (first_pos < count);
        first_live_byte: assert (mem[8*first_pos +: 8] == first_byte);
      end
      if (second_state == PENDING) begin
        second_live_slot: assert (second_pos < count);
        second_live_byte: assert (mem[8*second_pos +: 8] == second_byte);
        if (first_state == PENDING)
          order_in_queue: assert (first_pos < second_pos);
      end
      if (active && take_pop) begin
        if (first_state == PENDING && first_pos == 0)
          first_pops_intact: assert (dout == first_byte);
        if (second_state == PENDING && second_pos == 0)
          second_pops_in_order: assert (first_state == POPPED && dout == second_byte);
      end

      reaches_full: cover (full);
      wraps_writes: cover (active && wrapped && write_index == 0 && take_push);
      replaces_full_head: cover (active && full && take_push && take_pop);
      pops_tracked_pair: cover (second_state == POPPED && first_byte != second_byte);
    end
  end
endmodule
