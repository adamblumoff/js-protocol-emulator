// Manchester, LSB first. Acquire on the first rising midpoint,
// search for the sync byte, then collect a frame until the line goes idle.
// Bank 0 is an eight-block circular buffer. The producer only publishes a
// descriptor after the last byte has reached SRAM and the CRC has settled.
`default_nettype none
`timescale 1ns / 1ps

module manchester_rx (
    input wire clk, rst_n, en,
    input wire [7:0] pins,
`ifdef PC_MRX_DDR
    input wire [7:0] pins_fall,
    input wire [31:0] crc_value,
    input wire [2:0] debug_addr,
    input wire trace_seek, trace_next,
    output reg [15:0] debug_data,
`endif
    input wire wr_ctrl, wr_type, pop,
    input wire [15:0] wdata,
    output wire [15:0] ctrl_rd, head_rd,
    output reg [15:0] good, bad, drops, ethertype, filtered,
    input wire crc_match,
    output wire init_crc, feed_crc,
    output wire [7:0] octet,
    input wire slot,
    output wire store,
    output reg [8:0] byte_addr,
    output reg [7:0] payload
);
  reg [7:0] sync_byte;
  reg [2:0] pin_sel;
  reg enabled, filter_en, prefer_early;
  wire run = en && enabled && !wr_ctrl;
  assign ctrl_rd = {sync_byte, 1'b0, pin_sel, 1'b0, prefer_early, filter_en, enabled};

  reg [2:0] quiet, bit_no;
  reg locked, data;
  reg [7:0] shift;
`ifdef PC_MRX_DDR
  // Eight samples/bit. At each rising clock process a pair in time order.
  // A bit boundary is four samples from the last midpoint, the next
  // midpoint eight. Six is a tie, resolved by the early-bias option.
  reg rise, fall, prev;
  reg [3:0] age;
  wire edge_r = rise != prev;
  wire edge_f = fall != rise;
  wire change = edge_r || edge_f;
  wire rd = fall;
  wire idle = !change && quiet == 6;
  wire midpoint_r = edge_r && age >= (prefer_early ? 5 : 6);
  wire midpoint_f = edge_f && age >= (prefer_early ? 4 : 5);
  wire tick = run && locked && (midpoint_r || midpoint_f);
  wire sample_bit = midpoint_r ? rise : fall;
`else
  reg [6:0] hist;
  reg [2:0] timer;
  reg first;
  // Delay decoding by just over four bits. A train of equally spaced
  // transitions can represent either polarity. A missing boundary (two
  // midpoints four ticks apart) identifies which edges are midpoints.
  reg [17:0] look;
  wire rd = look[17];
  wire [16:0] edges = look[17:1] ^ look[16:0];
  wire [3:0] mids = {edges[4], edges[8], edges[12], edges[16]};
  wire [3:0] gaps = {edges[2], edges[6], edges[10], edges[14]};
  wire [3:0] before_gap = {edges[3], edges[7], edges[11], edges[15]};
  wire [3:0] after_gap = {edges[0], edges[4], edges[8], edges[12]};
  wire [3:0] isolated = mids & ~gaps & ~before_gap & after_gap;
  wire [2:0] train = mids[2:0] & gaps[2:0];
  wire advance = isolated[0] || (train[0] && isolated[1]) ||
                 ((&train[1:0]) && isolated[2]) || ((&train[2:0]) && isolated[3]);
  wire _unused_edges = &{1'b0, edges[9], edges[5], edges[1]};
  wire change = rd != hist[0];
  wire idle = !change && quiet == 6;  // seven identical samples, including rd
  wire tick = run && locked && !idle && timer == 0;

  // hist[0] is the nominal sample just after the midpoint. Keep that
  // phase while the two half-bit samples disagree. A double edge in the
  // first half means the midpoint has already arrived. Otherwise, on an
  // ambiguous cell, use the previous midpoint to select early or late.
  // Move at most one clock per bit, never restart on every transition.
  wire crossed = hist[2] != hist[3] && hist[3] != hist[4];
  wire ambiguous = hist[0] == hist[2];
  // After a long stable phase, a train shifted by one clock that returns
  // within two bits can be decoded either way. Only bias toward the
  // leading midpoint when the peer is known to exhibit early excursions.
  reg [5:0] stable_bits;
  wire transient_edge = (!change && !edges[16] && edges[15]) ||
                        (edges[16] && !edges[15] && !edges[14] && edges[13]);
  wire straddle = hist[2] != hist[3] && hist[0] != hist[1] &&
                  (advance || (prefer_early && (&stable_bits) && transient_edge));
  wire early = !first && (crossed || ((ambiguous || straddle) && hist[5] != hist[6]));
  wire late = !first && !early && ambiguous;
  wire sample_bit = early ? hist[1] : late ? rd : hist[0];
`endif
  assign octet = {sample_bit, shift[7:1]};
  assign init_crc = tick && !data && octet == sync_byte;
  assign feed_crc = tick && data && bit_no == 7;

  always @(posedge clk) begin
    if (!rst_n || !en) begin
      enabled <= 0;
      filter_en <= 0;
      prefer_early <= 0;
      sync_byte <= 0;
      pin_sel <= 0;
    end else if (wr_ctrl) begin
      enabled <= wdata[0];
      filter_en <= wdata[1];
      prefer_early <= wdata[2];
      pin_sel <= wdata[6:4];
      sync_byte <= wdata[15:8];
    end
    if (!rst_n) ethertype <= 0;
    else if (wr_type && !enabled) ethertype <= wdata;

`ifdef PC_MRX_DDR
    if (!rst_n || !run) begin
      rise <= 0;
      fall <= 0;
      prev <= 0;
      quiet <= 0;
      age <= 0;
      locked <= 0;
      data <= 0;
      bit_no <= 0;
      shift <= 0;
    end else begin
      rise <= pins[pin_sel];
      fall <= pins_fall[pin_sel];
      prev <= fall;
      if (change) quiet <= 0;
      else if (quiet != 7) quiet <= quiet + 1'b1;
      // Age counts half clocks since the last accepted transition,
      // measured at the end of the pair. Ignore intervening boundaries.
      if (!locked || idle) begin
        locked <= change && rd;
        age <= edge_r ? 1 : 0;
        data <= 0;
        bit_no <= 0;
        shift <= 0;
      end else if (tick) begin
        age <= midpoint_r ? 1 : 0;
        shift <= octet;
        if (init_crc) data <= 1;
        if (data) bit_no <= bit_no + 1'b1;
      end else if (age < 14) age <= age + 2;
    end
`else
    if (!rst_n || !run || !locked || idle) stable_bits <= 0;
    else if (tick) begin
      if (hist[0] != hist[1] || hist[2] != hist[3]) stable_bits <= 0;
      else if (!(&stable_bits)) stable_bits <= stable_bits + 1'b1;
    end
    if (!rst_n || !run) begin
      look <= 0;
      hist <= 0;
      quiet <= 0;
      locked <= 0;
      first <= 0;
      timer <= 0;
      shift <= 0;
      data <= 0;
      bit_no <= 0;
    end else begin
      look <= {look[16:0], pins[pin_sel]};
      hist <= {hist[5:0], rd};
      if (change) quiet <= 0;
      else if (quiet != 7) quiet <= quiet + 1'b1;
      if (!locked || idle) begin
        locked <= change && rd;
        first <= 1;
        timer <= 1;
        data <= 0;
        bit_no <= 0;
        shift <= 0;
      end else if (tick) begin
        first <= 0;
        timer <= early ? 2 : late ? 4 : 3;
        shift <= octet;
        if (init_crc) data <= 1;
        if (data) bit_no <= bit_no + 1'b1;
      end else timer <= timer - 1'b1;
    end
`endif
  end

  // Pointers count 64-byte blocks modulo 16. The high bit distinguishes
  // full from empty. One descriptor per start block, including at wrap.
  reg [3:0] head, tail;
  reg [8:0] desc [0:7]; // {CRC and length OK, byte count minus one}
  wire [8:0] front = desc[head[2:0]];
  wire ready = head != tail;
  assign head_rd = {1'b1, ready, ready && front[8], 1'b0, head[2:0],
                    ready ? {1'b0,front[7:0]} + 9'd1 : 9'd0};
  reg [8:0] count;
  reg overflow, missed, pending, mismatch;
  // Allow two DMA-B opportunities for the last byte, even when the
  // first coincides with an active DMA transfer. Latch the residue
  // before a subsequent sync can initialize the CRC unit.
  reg [3:0] finish;
  reg end_ok, residue_ok;
  wire [3:0] block_no = tail + {1'b0,count[8:6]};
  wire full = block_no == (head ^ 4'd8);
  wire [7:0] last_byte = count[7:0] - 1'b1;
  wire valid = residue_ok && end_ok && !overflow && count >= 64;
  wire reject = filter_en && (mismatch || count < 14);
  assign store = run && pending && slot;

  always @(posedge clk) begin
    if (!rst_n || !run) begin
      mismatch <= 0;
      filtered <= 0;
      finish <= 0;
      end_ok <= 0;
      residue_ok <= 0;
      head <= 0;
      tail <= 0;
      count <= 0;
      overflow <= 0;
      missed <= 0;
      pending <= 0;
      byte_addr <= 0;
      payload <= 0;
      good <= 0;
      bad <= 0;
      drops <= 0;
    end else begin
      if (pop && ready) head <= head + {2'd0,front[7:6]} + 1'b1;
      if (store) pending <= 0;
      if (feed_crc) begin
        if (filter_en && ((count == 12 && octet != ethertype[15:8]) ||
                          (count == 13 && octet != ethertype[7:0])))
          mismatch <= 1;
        if (count == 256) overflow <= 1;
        else begin
          count <= count + 1'b1;
          if (full || (pending && !slot)) missed <= 1;
          else if (!missed && !mismatch) begin
            pending <= 1;
            byte_addr <= {block_no[2:0],count[5:0]};
            payload <= octet;
          end
        end
      end
      if (idle && data) begin
        finish <= 8;
        end_ok <= rd && bit_no <= 2;
      end else if (finish != 0) finish <= finish - 1'b1;
      if (finish == 6) residue_ok <= crc_match;
      if (finish == 1) begin
        mismatch <= 0;
        if (valid) good <= good + 1'b1;
        else bad <= bad + 1'b1;
        if (reject) filtered <= filtered + 1'b1;
        else if (missed || (pending && !slot)) drops <= drops + 1'b1;
        else if (count != 0) begin
          desc[tail[2:0]] <= {valid,last_byte};
          tail <= tail + {2'd0,last_byte[7:6]} + 1'b1;
        end
        pending <= 0;
        count <= 0;
        missed <= 0;
        overflow <= 0;
      end
    end
  end
`ifdef PC_MRX_DDR
  // FPGA flight recorder. Pack eight sampled pairs per word, oldest
  // sample in bit 0. Freeze on the first bad frame before filtering.
  // Discard at most seven idle pairs after the last complete word.
  (* ram_style = "block" *) reg [15:0] trace_mem [0:2047];
  reg [13:0] history;
  reg [13:0] cursor;
  reg wrapped, frozen;
  reg [10:0] read_ptr;
  reg [15:0] trace_word;
  reg [15:0] good_before;
  reg [31:0] raw_crc;
  reg [8:0] bad_length;
  reg [3:0] ending;
  reg [5:0] reasons;

  always @(posedge clk) begin
    if (!rst_n || !run) begin
      cursor <= 0;
      wrapped <= 0;
      frozen <= 0;
      read_ptr <= 0;
    end else if (!frozen) begin
      history <= {fall, rise, history[13:2]};
      cursor <= cursor + 1'b1;
      if (&cursor) wrapped <= 1;
      if (idle && data) ending <= {rd, bit_no};
      if (finish == 6) raw_crc <= crc_value;
      if (finish == 1 && !valid) begin
        frozen <= 1;
        bad_length <= count;
        reasons <= {reject, missed, !residue_ok, !end_ok, overflow, count < 64};
        good_before <= good;
      end
    end else if (trace_seek) read_ptr <= wdata[10:0];
    else if (trace_next) read_ptr <= read_ptr + 1'b1;
  end

  always @(posedge clk) begin
    if (run && !frozen && (&cursor[2:0]))
      trace_mem[cursor[13:3]] <= {fall, rise, history};
    trace_word <= trace_mem[read_ptr];
  end

  always @* begin
    case (debug_addr)
      0: debug_data = frozen ? {4'hd, 1'b1, wrapped, ending, reasons} : 16'hd000;
      1: debug_data = frozen ? {7'd0, bad_length} : 16'd0;
      2: debug_data = frozen ? raw_crc[15:0] : 16'd0;
      3: debug_data = frozen ? raw_crc[31:16] : 16'd0;
      4: debug_data = frozen ? good_before : 16'd0;
      5: debug_data = frozen ? {5'd0, cursor[13:3]} : 16'd0;
      6: debug_data = frozen ? trace_word : 16'd0;
      default: debug_data = 16'hdd01;  // format identifier
    endcase
  end
`endif
  wire _unused = &{1'b0,wdata[7],wdata[3],shift[0]};
endmodule
`default_nettype wire
