/*
 * ProtoCore DMA channel (DMA-A at 0x54..0x57, DMA-B at 0x58..0x5B).
 *
 * Moves bytes between one engine's FIFO and SRAM bank 0 (byte addresses
 * 0..511, little-endian: byte 2w is word w [7:0], byte 2w+1 is word w [15:8]).
 * The channel owns one static arbiter slot of bank 0 (one access every four
 * clocks). Bytes are written with A_BM = 16'h00FF / 16'hFF00 and A_DIN = {b, b}.
 *
 *  RX (CTRL.TX = 0): engine RX FIFO -> SRAM. The pop request is a pure flop
 *     function (FIFO not empty, no byte buffered) and loses to a host RX_FIFO
 *     read of the same FIFO in the same clock. Without LEN.CMT_EN the channel
 *     completes after LEN bytes. With LEN.CMT_EN it keeps draining after LEN
 *     bytes (setting OVF, so the engine never stalls on a full RX FIFO) and
 *     completes once flags[CMT_SEL] has been seen (auto-cleared) and the FIFO
 *     is empty. If the CRC-32 unit is attached, every popped byte is fed and
 *     completion raises CRC32_OK when the residue matches.
 *  TX (CTRL.TX = 1): SRAM -> engine TX FIFO. While busy the channel owns the
 *     FIFO's single push port; host TX_FIFO writes are dropped and flagged as
 *     host_conflict. With the CRC-32 unit attached and APPEND_FCS set, the 4
 *     FCS bytes follow the LEN payload bytes.
 *  CHUNK (TX only): each start sends min(8, LEN - committed) bytes from
 *     BASE + committed and completes. A commit (CTRL.COMMIT, or flags[CMT_SEL]
 *     when LEN.CMT_EN) advances `committed` by the last chunk length; without
 *     a commit the next start replays the same chunk. With TRIG_EN the channel
 *     re-arms itself after every chunk. Writing BASE or LEN rewinds committed.
 *
 *  GO arms the channel; it starts on the next clock (TRIG_EN = 0) or when
 *  flags[TRIG_SEL] is set (TRIG_EN = 1, the flag is auto-cleared). Completion
 *  sets CUR.DONE, pulses done_pulse (event flag DMA_x_DONE) and, with DONE_EN,
 *  sets flags[DONE_SEL]. ABORT or SYS_CFG.sram_en = 0 stops the channel.
 */

`default_nettype none
`timescale 1ns / 1ps

module dma_engine (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        en,
    // host registers
    input  wire        wr_ctrl,
    input  wire        wr_base,
    input  wire        wr_len,
    input  wire        wr_cur,
    input  wire [15:0] wdata,
    output wire [15:0] ctrl_rd,
    output wire [15:0] base_rd,
    output wire [15:0] len_rd,
    output wire [15:0] cur_rd,
    // flags {evt, irq}
    input  wire [7:0]  flags,
    output reg  [7:0]  flag_clr,
    output wire [7:0]  flag_set,
    output wire        done_pulse,
    output wire        crc_ok_pulse,
    // engine FIFOs
    input  wire [3:0]  rx_empty,
    input  wire [31:0] rx_head_all,
    input  wire [3:0]  tx_full,
    input  wire [3:0]  host_rx_rd,
    input  wire [3:0]  host_tx_wr,
    input  wire        inhibit,      // another channel already serves this FIFO
    output wire [3:0]  rx_pop,
    output wire [3:0]  tx_own,
    output wire        tx_push,
    output wire [7:0]  tx_data,
    output wire [1:0]  sm_o,
    output wire        busy_o,
    output wire        tx_o,
    // SRAM bank 0 (this channel's arbiter slot)
    input  wire        slot,
    output wire        sreq,
    output wire        swe,
    output wire [7:0]  saddr,
    output wire [15:0] swdata,
    output wire [15:0] sbm,
    input  wire        rd_valid,
    input  wire [15:0] rd_data,
    // CRC-32 unit
    input  wire        crc_attached,
    input  wire        crc_append,
    input  wire        crc_busy,
    input  wire        crc_match,
    input  wire [31:0] crc_fcs,
    output wire        crc_init,
    output wire        crc_feed,
    output wire [7:0]  crc_byte
);

  reg [11:0] cfg;      // [1:0] sm, [2] tx, [3] chunk, [4] trig_en, [7:5] trig_sel, [8] done_en, [11:9] done_sel
  reg [8:0]  base;
  reg [9:0]  len;
  reg        cmt_en;
  reg [2:0]  cmt_sel;

  reg        busy;
  reg        armed;
  reg        done;
  reg        ovf;
  reg        conflict;
  reg [9:0]  cnt;
  reg [9:0]  cmt;
  reg [3:0]  clen;
  reg [7:0]  bb;
  reg        bb_v;
  reg        rd_infl;
  reg        rd_stale;
  reg [2:0]  fcs_i;
  reg        stopping;
  reg        cmt_pend;

  wire [1:0] sm       = cfg[1:0];
  wire       is_tx    = cfg[2];
  wire       chunk    = cfg[3] & cfg[2];
  wire       trig_en  = cfg[4];
  wire [2:0] trig_sel = cfg[7:5];
  wire       done_en  = cfg[8];
  wire [2:0] done_sel = cfg[11:9];

  wire [3:0] sm_hot   = 4'd1 << sm;
  wire [9:0] target   = chunk ? {6'd0, clen} : len;
  wire       pay_done = (cnt == target);
  wire [8:0] off      = chunk ? (cmt[8:0] + cnt[8:0]) : cnt[8:0];
  wire [8:0] byte_a   = base + off;

  wire       cmd_go     = wr_ctrl & wdata[13] & en;
  wire       cmd_commit = wr_ctrl & wdata[14];
  wire       cmd_abort  = (wr_ctrl & wdata[15]) | ~en;

  // ---------------------------------------------------------------- commit / start / trigger
  // A pending commit (ACK) is applied before the next chunk may start.
  wire       cmt_flag = cmt_en & flags[cmt_sel];
  wire       commit   = chunk & ~busy & ~cmd_abort & (cmt_pend | cmt_flag);
  wire       fire     = armed & ~busy & ~cmd_abort & ~commit & (~trig_en | flags[trig_sel]);
  wire [9:0] rem      = (len > cmt) ? (len - cmt) : 10'd0;
  wire [3:0] clen_nx  = (rem >= 10'd8) ? 4'd8 : rem[3:0];

  // ---------------------------------------------------------------- TX datapath
  wire       fcs_on   = crc_attached & crc_append & ~chunk;
  wire       fcs_done = ~fcs_on | (fcs_i == 3'd4);
  wire       tx_act   = busy & is_tx & ~inhibit & ~cmd_abort;
  wire       want_rd  = tx_act & ~pay_done & ~bb_v & ~rd_infl;
  wire       pay_push = tx_act & ~pay_done & bb_v & ~tx_full[sm];
  wire       fcs_push = tx_act & pay_done & ~fcs_done & ~crc_busy & ~tx_full[sm];
  wire [7:0] fcs_byte = crc_fcs[{fcs_i[1:0], 3'b000} +: 8];

  assign tx_push = pay_push | fcs_push;
  assign tx_data = pay_done ? fcs_byte : bb;

  // ---------------------------------------------------------------- RX datapath
  wire       rx_act   = busy & ~is_tx & ~inhibit & ~cmd_abort;
  wire       rx_room  = (cnt != len) | cmt_en;
  wire       rx_grant = rx_act & ~bb_v & rx_room & ~rx_empty[sm] & ~host_rx_rd[sm];
  wire [7:0] rx_byte  = rx_head_all[{sm, 3'b000} +: 8];
  wire       rx_store = rx_grant & (cnt != len);
  wire       rx_write = rx_act & bb_v & slot;
  wire       rx_stop  = rx_act & cmt_en & ~stopping & flags[cmt_sel];

  assign rx_pop = rx_grant ? sm_hot : 4'd0;

  // ---------------------------------------------------------------- SRAM request
  assign sreq   = (slot & want_rd) | rx_write;
  assign swe    = rx_write;
  assign saddr  = byte_a[8:1];
  assign swdata = {bb, bb};
  assign sbm    = byte_a[0] ? 16'hFF00 : 16'h00FF;

  // ---------------------------------------------------------------- completion
  wire tx_fin = tx_act & pay_done & ~bb_v & ~rd_infl & fcs_done;
  wire rx_fin = rx_act & ~bb_v & ~crc_busy & ~rx_grant &
                (cmt_en ? (stopping & rx_empty[sm]) : (cnt == len));
  wire finish = busy & ~cmd_abort & (is_tx ? tx_fin : rx_fin);

  assign done_pulse   = finish;
  assign crc_ok_pulse = finish & ~is_tx & crc_attached & crc_match;
  assign flag_set     = (finish & done_en) ? (8'd1 << done_sel) : 8'd0;

  assign crc_init = fire & crc_attached & ~chunk;
  assign crc_feed = crc_attached & ~chunk & (pay_push | rx_grant);
  assign crc_byte = is_tx ? bb : rx_byte;

  always @* begin
    flag_clr = 8'd0;
    if (fire & trig_en) flag_clr = flag_clr | (8'd1 << trig_sel);
    if (rx_stop)        flag_clr = flag_clr | (8'd1 << cmt_sel);
    if (commit & ~cmt_pend & cmt_flag) flag_clr = flag_clr | (8'd1 << cmt_sel);
  end

  always @(posedge clk) begin
    if (!rst_n) begin
      cfg      <= 12'd0;
      base     <= 9'd0;
      len      <= 10'd0;
      cmt_en   <= 1'b0;
      cmt_sel  <= 3'd0;
      busy     <= 1'b0;
      armed    <= 1'b0;
      done     <= 1'b0;
      ovf      <= 1'b0;
      conflict <= 1'b0;
      cnt      <= 10'd0;
      cmt      <= 10'd0;
      clen     <= 4'd0;
      bb       <= 8'd0;
      bb_v     <= 1'b0;
      rd_infl  <= 1'b0;
      rd_stale <= 1'b0;
      fcs_i    <= 3'd0;
      stopping <= 1'b0;
      cmt_pend <= 1'b0;
    end else begin
      // host configuration (cfg is frozen while a transfer runs, unless aborting)
      if (wr_ctrl & (~busy | wdata[15])) cfg <= wdata[11:0];
      if (wr_base) begin
        base <= wdata[8:0];
        cmt  <= 10'd0;
      end
      if (wr_len) begin
        len     <= wdata[9:0];
        cmt_en  <= wdata[12];
        cmt_sel <= wdata[15:13];
        cmt     <= 10'd0;
      end
      if (wr_cur) begin
        if (wdata[15]) conflict <= 1'b0;
        if (wdata[14]) ovf      <= 1'b0;
        if (wdata[13]) done     <= 1'b0;
      end
      if (cmd_commit & chunk) cmt_pend <= 1'b1;

      if ((host_tx_wr[sm] & busy & is_tx) | (host_rx_rd[sm] & busy & ~is_tx)) conflict <= 1'b1;

      // SRAM read return
      if (rd_valid) begin
        rd_infl <= 1'b0;
        if (rd_stale) begin
          rd_stale <= 1'b0;
        end else if (busy & is_tx) begin
          bb   <= byte_a[0] ? rd_data[15:8] : rd_data[7:0];
          bb_v <= 1'b1;
        end
      end
      if (slot & want_rd) rd_infl <= 1'b1;

      if (cmd_abort) begin
        busy     <= 1'b0;
        armed    <= 1'b0;
        bb_v     <= 1'b0;
        stopping <= 1'b0;
        cmt_pend <= 1'b0;
        if (rd_infl & ~rd_valid) rd_stale <= 1'b1;
      end else if (fire) begin
        armed    <= 1'b0;
        busy     <= 1'b1;
        done     <= 1'b0;
        ovf      <= 1'b0;
        cnt      <= 10'd0;
        clen     <= clen_nx;
        bb_v     <= 1'b0;
        fcs_i    <= 3'd0;
        stopping <= 1'b0;
        if (rd_infl & ~rd_valid) rd_stale <= 1'b1;
      end else begin
        if (cmd_go) armed <= 1'b1;
        if (pay_push) begin
          cnt  <= cnt + 10'd1;
          bb_v <= 1'b0;
        end
        if (fcs_push) fcs_i <= fcs_i + 3'd1;
        if (rx_grant) begin
          if (rx_store) begin
            bb   <= rx_byte;
            bb_v <= 1'b1;
          end else begin
            ovf  <= 1'b1;
          end
        end
        if (rx_write) begin
          cnt  <= cnt + 10'd1;
          bb_v <= 1'b0;
        end
        if (rx_stop) stopping <= 1'b1;
        if (finish) begin
          busy  <= 1'b0;
          done  <= 1'b1;
          armed <= chunk & trig_en;   // chunk mode re-arms for the next token
        end
        if (commit) begin
          cmt      <= cmt + {6'd0, clen};
          clen     <= 4'd0;
          cmt_pend <= 1'b0;
        end
      end
    end
  end

  assign ctrl_rd = {4'd0, cfg};
  assign base_rd = {7'd0, base};
  assign len_rd  = {cmt_sel, cmt_en, 2'd0, len};
  assign cur_rd  = {conflict, ovf, done, busy, 1'b0, armed, (chunk ? cmt : cnt)};
  assign tx_own  = (busy & is_tx) ? sm_hot : 4'd0;
  assign sm_o    = sm;
  assign busy_o  = busy;
  assign tx_o    = is_tx;

endmodule

`default_nettype wire
