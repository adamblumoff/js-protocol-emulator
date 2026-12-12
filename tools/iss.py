"""ProtoCore v2 golden model: a clock-by-clock mirror of the RTL in src/.

`ProtoCoreISS.step(ui_in, uio_in, rst_n)` advances one rising clock edge and
returns the registered pads `(uo_out, uio_out, uio_oe)` just after that edge,
bit-for-bit equal to `tt_um_adamblumoff_protocore` (spec/semantics.md).

The model is written register-transfer style: every clock it evaluates the
combinational logic from the current flip-flop values and the sampled inputs,
then updates every flip-flop at once. Module boundaries follow the RTL:
host_spi, protocore_top (global registers, banked IMEM, pin muxes),
proto_engine + bitstream_unit (x4), pc_fifo, and mem_subsys (mailbox,
sram_port x2 + SRAM macro model, dma_engine x2, crc32_unit, logic_analyzer).

Direct bus access for unit tests: `write_reg(addr, value)` and
`read_reg(addr)` each take exactly one clock, during which the host register
strobes (reg_wr_en, or reg_rd_en + reg_rd_fx) are driven directly instead of
coming from the SPI slave. The pins keep the values of the latest `step()`.
"""
if __package__:
    from . import isa_constants as isa
else:  # pragma: no cover
    import isa_constants as isa

FIFO_DEPTH = isa.FIFO_DEPTH
BANK_DEPTH = isa.IMEM_DEPTH

R_CTRL = isa.GLOBAL_REGS["CTRL"]
R_STATUS = isa.GLOBAL_REGS["STATUS"]
R_IRQ = isa.GLOBAL_REGS["IRQ_REG"]
R_IADDR = isa.GLOBAL_REGS["IMEM_ADDR"]
R_IDATA = isa.GLOBAL_REGS["IMEM_DATA"]
R_OD = isa.GLOBAL_REGS["OD_MASK"]
R_OWN_L = isa.GLOBAL_REGS["PIN_OWNER_LO"]
R_OWN_H = isa.GLOBAL_REGS["PIN_OWNER_HI"]
R_TS = isa.GLOBAL_REGS["TS_CNT"]
R_VERSION = isa.GLOBAL_REGS["VERSION"]
R_CAP = isa.GLOBAL_REGS["CAPABILITY"]
R_EVT = isa.GLOBAL_REGS["EVT_REG"]
R_SYS = isa.GLOBAL_REGS["SYS_CFG"]
G = isa.GLOBAL_REGS


def _rotr16(v, s):
    return ((v >> s) | (v << (16 - s))) & 0xFFFF if s else v


def _rotl16(v, s):
    return ((v << s) | (v >> (16 - s))) & 0xFFFF if s else v


_REV8 = [int(f"{v:08b}"[::-1], 2) for v in range(256)]


def _step8(c, d, p, reflect):
    for b in range(8):
        if reflect:
            fb = (c ^ (d >> b)) & 1
            c = (c >> 1) ^ (p if fb else 0)
        else:
            fb = ((c >> 31) ^ (d >> (7 - b))) & 1
            c = ((c << 1) & 0xFFFFFFFF) ^ (p if fb else 0)
    return c


class Fifo:
    """pc_fifo: 8-deep shift-register FIFO. A push into a full FIFO is dropped
    unless a pop happens in the same clock; clr empties it."""
    __slots__ = ("items",)

    def __init__(self):
        self.items = []

    def clock(self, clr, push, din, pop):
        items = self.items
        if clr:
            self.items = []
            return
        do_pop = pop and items
        do_push = push and (len(items) != FIFO_DEPTH or do_pop)
        if do_pop:
            del items[0]
        if do_push:
            items.append(din & 0xFF)


class Engine:
    """proto_engine + bitstream_unit + its two FIFOs."""

    def __init__(self, k):
        self.k = k
        self.txf = Fifo()
        self.rxf = Fifo()
        self.reset()

    # ------------------------------------------------------------------ reset
    def reset(self):
        self.clkdiv, self.rs_en, self.rs_rising, self.rs_off = 1, 0, 0, 0
        self.wrap_bot, self.wrap_top, self.tx_src, self.out_shr, self.in_shr = 0, 31, 0, 0, 0
        self.out_base = self.in_base = self.ss_pin = self.jmp_pin = 0
        self.btu_cfg = self.crc_poly = self.crc_init = self.crc_res = 0
        self.shiftctrl = self.div_frac = self.rs_phase = 0
        self.btu_cfg2, self.sync_cfg = 0x100, 0
        self.pc = self.x = self.y = self.osr = self.isr = self.isr_cnt = self.delay_cnt = 0
        self.osr_cnt = 8
        self.irq_waiting = 0
        self.out = self.oe = self.timeout_flag = self.btu_flag = 0
        self.div_cnt = self.div_lim_q = self.div_acc = self.div_ext = 0
        self.dp_exp_q = self.dp_w_q = self.dp_lo_q = self.dp_hi_q = self.dp_wrap_q = 0
        self.dp_eff_q = 1
        self.tick_q = self.win_hit = self.win_in_q = self.pins_prev = self.rs_prev = 0
        self.rs_lvl = self._rs_lvl_nx = self.dp_lock = self._dp_lock_nx = 0
        # bitstream unit
        self.crc = self.tx_run = self.tx_last = self.nrzi_tx = self.manch_ph = 0
        self.rx_run = self.rx_last = self.nrzi_rx_prev = self.se0_prev = self.sync_sr = 0
        self.crc_ok = 0
        self.crc_cnt = 0
        self.txf.items = []
        self.rxf.items = []

    # ------------------------------------------------------------------ views
    @property
    def tx(self):
        return self.txf.items

    @property
    def rx(self):
        return self.rxf.items

    @property
    def execctrl(self):
        return (self.in_shr << 15 | self.out_shr << 14 | self.tx_src << 12 |
                self.wrap_top << 6 | self.wrap_bot)

    @property
    def pinctrl(self):
        return self.jmp_pin << 12 | self.ss_pin << 8 | self.in_base << 4 | self.out_base

    @property
    def crc_mask(self):
        return 0xFFFF >> (15 - ((self.btu_cfg >> 8) & 15))

    def host_rdata(self, a):
        if a == 0:
            return self.rs_en << 15 | self.rs_rising << 14 | self.rs_off << 12 | self.clkdiv
        if a == 1:
            return self.execctrl
        if a == 2:
            return self.pinctrl
        if a == 3:
            return len(self.txf.items) << 8 | len(self.rxf.items)
        if a == 4:
            rx = self.rxf.items
            return 0x100 | rx[0] if rx else 0
        if a == 5:
            return self.pc << 8 | self.x
        return {6: self.btu_cfg, 7: self.crc_poly, 8: self.crc_init, 9: self.crc,
                10: self.crc_res, 11: self.shiftctrl, 12: self.rs_phase << 8 | self.div_frac,
                13: self.btu_cfg2, 14: self.sync_cfg}.get(a, 0)

    # ------------------------------------------------------------------ pre-arbiter
    def link_req(self, run, restart, instr):
        if not self.tx_src:
            return 0
        sc = self.shiftctrl
        ap_pull_req = (sc >> 1) & 1 and self.osr_cnt >= (((sc >> 5) & 7) or 8)
        if ap_pull_req:
            return 1 if (run and not restart) else 0
        exe = self.tick_q and self.delay_cnt == 0 and not restart
        if exe and instr >> 13 == 4 and instr & 0x80 and (not instr & 0x40 or self.osr_cnt & 8):
            return 1
        return 0

    # ------------------------------------------------------------------ one clock
    def evaluate(self, run, run_nx, restart, clkdiv_rst, wide, instr, uio_sync, gp_sync,
                 uio_out_q, uio_oe_q, uo_q, ts, flags, host_clr_timeout, host_clr_btu,
                 host_wr, host_addr, host_wdata, rx_pop, tx_dma_own, tx_dma_push,
                 tx_dma_data, link_empty, link_data):
        """Evaluate the engine for one clock; returns (flag_set, flag_clr).
        The next state is stored and applied by commit()."""
        btu_cfg, cfg2, sc = self.btu_cfg, self.btu_cfg2, self.shiftctrl
        line_mode = btu_cfg & 3
        stuff_len = (btu_cfg >> 2) & 7
        auto_stuff = (btu_cfg >> 5) & 1
        crc_en = (btu_cfg >> 6) & 1
        crc_lsb = (btu_cfg >> 7) & 1
        crc_w_m1 = (btu_cfg >> 8) & 15
        nrzi_inv = (btu_cfg >> 12) & 1
        tap_internal = (btu_cfg >> 13) & 1
        ones_only = cfg2 & 1
        rx_pair = (cfg2 >> 1) & 1
        crc_tx_inv = (cfg2 >> 2) & 1
        both_edge = (cfg2 >> 3) & 1
        dpll_win = (cfg2 >> 4) & 7
        sync_en = (cfg2 >> 7) & 1
        flag_mask = (cfg2 >> 8) & 15
        push_thr = ((sc >> 2) & 7) or 8
        pull_thr = ((sc >> 5) & 7) or 8
        wrap_cond = (sc >> 8) & 3

        host_wr_crc_init = host_wr and host_addr == 8
        host_tx_push = host_wr and host_addr == 3 and not tx_dma_own

        x, y, osr, isr = self.x, self.y, self.osr, self.isr
        osr_cnt, isr_cnt = self.osr_cnt, self.isr_cnt
        crc_reg = self.crc
        txi, rxi = self.txf.items, self.rxf.items
        tx_empty = 0 if txi else 1
        rx_empty = 0 if rxi else 1
        rx_full = 1 if len(rxi) == FIFO_DEPTH else 0

        # ---- virtual input pins
        uio_eff = ((uio_oe_q & uio_out_q) | (~uio_oe_q & uio_sync)) & 0xFF
        if tap_internal:
            pins = self.crc_ok << 15 | uo_q << 8 | uio_eff
        else:  # pin 14 = DPLL edge level (Manchester bit) while the window is on
            pins = (self.crc_ok << 15 | (self.rs_lvl if dpll_win else 0) << 14 |
                    gp_sync << 8 | uio_sync)
        in_base = self.in_base
        in_rot = _rotr16(pins, in_base)
        rs_pin = (in_rot >> self.rs_off) & 1
        rs_prev = self.rs_prev
        if both_edge:
            rs_edge = rs_pin ^ rs_prev
        elif self.rs_rising:
            rs_edge = rs_pin & (rs_prev ^ 1)
        else:
            rs_edge = (rs_pin ^ 1) & rs_prev

        # ---- clock divider / DPLL
        clkdiv = self.clkdiv
        clkdiv_nx = (host_wdata & 0xFFF) if (host_wr and host_addr == 0) else clkdiv
        div_cnt, div_lim_q = self.div_cnt, self.div_lim_q
        div_wrap = div_cnt >= div_lim_q
        frac_sum = self.div_acc + self.div_frac
        dp_on = dpll_win != 0
        dp_eff = clkdiv or 1
        dp_exp_nx = div_lim_q if self.rs_phase == 0 else self.rs_phase - 1
        dp_w_nx = dp_eff >> (8 - dpll_win)
        dp_exp_q, dp_w_q, dp_eff_q = self.dp_exp_q, self.dp_w_q, self.dp_eff_q
        dp_lo_r = (dp_exp_q - dp_w_q) & 0x1FFF
        dp_hi_r = dp_exp_q + dp_w_q
        dp_lo_wr = (dp_lo_r >> 12) & 1
        dp_hi_wr = 1 if dp_hi_r > div_lim_q else 0
        dp_lo_nx = ((dp_lo_r & 0xFFF) + dp_eff_q) & 0xFFF if dp_lo_wr else dp_lo_r & 0xFFF
        dp_hi_nx = ((dp_hi_r & 0xFFF) - dp_eff_q) & 0xFFF if dp_hi_wr else dp_hi_r & 0xFFF
        ge_lo = div_cnt >= self.dp_lo_q
        le_hi = div_cnt <= self.dp_hi_q
        dp_in = 1 if ((ge_lo or le_hi) if self.dp_wrap_q else (ge_lo and le_hi)) else 0
        rs_own = ((self.oe & 0x7FFF) >> ((in_base + self.rs_off) & 15)) & 1
        # windowed: one edge per window opening (the reload count rs_phase is itself inside
        # the window); unlocked (after a carrier loss): any edge
        rs_accept = self.rs_en and rs_edge and not rs_own and \
            (not dp_on or (dp_in and not self.win_hit) or not self.dp_lock)
        carrier_loss = 1 if (dp_on and self.rs_en and run and self.win_in_q and not dp_in
                             and not self.win_hit) else 0

        exe = 1 if (self.tick_q and self.delay_cnt == 0 and not restart) else 0

        # ---- instruction fields
        op = instr >> 13
        ss_mode = (instr >> 11) & 3
        f_sel = (instr >> 5) & 7
        f_btu = (instr >> 4) & 1
        f_cnt = instr & 15
        n_cnt = 8 if (f_cnt == 0 or f_cnt & 8) else f_cnt
        is_in, is_out, is_fifo, is_mov, is_irq = op == 2, op == 3, op == 4, op == 5, op == 6

        out_btu = f_btu and f_sel != 6
        btu_txm = {2: 1, 3: 2, 4: 3}.get(f_cnt, 0)
        out_subop = is_out and out_btu and btu_txm
        n_out = 1 if (f_btu or f_sel == 6 or f_sel == 7) else n_cnt
        out_mask = (1 << n_out) - 1
        if self.out_shr:
            out_bits = osr & out_mask
            osr_shift = osr >> n_out
        else:
            out_bits = (osr >> (8 - n_out)) & out_mask
            osr_shift = (osr << n_out) & 0xFF

        if f_sel == 0:
            in_src = in_rot & 0xFF
        elif f_sel == 1:
            in_src = x
        elif f_sel == 2:
            in_src = y
        elif f_sel == 3:
            in_src = 0
        elif f_sel == 4:
            in_src = isr
        elif f_sel == 5:
            in_src = osr
        elif f_sel == 6:
            in_src = crc_reg & 0xFF
        else:
            in_src = ts & 0xFF

        # ---- linked pull source
        tx_src = self.tx_src
        if tx_src == 0:
            pull_src_empty = tx_empty
            pull_src_data = txi[0] if txi else 0
        else:
            pull_src_empty = link_empty
            pull_src_data = link_data

        # ---- background autopush / autopull
        ap_push_req = 1 if (sc & 1 and isr_cnt >= push_thr) else 0
        ap_pull_req = 1 if ((sc >> 1) & 1 and osr_cnt >= pull_thr) else 0
        ap_push = ap_push_req and run and not restart and not rx_full
        ap_pull = ap_pull_req and run and not restart and not pull_src_empty
        msrc = instr & 7
        uses_isr = (is_in or (is_fifo and not instr & 0x80) or (is_irq and (instr >> 4) & 3 == 3)
                    or (is_mov and (f_sel == 5 or msrc == 5)))
        osr_wr = (is_fifo and instr & 0x80) or (is_mov and f_sel == 6 and msrc != 6)
        osr_rd = ((is_out and not out_subop) or (is_in and f_sel == 5) or (is_mov and msrc == 6))
        uses_osr = osr_rd or (osr_wr and not pull_src_empty)
        ap_block = (ap_push_req and uses_isr) or (ap_pull_req and uses_osr)
        exec_go = exe and not ap_block

        btu_tx_step = exec_go and is_out and out_btu
        btu_rx_step = exec_go and is_in and f_btu
        btu_crc_feed = exec_go and is_out and f_sel == 6
        btu_soft_rst = restart or (exec_go and is_mov and f_sel == 7) or \
            (exec_go and is_irq and (instr >> 4) & 3 == 1 and not instr & 1)
        crc_load = host_wr_crc_init or (exec_go and is_irq and (instr >> 4) & 3 == 1 and instr & 1)
        crc_seed = host_wdata if host_wr_crc_init else self.crc_init

        # ---- bitstream unit (combinational)
        crc_mask = 0xFFFF >> (15 - crc_w_m1)
        crc_out = (crc_reg & 1) if crc_lsb else (crc_reg >> crc_w_m1) & 1
        crc_shift = (crc_reg >> 1) if crc_lsb else (crc_reg << 1) & crc_mask
        stuff_on = 1 if (stuff_len and auto_stuff) else 0
        is_manch = line_mode == 2
        is_nrzi = line_mode == 1
        is_flush = btu_txm == 1
        is_crca = btu_txm == 3
        is_crcb = btu_txm in (2, 3)
        tx_run, tx_last, manch_ph = self.tx_run, self.tx_last, self.manch_ph
        tx_stuff = 1 if (stuff_on and tx_run == stuff_len) else 0
        stuff_bit = 0 if ones_only else tx_last ^ 1
        dbit = (crc_out ^ crc_tx_inv) if is_crcb else (out_bits & 1)
        cbit = stuff_bit if tx_stuff else dbit
        tx_commit = (not is_manch) or manch_ph
        nrzi_tx_nx = self.nrzi_tx ^ (cbit if nrzi_inv else cbit ^ 1)
        flush_idle = is_flush and not tx_stuff
        if is_nrzi:
            tx_pin = nrzi_tx_nx
        elif is_manch and manch_ph:
            tx_pin = cbit ^ 1
        else:
            tx_pin = cbit
        tx_drive = not flush_idle
        tx_run_inc = 7 if tx_run == 7 else tx_run + 1
        if ones_only:
            tx_run_data = tx_run_inc if dbit else 0
        else:
            tx_run_data = tx_run_inc if dbit == tx_last else 1
        crca_done = self.crc_cnt > crc_w_m1
        crca_last = self.crc_cnt == crc_w_m1
        stuff_next = stuff_on and tx_run_data == stuff_len
        crca_cons = crca_done if tx_stuff else (crca_done or (crca_last and not stuff_next))
        tx_consume = flush_idle or (tx_commit and (crca_cons if is_crca else
                                                   (is_flush or not tx_stuff)))
        tx_emit = btu_tx_step and not flush_idle and tx_commit
        tx_data_cm = tx_emit and not tx_stuff and not is_flush
        tx_stuff_cm = tx_emit and tx_stuff

        rx_sample = in_src & 1
        rx_sample2 = (in_src >> 1) & 1
        se0 = rx_pair and not rx_sample and not rx_sample2
        rx_same = 1 if rx_sample == self.nrzi_rx_prev else 0
        rx_bit = (rx_same ^ nrzi_inv) if is_nrzi else rx_sample
        rx_run, rx_last = self.rx_run, self.rx_last
        rx_discard = 1 if (stuff_on and rx_run == stuff_len) else 0
        rx_run_inc = 7 if rx_run == 7 else rx_run + 1
        if ones_only:
            rx_run_data = rx_run_inc if rx_bit else 0
        else:
            rx_run_data = rx_run_inc if rx_bit == rx_last else 1
        rx_run_stuf = 0 if (ones_only and not rx_bit) else 1
        rx_live = btu_rx_step and not se0
        rx_data_cm = rx_live and not rx_discard

        crc_step = btu_crc_feed or (crc_en and ((tx_data_cm and not is_crcb) or rx_data_cm))
        if btu_crc_feed:
            crc_in = out_bits & 1
        elif btu_tx_step:
            crc_in = dbit
        else:
            crc_in = rx_bit
        crc_next = crc_shift ^ ((self.crc_poly & crc_mask) if (crc_out ^ crc_in) else 0)
        crc_shout = tx_data_cm and is_crcb
        sync_nx = rx_bit << 7 | self.sync_sr
        sync_hit = sync_en and rx_data_cm and \
            ((sync_nx ^ self.sync_cfg) & (self.sync_cfg >> 8) & 0xFF) == 0
        se0_evt = btu_rx_step and se0 and self.se0_prev
        err_evt = tx_stuff_cm or \
            (tx_data_cm and not auto_stuff and stuff_len and tx_run_data == stuff_len) or \
            (rx_live and rx_discard and rx_bit == rx_last)
        if btu_soft_rst or crc_load:
            crc_d = crc_seed & crc_mask
        elif crc_step:
            crc_d = crc_next
        elif crc_shout:
            crc_d = crc_shift
        else:
            crc_d = crc_reg
        btu_flag_set = ((flag_mask & 1 and err_evt) or (flag_mask & 2 and se0_evt) or
                        (flag_mask & 4 and sync_hit) or (flag_mask & 8 and carrier_loss))

        # ---- IN datapath
        n_in = 1 if f_btu else n_cnt
        in_bits = rx_bit if f_btu else in_src & ((1 << n_in) - 1)
        if self.in_shr:
            isr_in = ((isr >> n_in) | (in_bits << (8 - n_in))) & 0xFF
        else:
            isr_in = ((isr << n_in) | in_bits) & 0xFF

        # ---- main decode
        stall = sym_stall = 0
        pc_jump = 0
        pc_jump_val = instr & 63
        x_nv, y_nv = x, y
        x_we = y_we = isr_we = osr_we = 0
        isr_nv, isr_cnt_nv, osr_nv, osr_cnt_nv = isr, isr_cnt, osr, osr_cnt
        pw_en = pd_en = 0
        pw_mask8 = pw_val8 = pd_val8 = 0
        instr_push = 0
        push_data = isr
        instr_pull_own = 0
        flag_set = flag_clr = 0
        irq_wait_set = irq_wait_clr = 0
        set_timeout = clr_flags = resync_cmd = 0
        new_delay = (instr >> 8) & 7

        if exec_go:
            if op == 0:  # JMP
                new_delay = (instr >> 6) & 3
                cond = (instr >> 8) & 7
                if cond == 0:
                    jt = 1
                elif cond == 1:
                    jt = x == 0
                elif cond == 2:
                    jt = x != 0
                    x_we, x_nv = 1, (x - 1) & 0xFF
                elif cond == 3:
                    jt = y == 0
                elif cond == 4:
                    jt = y != 0
                    y_we, y_nv = 1, (y - 1) & 0xFF
                elif cond == 5:
                    jt = (pins >> self.jmp_pin) & 1
                elif cond == 6:
                    jt = x != y
                else:
                    jt = self.timeout_flag or self.btu_flag
                    clr_flags = jt
                pc_jump = jt
            elif op == 1:  # WAIT
                src = (instr >> 5) & 3
                pol = (instr >> 7) & 1
                if src == 0:
                    wcond = ((in_rot >> (instr & 15)) & 1) == pol
                elif src == 1:
                    wcond = ((pins >> (instr & 15)) & 1) == pol
                elif src == 2:
                    wcond = ((flags >> (instr & 7)) & 1) == pol
                else:
                    e_now = (in_rot >> (instr & 7)) & 1
                    e_prev = (_rotr16(self.pins_prev, in_base) >> (instr & 7)) & 1
                    wcond = (e_now and not e_prev) if pol else (not e_now and e_prev)
                if wcond:
                    if src == 2 and pol and instr & 8:
                        flag_clr = 1 << (instr & 7)
                elif instr & 16:
                    if y == 0:
                        set_timeout = 1
                    else:
                        y_we, y_nv, stall = 1, y - 1, 1
                else:
                    stall = 1
            elif op == 2:  # IN
                if not (f_btu and rx_discard):
                    isr_we, isr_nv, isr_cnt_nv = 1, isr_in, min(isr_cnt + n_in, 8)
            elif op == 3:  # OUT
                if out_btu:
                    ob = tx_pin
                    pair = f_sel == 7 or (line_mode == 3 and f_sel == 0)
                    if tx_drive:
                        if f_sel in (0, 7):
                            pw_en, pw_mask8, pw_val8 = 1, (3 if pair else 1), ((ob ^ 1) << 1 | ob)
                        elif f_sel == 1:
                            pd_en, pw_mask8, pd_val8 = 1, 1, ob
                    if not tx_consume:
                        stall = sym_stall = 1
                    else:
                        if btu_txm == 0:
                            osr_we, osr_nv, osr_cnt_nv = 1, osr_shift, min(osr_cnt + n_out, 8)
                        if tx_drive:
                            if f_sel == 2:
                                x_we, x_nv = 1, ob
                            elif f_sel == 3:
                                y_we, y_nv = 1, ob
                            elif f_sel == 5:
                                pc_jump, pc_jump_val = 1, ob
                else:
                    osr_we, osr_nv, osr_cnt_nv = 1, osr_shift, min(osr_cnt + n_out, 8)
                    if f_sel == 0:
                        pw_en, pw_mask8, pw_val8 = 1, out_mask, out_bits
                    elif f_sel == 1:
                        pd_en, pw_mask8, pd_val8 = 1, out_mask, out_bits
                    elif f_sel == 2:
                        x_we, x_nv = 1, out_bits
                    elif f_sel == 3:
                        y_we, y_nv = 1, out_bits
                    elif f_sel == 5:
                        pc_jump, pc_jump_val = 1, out_bits & 63
                    elif f_sel == 7:
                        b0 = out_bits & 1
                        pw_en, pw_mask8, pw_val8 = 1, 3, (b0 ^ 1) << 1 | b0
            elif op == 4:  # FIFO
                if not instr & 0x80:
                    if not instr & 0x40 or isr_cnt & 8:
                        if rx_full:
                            if instr & 0x20:
                                stall = 1
                        else:
                            instr_push = 1
                            sp = instr & 31
                            if sp == 1:
                                push_data = ts & 0xFF
                            elif sp == 2:
                                push_data = ts >> 8
                            elif sp == 3:
                                push_data = crc_reg & 0xFF
                            elif sp == 4:
                                push_data = crc_reg >> 8
                            else:
                                push_data = isr
                                isr_we, isr_nv, isr_cnt_nv = 1, 0, 0
                else:
                    if not instr & 0x40 or osr_cnt & 8:
                        if pull_src_empty:
                            if instr & 0x20:
                                stall = 1
                        else:
                            osr_we, osr_nv, osr_cnt_nv = 1, pull_src_data, 0
                            instr_pull_own = tx_src == 0
            elif op == 5:  # MOV
                mop = (instr >> 3) & 3
                if msrc == 0:
                    raw = in_rot & 0xFF
                elif msrc == 1:
                    raw = x
                elif msrc == 2:
                    raw = y
                elif msrc == 3:
                    raw = 0
                elif msrc == 4:
                    raw = self.btu_flag << 3 | self.timeout_flag << 2 | rx_empty << 1 | tx_empty
                elif msrc == 5:
                    raw = isr
                elif msrc == 6:
                    raw = osr
                else:
                    raw = (crc_reg & 0xFF, ts & 0xFF, crc_reg >> 8, ts >> 8)[mop]
                if msrc == 7:
                    mv = raw
                elif mop == 1:
                    mv = raw ^ 0xFF
                elif mop == 2:
                    mv = _REV8[raw]
                else:
                    mv = raw
                if f_sel == 0:
                    pw_en, pw_mask8, pw_val8 = 1, 0xFF, mv
                elif f_sel == 1:
                    x_we, x_nv = 1, mv
                elif f_sel == 2:
                    y_we, y_nv = 1, mv
                elif f_sel == 3:
                    pd_en, pw_mask8, pd_val8 = 1, 0xFF, mv
                elif f_sel == 4:
                    pc_jump, pc_jump_val = 1, mv & 63
                elif f_sel == 5:
                    isr_we, isr_nv, isr_cnt_nv = 1, mv, 0
                elif f_sel == 6:
                    osr_we, osr_nv, osr_cnt_nv = 1, mv, 0
            elif op == 6:  # IRQ
                mode = (instr >> 4) & 3
                if mode == 0:
                    onehot = 1 << (instr & 7)
                    if instr & 0x80:
                        flag_clr = onehot
                    elif instr & 0x40:
                        if not self.irq_waiting:
                            flag_set, irq_wait_set, stall = onehot, 1, 1
                        elif flags & onehot:
                            stall = 1
                        else:
                            irq_wait_clr = 1
                    else:
                        flag_set = onehot
                elif mode == 2:
                    resync_cmd = 1
                elif mode == 3:
                    isr_we, isr_cnt_nv = 1, 8
                    isr_nv = (ts >> 8) if instr & 1 else ts & 0xFF
            else:  # SET
                imm = instr & 31
                if f_sel == 0:
                    pw_en, pw_mask8, pw_val8 = 1, 0x1F, imm
                elif f_sel == 1:
                    pd_en, pw_mask8, pd_val8 = 1, 0x1F, imm
                elif f_sel == 2:
                    x_we, x_nv = 1, imm
                elif f_sel == 3:
                    y_we, y_nv = 1, imm
                elif f_sel == 4:
                    x_we, x_nv = 1, (imm & 7) << 5 | (x & 31)
                elif f_sel == 5:
                    y_we, y_nv = 1, (imm & 7) << 5 | (y & 31)
                elif f_sel == 6:
                    pw_en, pd_en, pw_mask8, pw_val8, pd_val8 = 1, 1, 3, imm & 3, 3
                else:
                    new_delay = ((imm + 1) << 2) & 0xFF

        push_en = instr_push or ap_push
        pull_own = instr_pull_own or (ap_pull and tx_src == 0)
        complete = exe and not (stall or ap_block)

        # ---- pc sequencing
        pc = self.pc
        pc_inc = (pc + 1) & (63 if wide else 31)
        wmask = 63 if wide else 31
        at_top = pc == (self.wrap_top & wmask)
        osr_empty = (osr_cnt_nv if (exec_go and osr_we) else osr_cnt) >= pull_thr
        wrap_exit = (wrap_cond == 1 and self.btu_flag) or \
            (wrap_cond == 2 and osr_empty and pull_src_empty)
        data_gone = wrap_cond == 2 and osr_empty and pull_src_empty
        skip_loop = data_gone and not at_top and pc_inc == (self.wrap_bot & wmask)
        if pc_jump:
            pc_nx = pc_jump_val & wmask
        elif skip_loop:
            pc_nx = ((self.wrap_top & wmask) + 1) & wmask
        elif at_top and not wrap_exit:
            pc_nx = self.wrap_bot & wmask
        else:
            pc_nx = pc_inc

        # ---- pin write + side-set
        out_base = self.out_base
        out_cur, oe_cur = self.out, self.oe
        if pw_en:
            pm = _rotl16(pw_mask8, out_base)
            out_w = (out_cur & ~pm) | (_rotl16(pw_val8, out_base) & pm)
        else:
            out_w = out_cur
        if pd_en:
            pm = _rotl16(pw_mask8, out_base)
            oe_w = (oe_cur & ~pm) | (_rotl16(pd_val8, out_base) & pm)
        else:
            oe_w = oe_cur
        if complete and ss_mode:
            ssm = 1 << self.ss_pin
            if ss_mode == 3:
                ssb = ((out_cur >> self.ss_pin) & 1) ^ 1
            else:
                ssb = ss_mode == 2
            out_nx = (out_w & ~ssm) | (ssm if ssb else 0)
        else:
            out_nx = out_w

        # ================================================================ next state
        # sequential state (pc, regs)
        if restart:
            n_pc = self.wrap_bot & wmask
            n_x = n_y = n_osr = n_isr = n_isr_cnt = n_delay = n_irqw = 0
            n_osr_cnt = 8
        else:
            n_x, n_y, n_irqw = x, y, self.irq_waiting
            if exec_go:
                if x_we:
                    n_x = x_nv & 0xFF
                if y_we:
                    n_y = y_nv & 0xFF
                if irq_wait_set:
                    n_irqw = 1
                elif irq_wait_clr:
                    n_irqw = 0
            if ap_push:
                n_isr, n_isr_cnt = 0, 0
            elif exec_go and isr_we:
                n_isr, n_isr_cnt = isr_nv, isr_cnt_nv
            else:
                n_isr, n_isr_cnt = isr, isr_cnt
            if ap_pull:
                n_osr, n_osr_cnt = pull_src_data, 0
            elif exec_go and osr_we:
                n_osr, n_osr_cnt = osr_nv, osr_cnt_nv
            else:
                n_osr, n_osr_cnt = osr, osr_cnt
            if complete:
                n_delay, n_pc = new_delay, pc_nx
            elif exec_go and sym_stall:
                n_delay, n_pc = new_delay, pc
            elif self.tick_q and not exe:
                n_delay, n_pc = self.delay_cnt - 1, pc
            else:
                n_delay, n_pc = self.delay_cnt, pc

        # divider next state
        div_acc, div_ext = self.div_acc, self.div_ext
        n_div_cnt, n_div_acc, n_div_ext = div_cnt, div_acc, div_ext
        if restart or clkdiv_rst:
            n_div_cnt, n_div_acc, n_div_ext, div_zero_nx = 0, 0, 0, 1
        elif run:
            if resync_cmd:
                n_div_cnt, div_zero_nx = 0, 1
            elif rs_accept:
                n_div_cnt, div_zero_nx = self.rs_phase, self.rs_phase == 0
            elif div_wrap and div_ext:
                n_div_ext, div_zero_nx = 0, 0
            elif div_wrap:
                n_div_cnt, n_div_acc, n_div_ext, div_zero_nx = 0, frac_sum & 0xFF, frac_sum >> 8, 1
            else:
                n_div_cnt, div_zero_nx = div_cnt + 1, 0
        else:
            div_zero_nx = div_cnt == 0

        if restart:
            n_to = 0
        elif set_timeout:
            n_to = 1
        elif clr_flags or host_clr_timeout:
            n_to = 0
        else:
            n_to = self.timeout_flag
        if restart:
            n_bf = 0
        elif btu_flag_set:
            n_bf = 1
        elif clr_flags or host_clr_btu:
            n_bf = 0
        else:
            n_bf = self.btu_flag

        n_win_hit, n_win_in = self.win_hit, self.win_in_q
        if restart or clkdiv_rst:
            n_win_hit = n_win_in = 0
        elif run:
            n_win_in = dp_in
            if rs_accept:
                n_win_hit = 1
            elif self.win_in_q and not dp_in:
                n_win_hit = 0
        # DPLL lock and edge level: an accepted edge locks and latches the line level,
        # a carrier loss unlocks (the next edge is accepted anywhere) and clears the level
        if restart or clkdiv_rst:
            self._rs_lvl_nx = self._dp_lock_nx = 0
        elif run and rs_accept:
            self._rs_lvl_nx, self._dp_lock_nx = rs_pin, 1
        elif carrier_loss:
            self._rs_lvl_nx = self._dp_lock_nx = 0
        else:
            self._rs_lvl_nx, self._dp_lock_nx = self.rs_lvl, self.dp_lock

        # BTU sequential
        if btu_soft_rst:
            b_tx_run = b_tx_last = b_nrzi_tx = b_manch = 0
            b_rx_run = b_rx_last = b_nrzi_rx = b_se0 = b_sync = 0
        else:
            b_tx_run, b_tx_last, b_nrzi_tx, b_manch = tx_run, tx_last, self.nrzi_tx, manch_ph
            b_rx_run, b_rx_last, b_nrzi_rx = rx_run, rx_last, self.nrzi_rx_prev
            b_se0, b_sync = self.se0_prev, self.sync_sr
            if btu_tx_step and not flush_idle:
                if is_manch and not manch_ph:
                    b_manch = 1
                else:
                    b_manch = 0
                    if is_nrzi:
                        b_nrzi_tx = nrzi_tx_nx
                    if tx_stuff:
                        b_tx_run, b_tx_last = (0 if ones_only else 1), stuff_bit
                    else:
                        b_tx_run, b_tx_last = tx_run_data, dbit
            if btu_rx_step:
                b_se0 = 1 if se0 else 0
            if rx_live:
                if is_nrzi:
                    b_nrzi_rx = rx_sample
                b_rx_run = rx_run_stuf if rx_discard else rx_run_data
                b_rx_last = rx_bit
            if rx_data_cm:
                b_sync = sync_nx >> 1
        b_crc_ok = 1 if (crc_en and ((crc_reg ^ self.crc_res) & crc_mask) == 0) else 0
        tx_emit_b = btu_tx_step and not flush_idle and tx_commit
        if btu_soft_rst or crc_load:
            b_crc_cnt = 0
        elif tx_emit_b and is_crca:
            b_crc_cnt = 0 if crca_cons else (self.crc_cnt if tx_stuff else self.crc_cnt + 1)
        else:
            b_crc_cnt = self.crc_cnt

        self._nx = (
            n_pc, n_x, n_y, n_osr, n_osr_cnt, n_isr, n_isr_cnt, n_delay, n_irqw,
            out_nx & 0x7FFF, 0 if restart else oe_w & 0x7FFF, n_to, n_bf,
            n_div_cnt, (clkdiv_nx - 1) if clkdiv_nx else 0, n_div_acc, n_div_ext,
            dp_exp_nx & 0xFFF, dp_w_nx, dp_eff, dp_lo_nx, dp_hi_nx, dp_lo_wr | dp_hi_wr,
            1 if (run_nx and div_zero_nx) else 0, n_win_hit, n_win_in,
            pins if (self.tick_q or not run) else self.pins_prev, rs_pin,
            crc_d, b_tx_run, b_tx_last, b_nrzi_tx, b_manch, b_rx_run, b_rx_last,
            b_nrzi_rx, b_se0, b_sync, b_crc_ok, b_crc_cnt,
        )
        self._fifo = (restart,
                      (tx_dma_push if tx_dma_own else host_tx_push),
                      (tx_dma_data if tx_dma_own else host_wdata & 0xFF), pull_own,
                      push_en, push_data, rx_pop)
        self._host = (host_wr, host_addr, host_wdata)
        return flag_set, flag_clr

    def commit(self):
        (self.pc, self.x, self.y, self.osr, self.osr_cnt, self.isr, self.isr_cnt,
         self.delay_cnt, self.irq_waiting, self.out, self.oe, self.timeout_flag, self.btu_flag,
         self.div_cnt, self.div_lim_q, self.div_acc, self.div_ext,
         self.dp_exp_q, self.dp_w_q, self.dp_eff_q, self.dp_lo_q, self.dp_hi_q, self.dp_wrap_q,
         self.tick_q, self.win_hit, self.win_in_q, self.pins_prev, self.rs_prev,
         self.crc, self.tx_run, self.tx_last, self.nrzi_tx, self.manch_ph, self.rx_run,
         self.rx_last, self.nrzi_rx_prev, self.se0_prev, self.sync_sr, self.crc_ok,
         self.crc_cnt) = self._nx
        self.rs_lvl, self.dp_lock = self._rs_lvl_nx, self._dp_lock_nx
        clr, tpush, tdin, tpop, rpush, rdin, rpop = self._fifo
        self.txf.clock(clr, tpush, tdin, tpop)
        self.rxf.clock(clr, rpush, rdin, rpop)
        host_wr, a, d = self._host
        if host_wr:
            if a == 0:
                self.clkdiv, self.rs_off = d & 0xFFF, (d >> 12) & 3
                self.rs_rising, self.rs_en = (d >> 14) & 1, (d >> 15) & 1
            elif a == 1:
                self.wrap_bot, self.wrap_top, self.tx_src = d & 63, (d >> 6) & 63, (d >> 12) & 3
                self.out_shr, self.in_shr = (d >> 14) & 1, (d >> 15) & 1
            elif a == 2:
                self.out_base, self.in_base = d & 15, (d >> 4) & 15
                self.ss_pin, self.jmp_pin = (d >> 8) & 15, (d >> 12) & 15
            elif a == 6:
                self.btu_cfg = d & 0x3FFF
            elif a == 7:
                self.crc_poly = d
            elif a == 8:
                self.crc_init = d
            elif a == 10:
                self.crc_res = d
            elif a == 11:
                self.shiftctrl = d & 0x3FF
            elif a == 12:
                self.div_frac, self.rs_phase = d & 0xFF, d >> 8
            elif a == 13:
                self.btu_cfg2 = d & 0xFFF
            elif a == 14:
                self.sync_cfg = d


class SramPort:
    """sram_port boundary flops + the IHP behavioural macro (one bank).

    Unwritten macro bits read as X in RTL; the model stores 0 and counts reads
    of words with unwritten bits in `x_reads` so tests can catch them."""

    def __init__(self):
        self.mem = [0] * 256
        self.known = [0] * 256  # written-bit mask per word
        self.dr = 0
        self.dr_known = 0
        self.x_reads = 0
        self.reset()

    def reset(self):
        self.men = self.wen = self.ren = 0
        self.addr = self.din = self.bm = 0
        self.rd_p1 = self.rd_p2 = self.tag_p1 = self.tag_p2 = 0
        self.rd_valid = self.rd_tag = self.rd_data = 0

    def macro_clock(self):
        """The macro samples its (pre-edge) boundary flops at every clock edge."""
        a = self.addr
        if self.men and self.wen:
            bm = self.bm
            self.mem[a] = (self.mem[a] & ~bm) | (self.din & bm)
            self.known[a] |= bm
        elif self.men and self.ren:
            self.dr = self.mem[a]
            self.dr_known = self.known[a]

    def clock(self, en, req, we, addr, wdata, bm, tag):
        go = en and req
        if self.rd_p2:
            self.rd_data = self.dr
            if self.dr_known != 0xFFFF:
                self.x_reads += 1
        self.rd_valid, self.rd_tag = self.rd_p2, self.tag_p2
        self.rd_p2, self.tag_p2 = self.rd_p1, self.tag_p1
        self.rd_p1, self.tag_p1 = (1 if (go and not we) else 0), tag
        self.men = 1 if go else 0
        self.wen = 1 if (go and we) else 0
        self.ren = 1 if (go and not we) else 0
        if go:
            self.addr, self.din = addr, wdata
            self.bm = bm if we else 0


class Dma:
    """dma_engine."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.cfg = self.base = self.len = self.cmt_en = self.cmt_sel = 0
        self.busy = self.armed = self.done = self.ovf = self.conflict = 0
        self.cnt = self.cmt = self.clen = self.bb = self.bb_v = 0
        self.rd_infl = self.rd_stale = self.fcs_i = self.stopping = self.cmt_pend = 0

    @property
    def sm(self):
        return self.cfg & 3

    @property
    def is_tx(self):
        return (self.cfg >> 2) & 1

    def regs(self):
        chunk = (self.cfg >> 3) & (self.cfg >> 2) & 1
        return (self.cfg, self.base,
                self.cmt_sel << 13 | self.cmt_en << 12 | self.len,
                self.conflict << 15 | self.ovf << 14 | self.done << 13 | self.busy << 12 |
                self.armed << 10 | (self.cmt if chunk else self.cnt))

    def comb(self, en, wr, wdata, flags, rx_empty, rx_heads, tx_full, host_rx_rd, inhibit,
             slot, crc_attached, crc_append, crc_busy, crc_match, crc_fcs):
        """wr = (wr_ctrl, wr_base, wr_len, wr_cur). Returns the module outputs."""
        cfg = self.cfg
        sm = cfg & 3
        is_tx = (cfg >> 2) & 1
        chunk = (cfg >> 3) & is_tx
        trig_en = (cfg >> 4) & 1
        trig_sel = (cfg >> 5) & 7
        done_en = (cfg >> 8) & 1
        done_sel = (cfg >> 9) & 7
        busy, cnt, bb_v = self.busy, self.cnt, self.bb_v
        target = self.clen if chunk else self.len
        pay_done = cnt == target
        off = ((self.cmt + cnt) if chunk else cnt) & 0x1FF
        byte_a = (self.base + off) & 0x1FF
        wr_ctrl = wr[0]
        cmd_go = wr_ctrl and wdata & 0x2000 and en
        cmd_commit = wr_ctrl and wdata & 0x4000
        cmd_abort = (wr_ctrl and wdata & 0x8000) or not en
        cmt_flag = self.cmt_en and (flags >> self.cmt_sel) & 1
        commit = chunk and not busy and not cmd_abort and (self.cmt_pend or cmt_flag)
        fire = self.armed and not busy and not cmd_abort and not commit and \
            (not trig_en or (flags >> trig_sel) & 1)
        rem = (self.len - self.cmt) if self.len > self.cmt else 0
        clen_nx = 8 if rem >= 8 else rem
        fcs_on = crc_attached and crc_append and not chunk
        fcs_done = (not fcs_on) or self.fcs_i == 4
        txfull = (tx_full >> sm) & 1
        tx_act = busy and is_tx and not inhibit and not cmd_abort
        want_rd = tx_act and not pay_done and not bb_v and not self.rd_infl
        pay_push = tx_act and not pay_done and bb_v and not txfull
        fcs_push = tx_act and pay_done and not fcs_done and not crc_busy and not txfull
        fcs_byte = (crc_fcs >> (8 * (self.fcs_i & 3))) & 0xFF
        tx_push = pay_push or fcs_push
        tx_data = fcs_byte if pay_done else self.bb
        rxe = (rx_empty >> sm) & 1
        rx_act = busy and not is_tx and not inhibit and not cmd_abort
        rx_room = cnt != self.len or self.cmt_en
        rx_grant = rx_act and not bb_v and rx_room and not rxe and not (host_rx_rd >> sm) & 1
        rx_byte = rx_heads[sm]
        rx_store = rx_grant and cnt != self.len
        rx_write = rx_act and bb_v and slot
        rx_stop = rx_act and self.cmt_en and not self.stopping and \
            (flags >> self.cmt_sel) & 1
        sreq = (slot and want_rd) or rx_write
        tx_fin = tx_act and pay_done and not bb_v and not self.rd_infl and fcs_done
        rx_fin = rx_act and not bb_v and not crc_busy and not rx_grant and \
            ((self.stopping and rxe) if self.cmt_en else cnt == self.len)
        finish = busy and not cmd_abort and (tx_fin if is_tx else rx_fin)
        crc_ok_pulse = finish and not is_tx and crc_attached and crc_match
        flag_set = (1 << done_sel) if (finish and done_en) else 0
        flag_clr = 0
        if fire and trig_en:
            flag_clr |= 1 << trig_sel
        if rx_stop:
            flag_clr |= 1 << self.cmt_sel
        if commit and not self.cmt_pend and cmt_flag:
            flag_clr |= 1 << self.cmt_sel
        self._c = (cmd_go, cmd_commit, cmd_abort, commit, fire, clen_nx, pay_push, fcs_push,
                   rx_grant, rx_store, rx_write, rx_stop, finish, chunk, trig_en, byte_a,
                   rx_byte, slot and want_rd, wr, wdata, (host_rx_rd >> sm) & 1)
        return dict(
            rx_pop=(1 << sm) if rx_grant else 0,
            tx_own=(1 << sm) if (busy and is_tx) else 0,
            tx_push=1 if tx_push else 0, tx_data=tx_data,
            sreq=1 if sreq else 0, swe=1 if rx_write else 0, saddr=byte_a >> 1,
            swdata=self.bb << 8 | self.bb, sbm=0xFF00 if byte_a & 1 else 0x00FF,
            done=1 if finish else 0, crc_ok=1 if crc_ok_pulse else 0,
            flag_set=flag_set, flag_clr=flag_clr,
            crc_init=1 if (fire and crc_attached and not chunk) else 0,
            crc_feed=1 if (crc_attached and not chunk and (pay_push or rx_grant)) else 0,
            crc_byte=self.bb if is_tx else rx_byte)

    def commit(self, host_tx_wr, rd_valid, rd_data):
        (cmd_go, cmd_commit, cmd_abort, commit, fire, clen_nx, pay_push, fcs_push, rx_grant,
         rx_store, rx_write, rx_stop, finish, chunk, trig_en, byte_a, rx_byte, issue_rd,
         wr, wdata, host_rx_sm) = self._c
        wr_ctrl, wr_base, wr_len, wr_cur = wr
        busy, is_tx, sm = self.busy, self.is_tx, self.sm
        rd_infl, rd_stale = self.rd_infl, self.rd_stale
        if wr_ctrl and (not busy or wdata & 0x8000):
            self.cfg = wdata & 0xFFF
        if wr_base:
            self.base, self.cmt = wdata & 0x1FF, 0
        if wr_len:
            self.len, self.cmt_en, self.cmt_sel = wdata & 0x3FF, (wdata >> 12) & 1, wdata >> 13
            self.cmt = 0
        if wr_cur:
            if wdata & 0x8000:
                self.conflict = 0
            if wdata & 0x4000:
                self.ovf = 0
            if wdata & 0x2000:
                self.done = 0
        if cmd_commit and chunk:
            self.cmt_pend = 1
        if ((host_tx_wr >> sm) & 1 and busy and is_tx) or (host_rx_sm and busy and not is_tx):
            self.conflict = 1
        if rd_valid:
            self.rd_infl = 0
            if rd_stale:
                self.rd_stale = 0
            elif busy and is_tx:
                self.bb = (rd_data >> 8) if byte_a & 1 else rd_data & 0xFF
                self.bb_v = 1
        if issue_rd:
            self.rd_infl = 1
        if cmd_abort:
            self.busy = self.armed = self.bb_v = self.stopping = self.cmt_pend = 0
            if rd_infl and not rd_valid:
                self.rd_stale = 1
        elif fire:
            self.armed, self.busy, self.done, self.ovf, self.cnt = 0, 1, 0, 0, 0
            self.clen, self.bb_v, self.fcs_i, self.stopping = clen_nx, 0, 0, 0
            if rd_infl and not rd_valid:
                self.rd_stale = 1
        else:
            if cmd_go:
                self.armed = 1
            if pay_push:
                self.cnt, self.bb_v = (self.cnt + 1) & 0x3FF, 0
            if fcs_push:
                self.fcs_i = (self.fcs_i + 1) & 7
            if rx_grant:
                if rx_store:
                    self.bb, self.bb_v = rx_byte, 1
                else:
                    self.ovf = 1
            if rx_write:
                self.cnt, self.bb_v = (self.cnt + 1) & 0x3FF, 0
            if rx_stop:
                self.stopping = 1
            if finish:
                self.busy, self.done = 0, 1
                self.armed = 1 if (chunk and trig_en) else 0
            if commit:
                self.cmt = (self.cmt + self.clen) & 0x3FF
                self.clen, self.cmt_pend = 0, 0


class Crc32:
    """crc32_unit."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.ctrl, self.poly, self.res, self.crc = 0x1C, 0xEDB88320, 0xDEBB20E3, 0xFFFFFFFF
        self.in_q = self.in_v = 0

    @property
    def fcs(self):
        x = self.crc ^ (0xFFFFFFFF if self.ctrl & 16 else 0)
        if self.ctrl & 4:
            return x
        return int.from_bytes(x.to_bytes(4, "big"), "little")

    def commit(self, wr, wdata, dma_init, feed, feed_byte):
        wr_ctrl, wr_plo, wr_phi, wr_rlo, wr_rhi = wr
        do_init = dma_init or (wr_ctrl and wdata & 0x40)
        old_ctrl, old_poly = self.ctrl, self.poly
        if wr_ctrl:
            self.ctrl = wdata & 0x3F
        if wr_plo:
            self.poly = (self.poly & 0xFFFF0000) | wdata
        if wr_phi:
            self.poly = (self.poly & 0xFFFF) | wdata << 16
        if wr_rlo:
            self.res = (self.res & 0xFFFF0000) | wdata
        if wr_rhi:
            self.res = (self.res & 0xFFFF) | wdata << 16
        in_v, in_q = self.in_v, self.in_q
        self.in_v = 1 if (feed and not do_init) else 0
        if feed:
            self.in_q = feed_byte
        if do_init:
            self.crc = 0xFFFFFFFF if old_ctrl & 8 else 0
        elif in_v:
            self.crc = _step8(self.crc, in_q, old_poly, old_ctrl & 4)


class ManchesterRx:
    """Four-clock Manchester recovery and the circular bank-0 receive queue."""

    def __init__(self):
        self.ctrl = self.ethertype = 0
        self.flush()

    def flush(self):
        self.head = self.tail = self.good = self.bad = self.drops = 0
        self.desc = [0] * 8
        self.filtered = self.finish = 0
        self.residue_ok = self.end_ok = self.mismatch = False
        self.pending = None
        self.count = self.hist = self.quiet = self.look = 0
        self.overflow = self.missed = False
        self.acquire(False)

    def acquire(self, rising):
        self.stable_bits = 0
        self.locked = rising
        self.first = True
        self.timer = 1
        self.data = False
        self.bit_no = self.shift = 0

    def regs(self):
        front = 0x8000 | (self.head & 7) << 9
        if self.head != self.tail:
            front |= 0x4000 | self.desc[self.head & 7]
        return self.ctrl, front, self.good, self.bad, self.drops

    def step(self, enabled, pins, ctrl, pop, match, slot):
        """Return a bank write, CRC init and optional byte for the CRC pipeline."""
        if not enabled and not self.ctrl:
            return None, False, None
        if not enabled or ctrl is not None:
            self.ctrl = (ctrl & 0xFF77) if enabled else 0
            self.flush()
            return None, False, None
        if not self.ctrl & 1:
            return None, False, None

        full = (self.tail + self.count // 64) % 16 == (self.head ^ 8)
        if pop and self.head != self.tail:
            length = self.desc[self.head & 7] & 511
            self.head = (self.head + (length + 63) // 64) % 16
        store = None
        if slot:
            store, self.pending = self.pending, None

        if self.finish:
            if self.finish == 6:
                self.residue_ok = match
            self.finish -= 1
            if not self.finish:
                valid = bool(self.residue_ok and self.end_ok and not self.overflow and self.count >= 64)
                self.good = (self.good + valid) & 65535
                self.bad = (self.bad + (not valid)) & 65535
                if self.ctrl & 2 and (self.mismatch or self.count < 14):
                    self.filtered = (self.filtered + 1) & 65535
                elif self.missed or self.pending is not None:
                    self.drops = (self.drops + 1) & 65535
                elif self.count:
                    self.desc[self.tail & 7] = self.count | valid << 13
                    self.tail = (self.tail + (self.count + 63) // 64) % 16
                self.count = 0
                self.overflow = self.missed = self.mismatch = False
                self.pending = None

        rd = self.look >> 17
        ahead = self.look ^ (self.look >> 1)
        self.look = (self.look << 1 | (pins >> (self.ctrl >> 4 & 7) & 1)) & 0x3FFFF
        h = self.hist
        changed = rd != (h & 1)
        self.hist = (h << 1 | rd) & 127
        self.quiet = 0 if changed else min(7, self.quiet + 1)
        init, feed = False, None
        if not self.locked or self.quiet == 7:
            if self.data:
                self.finish = 8
                self.end_ok = bool(rd and self.bit_no <= 2)
            self.acquire(changed and rd)
        elif self.timer:
            self.timer -= 1
        else:
            edges = h ^ (h >> 1)
            ambiguous = not (h ^ (h >> 2)) & 1
            advance = False
            if (edges & 0x25) == 0x25:
                for k in range(16, -1, -2):
                    if not ahead & (1 << k):
                        advance = k % 4 == 2 and not ahead & (2 << k) and ahead & (1 << (k - 2))
                        if self.ctrl & 4 and self.stable_bits == 63 and k in (16, 14):
                            previous = changed if k == 16 else ahead & (2 << k)
                            advance |= not previous and bool(ahead & (1 << (k - 1)))
                        break
            self.stable_bits = 0 if edges & 5 else min(63, self.stable_bits + 1)
            if not self.first and ((edges & 12) == 12 or advance or (ambiguous and edges & 32)):
                sample, self.timer = h >> 1 & 1, 2
            elif not self.first and ambiguous:
                sample, self.timer = rd, 4
            else:
                sample, self.timer = h & 1, 3
            self.first = False
            self.shift = self.shift >> 1 | sample << 7
            if not self.data:
                self.data = init = self.shift == self.ctrl >> 8
            else:
                self.bit_no = (self.bit_no + 1) % 8
                if not self.bit_no:
                    feed = self.shift
                    mismatch = self.mismatch
                    if self.ctrl & 2 and self.count in (12, 13):
                        expected = self.ethertype >> 8 if self.count == 12 else self.ethertype & 255
                        self.mismatch |= feed != expected
                    if self.count == 256:
                        self.overflow = True
                    else:
                        if full or self.pending is not None:
                            self.missed = True
                        elif not self.missed and not mismatch:
                            self.pending = ((self.tail * 64 + self.count) % 512, feed)
                        self.count += 1
        return store, init, feed


class LogicAnalyzer:
    """logic_analyzer."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.cfg = self.presc = self.trig = 0
        self.post = 0xFF00
        self.armed = self.triggered = self.done = self.wrapped = self.ovf = 0
        self.wptr = self.post_cnt = self.p_cnt = self.first = self.e_cnt = self.last = 0
        self.sk0 = self.sk1 = self.sk_n = 0

    def regs(self):
        return (self.cfg << 1 | self.armed, self.presc, self.trig, self.post,
                self.armed << 15 | self.triggered << 14 | self.done << 13 | self.wrapped << 12 |
                self.ovf << 11 | self.wptr)

    def comb(self, en, wr, wdata, ticks, uio_eff, flags):
        cfg = self.cfg
        src_sel, tick_src, tick_sm = cfg & 1, (cfg >> 1) & 1, (cfg >> 2) & 3
        trig_mode, trig_flag = (cfg >> 4) & 3, (cfg >> 6) & 7
        post_n = (self.post & 0xFF) or 256
        wr_ctrl = wr[0]
        cmd_arm = wr_ctrl and wdata & 1 and en
        cmd_stop = (wr_ctrl and wdata & 0x8000) or not en
        p_hit = self.p_cnt == self.presc
        tick = self.armed and ((ticks >> tick_sm) & 1 if tick_src else p_hit)
        s = ((flags & 15) << 4 | (uio_eff & 15) if src_sel else uio_eff) & (self.post >> 8)
        e_nx = (self.e_cnt + 1) & 0x3FFFFF
        first = self.first
        change = first or s != self.last
        e_big = (e_nx >> 7) != 0
        e_sat = e_nx == 0x7FFF << 7
        w_val = s << 7 | (0 if first else e_nx & 127)
        w_ext = 0x8000 | (e_nx >> 7)
        n_new, w_a, w_b = 0, w_val, w_val
        if tick:
            if change:
                if not first and e_big:
                    n_new, w_a = 2, w_ext
                else:
                    n_new = 1
            elif e_sat:
                n_new, w_a = 1, w_ext
        tm = self.trig >> 8
        pat_hit = (s & tm) == (self.trig & tm & 0xFF)
        flag_hit = (flags >> trig_flag) & 1
        trig_now = (1, pat_hit, flag_hit, pat_hit or flag_hit)[trig_mode]
        wr_go = 1 if (self.armed and not cmd_stop and self.sk_n) else 0
        last_wr = wr_go and self.triggered and (self.post_cnt + 1) & 0x1FF == post_n
        sk_tot = self.sk_n - wr_go + n_new
        self._c = (wr, wdata, cmd_arm, cmd_stop, p_hit, tick, change, e_sat, e_nx, s,
                   trig_now, wr_go, last_wr, sk_tot, n_new, w_a, w_b)
        return wr_go, self.wptr, self.sk0, 1 if last_wr else 0

    def commit(self):
        (wr, wdata, cmd_arm, cmd_stop, p_hit, tick, change, e_sat, e_nx, s, trig_now, wr_go,
         last_wr, sk_tot, n_new, w_a, w_b) = self._c
        wr_ctrl, wr_presc, wr_trig, wr_post = wr
        armed, triggered = self.armed, self.triggered
        if not armed:
            if wr_ctrl:
                self.cfg = (wdata >> 1) & 0x1FF
            if wr_presc:
                self.presc = wdata
            if wr_trig:
                self.trig = wdata
            if wr_post:
                self.post = wdata
        if cmd_stop:
            self.armed, self.sk_n = 0, 0
        elif cmd_arm and not armed:
            self.armed = 1
            self.triggered = 1 if (wdata >> 5) & 3 == 0 else 0
            self.done = self.wrapped = self.ovf = self.wptr = self.post_cnt = self.p_cnt = 0
            self.first, self.e_cnt, self.sk_n = 1, 0, 0
        elif armed:
            sk_n, sk1 = self.sk_n, self.sk1
            self.p_cnt = 0 if p_hit else (self.p_cnt + 1) & 0xFFFF
            if tick:
                self.first = 0
                if change:
                    self.last, self.e_cnt = s, 0
                elif e_sat:
                    self.e_cnt = 0
                else:
                    self.e_cnt = e_nx
                if not self.triggered and trig_now:
                    self.triggered = 1
            if sk_tot > 2:
                self.ovf = 1
            key = (wr_go, n_new)
            if key == (0, 1):
                if sk_n == 0:
                    self.sk0 = w_a
                else:
                    self.sk1 = w_a
            elif key == (0, 2):
                if sk_n == 0:
                    self.sk0, self.sk1 = w_a, w_b
                else:
                    self.sk1 = w_a
            elif key == (1, 0):
                self.sk0 = sk1
            elif key == (1, 1):
                if sk_n == 1:
                    self.sk0 = w_a
                else:
                    self.sk0, self.sk1 = sk1, w_a
            elif key == (1, 2):
                if sk_n == 1:
                    self.sk0, self.sk1 = w_a, w_b
                else:
                    self.sk0, self.sk1 = sk1, w_a
            self.sk_n = 2 if sk_tot > 2 else sk_tot & 3
            if wr_go:
                if self.wptr == 0xFF:
                    self.wrapped = 1
                self.wptr = (self.wptr + 1) & 0xFF
                if triggered:
                    self.post_cnt = (self.post_cnt + 1) & 0x1FF
            if last_wr:
                self.armed, self.done, self.sk_n = 0, 1, 0


class ProtoCoreISS:
    """Complete chip model: pins in, registered pads out, one call per clock."""

    def __init__(self):
        self.engines = [Engine(k) for k in range(isa.NUM_ENGINES)]
        self.banks = [[0] * BANK_DEPTH for _ in range(isa.IMEM_BANKS)]
        self.sram = [SramPort(), SramPort()]
        self.dma = [Dma(), Dma()]
        self.crc32 = Crc32()
        self.la = LogicAnalyzer()
        self.cycles = 0
        self.ui_in = 1
        self.uio_in = 0
        self._reset()

    # ------------------------------------------------------------------ state
    def _reset(self):
        for e in self.engines:
            e.reset()
        for p in self.sram:
            p.reset()
        for d in self.dma:
            d.reset()
        self.crc32.reset()
        self.mrx = ManchesterRx()
        self.la.reset()
        # top
        self.uio_s1 = self.uio_sync = self.gp_s1 = self.gp_sync = 0
        self.sm_run = self.irq_flags = self.evt_flags = self.imem_addr = 0
        self.od = self.owner_lo = self.owner_hi = self.ts_cnt = 0
        self.sys_cfg, self.bank_busy, self.rx_peek_ne = 0x8, 0, 0
        self.uio_out = self.uio_oe = self.uo_r = 0
        # host_spi
        self.cs_sync, self.sck_sync, self.mosi_sync = 3, 0, 0
        self.bit_cnt = self.is_wr = self.rx_sr = self.tx_sr = self.miso = 0
        self.reg_addr = self.reg_wdata = self.reg_wr_en = self.reg_rd_en = self.reg_rd_fx = 0
        # mem_subsys
        self.cyc = 0
        self.h_addr = self.h_wpend = self.h_waddr = self.h_wdata = self.h_rpend = 0
        self.h_raddr = self.h_rinfl = self.h_rbank = self.rd_buf = 0
        self.underrun = self.dropped = self.cap_busy = 0

    @property
    def uo_out(self):
        return self.uo_r << 1 | self.miso

    @property
    def pads(self):
        return self.uo_out, self.uio_out, self.uio_oe

    @property
    def imem(self):
        """Bank 0 (all banks hold the same words after broadcast loads)."""
        return self.banks[0]

    def load_program(self, program, bank=None):
        """Backdoor IMEM load (no clocks). bank=None writes every bank; a paired
        64-word image may span banks k and k+1."""
        for pc, word in enumerate(program.words, program.origin):
            targets = range(4) if bank is None else [bank + (pc >> 5)]
            for b in targets:
                self.banks[b][pc & 31] = word

    # ------------------------------------------------------------------ host access
    def write_reg(self, addr, value):
        """One clock with reg_wr_en driven directly."""
        self._clock(self.ui_in, self.uio_in, 1, (1, 0, 0, addr & 127, value & 0xFFFF))

    def read_reg(self, addr):
        """One clock with reg_rd_en + reg_rd_fx; returns the captured word."""
        self._clock(self.ui_in, self.uio_in, 1, (0, 1, 1, addr & 127, 0))
        return self.last_rdata

    def step(self, ui_in=1, uio_in=0, rst_n=1):
        self.ui_in, self.uio_in = ui_in & 0xFF, uio_in & 0xFF
        self._clock(self.ui_in, self.uio_in, rst_n, None)
        return self.uo_out, self.uio_out, self.uio_oe

    # ------------------------------------------------------------------ read mux
    def _mem_rdata(self, a):
        if a == 0x50:
            return self.h_addr
        if a == 0x51:
            return self.rd_buf
        if a == 0x52:
            return (self.dropped << 3 | self.la.armed << 2 | self.underrun << 1 |
                    (1 if (self.h_wpend or self.h_rpend or self.h_rinfl) else 0))
        if 0x54 <= a <= 0x5B:
            return self.dma[(a - 0x54) >> 2].regs()[(a - 0x54) & 3]
        c = self.crc32
        if 0x5C <= a <= 0x62:
            return (c.ctrl, c.poly & 0xFFFF, c.poly >> 16, c.res & 0xFFFF, c.res >> 16,
                    c.crc & 0xFFFF, c.crc >> 16)[a - 0x5C]
        if 0x63 <= a <= 0x67:
            return self.mrx.regs()[a - 0x63]
        if 0x68 <= a <= 0x6C:
            return self.la.regs()[a - 0x68]
        if a == 0x6D:
            return self.mrx.ethertype
        if a == 0x6E:
            return self.mrx.filtered
        return 0

    def _rdata(self, a):
        grp = a >> 4
        if grp == 0:
            if a == R_CTRL:
                return self.sm_run
            if a == R_STATUS:
                v = 0
                for k, e in enumerate(self.engines):
                    t, r = len(e.txf.items), len(e.rxf.items)
                    v |= ((t == FIFO_DEPTH) | (t == 0) << 4 | (r == FIFO_DEPTH) << 8 |
                          (r == 0) << 12) << k
                return v
            if a == R_IRQ:
                return (sum(e.btu_flag << (8 + k) | e.timeout_flag << (4 + k)
                            for k, e in enumerate(self.engines)) | self.irq_flags)
            if a == R_IADDR:
                return self.imem_addr
            if a == R_IDATA:
                rb = self.imem_addr >> 5
                return 0 if (self.bank_busy >> rb) & 1 else self._bank_q[rb]
            return {R_OD: self.od, R_OWN_L: self.owner_lo, R_OWN_H: self.owner_hi,
                    R_TS: self.ts_cnt, R_VERSION: isa.VERSION, R_CAP: isa.CAPABILITY,
                    R_EVT: self.evt_flags, R_SYS: self.sys_cfg}.get(a, 0)
        if 1 <= grp <= 4:
            return self.engines[grp - 1].host_rdata(a & 15)
        if grp in (5, 6):
            return self._mem_rdata(a)
        return 0

    # ------------------------------------------------------------------ one clock
    def _clock(self, ui_in, uio_in, rst_n, bus):
        self.cycles += 1
        engines = self.engines
        # SRAM macros sample their boundary flops at every edge (even in reset)
        for p in self.sram:
            p.macro_clock()
        if not rst_n:
            self._reset()
            return

        # ---------------------------------------------------------------- host strobes
        if bus is None:
            wr_en, rd_en, rd_fx, addr, wdata = (self.reg_wr_en, self.reg_rd_en, self.reg_rd_fx,
                                                self.reg_addr, self.reg_wdata)
        else:
            wr_en, rd_en, rd_fx, addr, wdata = bus

        def wr_at(a):
            return 1 if (wr_en and addr == a) else 0

        wr_ctrl, wr_irq, wr_evt = wr_at(R_CTRL), wr_at(R_IRQ), wr_at(R_EVT)
        wr_iaddr, wr_idata, wr_od = wr_at(R_IADDR), wr_at(R_IDATA), wr_at(R_OD)
        wr_own_l, wr_own_h, wr_sys = wr_at(R_OWN_L), wr_at(R_OWN_H), wr_at(R_SYS)
        sm_restart = (wdata >> 4) & 15 if wr_ctrl else 0
        sm_cdrst = (wdata >> 8) & 15 if wr_ctrl else 0
        ts_rst = wr_ctrl and wdata & 0x1000
        host_irq_clr = wdata & 15 if wr_irq else 0
        host_irq_set = (wdata >> 12) & 15 if wr_irq else 0
        host_to_clr = (wdata >> 4) & 15 if wr_irq else 0
        host_btu_clr = (wdata >> 8) & 15 if wr_irq else 0
        host_evt_clr = wdata & 15 if wr_evt else 0
        host_evt_set = (wdata >> 4) & 15 if wr_evt else 0

        sys_cfg = self.sys_cfg
        sram_en = sys_cfg & 1
        pair01, pair23 = (sys_cfg >> 1) & 1, (sys_cfg >> 2) & 1
        imem_bcast = (sys_cfg >> 3) & 1
        sm_run_nx = wdata & 15 if wr_ctrl else self.sm_run
        pair_nx = (wdata >> 1) & 3 if wr_sys else (sys_cfg >> 1) & 3
        run_eff = self.sm_run & ~(pair23 << 3 | pair01 << 1)
        run_eff_nx = sm_run_nx & ~((pair_nx >> 1) << 3 | (pair_nx & 1) << 1)
        r = run_eff_nx
        bank_busy_nx = ((((r >> 2) if pair_nx & 2 else (r >> 3)) & 1) << 3 | (r & 4) |
                        (((r if pair_nx & 1 else (r >> 1)) & 1) << 1) | (r & 1))
        flags = self.evt_flags << 4 | self.irq_flags

        # ---------------------------------------------------------------- IMEM fetch
        bank_busy, imem_addr = self.bank_busy, self.imem_addr
        pcs = [e.pc for e in engines]
        bank_q = []
        for k in range(4):
            if k & 1:
                paired = pair01 if k == 1 else pair23
                fetch = pcs[k - 1] & 31 if paired else pcs[k] & 31
            else:
                fetch = pcs[k] & 31
            raddr = fetch if (bank_busy >> k) & 1 else imem_addr & 31
            bank_q.append(self.banks[k][raddr])
        self._bank_q = bank_q
        instrs = []
        wides = (pair01, 0, pair23, 0)
        for k in range(4):
            if k & 1 == 0 and wides[k] and pcs[k] & 32:
                q = bank_q[k + 1]
            else:
                q = bank_q[k]
            instrs.append(q if (run_eff >> k) & 1 else 0)

        # ---------------------------------------------------------------- read mux
        if rd_en:
            rdata = self._rdata(addr)
            self.last_rdata = rdata
        else:
            rdata = 0

        # ---------------------------------------------------------------- FIFO status
        rx_empty = tx_full = 0
        rx_heads = []
        for k, e in enumerate(engines):
            rxi = e.rxf.items
            if not rxi:
                rx_empty |= 1 << k
            if len(e.txf.items) == FIFO_DEPTH:
                tx_full |= 1 << k
            rx_heads.append(rxi[0] if rxi else 0)

        sel = addr >> 4
        rd_rxfifo = (addr & 15) == 4
        host_rx_rd = 0
        host_tx_wr = 0
        if 1 <= sel <= 4:
            k = sel - 1
            if rd_fx and rd_rxfifo and (rd_en or self.rx_peek_ne):
                host_rx_rd = 1 << k
            if wr_en and (addr & 15) == 3:
                host_tx_wr = 1 << k

        # ---------------------------------------------------------------- memory subsystem comb
        cyc = self.cyc
        crc = self.crc32
        crc_src = crc.ctrl & 3
        crc_a, crc_b = crc_src == 1, crc_src == 2
        crc_append = (crc.ctrl >> 5) & 1
        crc_busy = crc.in_v
        crc_match = crc.crc == crc.res
        crc_fcs = crc.fcs
        da, db = self.dma
        b_inhibit = da.busy and da.sm == db.sm and da.is_tx == db.is_tx
        wa = (wr_at(0x54), wr_at(0x55), wr_at(0x56), wr_at(0x57))
        wb = (wr_at(0x58), wr_at(0x59), wr_at(0x5A), wr_at(0x5B))
        oa = da.comb(sram_en, wa, wdata, flags, rx_empty, rx_heads, tx_full, host_rx_rd, 0,
                     cyc == 1, crc_a, crc_append, crc_busy, crc_match, crc_fcs)
        ob = db.comb(sram_en, wb, wdata, flags, rx_empty, rx_heads, tx_full, host_rx_rd,
                     b_inhibit, cyc == 2, crc_b, crc_append, crc_busy, crc_match, crc_fcs)
        b_tx_own_eff = ob["tx_own"] & ~oa["tx_own"]
        dma_rx_pop = oa["rx_pop"] | ob["rx_pop"]
        dma_tx_own = oa["tx_own"] | b_tx_own_eff

        uio_eff = ((self.uio_oe & self.uio_out) | (~self.uio_oe & self.uio_sync)) & 0xFF
        ticks = sum(e.tick_q << k for k, e in enumerate(engines))
        la = self.la
        la_wr = (wr_at(0x68), wr_at(0x69), wr_at(0x6A), wr_at(0x6B))
        la_armed = la.armed
        la_wreq, la_waddr, la_wword, la_done = la.comb(sram_en, la_wr, wdata, ticks, uio_eff,
                                                       flags)

        # host mailbox
        h_busy = self.h_wpend or self.h_rpend or self.h_rinfl
        h_do_w = self.h_wpend
        h_bank = (self.h_waddr if h_do_w else self.h_raddr) >> 8
        h_want = self.h_wpend or (self.h_rpend and not self.h_rinfl)
        h_lock = h_bank and la_armed
        h_can = sram_en and not h_lock and (1 if h_bank else (cyc == 0 or cyc == 3))
        h_issue = h_want and h_can
        h_drop = h_want and (not sram_en or h_lock)
        h_saddr = (self.h_waddr if h_do_w else self.h_raddr) & 0xFF
        s0, s1 = self.sram
        h_ret = self.h_rinfl and (s1.rd_valid if self.h_rbank else
                                  (s0.rd_valid and s0.rd_tag in (0, 3)))

        if wr_at(0x6D) and not self.mrx.ctrl & 1:
            self.mrx.ethertype = wdata
        store, rx_init, rx_byte = self.mrx.step(
            sram_en and crc_src == 3, uio_eff, wdata if wr_at(0x63) else None,
            wr_at(0x64) and wdata & 1, crc_match, cyc == 2 and not ob["sreq"])

        # bank 0 arbiter
        if cyc == 1:
            b0 = (oa["sreq"], oa["swe"], oa["saddr"], oa["swdata"], oa["sbm"])
        elif store is not None:
            byte_addr, payload = store
            b0 = (1, 1, byte_addr >> 1, payload * 257, 0xFF00 if byte_addr & 1 else 0xFF)
        elif cyc == 2:
            b0 = (ob["sreq"], ob["swe"], ob["saddr"], ob["swdata"], ob["sbm"])
        else:
            b0 = (h_issue and not h_bank, h_do_w, h_saddr, self.h_wdata, 0xFFFF)
        if la_armed:
            b1 = (la_wreq, 1, la_waddr, la_wword, 0xFFFF)
        else:
            b1 = (h_issue and h_bank, 1 if (h_do_w or la_armed) else 0, h_saddr,
                  self.h_wdata, 0xFFFF)

        mem_flag_set = oa["flag_set"] | ob["flag_set"]
        mem_flag_clr = oa["flag_clr"] | ob["flag_clr"]
        mem_evt_set = ((1 if (oa["crc_ok"] or ob["crc_ok"]) else 0) << 3 | la_done << 2 |
                       ob["done"] << 1 | oa["done"])

        # ---------------------------------------------------------------- engines + arbiter
        tgts = [(k + e.tx_src) & 3 for k, e in enumerate(engines)]
        link_reqs = [e.link_req((run_eff >> k) & 1, (sm_restart >> k) & 1, instrs[k])
                     for k, e in enumerate(engines)]
        claimed = host_rx_rd | dma_rx_pop
        rx_pop = (host_rx_rd & ~rx_empty) | dma_rx_pop
        link_empty = []
        for a in range(4):
            t = tgts[a]
            le = 1 if ((rx_empty | claimed) >> t) & 1 else 0
            link_empty.append(le)
            if link_reqs[a]:
                if not le:
                    rx_pop |= 1 << t
                claimed |= 1 << t

        uio_sync, gp_sync = self.uio_sync, self.gp_sync
        uio_out_q, uio_oe_q, uo_q = self.uio_out, self.uio_oe, self.uo_r
        ts = self.ts_cnt
        eng_set = eng_clr = 0
        hw_sel = sel if wr_en else 0
        for k, e in enumerate(engines):
            own = (dma_tx_own >> k) & 1
            if (oa["tx_own"] >> k) & 1:
                dpush, ddata = oa["tx_push"], oa["tx_data"]
            else:
                dpush, ddata = ((b_tx_own_eff >> k) & 1) and ob["tx_push"], ob["tx_data"]
            fs, fc = e.evaluate(
                (run_eff >> k) & 1, (run_eff_nx >> k) & 1, (sm_restart >> k) & 1,
                (sm_cdrst >> k) & 1, wides[k], instrs[k], uio_sync, gp_sync, uio_out_q,
                uio_oe_q, uo_q, ts, flags, (host_to_clr >> k) & 1, (host_btu_clr >> k) & 1,
                1 if hw_sel == k + 1 else 0, addr & 15, wdata, (rx_pop >> k) & 1, own, dpush,
                ddata, link_empty[k], rx_heads[tgts[k]])
            eng_set |= fs
            eng_clr |= fc

        # ---------------------------------------------------------------- pads (pre-edge values)
        outs = [e.out for e in engines]
        oes = [e.oe for e in engines]
        od, owner_lo, owner_hi = self.od, self.owner_lo, self.owner_hi
        uio_out_nx = uio_oe_nx = uo_nx = 0
        for p in range(8):
            own = (owner_lo >> (2 * p)) & 3
            raw_v = ((outs[own] >> p) & 1) ^ ((od >> (8 + p)) & 1)
            if (od >> p) & 1:
                oe = (run_eff >> own) & 1 and not raw_v
            else:
                uio_out_nx |= raw_v << p
                oe = (run_eff >> own) & 1 and (oes[own] >> p) & 1
            if oe:
                uio_oe_nx |= 1 << p
        for p in range(7):
            own = (owner_hi >> (2 * p)) & 3
            uo_nx |= ((outs[own] >> (8 + p)) & 1) << p

        # ---------------------------------------------------------------- commits
        for e in engines:
            e.commit()

        # IMEM banks
        if wr_idata:
            for k in range(4):
                if imem_bcast or (imem_addr >> 5) == k:
                    self.banks[k][imem_addr & 31] = wdata

        # memory subsystem
        crc.commit((wr_at(0x5C), wr_at(0x5D), wr_at(0x5E), wr_at(0x5F), wr_at(0x60)), wdata,
                   rx_init or (crc_a and oa["crc_init"]) or (crc_b and ob["crc_init"]),
                   rx_byte is not None or (crc_a and oa["crc_feed"]) or (crc_b and ob["crc_feed"]),
                   rx_byte if rx_byte is not None else ob["crc_byte"] if crc_b else oa["crc_byte"])
        b0_valid, b0_tag, b0_data = s0.rd_valid, s0.rd_tag, s0.rd_data
        da.commit(host_tx_wr, b0_valid and b0_tag == 1, b0_data)
        db.commit(host_tx_wr, b0_valid and b0_tag == 2, b0_data)
        la.commit()
        self._mailbox_commit(h_issue, h_drop, h_do_w, h_ret, h_busy, s0, s1, addr, wdata,
                             wr_en, rd_en, rd_fx)
        s0.clock(sram_en, b0[0], b0[1], b0[2], b0[3], b0[4], cyc)
        s1.clock(sram_en, b1[0], b1[1], b1[2], b1[3], b1[4], 0)
        self.cyc = (cyc + 1) & 3

        # top registers
        if rd_en:
            self.rx_peek_ne = 0 if (rx_empty >> ((sel - 1) & 3)) & 1 else 1
        self.bank_busy = bank_busy_nx
        if wr_ctrl:
            self.sm_run = wdata & 15
        if wr_sys:
            self.sys_cfg = wdata & 15
        if wr_od:
            self.od = wdata
        if wr_own_l:
            self.owner_lo = wdata
        if wr_own_h:
            self.owner_hi = wdata & 0x3FFF
        if wr_iaddr:
            self.imem_addr = wdata & 127
        elif wr_idata:
            if imem_bcast:
                self.imem_addr = (imem_addr & 0x60) | ((imem_addr + 1) & 31)
            else:
                self.imem_addr = (imem_addr + 1) & 127
        self.irq_flags = ((self.irq_flags & ~((eng_clr | mem_flag_clr) & 15 | host_irq_clr)) |
                          (eng_set | mem_flag_set) & 15 | host_irq_set) & 15
        self.evt_flags = ((self.evt_flags & ~((eng_clr | mem_flag_clr) >> 4 | host_evt_clr)) |
                          (eng_set | mem_flag_set) >> 4 | host_evt_set | mem_evt_set) & 15
        self.ts_cnt = 0 if ts_rst else (ts + 1) & 0xFFFF

        self.uio_out, self.uio_oe, self.uo_r = uio_out_nx, uio_oe_nx, uo_nx

        # host_spi (uses the pre-edge synchronizer outputs)
        self._spi_commit(rd_en, rdata, ui_in)
        self.uio_s1, self.uio_sync = uio_in, self.uio_s1
        self.gp_s1, self.gp_sync = ui_in >> 3, self.gp_s1

    def _mailbox_commit(self, h_issue, h_drop, h_do_w, h_ret, h_busy, s0, s1, addr, wdata,
                        wr_en, rd_en, rd_fx):
        cap_sdata = rd_en and addr == 0x51
        fx_sdata = rd_fx and addr == 0x51
        wr_saddr = wr_en and addr == 0x50
        wr_sdata = wr_en and addr == 0x51
        wr_sstat = wr_en and addr == 0x52
        h_wpend = self.h_wpend
        cap_busy = self.cap_busy
        if h_issue:
            if h_do_w:
                self.h_wpend = 0
            else:
                self.h_rpend, self.h_rinfl, self.h_rbank = 0, 1, self.h_raddr >> 8
        elif h_drop:
            self.dropped = 1
            if h_do_w:
                self.h_wpend = 0
            else:
                self.h_rpend = 0
        if h_ret:
            self.rd_buf = s1.rd_data if self.h_rbank else s0.rd_data
            self.h_rinfl = 0
        if cap_sdata:
            self.cap_busy = 1 if h_busy else 0
        h_inc = (self.h_addr & 0x100) | ((self.h_addr + 1) & 0xFF)
        if wr_saddr:
            self.h_addr = self.h_raddr = wdata & 0x1FF
            self.h_rpend = 1
        elif fx_sdata:
            if (h_busy if cap_sdata else cap_busy):
                self.underrun = 1
            self.h_addr = self.h_raddr = h_inc
            self.h_rpend = 1
        elif wr_sdata:
            if h_wpend and not (h_issue and h_do_w):
                self.dropped = 1
            self.h_wpend, self.h_waddr, self.h_wdata = 1, self.h_addr, wdata
            self.h_addr = self.h_raddr = h_inc
            self.h_rpend = 1
        if wr_sstat:
            if wdata & 2:
                self.underrun = 0
            if wdata & 8:
                self.dropped = 0

    def _spi_commit(self, rd_en, rdata, ui):
        cs_n = (self.cs_sync >> 1) & 1
        sck = (self.sck_sync >> 1) & 1
        sck_prev = (self.sck_sync >> 2) & 1
        mosi = (self.mosi_sync >> 1) & 1
        sck_rise = not cs_n and sck and not sck_prev
        sck_fall = not cs_n and not sck and sck_prev
        self.reg_wr_en = self.reg_rd_en = self.reg_rd_fx = 0
        tx_sr = self.tx_sr
        if rd_en:
            self.tx_sr = rdata
        if cs_n:
            self.bit_cnt = self.is_wr = self.miso = 0
        else:
            if sck_rise:
                rx_sr = self.rx_sr
                self.rx_sr = ((rx_sr << 1) | mosi) & 0x7FFF
                bc = self.bit_cnt
                if bc == 7:
                    self.is_wr = (rx_sr >> 6) & 1
                    self.reg_addr = (rx_sr & 0x3F) << 1 | mosi
                    if not (rx_sr >> 6) & 1:
                        self.reg_rd_en = self.reg_rd_fx = 1
                    self.bit_cnt = 8
                elif bc == 23:
                    if self.is_wr:
                        self.reg_wdata = ((rx_sr << 1) | mosi) & 0xFFFF
                        self.reg_wr_en = 1
                        self.bit_cnt = 8
                    else:
                        self.reg_rd_en = 1
                        self.bit_cnt = 24
                elif bc == 24:
                    if not self.is_wr:
                        self.reg_rd_fx = 1
                        self.bit_cnt = 9
                else:
                    self.bit_cnt = (bc + 1) & 31
            if sck_fall:
                if not self.is_wr and self.bit_cnt >= 8:
                    self.miso = (tx_sr >> 15) & 1
                    self.tx_sr = (tx_sr << 1) & 0xFFFF
                else:
                    self.miso = 0
        self.cs_sync = ((self.cs_sync << 1) | (ui & 1)) & 3
        self.sck_sync = ((self.sck_sync << 1) | ((ui >> 1) & 1)) & 7
        self.mosi_sync = ((self.mosi_sync << 1) | ((ui >> 2) & 1)) & 3


# Compatibility alias: the direct-bus model and the pin-level model are one class.
ProtoCoreCoreModel = ProtoCoreISS
