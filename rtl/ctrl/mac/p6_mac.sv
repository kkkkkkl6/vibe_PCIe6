// Logical Physical Layer (MAC) at 2.5, 32 and 64 GT/s with a PIPE 7.1 SerDes-architecture interface
// (docs/design/phy_arch.md §4-5). Trains the Link to L0. In Configuration.Idle and L0 it sends the
// flits given on tx_flit (from the flit layer, p6_flit_link) and hands received flits up on rx_flit;
// in Non-Flit Mode it sends Idle data.
//
//   PIPE RX ──▶ p6_rx_lane (x NUM_LANES) ──▶ p6_rx_deskew ──▶ p6_rx_data ──┬─▶ rx_flit
//                    │ TS1/TS2                                             │ IDLE Flit seen
//                    ▼                                                     ▼
//                 p6_ltssm ◀──────────── p6_pipe_ctrl (reset, power, receiver detect)
//                    │ mode, Link / Lane numbers
//                    ▼
//   PIPE TX ◀── p6_tx / p6_tx32 / p6_tx64 ◀── tx_flit
//
// 32 and 64 GT/s: the elastic buffer of p6_rx_lane feeds p6_rx_hs (instead of the 2.5 GT/s receive path) and
// p6_ts_map translates TS1/TS2. The PIPE Rate selects which path is used; the others get Electrical Idle.
// PCLK comes from outside: the clock generator follows pclk_sel (PCLK Rate codes) and reports pclk_cur.
// p6_eq runs Recovery.Equalization and writes the PHY registers over the message bus of each Lane. A speed
// change is started only if No Equalization Needed or Equalization Bypass was negotiated (EQ_CTRL).
module p6_mac
  import p6_mac_pkg::*;
#(
    parameter int unsigned NUM_LANES     = 4,
    parameter bit          IS_DSP        = 1'b0,
    parameter logic [7:0]  LINK_NUM      = 8'd0,
    parameter bit          LANE_REVERSAL = 1'b1,
    parameter bit          FLIT_MODE     = 1'b1,
    parameter bit          FAST_SIM      = 1'b0,
    parameter logic [1:0]  EQ_CTRL       = 2'b01,   // 01b equalize at 32 and 64 GT/s, 10b No Equalization Needed
    parameter logic [1:0]  PRECODE       = 2'b00,   // ask the partner for precoding at {64, 32} GT/s
    parameter logic [3:0]  TX_PRE32      = 4'd4,    // starting presets: ours, and the ones given to the partner
    parameter logic [3:0]  TX_PRE64      = 4'd0,
    parameter logic [3:0]  PART_PRE32    = 4'd4,
    parameter logic [3:0]  PART_PRE64    = 4'd0,
    parameter logic [10:0] EQ_PRE_LIST   = 11'h3FF  // presets tried in equalization
) (
    input  logic                     pclk,
    input  logic                     rst_n,
    // PIPE: MAC -> PHY
    output logic                     reset_n,
    output logic [3:0]               power_down,
    output logic [3:0]               rate,
    output logic [2:0]               width,
    output logic [4:0]               pclk_rate,
    output logic                     tx_detect_rx,
    output logic [4*NUM_LANES-1:0]   tx_elec_idle,
    output logic [80*NUM_LANES-1:0]  tx_data,
    output logic [NUM_LANES-1:0]     tx_data_valid,
    output logic [NUM_LANES-1:0]     rx_standby,
    // PIPE: PHY -> MAC
    input  logic                     phy_status,
    input  logic [80*NUM_LANES-1:0]  rx_data,
    input  logic [NUM_LANES-1:0]     rx_clk,
    input  logic [NUM_LANES-1:0]     rx_valid,
    input  logic [NUM_LANES-1:0]     rx_elec_idle,
    input  logic [3*NUM_LANES-1:0]   rx_status,
    input  logic                     pclk_change_ok,
    output logic                     pclk_change_ack,
    // PIPE message bus, 8 bits per Lane
    output logic [8*NUM_LANES-1:0]   m2p_message_bus,
    input  logic [8*NUM_LANES-1:0]   p2m_message_bus,
    // PCLK generator
    output logic [4:0]               pclk_sel,
    input  logic [4:0]               pclk_cur,
    // flits to / from the flit layer (one flit per FLIT unit; see p6_tx, p6_rx_data)
    input  logic [8*256-1:0]         tx_flit,
    output logic                     tx_flit_take,
    output logic [8*256-1:0]         rx_flit,
    output logic                     rx_flit_valid,
    // directed by higher layers / flit layer state
    input  logic                     retrain,        // go to Recovery (REPLAY_NUM rollover, Retrain Link, ...)
    input  logic                     speed_req,      // go to the highest common rate (level)
    input  logic                     hot_reset_req,  // Downstream Port: Hot Reset
    input  logic [1:0]               low_req,        // {L2, L1}: both ends agreed to enter it
    input  logic                     low_wake,       // leave L1
    // L0p (p6_l0p): DLLPs, requests of higher layers, status
    input  logic                     l0p_en,
    input  logic                     l0p_nak_dn,
    input  logic                     l0p_hold,
    input  logic                     l0p_req,
    input  logic [2:0]               l0p_req_wl,
    input  logic                     l0p_req_prio,
    output logic                     l0p_ack,
    output logic                     l0p_ok,
    output logic                     l0p_busy,
    output logic                     l0p_capable,
    input  logic                     rx_dllp_valid,
    input  logic [31:0]              rx_dllp,
    input  logic                     dllp_take,
    output logic                     l0p_dllp_ov,
    output logic [31:0]              l0p_dllp,
    output logic [NUM_LANES-1:0]     lanes_active,   // Lanes that carry the received Data Stream
    output logic                     idle_hs,        // pulse: entering Configuration.Idle / Recovery.Idle
    output logic                     hot_reset,      // LTSSM in Hot Reset
    output logic                     eq_block,       // Downstream Port: equalization is still to be done, no DLLP
    output logic                     eq_used,        // equalization was negotiated for this Link
    // status
    output ltssm_t                   ltssm_state,
    output logic                     link_up,
    output logic [4:0]               link_width,
    output logic                     flit_mode,
    output logic [NUM_LANES-1:0]     lanes_configured,
    output logic [4*NUM_LANES-1:0]   lane_logical,
    output logic [NUM_LANES-1:0]     rx_locked,
    output logic [NUM_LANES-1:0]     rx_inverted,
    output logic                     deskew_ok,
    output logic                     to_detect,
    output logic                     rx_code_err,
    output logic                     rx_flit_cut,
    output logic                     rx_link_err,    // pulse: Framing Error in L0 (Receiver Error, Table 4-48)
    output logic                     rx_misalign,
    // configuration space
    input  logic                     ext_synch,
    input  logic                     eq_byp_dis,     // 32.0 GT/s Control Register
    input  logic                     eq_noeq_dis,
    output p6_link_regs_pkg::link_sts_t link_sts,
    output logic [1:0]               eq_request      // Link Equalization Request: {64, 32} GT/s
);

  localparam int unsigned NL = NUM_LANES;

  logic rate_ok, hs, rate64, tx_quiet, frame_err;
  logic [3:0] want_rate;
  assign hs = rate != RATE_2G5;
  assign rate64 = rate == RATE_64G;

  assign width      = 3'd3;  // 80 bits
  logic rx_stby;
  assign rx_standby = {NL{rx_stby}};

  logic srst_n;
  p6_rst_sync u_rst (
      .clk    (pclk),
      .rst_n_i(rst_n),
      .rst_n_o(srst_n)
  );

  // one word per lane every other PCLK
  logic tick_q;
  always_ff @(posedge pclk or negedge srst_n) begin
    if (!srst_n) tick_q <= 1'b0;
    else tick_q <= !tick_q;
  end

  // ---- PIPE handshakes
  logic cfg_req, cfg_ok, bus_idle, eq_ready;
  logic phy_ready, want_p0, pwr_ok, det_req, det_done;
  logic [NL-1:0] det_mask;

  p6_pipe_ctrl #(
      .NL(NL)
  ) u_pipe (
      .clk           (pclk),
      .rst_n         (srst_n),
      .pipe_reset_n_o(reset_n),
      .power_down_o  (power_down),
      .tx_detect_rx_o(tx_detect_rx),
      .rate_o        (rate),
      .pclk_rate_o   (pclk_rate),
      .rx_standby_o  (rx_stby),
      .pclk_change_ok_i (pclk_change_ok),
      .pclk_change_ack_o(pclk_change_ack),
      .pclk_sel_o    (pclk_sel),
      .pclk_cur_i    (pclk_cur),
      .want_rate_i   (want_rate),
      .bus_idle_i    (bus_idle),
      .cfg_req_o     (cfg_req),
      .cfg_ok_i      (cfg_ok),
      .rate_ok_o     (rate_ok),
      .phy_status_i  (phy_status),
      .rx_status_i   (rx_status),
      .ready_o       (phy_ready),
      .want_p0_i     (want_p0),
      .tx_idle_i     (tx_quiet),
      .pwr_ok_o      (pwr_ok),
      .det_req_i     (det_req),
      .det_done_o    (det_done),
      .det_mask_o    (det_mask)
  );

  // ---- receive lanes
  logic pol_en, pol_clr;
  logic lo_stream;                   // 2.5 GT/s, L0 in Flit Mode
  logic flits_off;                   // data was lost in L0: no flit is good until the next sequence number handshake
  logic [NL-1:0] ln_idle, ln_ts_valid, ln_wvalid, ln_skp, ln_marker, ln_cerr, ln_moved;
  ts_t [NL-1:0] ln_ts;
  logic [NL-1:0] ln_locked, raw_valid, raw_mark, ln_eios, ei_raw;
  logic [NL-1:0][63:0] raw_word;
  sym_t [NL-1:0][7:0] ln_word;
  logic [NL-1:0][6:0] ln_stamp;

  for (genvar l = 0; l < int'(NL); l++) begin : g_rx
    /* verilator lint_off PINCONNECTEMPTY */
    p6_sync_2ff #(
        .RESET_VALUE(1'b1)
    ) u_ei (
        .clk   (pclk),
        .rst_n (srst_n),
        .d_i   (rx_elec_idle[l]),
        .q_o   (ei_raw[l]),
        .meta_o()
    );
    /* verilator lint_on PINCONNECTEMPTY */
    p6_rx_lane u_lane (
        .clk         (pclk),
        .rst_n       (srst_n),
        .arst_n      (rst_n),
        .rx_clk      (rx_clk[l]),
        .rx_data     (rx_data[80*l+:80]),
        .rx_idle     (rx_elec_idle[l] || !rx_valid[l]),
        .pol_en_i    (pol_en),
        .pol_clr_i   (pol_clr),
        .hs_i        (hs),
        .r64_i       (rate64),
        .flush_i     (!rate_ok),
        .stream_i    (lo_stream),
        .idle_o      (ln_idle[l]),
        .locked_o    (ln_locked[l]),
        .inverted_o  (rx_inverted[l]),
        .eios_o      (ln_eios[l]),
        .code_err_o  (ln_cerr[l]),
        .raw_valid_o (raw_valid[l]),
        .raw_word_o  (raw_word[l]),
        .raw_mark_o  (raw_mark[l]),
        .ts_valid_o  (ln_ts_valid[l]),
        .ts_o        (ln_ts[l]),
        .word_valid_o(ln_wvalid[l]),
        .word_o      (ln_word[l]),
        .stamp_o     (ln_stamp[l]),
        .skp_o       (ln_skp[l]),
        .moved_o     (ln_moved[l]),
        .marker_o    (ln_marker[l])
    );
  end

  // ---- deskew and data checks on the configured lanes
  logic [NL-1:0] cfg_mask;
  logic [NL-1:0][3:0] logical;
  logic [2:0] wlog2;
  logic flit_en, deskew_clear;
  logic dk_valid, dk_skp;
  sym_t [NL-1:0][7:0] dk_word;
  logic idle_flit, bad_flit, idle_word, flit_cut;
  // the 2.5 GT/s path (lo_) and the 32 / 64 GT/s path (hi_)
  logic lo_dk_ok, lo_misalign, lo_idle_flit, lo_bad_flit, lo_flit_valid, lo_cut, lo_lost;
  logic hi_dk_ok, hi_misalign, hi_idle_flit, hi_bad_flit, hi_flit_valid, hi_cut, hi_end;
  logic [8*256-1:0] lo_flit, hi_flit;

  /* verilator lint_off PINCONNECTEMPTY */
  p6_rx_deskew #(
      .NL(NL)
  ) u_deskew (
      .clk       (pclk),
      .rst_n     (srst_n),
      .clear_i   (deskew_clear),
      .stream_i  (lo_stream),
      .mask_i    (cfg_mask),
      .valid_i   (ln_wvalid),
      .word_i    (ln_word),
      .stamp_i   (ln_stamp),
      .skp_i     (ln_skp),
      .marker_i  (ln_marker),
      .logical_i (logical),
      .wlog2_i   (wlog2),
      .first_i   ('0),
      .len_i     ('0),
      .eios_i    ('0),
      .sds_i     ('0),
      .dn_ok_i   (1'b0),
      .dn_wl_i   ('0),
      .up_ok_i   (1'b0),
      .up_wl_i   ('0),
      .act_o     (),
      .wl_o      (),
      .l0p_err_o (),
      .stream_end_o(),
      .valid_o   (dk_valid),
      .word_o    (dk_word),
      .skp_o     (dk_skp),
      .marker_o  (),
      .aligned_o (lo_dk_ok),
      .misalign_o(lo_misalign)
  );

  logic [8*14-1:0] idle_tail;
  p6_idle_flit u_idle (.tail_o(idle_tail));

  p6_rx_data #(
      .NL(NL)
  ) u_rxd (
      .clk        (pclk),
      .rst_n      (srst_n),
      .valid_i    (dk_valid),
      .word_i     (dk_word),
      .skp_i      (dk_skp),
      .plain_i    (1'b0),
      .stream_i   (lo_stream),
      .mask_i     (cfg_mask),
      .logical_i  (logical),
      .wlog2_i    (wlog2),
      .flit_mode_i(flit_en),
      .idle_tail_i(idle_tail),
      .idle_flit_o(lo_idle_flit),
      .bad_flit_o (lo_bad_flit),
      .idle_word_o(idle_word),
      .flit_o     (lo_flit),
      .flit_valid_o(lo_flit_valid),
      .cut_o      (lo_cut),
      .lost_o     (lo_lost),
      .data_err_o ()
  );

  // ---- receive path at 32 and 64 GT/s
  logic [NL-1:0] tx_precode;
  logic rx_precode;
  logic [NL-1:0] hs_locked, hs_ts_valid, hs_eios, hs_ferr;
  ts32_t [NL-1:0] hs_ts32;
  ts64_t [NL-1:0] hs_ts64;
  logic recover, shift_ok;
  // L0p
  logic rx_dn, rx_up, l0p_err, l0p_tmo, tx_dn, tx_side, side_ts2, side_done, side_e4, side_sent;
  logic h32_side_sent, h64_side_sent;
  logic [2:0] rx_dn_wl, rx_up_wl, rx_wl, tx_wl, l0p_wl, h32_wl, h64_wl;
  logic [NL-1:0] rx_act, act, eios_ign;
  assign act = hs ? rx_act & cfg_mask : cfg_mask;
  p6_rx_hs #(
      .NL(NL)
  ) u_rx_hs (
      .clk          (pclk),
      .rst_n        (srst_n),
      .rate64_i     (rate64),
      .valid_i      (raw_valid),
      .word_i       (raw_word),
      .mark_i       (raw_mark),
      .idle_i       (ln_idle | {NL{!hs}}),
      .precode_i    ({NL{rx_precode}}),
      .mask_i       (cfg_mask),
      .logical_i    (logical),
      .wlog2_i      (wlog2),
      .shift_ok_i   (shift_ok),
      .recover_i    (recover),
      .clear_i      (deskew_clear),
      .idle_tail_i  (idle_tail),
      .dn_ok_i      (rx_dn),
      .dn_wl_i      (rx_dn_wl),
      .up_ok_i      (rx_up),
      .up_wl_i      (rx_up_wl),
      .act_o        (rx_act),
      .wl_o         (rx_wl),
      .l0p_err_o    (l0p_err),
      .stream_end_o (hi_end),
      .aligned_o    (hs_locked),
      .stream_o     (),
      .ts_valid_o   (hs_ts_valid),
      .ts32_o       (hs_ts32),
      .ts64_o       (hs_ts64),
      .eieos_o      (),
      .eios_o       (hs_eios),
      .framing_err_o(hs_ferr),
      .deskew_ok_o  (hi_dk_ok),
      .misalign_o   (hi_misalign),
      .flit_o       (hi_flit),
      .flit_valid_o (hi_flit_valid),
      .idle_flit_o  (hi_idle_flit),
      .bad_flit_o   (hi_bad_flit),
      .cut_o        (hi_cut)
  );
  /* verilator lint_on PINCONNECTEMPTY */

  assign deskew_ok     = hs ? hi_dk_ok : lo_dk_ok;
  assign rx_misalign   = hs ? hi_misalign : lo_misalign;
  assign idle_flit     = hs ? hi_idle_flit : lo_idle_flit;
  assign bad_flit      = hs ? hi_bad_flit : lo_bad_flit;
  assign flit_cut      = hs ? hi_cut : lo_cut;
  assign lo_stream     = !hs && flit_en && ltssm_state == ST_L0;
  // a flit that lost symbols: all ones, which neither FEC nor CRC accept, so the flit layer counts an invalid flit
  // (§4.2.3.4.2.1) and asks for it again
  assign rx_flit       = hs ? hi_flit : lo_lost ? '1 : lo_flit;
  assign rx_flit_valid = ((hs ? hi_flit_valid : lo_flit_valid) && !flits_off) || (!hs && lo_lost);
  assign rx_locked     = hs ? hs_locked : ln_locked;

  // ---- TS1 / TS2 of the present rate
  tx_mode_t tx_mode;
  logic [NL-1:0] tx_on, tx_link_pad, tx_lane_pad;
  logic [7:0] tx_link, rate_id, ts_ctrl;
  logic [NL-1:0][7:0] tx_lane;
  logic [NL-1:0] map_valid, rx_ts_valid;
  ts_t [NL-1:0] map_ts, rx_ts;
  logic [NL-1:0][71:0] tx_sym32;
  logic [NL-1:0][47:0] tx_sym64;
  logic ts_nums;
  logic [7:0] link_num;
  eq_ts_t [NL-1:0] tx_eq;
  logic [NL-1:0][7:0] eq_sym;
  logic eq_ts0, eq_ts2, eq_req;
  p6_ts_map #(
      .NL(NL)
  ) u_ts_map (
      .rate64_i  (rate64),
      .nums_i    (ts_nums),
      .pad_only_i(ltssm_state == ST_RCV_IDLE),
      .ts2_i     (tx_mode == TX_TS2 || (ltssm_state == ST_L0 && side_ts2)),
      .ts0_i     (eq_ts0),
      .eq_ts_i   (eq_ts2),
      .req_eq_i  (eq_req),
      .eq_i      (tx_eq),
      .eq_sym_o  (eq_sym),
      .link_pad_i(tx_link_pad),
      .link_i    (tx_link),
      .lane_pad_i(tx_lane_pad),
      .lane_i    (tx_lane),
      .rate_id_i (rate_id),
      .ctrl_i    (ts_ctrl),
      .tx32_o    (tx_sym32),
      .tx64_o    (tx_sym64),
      .own_link_i(link_num),
      .own_lane_i(logical),
      .rx_valid_i(hs_ts_valid),
      .rx32_i    (hs_ts32),
      .rx64_i    (hs_ts64),
      .ts_valid_o(map_valid),
      .ts_o      (map_ts)
  );
  assign rx_ts_valid = hs ? map_valid : ln_ts_valid;
  assign rx_ts = hs ? map_ts : ln_ts;

  // ---- LTSSM
  logic ts_sent, flit_sent, idle_sent;
  logic eieos_req, eieos4, ts_cnt_clr, noeq, byp;
  logic lt_eieos_req, lt_cnt_clr, eq_eieos_req, eq_cnt_clr, eieos_sent;
  logic tb, eq_next, eq_take, eq_take64, eq_done, eq_fail, eq_mismatch;
  logic [NL-1:0] eq_take_v, eq_take_prec;
  logic [NL-1:0][3:0] eq_take_pre;
  assign eieos_req = lt_eieos_req || eq_eieos_req;
  assign ts_cnt_clr = lt_cnt_clr || eq_cnt_clr;
  assign eq_used = byp;

  assign frame_err = hs && (|(hs_ferr & (ltssm_state == ST_L0 ? act : cfg_mask)) || (l0p_err && ltssm_state == ST_L0));
  // Receiver Error in L0 (Table 4-48). Not for 8b/10b errors: in Flit Mode the Symbol goes to the FEC (§4.2.1.1.3)
  assign rx_link_err = frame_err && ltssm_state == ST_L0;

  // Data that never came: a Lane in use without Symbol lock (2.5 GT/s) or Block alignment, or the Lanes out of step; at
  // 2.5 GT/s also an Ordered Set, real or not, in the middle of a word or of a flit; at 32
  // and 64 GT/s an EIEOS, which ends the Data Stream, real or not. Flits may be missing then, and nobody
  // can count them, so the Link goes to Recovery, where the sequence numbers are exchanged again (Link Error in L0,
  // §4.2.7). That clears the deskew buffers in the same clock, and flits_off stops what is behind them: nothing behind the
  // gap reaches the flit layer. A Lane without a signal is left to the Electrical Idle rules of the LTSSM until the signal
  // is back. An EIOS ends the data for good (L1, L2, L0p).
  logic [NL-1:0] eios_seen_q, eios_seen, gap_q, gap;
  logic data_lost, flits_off_q;
  assign eios_seen = eios_seen_q | (hs ? hs_eios : ln_eios);
  assign gap = (gap_q | ~rx_locked) & act & ~(ltssm_state == ST_L0 ? eios_seen : '0);
  assign data_lost = ltssm_state == ST_L0 && (|(gap & ~ln_idle) || |(ln_moved & act & ~eios_seen) ||
                     ((!deskew_ok || lo_lost || (hs && hi_end)) && (eios_seen & act) == '0));
  // from then on no flit is good until the sequence numbers were exchanged again
  assign flits_off = data_lost || flits_off_q;
  always_ff @(posedge pclk or negedge srst_n) begin
    if (!srst_n) begin
      eios_seen_q <= '0;
      gap_q       <= '0;
    end else if (ltssm_state inside {ST_L0, ST_RCV_IDLE, ST_CFG_IDLE}) begin
      // a Lane that comes back (L0p) gets TS first; an EIOS before L0 is a false one (nothing is agreed yet)
      eios_seen_q <= ltssm_state == ST_L0 ? eios_seen & ~rx_ts_valid : '0;
      gap_q       <= gap;
    end else begin
      eios_seen_q <= '0;
      gap_q       <= '0;
    end
  end
  always_ff @(posedge pclk or negedge srst_n) begin
    if (!srst_n) flits_off_q <= 1'b0;
    else flits_off_q <= flits_off && ltssm_state inside {ST_L0, ST_RCV_LOCK, ST_RCV_CFG};
  end
  assign eq_request = {2{eq_req}} & {rate64, hs && !rate64};
  p6_ltssm #(
      .NL           (NL),
      .IS_DSP       (IS_DSP),
      .LINK_NUM     (LINK_NUM),
      .LANE_REVERSAL(LANE_REVERSAL),
      .FLIT_MODE    (FLIT_MODE),
      .SPEED_CHANGE (1'b1),
      .EQ_CTRL      (EQ_CTRL),
      .FAST_SIM     (FAST_SIM)
  ) u_ltssm (
      .clk           (pclk),
      .rst_n         (srst_n),
      .phy_ready_i   (phy_ready && eq_ready),
      .want_p0_o     (want_p0),
      .pwr_ok_i      (pwr_ok),
      .det_req_o     (det_req),
      .det_done_i    (det_done),
      .det_mask_i    (det_mask),
      .want_rate_o   (want_rate),
      .rate_ok_i     (rate_ok),
      .tx_idle_i     (tx_quiet),
      .rx_idle_i     (ln_idle),
      .rx_eios_i     (hs ? hs_eios : ln_eios),
      .ei_raw_i      (ei_raw),
      .low_i         (low_req),
      .rx_act_i      (act),
      .eios_ign_i    (eios_ign),
      .l0p_cap_o     (l0p_capable),
      .wake_i        (low_wake),
      .ts_valid_i    (rx_ts_valid),
      .ts_i          (rx_ts),
      .deskew_ok_i   (deskew_ok),
      .idle_flit_i   (idle_flit),
      .bad_flit_i    (bad_flit),
      .idle_word_i   (idle_word),
      .frame_err_i   (frame_err || data_lost),
      .retrain_i     (retrain || l0p_tmo),
      .speed_req_i   (speed_req && (noeq || byp)),
      .eq_done_i     (eq_done),
      .eq_fail_i     (eq_fail),
      .eq_mismatch_i (eq_mismatch),
      .tb_o          (tb),
      .eq_next_o     (eq_next),
      .eq_take_o     (eq_take),
      .eq_take64_o   (eq_take64),
      .eq_take_v_o   (eq_take_v),
      .eq_take_pre_o (eq_take_pre),
      .eq_take_prec_o(eq_take_prec),
      .eq_ts2_o      (eq_ts2),
      .ext_synch_i   (ext_synch),
      .byp_dis_i     (eq_byp_dis),
      .noeq_dis_i    (eq_noeq_dis),
      .enh_o         (link_sts.enh_ctrl),
      .retimer_o     (link_sts.retimer),
      .eq_req_o      (eq_req),
      .eq_block_o    (eq_block),
      .hot_reset_req_i(hot_reset_req),
      .ts_sent_i     (ts_sent),
      .flit_sent_i   (flit_sent),
      .idle_sent_i   (idle_sent),
      .tx_mode_o     (tx_mode),
      .tx_on_o       (tx_on),
      .tx_link_pad_o (tx_link_pad),
      .tx_link_o     (tx_link),
      .tx_lane_pad_o (tx_lane_pad),
      .tx_lane_o     (tx_lane),
      .rate_id_o     (rate_id),
      .ctrl_o        (ts_ctrl),
      .ts_nums_o     (ts_nums),
      .eieos_req_o   (lt_eieos_req),
      .eieos4_o      (eieos4),
      .ts_cnt_clr_o  (lt_cnt_clr),
      .recover_o     (recover),
      .shift_ok_o    (shift_ok),
      .cfg_mask_o    (cfg_mask),
      .logical_o     (logical),
      .wlog2_o       (wlog2),
      .flit_mode_o   (flit_en),
      .link_up_o     (link_up),
      .link_num_o    (link_num),
      .noeq_o        (noeq),
      .byp_o         (byp),
      .pol_en_o      (pol_en),
      .pol_clr_o     (pol_clr),
      .deskew_clear_o(deskew_clear),
      .state_o       (ltssm_state),
      .hot_reset_o   (hot_reset),
      .idle_hs_o     (idle_hs),
      .to_detect_o   (to_detect)
  );

  // ---- L0p
  assign tx_wl = !hs ? wlog2 : rate64 ? h64_wl : h32_wl;
  assign side_sent = rate64 ? h64_side_sent : h32_side_sent;
  always_comb begin
    for (int l = 0; l < int'(NL); l++)
      eios_ign[l] = hs && (!act[l] || (rx_dn && 32'(logical[l]) >= (1 << rx_dn_wl)));
  end
  p6_l0p #(
      .NL      (NL),
      .IS_DSP  (IS_DSP),
      .FAST_SIM(FAST_SIM)
  ) u_l0p (
      .clk            (pclk),
      .rst_n          (srst_n),
      .tb_i           (tb),
      .in_l0_i        (ltssm_state == ST_L0),
      .hs_i           (hs),
      .capable_i      (l0p_capable),
      .hold_i         (l0p_hold),
      .mask_i         (cfg_mask),
      .logical_i      (logical),
      .cfg_wl_i       (wlog2),
      .tx_wl_i        (tx_wl),
      .rx_wl_i        (rx_wl),
      .link_i         (link_num),
      .en_i           (l0p_en),
      .nak_dn_i       (l0p_nak_dn),
      .req_i          (l0p_req),
      .req_wl_i       (l0p_req_wl),
      .req_prio_i     (l0p_req_prio),
      .ack_o          (l0p_ack),
      .ok_o           (l0p_ok),
      .busy_o         (l0p_busy),
      .rx_dllp_valid_i(rx_dllp_valid),
      .rx_dllp_i      (rx_dllp),
      .dllp_take_i    (dllp_take && l0p_dllp_ov),
      .dllp_ov_o      (l0p_dllp_ov),
      .dllp_o         (l0p_dllp),
      .rx_idle_i      (ln_idle),
      .ts_valid_i     (rx_ts_valid),
      .ts_i           (rx_ts),
      .rx_dn_o        (rx_dn),
      .rx_dn_wl_o     (rx_dn_wl),
      .rx_up_o        (rx_up),
      .rx_up_wl_o     (rx_up_wl),
      .tx_dn_o        (tx_dn),
      .tx_side_o      (tx_side),
      .tx_wl_o        (l0p_wl),
      .side_ts2_o     (side_ts2),
      .side_done_o    (side_done),
      .side_eieos4_o  (side_e4),
      .side_ts2_sent_i(side_sent),
      .tmo_o          (l0p_tmo)
  );
  assign lanes_active = act;

  // ---- equalization and PHY registers
  /* verilator lint_off PINCONNECTEMPTY */
  p6_eq #(
      .NL        (NL),
      .IS_DSP    (IS_DSP),
      .FAST_SIM  (FAST_SIM),
      .TX_PRE32  (TX_PRE32),
      .TX_PRE64  (TX_PRE64),
      .PART_PRE32(PART_PRE32),
      .PART_PRE64(PART_PRE64),
      .PRECODE   (PRECODE),
      .PRE_LIST  (EQ_PRE_LIST)
  ) u_eq (
      .clk         (pclk),
      .rst_n       (srst_n),
      .tb_i        (tb),
      .phy_ready_i (phy_ready),
      .ready_o     (eq_ready),
      .rate_i      (rate),
      .hold_i      (!rate_ok && phy_ready),
      .bus_idle_o  (bus_idle),
      .cfg_req_i   (cfg_req),
      .cfg_ok_o    (cfg_ok),
      .m2p_o       (m2p_message_bus),
      .p2m_i       (p2m_message_bus),
      .bus_err_o   (),
      .detect_i    (!link_up && ltssm_state inside {ST_DETECT_QUIET, ST_DETECT_ACTIVE}),
      .in_eq_i     (ltssm_state == ST_RCV_EQ),
      .eq_next_i   (eq_next),
      .mask_i      (cfg_mask),
      .take_i      (eq_take),
      .take64_i    (eq_take64),
      .take_req_i  (eq_ts2),
      .take_v_i    (eq_take_v),
      .take_pre_i  (eq_take_pre),
      .take_prec_i (eq_take_prec),
      .eq_ts2_i    (eq_ts2),
      .done_o      (eq_done),
      .fail_o      (eq_fail),
      .mismatch_o  (eq_mismatch),
      .ts_valid_i  (map_valid & {NL{hs}}),
      .ts_i        (map_ts),
      .ts_sent_i   (ts_sent),
      .eieos_sent_i(eieos_sent),
      .ts0_o       (eq_ts0),
      .eq_o        (tx_eq),
      .cnt_clr_o   (eq_cnt_clr),
      .eieos_req_o (eq_eieos_req),
      .tx_precode_o(tx_precode),
      .rx_precode_o(rx_precode),
      .sts_o       (link_sts.eq)
  );
  /* verilator lint_on PINCONNECTEMPTY */

  // ---- transmit: one transmitter per rate, the ones not in use are kept in Electrical Idle
  tx_mode_t mode_lo, mode_32, mode_64;
  logic h32_eieos, h64_eieos;
  assign eieos_sent = rate64 ? h64_eieos : h32_eieos;
  logic lo_valid, lo_ts, lo_flit_sent, lo_take, h32_ts, h32_take, h64_ts, h64_take;
  logic [80*NL-1:0] lo_data, h32_data, h64_data;
  logic [4*NL-1:0] lo_ei, h32_ei, h64_ei;
  assign mode_lo = hs ? TX_EI : tx_mode;
  assign mode_32 = (hs && !rate64) ? tx_mode : TX_EI;
  assign mode_64 = rate64 ? (eq_ts0 && tx_mode == TX_TS1 ? TX_TS0 : tx_mode) : TX_EI;
  /* verilator lint_off PINCONNECTEMPTY */
  p6_tx #(
      .NL(NL)
  ) u_tx (
      .clk            (pclk),
      .rst_n          (srst_n),
      .tick_i         (tick_q),
      .mode_i         (mode_lo),
      .lane_on_i      (tx_on),
      .link_pad_i     (tx_link_pad),
      .link_i         (tx_link),
      .lane_pad_i     (tx_lane_pad),
      .lane_num_i     (tx_lane),
      .rate_id_i      (rate_id),
      .ctrl_i         (ts_ctrl),
      .eq_i           (eq_ts2),
      .eq_sym_i       (eq_sym),
      .logical_i      (logical),
      .wlog2_i        (wlog2),
      .flit_i         (tx_flit),
      .flit_take_o    (lo_take),
      .tx_data_o      (lo_data),
      .tx_elec_idle_o (lo_ei),
      .tx_data_valid_o(lo_valid),
      .ts_sent_o      (lo_ts),
      .ts2_sent_o     (),
      .flit_sent_o    (lo_flit_sent),
      .idle_sent_o    (idle_sent)
  );

  p6_tx32 #(
      .NL(NL)
  ) u_tx32 (
      .clk            (pclk),
      .rst_n          (srst_n),
      .mode_i         (mode_32),
      .lane_on_i      (tx_on),
      .ts_sym_i       (tx_sym32),
      .eieos_req_i    (eieos_req),
      .ts_cnt_clr_i   (ts_cnt_clr),
      .precode_i      (tx_precode),
      .logical_i      (logical),
      .wlog2_i        (wlog2),
      .dn_i           (tx_dn),
      .dn_wl_i        (l0p_wl),
      .side_i         (tx_side),
      .side_wl_i      (l0p_wl),
      .side_ts2_i     (side_ts2),
      .side_done_i    (side_done),
      .side_ts2_sent_o(h32_side_sent),
      .wl_o           (h32_wl),
      .flit_i         (tx_flit),
      .flit_take_o    (h32_take),
      .tx_data_o      (h32_data),
      .tx_elec_idle_o (h32_ei),
      .tx_data_valid_o(),
      .ts_sent_o      (h32_ts),
      .eieos_sent_o   (h32_eieos),
      .skp_sent_o     (),
      .idle_o         (),
      .stream_o       ()
  );

  p6_tx64 #(
      .NL(NL)
  ) u_tx64 (
      .clk            (pclk),
      .rst_n          (srst_n),
      .mode_i         (mode_64),
      .lane_on_i      (tx_on),
      .ts_sym_i       (tx_sym64),
      .eieos_req_i    (eieos_req),
      .eieos4_i       (eieos4),
      .ts_cnt_clr_i   (ts_cnt_clr),
      .precode_i      (tx_precode),
      .logical_i      (logical),
      .wlog2_i        (wlog2),
      .dn_i           (tx_dn),
      .dn_wl_i        (l0p_wl),
      .side_i         (tx_side),
      .side_wl_i      (l0p_wl),
      .side_ts2_i     (side_ts2),
      .side_done_i    (side_done),
      .side_eieos4_i  (side_e4),
      .side_ts2_sent_o(h64_side_sent),
      .wl_o           (h64_wl),
      .flit_i         (tx_flit),
      .flit_take_o    (h64_take),
      .tx_data_o      (h64_data),
      .tx_elec_idle_o (h64_ei),
      .tx_data_valid_o(),
      .ts_sent_o      (h64_ts),
      .eieos_sent_o   (h64_eieos),
      .skp_sent_o     (),
      .stream_o       ()
  );
  /* verilator lint_on PINCONNECTEMPTY */

  always_comb begin
    if (rate64) begin
      tx_data = h64_data;
      // 2 bits per Lane count at 64 GT/s; the other two repeat them, so that a PHY still at the old rate
      // sees Electrical Idle in all 4 bits when Rate changes
      for (int l = 0; l < int'(NL); l++) tx_elec_idle[4*l+:4] = {2{h64_ei[4*l+:2]}};
      tx_flit_take = h64_take;
      flit_sent = h64_take;
      ts_sent = h64_ts;
    end else if (hs) begin
      tx_data = h32_data;
      tx_elec_idle = h32_ei;
      tx_flit_take = h32_take;
      flit_sent = h32_take;
      ts_sent = h32_ts;
    end else begin
      tx_data = lo_data;
      tx_elec_idle = lo_ei;
      tx_flit_take = lo_take;
      flit_sent = lo_flit_sent;
      ts_sent = lo_ts;
    end
    tx_quiet = &tx_elec_idle;
  end
  assign tx_data_valid = {NL{lo_valid || hs}};  // always 1 at 32 and 64 GT/s

  // ---- status
  assign flit_mode = flit_en;
  assign lanes_configured = cfg_mask;
  assign link_width = 5'(1 << (hs ? rx_wl : wlog2)) & {5{|cfg_mask}};
  for (genvar l = 0; l < int'(NL); l++) begin : g_log
    assign lane_logical[4*l+:4] = logical[l];
  end
  assign rx_code_err = hs ? |(hs_ferr & cfg_mask) : |ln_cerr;
  assign rx_flit_cut = flit_cut && link_up;

`ifdef P6_F_LOSS      // not FORMAL: the blocks below keep their own checks out
  // --- Formal properties (dv/formal/p6_mac_loss.sby), DE-3: whatever is lost in the Data Stream at 2.5 GT/s in L0
  // ends L0 at
  // once, and no flit goes to the flit layer from then on until the LTSSM starts the handshake of the sequence
  // numbers. The
  // LTSSM is real, all other blocks are cut away and their outputs are free ---
  logic f_past = 1'b0;
  always_ff @(posedge pclk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!srst_n);
  // an EIOS came in this stay in L0; without Symbol lock at some time since
  logic [NL-1:0] f_eios, f_nolock;
  logic f_loss, f_off, f_was, f_l0;
  ltssm_t f_st;
  logic f_hs, f_hsr;
  always_ff @(posedge pclk) begin
    f_hs  <= idle_hs;
    f_hsr <= hs;
  end
  // the rate changes only in Recovery.Speed or on the way to Detect (p6_ltssm.sby); p6_pipe_ctrl is cut away here
  always_comb if (f_past && ltssm_state inside {ST_L0, ST_RCV_IDLE, ST_CFG_IDLE, ST_RCV_LOCK,
      ST_RCV_CFG}) assume (hs == f_hsr);
  assign f_l0 = ltssm_state == ST_L0 && !hs;
  always_comb begin
    f_loss = 1'b0;
    if (f_l0) begin
      for (int l = 0; l < int'(NL); l++) begin
        if (cfg_mask[l] && !f_eios[l] && !ln_eios[l]) begin
          // a) lock lost, and data again
          if ((f_nolock[l] || !ln_locked[l]) && !ln_idle[l]) f_loss = 1'b1;
          if (ln_moved[l]) f_loss = 1'b1;                                                     // b) and overflow
        end
      end
      if (((f_eios | ln_eios) & cfg_mask) == '0 && (lo_lost || !lo_dk_ok)) f_loss = 1'b1;     // c), d)
    end
  end
  always_ff @(posedge pclk or negedge srst_n) begin
    if (!srst_n) begin
      f_eios   <= '0;
      f_nolock <= '0;
      f_off    <= 1'b0;
      f_was    <= 1'b0;
      f_st     <= ST_DETECT_QUIET;
    end else begin
      f_st <= ltssm_state;
      f_was <= f_loss;
      f_eios <= f_l0 ? (f_eios | ln_eios) & ~ln_ts_valid : '0;
      f_nolock <= f_l0 ? (f_nolock | ~ln_locked) & cfg_mask & ~(f_eios | ln_eios) : '0;
      f_off <= (f_loss || f_off) && ltssm_state inside {ST_L0, ST_RCV_LOCK, ST_RCV_CFG};
    end
  end
  always_comb begin
    if (srst_n && f_past) begin
      // the words that wait in the deskew are dropped
      if (f_loss) assert (deskew_clear);
      if (f_was) assert (ltssm_state == ST_RCV_LOCK);                    // and L0 is left with the next clock
      if (f_loss || f_off) assert (rx_flit_valid == (!hs && lo_lost));   // only the invalid flit of c) passes
      if (!hs && lo_lost) assert (rx_flit == '1 && rx_flit_valid);
      // L0 is entered again only through the handshake of the sequence numbers
      if (ltssm_state == ST_L0 && f_st != ST_L0) assert (f_st inside {ST_RCV_IDLE, ST_CFG_IDLE});
      if (ltssm_state inside {ST_RCV_IDLE, ST_CFG_IDLE} && f_st != ltssm_state) assert (f_hs);
      // invariants
      if (f_l0) assert ((f_nolock & ~f_eios) == (f_nolock & gap_q) && (f_eios & cfg_mask) == (eios_seen_q & cfg_mask));
      if (f_off) assert (flits_off_q);
      if (f_off && f_st != ltssm_state) assert (!f_l0 || f_was);
    end
  end

  // The same at 32 and 64 GT/s. Losses there: a Framing Error on a Lane in use, Block alignment lost, the Data Stream
  // over without an EIOS (FV-12), Lanes out of
  // step, an L0p
  // change against the agreement. f_heios: an EIOS came on this Lane in this stay in L0, and no TS since (L1, L2, L0p)
  logic [NL-1:0] f_heios, f_hnoal;
  logic f_hloss, f_hgap, f_hoff, f_hwas, f_hl0;   // f_hgap: all but Framing Errors and L0p errors
  assign f_hl0 = ltssm_state == ST_L0 && hs;
  always_comb begin
    f_hloss = 1'b0;
    f_hgap = 1'b0;
    if (f_hl0) begin
      for (int l = 0; l < int'(NL); l++) begin
        if (act[l] && hs_ferr[l]) f_hloss = 1'b1;
        if (act[l] && !f_heios[l] && !hs_eios[l] && (f_hnoal[l] || !hs_locked[l]) && !ln_idle[l]) f_hgap = 1'b1;
      end
      if (l0p_err) f_hloss = 1'b1;
      if (((f_heios | hs_eios) & act) == '0 && (!hi_dk_ok || hi_end)) f_hgap = 1'b1;
      f_hloss = f_hloss || f_hgap;
    end
  end
  always_ff @(posedge pclk or negedge srst_n) begin
    if (!srst_n) begin
      f_heios <= '0;
      f_hnoal <= '0;
      f_hoff  <= 1'b0;
      f_hwas  <= 1'b0;
    end else begin
      f_hwas  <= f_hloss;
      f_heios <= f_hl0 ? (f_heios | hs_eios) & ~rx_ts_valid : '0;
      f_hnoal <= f_hl0 ? (f_hnoal | ~hs_locked) & act & ~(f_heios | hs_eios) : '0;
      f_hoff  <= (f_hgap || f_hoff) && ltssm_state inside {ST_L0, ST_RCV_LOCK, ST_RCV_CFG};
    end
  end
  always_comb begin
    if (srst_n && f_past) begin
      if (f_hloss) assert (deskew_clear);
      if (f_hwas) assert (ltssm_state == ST_RCV_LOCK);
      // no flit until the handshake. After a Framing Error p6_mac does not block: the Lanes give no data then before
      // a new SDS and
      // SKP (p6_rx_hs_lanes.sby), the deskew nothing before a new TS or EIEOS (p6_rx_deskew.sby)
      if (hs && (f_hgap || f_hoff)) assert (!rx_flit_valid);                  // nothing goes up until the handshake
      if (f_hl0) assert (f_heios == eios_seen_q && (f_hnoal & ~gap_q) == '0);
      if (f_hoff) assert (flits_off_q);
    end
  end
`endif

endmodule
