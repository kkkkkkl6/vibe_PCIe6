// Link core: logical Physical Layer (p6_mac) + flit layer with retry (p6_flit_link) + Data Link
// Layer (p6_dll). PIPE on one side; on the other, the 236 TLP bytes of each Payload Flit and the
// flow-control information the Transaction Layer needs (p6_core adds the Transaction Layer).
module p6_link
  import p6_mac_pkg::*;
  import p6_fields_pkg::*;
#(
    parameter int unsigned NUM_LANES      = 4,
    parameter bit          IS_DSP         = 1'b0,
    parameter logic [7:0]  LINK_NUM       = 8'd0,
    parameter bit          LANE_REVERSAL  = 1'b1,
    parameter bit          FAST_SIM       = 1'b0,
    parameter logic [1:0]  EQ_CTRL        = 2'b01,  // 01b equalize at 32 and 64 GT/s, 10b No Equalization Needed
    parameter logic [1:0]  PRECODE        = 2'b00,  // ask the partner for precoding at {64, 32} GT/s
    parameter int unsigned RETRY_DEPTH    = 16,     // TX Retry Buffer, in flits
    parameter int unsigned RX_RETRY_DEPTH = 16,     // RX Retry Buffer, in flits
    parameter bit          SEL_NAK        = 1'b1,   // send Selective Naks
    parameter int unsigned REPLAY_TIMEOUT = 1500,
    // shared credits advertised in InitFC (the receive buffers behind them are the TL's)
    parameter logic [7:0]  SHARED_P_HDR    = 8'd32,
    parameter logic [11:0] SHARED_P_DATA   = 12'd256,
    parameter logic [7:0]  SHARED_NP_HDR   = 8'd32,
    parameter logic [11:0] SHARED_NP_DATA  = 12'd4,
    parameter logic [7:0]  SHARED_CPL_HDR  = 8'd32,
    parameter logic [11:0] SHARED_CPL_DATA = 12'd256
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
    output logic [8*NUM_LANES-1:0]   m2p_message_bus,
    input  logic [8*NUM_LANES-1:0]   p2m_message_bus,
    output logic [4:0]               pclk_sel,       // PCLK generator: rate asked for (PCLK Rate codes)
    input  logic [4:0]               pclk_cur,       // ... and the rate PCLK runs at
    // TLP bytes of Payload Flits
    input  logic                     tx_tlp_valid,
    input  logic [8*236-1:0]         tx_tlp,
    output logic                     tx_tlp_ready,
    output logic                     rx_tlp_valid,   // rx_tlp is taken with rx_tlp_ready
    input  logic                     rx_tlp_ready,
    output logic [8*236-1:0]         rx_tlp,
    // flow control: CREDITS_ALLOCATED for UpdateFC (P, NP, Cpl), received FC updates
    input  logic [2:0][7:0]          fc_alloc_h,
    input  logic [2:0][11:0]         fc_alloc_d,
    output logic                     rx_upd_valid,
    output dllp_fc_t                 rx_upd,
    output logic                     rx_ofc_valid,
    output logic [31:0]              rx_ofc,
    // directed by higher layers
    input  logic                     retrain_req,    // go to Recovery (Retrain Link or similar)
    input  logic                     speed_req,      // go to the highest common rate (level)
    input  logic                     hot_reset_req,  // Downstream Port: Hot Reset
    // power management (p6_pm)
    input  logic                     pm_block,       // no new Payload Flit
    input  logic                     pm_dllp_ov,     // pm_dllp goes out instead of the DLLP of p6_dll
    input  logic [31:0]              pm_dllp,
    output logic                     pm_dllp_take,
    input  logic [1:0]               pm_low,         // {L2, L1}: enter it
    input  logic                     pm_wake,        // leave L1
    // L0p (p6_l0p in p6_mac)
    input  logic                     l0p_en,
    input  logic                     l0p_nak_dn,     // refuse to get narrower
    input  logic                     l0p_req,        // level, until l0p_ack
    input  logic [2:0]               l0p_req_wl,
    input  logic                     l0p_req_prio,
    output logic                     l0p_ack,
    output logic                     l0p_ok,
    output logic                     l0p_busy,
    output logic                     l0p_capable,    // both ends support it
    output logic [NUM_LANES-1:0]     lanes_active,
    output logic                     retry_empty,    // every Payload Flit is acknowledged
    output logic                     rx_dllp_valid,  // a DLLP arrived, in rx_ofc
    // status
    output ltssm_t                   ltssm_state,
    output logic                     link_up,
    output logic                     hot_reset,      // LTSSM in Hot Reset
    output logic [4:0]               link_width,
    output logic                     flit_mode,
    output logic [NUM_LANES-1:0]     lanes_configured,
    output logic [4*NUM_LANES-1:0]   lane_logical,
    output logic [NUM_LANES-1:0]     rx_inverted,
    output logic [2:0]               dl_state,
    output logic                     dl_up,
    output logic [1:0]               flit_phase,
    output logic                     remote_feature_valid,
    output logic [22:0]              remote_feature,
    output logic [6*32-1:0]          remote_fc,     // InitFC: P, NP, Cpl dedicated, P, NP, Cpl shared
    output logic                     ev_replay,
    output logic                     ev_timeout,
    output logic                     ev_nak_tx,
    output logic                     ev_sel_nak,
    output logic                     ev_sel_replay,
    output logic                     ev_rx_invalid,
    output logic                     ev_protocol_err,
    output logic                     ev_rollover,
    output logic                     ev_seq_tmo,     // 256 / 512 flits in the Sequence Number Handshake
    output logic                     ev_flit_cut,
    output logic                     ev_rx_err,      // Receiver Error (Framing Error in L0)
    // configuration space (§7.7.6 to §7.7.8)
    input  logic                     ext_synch,      // Extended Synch: 1024 TS1 in Recovery.RcvrLock
    input  logic                     eq_byp_dis,
    input  logic                     eq_noeq_dis,
    output p6_link_regs_pkg::link_sts_t link_sts,
    output logic [1:0]               eq_request,
    output p6_link_regs_pkg::flit_chk_t flit_chk
);

  logic [8*256-1:0] tx_flit, rx_flit;
  logic tx_take, rx_flit_valid, idle_hs, retrain, eq_block, eq_used;
  logic [31:0] dllp, rx_dllp;
  logic dllp_take, rx_fi2, dl_active;
  logic l0p_dllp_ov;
  logic [31:0] l0p_dllp;

  /* verilator lint_off PINCONNECTEMPTY */
  p6_mac #(
      .NUM_LANES    (NUM_LANES),
      .IS_DSP       (IS_DSP),
      .LINK_NUM     (LINK_NUM),
      .LANE_REVERSAL(LANE_REVERSAL),
      .FLIT_MODE    (1'b1),
      .FAST_SIM     (FAST_SIM),
      .EQ_CTRL      (EQ_CTRL),
      .PRECODE      (PRECODE)
  ) u_mac (
      .pclk            (pclk),
      .rst_n           (rst_n),
      .reset_n         (reset_n),
      .power_down      (power_down),
      .rate            (rate),
      .width           (width),
      .pclk_rate       (pclk_rate),
      .tx_detect_rx    (tx_detect_rx),
      .tx_elec_idle    (tx_elec_idle),
      .tx_data         (tx_data),
      .tx_data_valid   (tx_data_valid),
      .rx_standby      (rx_standby),
      .phy_status      (phy_status),
      .rx_data         (rx_data),
      .rx_clk          (rx_clk),
      .rx_valid        (rx_valid),
      .rx_elec_idle    (rx_elec_idle),
      .rx_status       (rx_status),
      .pclk_change_ok  (pclk_change_ok),
      .pclk_change_ack (pclk_change_ack),
      .m2p_message_bus (m2p_message_bus),
      .p2m_message_bus (p2m_message_bus),
      .pclk_sel        (pclk_sel),
      .pclk_cur        (pclk_cur),
      .tx_flit         (tx_flit),
      .tx_flit_take    (tx_take),
      .rx_flit         (rx_flit),
      .rx_flit_valid   (rx_flit_valid),
      .retrain         (retrain),
      .speed_req       (speed_req),
      .hot_reset_req   (hot_reset_req),
      .low_req         (pm_low),
      .low_wake        (pm_wake),
      .l0p_en          (l0p_en),
      .l0p_nak_dn      (l0p_nak_dn),
      .l0p_hold        (pm_block),
      .l0p_req         (l0p_req),
      .l0p_req_wl      (l0p_req_wl),
      .l0p_req_prio    (l0p_req_prio),
      .l0p_ack         (l0p_ack),
      .l0p_ok          (l0p_ok),
      .l0p_busy        (l0p_busy),
      .l0p_capable     (l0p_capable),
      .rx_dllp_valid   (rx_dllp_valid),
      .rx_dllp         (rx_dllp),
      .dllp_take       (dllp_take),
      .l0p_dllp_ov     (l0p_dllp_ov),
      .l0p_dllp        (l0p_dllp),
      .lanes_active    (lanes_active),
      .idle_hs         (idle_hs),
      .hot_reset       (hot_reset),
      .eq_block        (eq_block),
      .eq_used         (eq_used),
      .ltssm_state     (ltssm_state),
      .link_up         (link_up),
      .link_width      (link_width),
      .flit_mode       (flit_mode),
      .lanes_configured(lanes_configured),
      .lane_logical    (lane_logical),
      .rx_locked       (),
      .rx_inverted     (rx_inverted),
      .deskew_ok       (),
      .to_detect       (),
      .rx_code_err     (),
      .rx_flit_cut     (ev_flit_cut),
      .rx_link_err     (ev_rx_err),
      .rx_misalign     (),
      .ext_synch       (ext_synch),
      .eq_byp_dis      (eq_byp_dis),
      .eq_noeq_dis     (eq_noeq_dis),
      .link_sts        (link_sts),
      .eq_request      (eq_request)
  );
  /* verilator lint_on PINCONNECTEMPTY */

  // ---- reset synchronized like the MAC's
  logic srst_n;
  p6_rst_sync u_rst (
      .clk    (pclk),
      .rst_n_i(rst_n),
      .rst_n_o(srst_n)
  );

  dllp_fc_t [5:0] rfc;                                    // what the partner advertised in InitFC
  logic fc_tmo;

  // Recovery is directed by the flit layer (REPLAY_NUM rollover, Sequence Number Handshake timeout), the Flow Control
  // Update timeout, and by the higher layer. Registered: the flit layer reacts to idle_hs in the same clock.
  always_ff @(posedge pclk or negedge srst_n) begin
    if (!srst_n) retrain <= 1'b0;
    else retrain <= retrain_req || ev_rollover || ev_seq_tmo || fc_tmo;
  end

  // Flow Control Update timeout (§2.6.1.2): 200 us (-0 % / +50 %) in L0 without a DLLP or an Optimized_Update_FC. Off if
  // the partner advertised infinite shared credits (scale 00b, value 0) for all three classes.
  localparam logic [13:0] FC_TIMEOUT = 14'd13_000;       // of 16 ns: 208 us
  logic [13:0] fc_t_q;
  logic [3:0] fc_pre_q;
  logic fc_tick, fc_inf;
  assign fc_tick = rate == RATE_2G5 || (rate == RATE_32G ? &fc_pre_q[2:0] : &fc_pre_q);
  assign fc_tmo = fc_t_q == FC_TIMEOUT;
  always_comb begin
    fc_inf = dl_up;
    for (int c = 3; c < 6; c++)
      if ({rfc[c].hdr_scale, rfc[c].hdr_fc, rfc[c].data_scale, rfc[c].data_fc} != '0) fc_inf = 1'b0;
  end
  always_ff @(posedge pclk or negedge srst_n) begin
    if (!srst_n) begin
      fc_t_q   <= '0;
      fc_pre_q <= '0;
    end else begin
      fc_pre_q <= fc_pre_q + 4'd1;
      if (ltssm_state != ST_L0 || rx_dllp_valid || rx_ofc_valid || fc_inf || fc_tmo) fc_t_q <= '0;
      else if (fc_tick) fc_t_q <= fc_t_q + 14'd1;
    end
  end

  logic [8*14-1:0] idle_tail;
  p6_idle_flit u_idle (.tail_o(idle_tail));

  assign pm_dllp_take = dllp_take && !l0p_dllp_ov;

  p6_flit_link #(
      .DEPTH         (RETRY_DEPTH),
      .RX_DEPTH      (RX_RETRY_DEPTH),
      .SEL_NAK       (SEL_NAK),
      .REPLAY_TIMEOUT(REPLAY_TIMEOUT)
  ) u_flit (
      .clk              (pclk),
      .rst_n            (srst_n),
      .rate_i           (rate),
      .link_up_i        (link_up),
      .in_l0_i          (ltssm_state == ST_L0),
      .idle_hs_i        (idle_hs),
      .idle_tail_i      (idle_tail),
      .tx_take_i        (tx_take),
      .tx_flit_o        (tx_flit),
      .rx_flit_valid_i  (rx_flit_valid),
      .rx_flit_i        (rx_flit),
      .tx_tlp_valid_i   (tx_tlp_valid && !pm_block),
      .retry_empty_o    (retry_empty),
      .tx_tlp_i         (tx_tlp),
      .tx_tlp_ready_o   (tx_tlp_ready),
      .rx_tlp_valid_o   (rx_tlp_valid),
      .rx_tlp_ready_i   (rx_tlp_ready),
      .rx_tlp_o         (rx_tlp),
      .dllp_i           (l0p_dllp_ov ? l0p_dllp : pm_dllp_ov ? pm_dllp : dllp),
      .dllp_take_o      (dllp_take),
      .dl_active_i      (dl_active),
      .rx_dllp_valid_o  (rx_dllp_valid),
      .rx_dllp_o        (rx_dllp),
      .rx_ofc_valid_o   (rx_ofc_valid),
      .rx_fi2_o         (rx_fi2),
      .phase_o          (flit_phase),
      .ev_replay_o      (ev_replay),
      .ev_timeout_o     (ev_timeout),
      .ev_nak_tx_o      (ev_nak_tx),
      .ev_sel_nak_o     (ev_sel_nak),
      .ev_sel_replay_o  (ev_sel_replay),
      .ev_rx_invalid_o  (ev_rx_invalid),
      .ev_protocol_err_o(ev_protocol_err),
      .chk_o            (flit_chk),
      .rollover_o       (ev_rollover),
      .seq_tmo_o        (ev_seq_tmo)
  );

  // No DLLP before autonomous equalization is complete (§4.2.4): a Downstream Port waits for its own LTSSM, an
  // Upstream Port for the first DLLP of the Downstream Port. Until then p6_dll stays in DL_Inactive (NOP2).
  logic dll_go_q;
  always_ff @(posedge pclk or negedge srst_n) begin
    if (!srst_n) dll_go_q <= 1'b0;
    else if (!link_up) dll_go_q <= 1'b0;
    else if (IS_DSP ? !eq_block : (!eq_used || (rx_dllp_valid && rx_dllp != '0))) dll_go_q <= 1'b1;
  end

  p6_dll #(
      .FEATURE_SUPPORT(23'h000041),   // Scaled Flow Control; L0p Exit Latency 2 to 4 µs (Table 3-1)
      .SHARED_P_HDR   (SHARED_P_HDR),
      .SHARED_P_DATA  (SHARED_P_DATA),
      .SHARED_NP_HDR  (SHARED_NP_HDR),
      .SHARED_NP_DATA (SHARED_NP_DATA),
      .SHARED_CPL_HDR (SHARED_CPL_HDR),
      .SHARED_CPL_DATA(SHARED_CPL_DATA)
  ) u_dll (
      .clk                   (pclk),
      .rst_n                 (srst_n),
      .link_up_i             (link_up && dll_go_q),
      .dllp_o                (dllp),
      .dllp_take_i           (dllp_take && !pm_dllp_ov && !l0p_dllp_ov),
      .rx_dllp_valid_i       (rx_dllp_valid),
      .rx_dllp_i             (rx_dllp),
      .rx_fi2_i              (rx_fi2),
      .fc_alloc_h_i          (fc_alloc_h),
      .fc_alloc_d_i          (fc_alloc_d),
      .rx_upd_valid_o        (rx_upd_valid),
      .rx_upd_o              (rx_upd),
      .dl_state_o            (dl_state),
      .dl_up_o               (dl_up),
      .dl_active_o           (dl_active),
      .remote_feature_valid_o(remote_feature_valid),
      .remote_feature_o      (remote_feature),
      .remote_fc_o           (rfc)
  );
  assign remote_fc = rfc;
  assign rx_ofc = rx_dllp;

`ifdef P6_F_LINK_FC   // not FORMAL: the blocks below keep their own checks out
  // --- Formal properties (dv/formal/p6_link_fc_timeout.sby): the Flow Control Update timeout (§2.6.1.2). The MAC,
  // the flit
  // layer and the Data Link Layer are cut away, their outputs are free ---
  logic f_past = 1'b0;
  always_ff @(posedge pclk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!srst_n);
  logic [3:0] f_rate;
  logic f_l0;
  always_ff @(posedge pclk) begin
    f_rate <= rate;
    f_l0   <= ltssm_state == ST_L0;
  end
  always_comb begin
    assume (rate inside {RATE_2G5, RATE_32G, RATE_64G});
    if (f_past && f_l0) assume (rate == f_rate);        // the rate changes only in Recovery.Speed (p6_ltssm)
  end
  // a clock of its own: ns since L0 was entered, a DLLP or an Optimized_Update_FC came, or the timeout came. PCLK has
  // 16 ns at 2.5 GT/s, 2 ns at 32 GT/s and 1 ns at 64 GT/s
  logic [18:0] f_ns;
  logic f_run, f_inf, f_tmo;
  always_comb begin
    f_inf = dl_up;                                      // Infinite credits for all three classes (Table 3-2)
    for (int c = 3; c < 6; c++) begin
      if (rfc[c].hdr_scale != 2'd0 || rfc[c].hdr_fc != '0 || rfc[c].data_scale != 2'd0
          || rfc[c].data_fc != '0) f_inf = 1'b0;
    end
  end
  assign f_run = ltssm_state == ST_L0 && !rx_dllp_valid && !rx_ofc_valid && !f_inf;
  always_ff @(posedge pclk or negedge srst_n) begin
    if (!srst_n) begin
      f_ns  <= '0;
      f_tmo <= 1'b0;
    end else begin
      f_tmo <= fc_tmo;
      if (!f_run || fc_tmo) f_ns <= '0;
      else f_ns <= f_ns + (rate == RATE_2G5 ? 19'd16 : rate == RATE_32G ? 19'd2 : 19'd1);
    end
  end
  logic [19:0] f_cnt;
  logic [4:0] f_sub;                                    // ns since the last tick of 16 ns
  assign f_cnt = {2'd0, fc_t_q, 4'd0};
  assign f_sub = rate == RATE_2G5 ? 5'd0 : rate == RATE_32G ? {1'b0, fc_pre_q[2:0], 1'b0} : {1'b0, fc_pre_q};
  always_comb begin
    if (srst_n && f_past) begin
      assert (32'(fc_t_q) <= 13_000);
      if (fc_t_q != '0 || f_ns != '0) assert (f_l0);
      // the counter with its part of a tick is ahead of the time by less than one tick, never behind it
      if (f_l0) assert (20'(f_ns) <= f_cnt + 20'(f_sub) && 20'(f_ns) + 20'd16 > f_cnt + 20'(f_sub));
      if (fc_tmo) assert (f_ns > 19'd200_000 && f_ns < 19'd300_000);         // 200 us, -0 % / +50 %
      assert (f_ns < 19'd300_000);                                           // and it always comes
      if (f_tmo) assert (retrain && fc_t_q == '0);
    end
  end
  always_ff @(posedge pclk) begin
    cover (srst_n && f_l0 && f_ns == 19'd48 && rate == RATE_2G5);
    cover (srst_n && f_l0 && f_ns == 19'd48 && rate == RATE_64G);
  end
`endif

endmodule
