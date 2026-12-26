// Testbench: one Port of a full link: p6_link (MAC, flit layer with retry, Data Link Layer) on p6_phy, with the models of
// the analog parts and a source and check of TLP bytes. The wires are outside. The registers of the PHY are for the
// firmware; nothing else in the Port is driven by the test.
module p6_full_end
  import p6_mac_pkg::*;
#(
    parameter int unsigned NL = 1,
    parameter bit IS_DSP = 1'b0,
    localparam int unsigned LW = NL > 1 ? $clog2(NL) : 1
) (
    input  logic        rst_n,
    input  real         ppm_i,
    input  real         far_ppm_i,
    input  real         adc_off_i [NL],
    // directed
    input  logic        speed_req_i,
    input  logic        retrain_req_i,
    // traffic: Payload Flits up to number tlp_goal_i, contents from tlp_seed_i
    input  int unsigned tlp_goal_i,
    input  int unsigned tlp_seed_i,          // of this end's transmitter
    input  int unsigned far_seed_i,
    output int unsigned tlp_tx_o,
    output int unsigned tlp_rx_o,
    output int unsigned tlp_bad_o,           // not the next one of the far end
    // status
    output ltssm_t      ltssm_o,
    output logic [ 3:0] rate_o,              // the rate the PHY runs at
    output logic [ 4:0] width_o,
    output logic [ 1:0] eq_phase_o,
    output logic [ 3:0] rx_o,                // Lane 0: PAM4RestrictedLevels, TS0 seen last, RxValid, RxElecIdle
    output logic [ 2:0] dl_state_o,
    output logic        err_o,               // pulse: the MAC broke a rule of the PIPE interface
    output int unsigned flits_o,             // received flits with a check result
    output int unsigned fixed_o,             // FEC groups with a corrected byte
    output int unsigned invalid_o,           // flits with a wrong CRC after the FEC
    output int unsigned replays_o,
    output int unsigned naks_o,
    output int unsigned timeouts_o,
    output int unsigned recoveries_o,        // L0 -> Recovery
    // registers of the PHY
    input  logic          csr_clk,
    input  logic          csr_req_i,
    input  logic          csr_wr_i,
    input  logic [LW+6:0] csr_addr_i,
    input  logic [31:0]   csr_wdata_i,
    output logic          csr_ack_o,
    output logic [31:0]   csr_rdata_o,
    // the wires
    output logic          pclk_o,
    output logic          tx_clk_o,
    output real           tx_v_o [NL][32],
    output logic [NL-1:0] rx_run_o,
    output logic [NL-1:0] rx_dsp_clk_o,
    output real           rx_t_o [NL][64],
    input  real           rx_v_i [NL][64],
    input  real           start_i[NL],
    input  logic [NL-1:0] far_same_i,
    output logic [NL-1:0][3:0] ctle_o
);

  logic pclk, reset_n, tx_detect_rx, phy_status, change_ok, change_ack, lock, det_go, det_done_q;
  logic [3:0] power_down, rate;
  logic [4:0] pclk_rate, pclk_sel, pclk_cur, det_cnt_q;
  logic [4*NL-1:0] tx_elec_idle;
  logic [80*NL-1:0] tx_data, rx_data;
  logic [NL-1:0] tx_data_valid, rx_standby, rx_clk, rx_valid, rx_elec_idle;
  logic [3*NL-1:0] rx_status;
  logic [8*NL-1:0] m2p, p2m;

  // ---------------- controller ----------------
  logic tlp_valid, tlp_ready, rx_tlp_valid, rx_tlp_ready;
  logic [8*236-1:0] tlp, rx_tlp;
  logic ev_replay, ev_timeout, ev_nak;
  /* verilator lint_off UNUSEDSIGNAL */  // only the counts are used
  p6_link_regs_pkg::flit_chk_t chk;
  /* verilator lint_on UNUSEDSIGNAL */

  /* verilator lint_off PINCONNECTEMPTY */
  p6_link #(
      .NUM_LANES(NL),
      .IS_DSP   (IS_DSP),
      .FAST_SIM (1'b1)
  ) u_link (
      .pclk                (pclk),
      .rst_n               (rst_n),
      .reset_n             (reset_n),
      .power_down          (power_down),
      .rate                (rate),
      .width               (),
      .pclk_rate           (pclk_rate),
      .tx_detect_rx        (tx_detect_rx),
      .tx_elec_idle        (tx_elec_idle),
      .tx_data             (tx_data),
      .tx_data_valid       (tx_data_valid),
      .rx_standby          (rx_standby),
      .phy_status          (phy_status),
      .rx_data             (rx_data),
      .rx_clk              (rx_clk),
      .rx_valid            (rx_valid),
      .rx_elec_idle        (rx_elec_idle),
      .rx_status           (rx_status),
      .pclk_change_ok      (change_ok),
      .pclk_change_ack     (change_ack),
      .m2p_message_bus     (m2p),
      .p2m_message_bus     (p2m),
      .pclk_sel            (pclk_sel),
      .pclk_cur            (pclk_cur),
      .tx_tlp_valid        (tlp_valid),
      .tx_tlp              (tlp),
      .tx_tlp_ready        (tlp_ready),
      .rx_tlp_valid        (rx_tlp_valid),
      .rx_tlp_ready        (rx_tlp_ready),
      .rx_tlp              (rx_tlp),
      .fc_alloc_h          ('0),
      .fc_alloc_d          ('0),
      .rx_upd_valid        (),
      .rx_upd              (),
      .rx_ofc_valid        (),
      .rx_ofc              (),
      .retrain_req         (retrain_req_i),
      .speed_req           (speed_req_i),
      .hot_reset_req       (1'b0),
      .pm_block            (1'b0),
      .pm_dllp_ov          (1'b0),
      .pm_dllp             ('0),
      .pm_dllp_take        (),
      .pm_low              ('0),
      .pm_wake             (1'b0),
      .l0p_en              (1'b0),
      .l0p_nak_dn          (1'b0),
      .l0p_req             (1'b0),
      .l0p_req_wl          ('0),
      .l0p_req_prio        (1'b0),
      .l0p_ack             (),
      .l0p_ok              (),
      .l0p_busy            (),
      .l0p_capable         (),
      .lanes_active        (),
      .retry_empty         (),
      .rx_dllp_valid       (),
      .ltssm_state         (ltssm_o),
      .link_up             (),
      .hot_reset           (),
      .link_width          (width_o),
      .flit_mode           (),
      .lanes_configured    (),
      .lane_logical        (),
      .rx_inverted         (),
      .dl_state            (dl_state_o),
      .dl_up               (),
      .flit_phase          (),
      .remote_feature_valid(),
      .remote_feature      (),
      .remote_fc           (),
      .ev_replay           (ev_replay),
      .ev_timeout          (ev_timeout),
      .ev_nak_tx           (ev_nak),
      .ev_sel_nak          (),
      .ev_sel_replay       (),
      .ev_rx_invalid       (),
      .ev_protocol_err     (),
      .ev_rollover         (),
      .ev_seq_tmo          (),
      .ev_flit_cut         (),
      .ev_rx_err           (),
      .ext_synch           (1'b0),
      .eq_byp_dis          (1'b0),
      .eq_noeq_dis         (1'b0),
      .link_sts            (),
      .eq_request          (),
      .flit_chk            (chk)
  );
  /* verilator lint_on PINCONNECTEMPTY */

  // ---------------- TLP bytes: number n, 59 words mixed from seed, n and the position ----------------
  function automatic logic [31:0] mix(input logic [31:0] seed, input logic [31:0] n, input logic [31:0] i);
    mix = seed ^ (n * 32'h9E37_79B9) ^ (i * 32'h85EB_CA6B);
    mix = (mix ^ (mix >> 16)) * 32'h45D9_F3B3;
    mix = (mix ^ (mix >> 13)) * 32'hC2B2_AE35;
    mix = mix ^ (mix >> 16);
  endfunction
  function automatic logic [8*236-1:0] payload(input logic [31:0] seed, input logic [31:0] n);
    for (int i = 0; i < 59; i++) payload[32*i+:32] = i == 0 ? n : mix(seed, n, 32'(i));
  endfunction

  logic [4:0] gap;
  assign gap = 5'(mix(tlp_seed_i ^ 32'h5555_0000, tlp_tx_o, 32'd99));
  logic [3:0] wait_q;
  assign tlp_valid = tlp_tx_o < tlp_goal_i && dl_state_o == 3'd4 && wait_q == '0;
  assign tlp = payload(tlp_seed_i, tlp_tx_o);
  assign rx_tlp_ready = 1'b1;
  always_ff @(posedge pclk or negedge rst_n) begin
    if (!rst_n) begin
      tlp_tx_o     <= 0;
      tlp_rx_o     <= 0;
      tlp_bad_o    <= 0;
      flits_o      <= 0;
      fixed_o      <= 0;
      invalid_o    <= 0;
      replays_o    <= 0;
      naks_o       <= 0;
      timeouts_o   <= 0;
      wait_q       <= '0;
    end else begin
      if (wait_q != '0) wait_q <= wait_q - 1'b1;
      if (tlp_valid && tlp_ready) begin
        tlp_tx_o <= tlp_tx_o + 1;
        wait_q   <= gap[4] ? gap[3:0] : '0;
      end
      if (rx_tlp_valid) begin
        tlp_rx_o <= tlp_rx_o + 1;
        if (rx_tlp != payload(far_seed_i, tlp_rx_o)) tlp_bad_o <= tlp_bad_o + 1;
      end
      if (chk.valid) begin
        flits_o   <= flits_o + 1;
        fixed_o   <= fixed_o + 32'(chk.single[0]) + 32'(chk.single[1]) + 32'(chk.single[2]);
        invalid_o <= invalid_o + 32'(!chk.good);
      end
      replays_o  <= replays_o + 32'(ev_replay);
      naks_o     <= naks_o + 32'(ev_nak);
      timeouts_o <= timeouts_o + 32'(ev_timeout);
    end
  end

  ltssm_t last_q;
  always_ff @(posedge pclk or negedge rst_n) begin
    if (!rst_n) begin
      last_q       <= ST_DETECT_QUIET;
      recoveries_o <= 0;
    end else begin
      last_q <= ltssm_o;
      if (last_q == ST_L0 && ltssm_o != ST_L0) recoveries_o <= recoveries_o + 1;
    end
  end

  assign eq_phase_o = u_link.u_mac.u_eq.ph_q;
  assign rx_o = {u_link.u_mac.u_eq.pam4r_q, u_link.u_mac.u_eq.last0_q[0], rx_valid[0], rx_elec_idle[0]};

  // ---------------- PHY ----------------
  logic signed [NL-1:0][31:0][7:0] code;
  logic signed [NL-1:0][31:0][5:0] codes;
  logic [NL-1:0][31:0] edge_neg;
  logic [NL-1:0][5:0] phase_code, vga;
  logic signed [NL-1:0][7:0] offset;
  logic [NL-1:0] sig;
  real ui_ps;

  assign pclk_o = pclk;
  p6_phy_pll u_pll (
      .ppm_i     (ppm_i),
      .rate_i    (rate_o),
      .pclk_sel_i(pclk_sel),
      .tx_clk_o  (tx_clk_o),
      .pclk_o    (pclk),
      .pclk_cur_o(pclk_cur),
      .lock_o    (lock)
  );

  // Receiver detection: answer after 20 PCLKs, a receiver on every Lane
  always_ff @(posedge pclk or negedge reset_n) begin
    if (!reset_n) begin
      det_cnt_q  <= '0;
      det_done_q <= 1'b0;
    end else begin
      det_cnt_q  <= det_go ? 5'd20 : det_cnt_q == '0 ? '0 : det_cnt_q - 5'd1;
      det_done_q <= det_cnt_q == 5'd1;
    end
  end

  /* verilator lint_off PINCONNECTEMPTY */
  p6_phy #(
      .NL(NL)
  ) u_phy (
      .pclk               (pclk),
      .reset_n_i          (reset_n),
      .power_down_i       (power_down),
      .rate_i             (rate),
      .pclk_rate_i        (pclk_rate),
      .tx_detect_rx_i     (tx_detect_rx),
      .pclk_change_ack_i  (change_ack),
      .pclk_change_ok_o   (change_ok),
      .phy_status_o       (phy_status),
      .tx_data_i          (tx_data),
      .tx_data_valid_i    (tx_data_valid),
      .tx_elec_idle_i     (tx_elec_idle),
      .rx_standby_i       (rx_standby),
      .m2p_i              (m2p),
      .p2m_o              (p2m),
      .rx_clk_o           (rx_clk),
      .rx_data_o          (rx_data),
      .rx_valid_o         (rx_valid),
      .rx_elec_idle_o     (rx_elec_idle),
      .rx_status_o        (rx_status),
      .rx_standby_status_o(),
      .tx_clk             (tx_clk_o),
      .pll_lock_i         (lock),
      .rate_o             (rate_o),
      .rxdet_go_o         (det_go),
      .rxdet_done_i       (det_done_q),
      .rxdet_i            ('1),
      .tx_code_o          (code),
      .rx_dsp_clk         (rx_dsp_clk_o),
      .rx_codes_i         (codes),
      .rx_edge_neg_i      (edge_neg),
      .rx_sig_i           (sig),
      .rx_en_o            (rx_run_o),
      .rx_phase_o         (phase_code),
      .rx_vga_o           (vga),
      .rx_ctle_o          (ctle_o),
      .rx_offset_o        (offset),
      .csr_clk            (csr_clk),
      .csr_req_i          (csr_req_i),
      .csr_wr_i           (csr_wr_i),
      .csr_addr_i         (csr_addr_i),
      .csr_wdata_i        (csr_wdata_i),
      .csr_ack_o          (csr_ack_o),
      .csr_rdata_o        (csr_rdata_o),
      .err_o              (err_o)
  );

  assign ui_ps = (rate_o == 4'd0 ? 400.0 : 31.25) * (1.0 + far_ppm_i * 1.0e-6);
  for (genvar l = 0; l < int'(NL); l++) begin : g_lane
    p6_phy_tx_drv u_drv (
        .code_i(code[l]),
        .rlm_i (1.0),
        .v_o   (tx_v_o[l])
    );
    p6_phy_rx_afe u_afe (
        .en_i        (1'b1),
        .track_i     (far_same_i[l]),
        .ui_ps_i     (ui_ps),
        .ppm_i       (ppm_i - far_ppm_i),
        .start_i     (start_i[l]),
        .phase_code_i(phase_code[l]),
        .vga_i       (vga[l]),
        .off_i       (adc_off_i[l]),
        .trim_i      (offset[l]),
        .clk_o       (rx_dsp_clk_o[l]),
        .t_o         (rx_t_o[l]),
        .v_i         (rx_v_i[l]),
        .codes_o     (codes[l]),
        .edge_neg_o  (edge_neg[l]),
        .sig_o       (sig[l]),
        .phase_o     ()
    );
  end
  /* verilator lint_on PINCONNECTEMPTY */

endmodule
