// Logical Physical Layer (MAC) at 2.5 GT/s with a PIPE 7.1 SerDes-architecture interface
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
//   PIPE TX ◀── p6_tx ◀── tx_flit
module p6_mac
  import p6_mac_pkg::*;
#(
    parameter int unsigned NUM_LANES     = 4,
    parameter bit          IS_DSP        = 1'b0,
    parameter logic [7:0]  LINK_NUM      = 8'd0,
    parameter bit          LANE_REVERSAL = 1'b1,
    parameter bit          FLIT_MODE     = 1'b1,
    parameter bit          FAST_SIM      = 1'b0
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
    // flits to / from the flit layer (one flit per FLIT unit; see p6_tx, p6_rx_data)
    input  logic [8*256-1:0]         tx_flit,
    output logic                     tx_flit_take,
    output logic [8*256-1:0]         rx_flit,
    output logic                     rx_flit_valid,
    // directed by higher layers / flit layer state
    input  logic                     retrain,        // go to Recovery (REPLAY_NUM rollover, Retrain Link, ...)
    input  logic                     hot_reset_req,  // Downstream Port: Hot Reset
    output logic                     idle_hs,        // pulse: entering Configuration.Idle / Recovery.Idle
    output logic                     hot_reset,      // LTSSM in Hot Reset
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
    output logic                     rx_misalign
);

  localparam int unsigned NL = NUM_LANES;

  // verilator lint_off UNUSEDSIGNAL
  logic unused;
  logic rate_ok, pclk_change_ack;
  logic [3:0] want_rate;
  logic [4:0] pclk_sel;
  assign unused = ^{pclk_change_ack, pclk_sel};  // used once the 32 and 64 GT/s paths are connected (M8)
  // verilator lint_on UNUSEDSIGNAL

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
      .pclk_cur_i    (pclk_sel),
      .want_rate_i   (want_rate),
      .rate_ok_o     (rate_ok),
      .phy_status_i  (phy_status),
      .rx_status_i   (rx_status),
      .ready_o       (phy_ready),
      .want_p0_i     (want_p0),
      .tx_idle_i     (&tx_elec_idle),
      .pwr_ok_o      (pwr_ok),
      .det_req_i     (det_req),
      .det_done_o    (det_done),
      .det_mask_o    (det_mask)
  );

  // ---- receive lanes
  logic pol_en, pol_clr;
  logic [NL-1:0] ln_idle, ln_ts_valid, ln_wvalid, ln_skp, ln_marker, ln_cerr;
  ts_t [NL-1:0] ln_ts;
  sym_t [NL-1:0][7:0] ln_word;
  logic [NL-1:0][6:0] ln_stamp;

  for (genvar l = 0; l < int'(NL); l++) begin : g_rx
    p6_rx_lane u_lane (
        .clk         (pclk),
        .rst_n       (srst_n),
        .arst_n      (rst_n),
        .rx_clk      (rx_clk[l]),
        .rx_data     (rx_data[80*l+:80]),
        .rx_idle     (rx_elec_idle[l] || !rx_valid[l]),
        .pol_en_i    (pol_en),
        .pol_clr_i   (pol_clr),
        .idle_o      (ln_idle[l]),
        .locked_o    (rx_locked[l]),
        .inverted_o  (rx_inverted[l]),
        .code_err_o  (ln_cerr[l]),
        .ts_valid_o  (ln_ts_valid[l]),
        .ts_o        (ln_ts[l]),
        .word_valid_o(ln_wvalid[l]),
        .word_o      (ln_word[l]),
        .stamp_o     (ln_stamp[l]),
        .skp_o       (ln_skp[l]),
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

  /* verilator lint_off PINCONNECTEMPTY */
  p6_rx_deskew #(
      .NL(NL)
  ) u_deskew (
      .clk       (pclk),
      .rst_n     (srst_n),
      .clear_i   (deskew_clear),
      .mask_i    (cfg_mask),
      .valid_i   (ln_wvalid),
      .word_i    (ln_word),
      .stamp_i   (ln_stamp),
      .skp_i     (ln_skp),
      .marker_i  (ln_marker),
      .valid_o   (dk_valid),
      .word_o    (dk_word),
      .skp_o     (dk_skp),
      .marker_o  (),
      .aligned_o (deskew_ok),
      .misalign_o(rx_misalign)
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
      .mask_i     (cfg_mask),
      .logical_i  (logical),
      .wlog2_i    (wlog2),
      .flit_mode_i(flit_en),
      .idle_tail_i(idle_tail),
      .idle_flit_o(idle_flit),
      .bad_flit_o (bad_flit),
      .idle_word_o(idle_word),
      .flit_o     (rx_flit),
      .flit_valid_o(rx_flit_valid),
      .cut_o      (flit_cut),
      .data_err_o ()
  );
  /* verilator lint_on PINCONNECTEMPTY */

  // ---- LTSSM
  tx_mode_t tx_mode;
  logic [NL-1:0] tx_on, tx_link_pad, tx_lane_pad;
  logic [7:0] tx_link, rate_id, ts_ctrl;
  logic [NL-1:0][7:0] tx_lane;
  logic ts_sent, ts2_sent, flit_sent, idle_sent;

  p6_ltssm #(
      .NL           (NL),
      .IS_DSP       (IS_DSP),
      .LINK_NUM     (LINK_NUM),
      .LANE_REVERSAL(LANE_REVERSAL),
      .FLIT_MODE    (FLIT_MODE),
      .SPEED_CHANGE (1'b0),  // until the 32 and 64 GT/s paths are connected
      .FAST_SIM     (FAST_SIM)
  ) u_ltssm (
      .clk           (pclk),
      .rst_n         (srst_n),
      .phy_ready_i   (phy_ready),
      .want_p0_o     (want_p0),
      .pwr_ok_i      (pwr_ok),
      .det_req_o     (det_req),
      .det_done_i    (det_done),
      .det_mask_i    (det_mask),
      .want_rate_o   (want_rate),
      .rate_ok_i     (rate_ok),
      .tx_idle_i     (&tx_elec_idle),
      .rx_idle_i     (ln_idle),
      .rx_eios_i     ('0),
      .ts_valid_i    (ln_ts_valid),
      .ts_i          (ln_ts),
      .deskew_ok_i   (deskew_ok),
      .idle_flit_i   (idle_flit),
      .bad_flit_i    (bad_flit),
      .idle_word_i   (idle_word),
      .retrain_i     (retrain),
      .speed_req_i   (1'b0),
      .eq32_done_i   (1'b0),
      .eq64_done_i   (1'b0),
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
      .cfg_mask_o    (cfg_mask),
      .logical_o     (logical),
      .wlog2_o       (wlog2),
      .flit_mode_o   (flit_en),
      .link_up_o     (link_up),
      .pol_en_o      (pol_en),
      .pol_clr_o     (pol_clr),
      .deskew_clear_o(deskew_clear),
      .state_o       (ltssm_state),
      .hot_reset_o   (hot_reset),
      .idle_hs_o     (idle_hs),
      .to_detect_o   (to_detect)
  );

  // ---- transmit
  logic tx_valid;
  /* verilator lint_off PINCONNECTEMPTY */
  p6_tx #(
      .NL(NL)
  ) u_tx (
      .clk            (pclk),
      .rst_n          (srst_n),
      .tick_i         (tick_q),
      .mode_i         (tx_mode),
      .lane_on_i      (tx_on),
      .link_pad_i     (tx_link_pad),
      .link_i         (tx_link),
      .lane_pad_i     (tx_lane_pad),
      .lane_num_i     (tx_lane),
      .rate_id_i      (rate_id),
      .ctrl_i         (ts_ctrl),
      .logical_i      (logical),
      .wlog2_i        (wlog2),
      .flit_i         (tx_flit),
      .flit_take_o    (tx_flit_take),
      .tx_data_o      (tx_data),
      .tx_elec_idle_o (tx_elec_idle),
      .tx_data_valid_o(tx_valid),
      .ts_sent_o      (ts_sent),
      .ts2_sent_o     (ts2_sent),
      .flit_sent_o    (flit_sent),
      .idle_sent_o    (idle_sent)
  );
  /* verilator lint_on PINCONNECTEMPTY */
  assign tx_data_valid = {NL{tx_valid}};

  // verilator lint_off UNUSEDSIGNAL
  logic unused_tx;
  assign unused_tx = ts2_sent;
  // verilator lint_on UNUSEDSIGNAL

  // ---- status
  assign flit_mode = flit_en;
  assign lanes_configured = cfg_mask;
  assign link_width = 5'(1 << wlog2) & {5{|cfg_mask}};
  for (genvar l = 0; l < int'(NL); l++) begin : g_log
    assign lane_logical[4*l+:4] = logical[l];
  end
  assign rx_code_err = |ln_cerr;
  assign rx_flit_cut = flit_cut && link_up;

endmodule
