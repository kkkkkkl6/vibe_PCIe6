// Endpoint controller core: p6_link (MAC + flit layer + DLL) + Transaction Layer (p6_tl_tx,
// p6_tl_rx) + configuration space (p6_cfg). PIPE on one side, the application interface on the
// other (docs/design/tl_arch.md). The Transaction Layer and the configuration registers are held in
// reset while Physical LinkUp = 0 (DL_Inactive, which includes Hot Reset): for an Upstream Port
// DL_Down is handled as a reset (§2.9.1, §6.6.1). They leave reset long before DL_Up, so no early
// TLP is missed.
module p6_core
  import p6_mac_pkg::*;
  import p6_fields_pkg::*;
  import p6_tl_pkg::*;
#(
    parameter int unsigned NUM_LANES      = 4,
    parameter bit          LANE_REVERSAL  = 1'b1,
    parameter bit          FAST_SIM       = 1'b0,
    parameter logic [1:0]  EQ_CTRL        = 2'b01,  // 01b equalize at 32 and 64 GT/s, 10b No Equalization Needed
    parameter logic [1:0]  PRECODE        = 2'b00,  // ask the partner for precoding at {64, 32} GT/s
    parameter int unsigned RETRY_DEPTH    = 16,
    parameter int unsigned RX_RETRY_DEPTH = 16,
    parameter int unsigned REPLAY_TIMEOUT = 1500,
    // shared credits advertised; the receive buffers are sized from them
    parameter logic [7:0]  P_HDR          = 8'd32,
    parameter logic [11:0] P_DATA         = 12'd128,
    parameter logic [7:0]  NP_HDR         = 8'd32,
    parameter logic [11:0] NP_DATA        = 12'd4,
    parameter logic [7:0]  CPL_HDR        = 8'd32,
    parameter logic [11:0] CPL_DATA       = 12'd128,
    // configuration space
    parameter logic [15:0] VENDOR_ID      = 16'h1234,
    parameter logic [15:0] DEVICE_ID      = 16'h0006,
    parameter int unsigned BAR0_BITS      = 20,
    parameter int unsigned BAR2_BITS      = 12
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
    // application TX
    input  logic                     app_tx_valid,
    output logic                     app_tx_ready,
    input  logic                     app_tx_sop,
    input  logic                     app_tx_eop,
    input  tl_hdr_t                  app_tx_hdr,
    input  logic [32*BEAT_DW-1:0]    app_tx_data,
    // application RX
    output logic                     app_rx_valid,
    input  logic                     app_rx_ready,
    output logic                     app_rx_sop,
    output logic                     app_rx_eop,
    output tl_hdr_t                  app_rx_hdr,
    output logic [32*BEAT_DW-1:0]    app_rx_data,
    input  logic                     app_rx_np_ok,
    // configuration and status
    output logic [15:0]              cfg_own_id,
    output logic                     cfg_mse,
    output logic                     cfg_bme,
    output logic [2:0]               cfg_mps,
    output logic [2:0]               cfg_mrrs,
    output ltssm_t                   ltssm_state,
    output logic                     link_up,
    output logic [4:0]               link_width,
    output logic                     flit_mode,
    output logic [2:0]               dl_state,
    output logic                     dl_up,
    output logic [31:0]              tx_tlp_count,
    // directed by the application
    input  logic                     retrain_req,    // go to Recovery
    input  logic                     speed_req,      // go to the highest common rate (level)
    output logic                     hot_reset,      // LTSSM in Hot Reset (received from the Root Port)
    // events (pulses)
    output logic                     ev_replay,
    output logic                     ev_rx_invalid,
    output logic                     ev_protocol_err,
    output logic                     ev_rollover,
    output logic                     ev_seq_tmo,
    output logic                     ev_malformed,
    output logic                     ev_ur,
    output logic                     ev_msg,
    output logic                     ev_rx_overflow,
    output logic                     ev_prefix,
    output logic                     ev_fc_err
);

  // ------------------------------------------------------------------ link core
  logic tx_tlp_valid, tx_tlp_ready, rx_tlp_valid, rx_tlp_ready;
  logic [8*236-1:0] tx_tlp, rx_tlp;
  logic [2:0][7:0] alloc_h;
  logic [2:0][11:0] alloc_d;
  logic rx_upd_valid, rx_ofc_valid;
  dllp_fc_t rx_upd;
  logic [31:0] rx_ofc;
  logic [6*32-1:0] remote_fc;

  /* verilator lint_off PINCONNECTEMPTY */
  p6_link #(
      .NUM_LANES      (NUM_LANES),
      .IS_DSP         (1'b0),
      .LANE_REVERSAL  (LANE_REVERSAL),
      .FAST_SIM       (FAST_SIM),
      .EQ_CTRL        (EQ_CTRL),
      .PRECODE        (PRECODE),
      .RETRY_DEPTH    (RETRY_DEPTH),
      .RX_RETRY_DEPTH (RX_RETRY_DEPTH),
      .REPLAY_TIMEOUT (REPLAY_TIMEOUT),
      .SHARED_P_HDR   (P_HDR),
      .SHARED_P_DATA  (P_DATA),
      .SHARED_NP_HDR  (NP_HDR),
      .SHARED_NP_DATA (NP_DATA),
      .SHARED_CPL_HDR (CPL_HDR),
      .SHARED_CPL_DATA(CPL_DATA)
  ) u_link (
      .pclk                (pclk),
      .rst_n               (rst_n),
      .reset_n             (reset_n),
      .power_down          (power_down),
      .rate                (rate),
      .width               (width),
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
      .pclk_change_ok      (pclk_change_ok),
      .pclk_change_ack     (pclk_change_ack),
      .m2p_message_bus     (m2p_message_bus),
      .p2m_message_bus     (p2m_message_bus),
      .pclk_sel            (pclk_sel),
      .pclk_cur            (pclk_cur),
      .tx_tlp_valid        (tx_tlp_valid),
      .tx_tlp              (tx_tlp),
      .tx_tlp_ready        (tx_tlp_ready),
      .rx_tlp_valid        (rx_tlp_valid),
      .rx_tlp_ready        (rx_tlp_ready),
      .rx_tlp              (rx_tlp),
      .fc_alloc_h          (alloc_h),
      .fc_alloc_d          (alloc_d),
      .rx_upd_valid        (rx_upd_valid),
      .rx_upd              (rx_upd),
      .rx_ofc_valid        (rx_ofc_valid),
      .rx_ofc              (rx_ofc),
      .retrain_req         (retrain_req),
      .speed_req           (speed_req),
      .hot_reset_req       (1'b0),   // an Endpoint only receives Hot Reset
      .ltssm_state         (ltssm_state),
      .link_up             (link_up),
      .hot_reset           (hot_reset),
      .link_width          (link_width),
      .flit_mode           (flit_mode),
      .lanes_configured    (),
      .lane_logical        (),
      .rx_inverted         (),
      .dl_state            (dl_state),
      .dl_up               (dl_up),
      .flit_phase          (),
      .remote_feature_valid(),
      .remote_feature      (),
      .remote_fc           (remote_fc),
      .ev_replay           (ev_replay),
      .ev_timeout          (),
      .ev_nak_tx           (),
      .ev_sel_nak          (),
      .ev_sel_replay       (),
      .ev_rx_invalid       (ev_rx_invalid),
      .ev_protocol_err     (ev_protocol_err),
      .ev_rollover         (ev_rollover),
      .ev_seq_tmo          (ev_seq_tmo),
      .ev_flit_cut         ()
  );
  /* verilator lint_on PINCONNECTEMPTY */

  // ------------------------------------------------------------------ Transaction Layer reset
  logic link_up_q, tl_rst_n;
  always_ff @(posedge pclk or negedge rst_n) begin
    if (!rst_n) link_up_q <= 1'b0;
    else link_up_q <= link_up;
  end
  p6_rst_sync u_tl_rst (
      .clk    (pclk),
      .rst_n_i(rst_n && link_up_q),
      .rst_n_o(tl_rst_n)
  );

  // ------------------------------------------------------------------ configuration space
  logic [15:0] own_id;
  logic mse, bme;
  logic [2:0] mps, mrrs;
  logic [63:0] bar0_base;
  logic [31:0] bar2_base;
  logic cfg_valid, cfg_wr, cfg_ack;
  logic [9:0] cfg_reg;
  logic [3:0] cfg_be;
  logic [31:0] cfg_wdata, cfg_rdata;
  logic [15:0] cfg_dest;
  logic tl_pending, rx_ur;

  /* verilator lint_off PINCONNECTEMPTY */
  p6_cfg #(
      .VENDOR_ID (VENDOR_ID),
      .DEVICE_ID (DEVICE_ID),
      .SUBSYS_VID(VENDOR_ID),
      .SUBSYS_ID (DEVICE_ID),
      .BAR0_BITS (BAR0_BITS),
      .BAR2_BITS (BAR2_BITS),
      .MAX_WIDTH (NUM_LANES)
  ) u_cfg (
      .clk          (pclk),
      .rst_n        (tl_rst_n),  // DL_Down / Hot Reset reset the registers (§2.9.1)
      .req_valid_i  (cfg_valid),
      .req_wr_i     (cfg_wr),
      .req_reg_i    (cfg_reg),
      .req_be_i     (cfg_be),
      .req_wdata_i  (cfg_wdata),
      .req_dest_i   (cfg_dest),
      .ack_o        (cfg_ack),
      .rdata_o      (cfg_rdata),
      .link_speed_i (4'(rate + 4'd1)),  // PIPE Rate code 0, 4, 5 -> 1, 5, 6 (2.5, 32, 64 GT/s)
      .link_width_i (6'(link_width)),
      .flit_mode_i  (flit_mode),
      .tx_pending_i (tl_pending),
      .ur_det_i     (rx_ur),
      .own_id_o     (own_id),
      .mse_o        (mse),
      .bme_o        (bme),
      .mps_o        (mps),
      .mrrs_o       (mrrs),
      .bar0_base_o  (bar0_base),
      .bar2_base_o  (bar2_base),
      .ext_tag_en_o (),
      .tag10_en_o   ()
  );
  /* verilator lint_on PINCONNECTEMPTY */

  // ------------------------------------------------------------------ transmit
  logic ic_valid, ic_ready;
  tl_hdr_t ic_hdr;
  logic [31:0] ic_data;
  dllp_fc_t [2:0] init_shared;
  assign init_shared[0] = remote_fc[32*3+:32];
  assign init_shared[1] = remote_fc[32*4+:32];
  assign init_shared[2] = remote_fc[32*5+:32];

  p6_tl_tx u_tx (
      .clk           (pclk),
      .rst_n         (tl_rst_n),
      .dl_up_i       (dl_up),
      .own_id_i      (own_id),
      .bme_i         (bme),
      .app_valid_i   (app_tx_valid),
      .app_ready_o   (app_tx_ready),
      .app_sop_i     (app_tx_sop),
      .app_eop_i     (app_tx_eop),
      .app_hdr_i     (app_tx_hdr),
      .app_data_i    (app_tx_data),
      .ic_valid_i    (ic_valid),
      .ic_ready_o    (ic_ready),
      .ic_hdr_i      (ic_hdr),
      .ic_data_i     (ic_data),
      .fc_init_i     (dl_up),
      .fc_init_val_i (init_shared),
      .fc_upd_valid_i(rx_upd_valid),
      .fc_upd_i      (rx_upd),
      .fc_opt_valid_i(rx_ofc_valid),
      .fc_opt_i      (rx_ofc),
      .fc_err_o      (ev_fc_err),
      .tx_tlp_valid_o(tx_tlp_valid),
      .tx_tlp_o      (tx_tlp),
      .tx_tlp_ready_i(tx_tlp_ready),
      .pending_o     (tl_pending),
      .sent_o        (tx_tlp_count)
  );

  // ------------------------------------------------------------------ receive
  /* verilator lint_off PINCONNECTEMPTY */
  p6_tl_rx #(
      .P_HDR    (P_HDR),
      .P_DATA   (P_DATA),
      .NP_HDR   (NP_HDR),
      .NP_DATA  (NP_DATA),
      .CPL_HDR  (CPL_HDR),
      .CPL_DATA (CPL_DATA),
      .BAR0_BITS(BAR0_BITS),
      .BAR2_BITS(BAR2_BITS)
  ) u_rx (
      .clk           (pclk),
      .rst_n         (tl_rst_n),
      .rx_tlp_valid_i(rx_tlp_valid),
      .rx_tlp_ready_o(rx_tlp_ready),
      .rx_tlp_i      (rx_tlp),
      .own_id_i      (own_id),
      .mse_i         (mse),
      .mps_i         (mps),
      .bar0_base_i   (bar0_base),
      .bar2_base_i   (bar2_base),
      .app_valid_o   (app_rx_valid),
      .app_ready_i   (app_rx_ready),
      .app_sop_o     (app_rx_sop),
      .app_eop_o     (app_rx_eop),
      .app_hdr_o     (app_rx_hdr),
      .app_data_o    (app_rx_data),
      .app_np_ok_i   (app_rx_np_ok),
      .cfg_valid_o   (cfg_valid),
      .cfg_wr_o      (cfg_wr),
      .cfg_reg_o     (cfg_reg),
      .cfg_be_o      (cfg_be),
      .cfg_wdata_o   (cfg_wdata),
      .cfg_dest_o    (cfg_dest),
      .cfg_ack_i     (cfg_ack),
      .cfg_rdata_i   (cfg_rdata),
      .ic_valid_o    (ic_valid),
      .ic_ready_i    (ic_ready),
      .ic_hdr_o      (ic_hdr),
      .ic_data_o     (ic_data),
      .alloc_h_o     (alloc_h),
      .alloc_d_o     (alloc_d),
      .fi2_o         (),
      .ev_malformed_o(ev_malformed),
      .ev_ur_o       (rx_ur),
      .ev_msg_o      (ev_msg),
      .ev_overflow_o (ev_rx_overflow),
      .ev_prefix_o   (ev_prefix)
  );
  /* verilator lint_on PINCONNECTEMPTY */
  assign ev_ur = rx_ur;

  // dedicated InitFC values (Zero, per Table 3-2 row 4) are not used: only shared credits are
  logic unused;
  assign unused = ^remote_fc[95:0];

  assign cfg_own_id = own_id;
  assign cfg_mse = mse;
  assign cfg_bme = bme;
  assign cfg_mps = mps;
  assign cfg_mrrs = mrrs;

endmodule
