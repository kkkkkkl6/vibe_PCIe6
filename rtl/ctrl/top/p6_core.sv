// Endpoint controller core: p6_link (MAC + flit layer + DLL) + Transaction Layer (p6_tl_tx,
// p6_tl_rx) + configuration space (p6_cfg). PIPE on one side, the application interface on the
// other (docs/design/tl_arch.md). The Transaction Layer and the configuration registers are held in
// reset while Physical LinkUp = 0 (DL_Inactive, which includes Hot Reset): for an Upstream Port
// DL_Down is handled as a reset (§2.9.1, §6.6.1). They leave reset long before DL_Up, so no early
// TLP is missed. Errors of all layers go to p6_err, which sets the AER registers and sends the error
// messages (docs/design/err_arch.md). Sticky registers are reset by rst_n only (§7.4).
module p6_core
  import p6_mac_pkg::*;
  import p6_fields_pkg::*;
  import p6_tl_pkg::*;
  import p6_err_pkg::*;
  import p6_link_regs_pkg::*;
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
    parameter logic [15:0] SUBSYS_VID     = VENDOR_ID,
    parameter logic [15:0] SUBSYS_ID      = DEVICE_ID,
    parameter logic [7:0]  REVISION_ID    = 8'h01,
    parameter logic [23:0] CLASS_CODE     = 24'hFF0000,
    parameter int unsigned BAR0_BITS      = 20,
    parameter int unsigned BAR2_BITS      = 12,
    parameter int unsigned NUM_IRQ        = 16      // interrupt sources and vectors: 1, 2, 4, 8, 16 or 32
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
    // a read of the application got no completion in time (pulse): its Tag is free again
    output logic                     app_cpl_tmo,
    output logic [13:0]              app_cpl_tmo_tag,
    // interrupt sources of the application (levels): INTx, MSI or MSI-X, as software enables
    input  logic [NUM_IRQ-1:0]       app_irq,
    // power management: a wake-up event of the application (pulse); the Function is in D3Hot
    input  logic                     app_pme,
    output logic                     pm_d3,
    // L0p: ask for another Link width (pulse; 0-4: x1-x16), refuse to get narrower. link_width is the present width
    input  logic                     app_l0p_req,
    input  logic [2:0]               app_l0p_wl,
    input  logic                     app_l0p_prio,
    input  logic                     app_l0p_nak,
    output logic                     app_l0p_done,   // pulse: a request of the application or of software is over ...
    output logic                     app_l0p_ok,     // ... with this width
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
    output logic                     cfg_ext_tag_en, // 8-bit Tags (else 5 bits), 10-bit, 14-bit
    output logic                     cfg_tag10_en,
    output logic                     cfg_tag14_en,
    output logic                     cfg_ro_en,      // Relaxed Ordering, No Snoop allowed in requests
    output logic                     cfg_ns_en,
    output logic                     cfg_rcb128,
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
    output logic                     ev_err_msg,     // an error message was handed to the transmitter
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
  logic ev_replay_tmo, ev_rx_err;
  // power management
  logic pm_block, pm_dllp_ov, pm_dllp_take, pm_wake, retry_empty, rx_dllp_valid;
  logic [31:0] pm_dllp;
  logic [1:0] pm_low, flit_phase;
  // for the configuration space
  logic eq_byp_dis, eq_noeq_dis, ext_synch;
  link_sts_t link_sts;
  logic [1:0] eq_request;
  flit_chk_t flit_chk;
  flitlog_ctl_t flog_ctl;
  flitlog_sts_t flog_sts;
  logic [NUM_LANES-1:0] lane_on, lanes_cfg;
  // L0p
  logic l0p_en, width_dis, l0p_busy, l0p_capable, l0p_sw, l0p_req_q, l0p_prio_q;
  logic [2:0] l0p_sw_wl, l0p_wl_q;
  logic [4*NUM_LANES-1:0] lane_logical;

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
      .pm_block            (pm_block),
      .pm_dllp_ov          (pm_dllp_ov),
      .pm_dllp             (pm_dllp),
      .pm_dllp_take        (pm_dllp_take),
      .pm_low              (pm_low),
      .pm_wake             (pm_wake),
      .retry_empty         (retry_empty),
      .l0p_en              (l0p_en),
      .l0p_nak_dn          (app_l0p_nak),
      .l0p_req             (l0p_req_q),
      .l0p_req_wl          (l0p_wl_q),
      .l0p_req_prio        (l0p_prio_q),
      .l0p_ack             (app_l0p_done),
      .l0p_ok              (app_l0p_ok),
      .l0p_busy            (l0p_busy),
      .l0p_capable         (l0p_capable),
      .lanes_active        (lane_on),
      .rx_dllp_valid       (rx_dllp_valid),
      .ltssm_state         (ltssm_state),
      .link_up             (link_up),
      .hot_reset           (hot_reset),
      .link_width          (link_width),
      .flit_mode           (flit_mode),
      .lanes_configured    (lanes_cfg),
      .lane_logical        (lane_logical),
      .rx_inverted         (),
      .dl_state            (dl_state),
      .dl_up               (dl_up),
      .flit_phase          (flit_phase),
      .remote_feature_valid(),
      .remote_feature      (),
      .remote_fc           (remote_fc),
      .ev_replay           (ev_replay),
      .ev_timeout          (ev_replay_tmo),
      .ev_nak_tx           (),
      .ev_sel_nak          (),
      .ev_sel_replay       (),
      .ev_rx_invalid       (ev_rx_invalid),
      .ev_protocol_err     (ev_protocol_err),
      .ev_rollover         (ev_rollover),
      .ev_seq_tmo          (ev_seq_tmo),
      .ev_flit_cut         (),
      .ev_rx_err           (ev_rx_err),
      .ext_synch           (ext_synch),
      .eq_byp_dis          (eq_byp_dis),
      .eq_noeq_dis         (eq_noeq_dis),
      .link_sts            (link_sts),
      .eq_request          (eq_request),
      .flit_chk            (flit_chk)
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

  // ------------------------------------------------------------------ Flit Logging (sticky: reset by rst_n only)
  p6_flit_log #(
      .NL(NUM_LANES)
  ) u_flog (
      .clk           (pclk),
      .por_n         (rst_n),
      .chk_i         (flit_chk),
      .frame_err_i   (ev_rx_err),
      .rate_i        (rate),
      .width_i       (link_width),
      .lane_on_i     (lane_on),
      .lane_logical_i(lane_logical),
      .ctl_i         (flog_ctl),
      .sts_o         (flog_sts)
  );

  // ------------------------------------------------------------------ configuration space
  logic [15:0] own_id;
  logic mse, bme;
  localparam logic [2:0] MPS_SUPPORTED = 3'd2;          // 512 bytes: also the limit of the receiver
  logic [2:0] mps, mrrs;
  logic [63:0] bar0_base;
  logic [31:0] bar2_base, bar4_base, msi_pend;
  p6_intr_pkg::intr_regs_t intr_regs;
  logic cfg_valid, cfg_wr, cfg_ack;
  logic [9:0] cfg_reg;
  logic [3:0] cfg_be;
  logic [31:0] cfg_wdata, cfg_rdata;
  logic [15:0] cfg_dest;
  logic [8:0] cfg_seg;
  logic [8:0] own_seg;     // {captured, Segment}
  logic rd_pending, cto_dis, aspm_l1, pme_en, pme_sts;
  err_regs_t err_regs;
  err_set_t  err_set;
  tlp_err_t  tlp_err;
  logic tlp_err_valid, poison_rx, poison_cpl, cpl_ur, cpl_ca, spl_valid;
  logic [9:0] spl;

  /* verilator lint_off PINCONNECTEMPTY */
  p6_cfg #(
      .VENDOR_ID (VENDOR_ID),
      .DEVICE_ID (DEVICE_ID),
      .SUBSYS_VID(SUBSYS_VID),
      .SUBSYS_ID (SUBSYS_ID),
      .REVISION_ID(REVISION_ID),
      .CLASS_CODE(CLASS_CODE),
      .BAR0_BITS (BAR0_BITS),
      .BAR2_BITS (BAR2_BITS),
      .MAX_WIDTH (NUM_LANES),
      .NUM_IRQ   (NUM_IRQ),
      .EQ_CTRL   (EQ_CTRL),
      .MPS_SUPPORTED(MPS_SUPPORTED)
  ) u_cfg (
      .clk          (pclk),
      .rst_n        (tl_rst_n),  // DL_Down / Hot Reset reset the registers (§2.9.1)
      .por_n        (rst_n),     // ... except the sticky ones (§7.4)
      .req_valid_i  (cfg_valid),
      .req_wr_i     (cfg_wr),
      .req_reg_i    (cfg_reg),
      .req_be_i     (cfg_be),
      .req_wdata_i  (cfg_wdata),
      .req_dest_i   (cfg_dest),
      .req_seg_i    (cfg_seg),
      .ack_o        (cfg_ack),
      .rdata_o      (cfg_rdata),
      .link_speed_i (4'(rate + 4'd1)),  // PIPE Rate code 0, 4, 5 -> 1, 5, 6 (2.5, 32, 64 GT/s)
      .link_width_i (6'(link_width)),
      .flit_mode_i  (flit_mode),
      .dl_up_i      (dl_up),
      .link_sts_i   (link_sts),
      .eq_request_i (eq_request),
      .flog_i       (flog_sts),
      .flog_o       (flog_ctl),
      .eq_byp_dis_o (eq_byp_dis),
      .eq_noeq_dis_o(eq_noeq_dis),
      .d3_o         (pm_d3),
      .ext_synch_o  (ext_synch),
      .l0p_en_o     (l0p_en),
      .width_dis_o  (width_dis),
      .l0p_req_o    (l0p_sw),
      .l0p_wl_o     (l0p_sw_wl),
      .remote_l0p_i (l0p_capable),
      .aspm_l1_o    (aspm_l1),
      .pme_en_o     (pme_en),
      .pme_sts_o    (pme_sts),
      .pme_set_i    (app_pme),
      .tx_pending_i (rd_pending),
      .err_regs_o   (err_regs),
      .err_set_i    (err_set),
      .poison_rx_i  (poison_rx),
      .poison_cpl_i (poison_cpl),
      .cpl_ur_i     (cpl_ur),
      .cpl_ca_i     (cpl_ca),
      .spl_valid_i  (spl_valid),
      .spl_i        (spl),
      .own_id_o     (own_id),
      .own_seg_o    (own_seg),
      .mse_o        (mse),
      .bme_o        (bme),
      .mps_o        (mps),
      .mrrs_o       (mrrs),
      .bar0_base_o  (bar0_base),
      .bar2_base_o  (bar2_base),
      .bar4_base_o  (bar4_base),
      .intr_regs_o  (intr_regs),
      .msi_pend_i   (msi_pend),
      .intx_status_i(|app_irq || flog_sts.cnt_int),
      .cto_dis_o    (cto_dis),
      .ext_tag_en_o (cfg_ext_tag_en),
      .tag10_en_o   (cfg_tag10_en),
      .tag14_en_o   (cfg_tag14_en),
      .ro_en_o      (cfg_ro_en),
      .ns_en_o      (cfg_ns_en),
      .rcb128_o     (cfg_rcb128)
  );
  /* verilator lint_on PINCONNECTEMPTY */

  // ------------------------------------------------------------------ errors
  logic msg_valid, msg_ready;
  logic [7:0] msg_code;
  tl_hdr_t cp_hdr, irq_hdr;
  logic [31:0] irq_data;
  logic irq_valid, irq_ready, cp_ready;
  p6_err u_err (
      .clk         (pclk),
      .rst_n       (tl_rst_n),
      .rx_err_i    (ev_rx_err),
      .rollover_i  (ev_rollover),
      .replay_tmo_i(ev_replay_tmo),
      .dl_proto_i  (ev_protocol_err),
      .fc_proto_i  (ev_fc_err),
      .overflow_i  (ev_rx_overflow),
      .cpl_tmo_i   (app_cpl_tmo),
      .tlp_valid_i (tlp_err_valid),
      .tlp_err_i   (tlp_err),
      .regs_i      (err_regs),
      .set_o       (err_set),
      .msg_valid_o (msg_valid),
      .msg_ready_i (msg_ready),
      .msg_code_o  (msg_code)
  );
  // error messages: Msg, routed to the Root Complex, TC0 (§2.2.8.3)
  always_comb begin
    cp_hdr = '0;
    cp_hdr.kind = K_MSG;
    cp_hdr.tlp_type = TLP_MSG_RC;
    cp_hdr.tag = 14'(msg_code);
  end
  assign ev_err_msg = msg_valid && msg_ready;

  // ------------------------------------------------------------------ interrupts
  logic reg_valid, reg_wr;
  logic [11:0] reg_addr;
  logic [1:0]  reg_dw;
  logic [7:0]  reg_be;
  logic [63:0] reg_wdata, reg_rdata;
  p6_intr #(
      .NV(NUM_IRQ)
  ) u_intr (
      .clk        (pclk),
      .rst_n      (tl_rst_n),
      .irq_i      (app_irq),
      .core_irq_i (flog_sts.cnt_int),
      .regs_i     (intr_regs),
      .msi_pend_o (msi_pend),
      .reg_valid_i(reg_valid),
      .reg_wr_i   (reg_wr),
      .reg_addr_i (reg_addr),
      .reg_dw_i   (reg_dw),
      .reg_be_i   (reg_be),
      .reg_wdata_i(reg_wdata),
      .reg_rdata_o(reg_rdata),
      .tx_valid_o (irq_valid),
      .tx_ready_i (irq_ready),
      .tx_hdr_o   (irq_hdr),
      .tx_data_o  (irq_data)
  );
  // ------------------------------------------------------------------ Device Readiness Status (§6.22.1)
  // The Function is ready as soon as the Link is up. The DRS Message goes first after every DL_Up; Configuration
  // Requests wait until it is queued, so none is answered before it (§2.3.1)
  logic drs_q;
  tl_hdr_t drs_hdr;
  always_ff @(posedge pclk or negedge tl_rst_n) begin
    if (!tl_rst_n) drs_q <= 1'b0;
    else if (dl_up && cp_ready) drs_q <= 1'b1;
  end
  always_comb begin
    drs_hdr = '0;
    drs_hdr.kind = K_MSG;
    drs_hdr.tlp_type = TLP_MSG_LOCAL;
    drs_hdr.tag = 14'h7F;                                 // Vendor_Defined Type 1
    drs_hdr.addr = {32'h0000_0001, 32'h0800_0000};        // Vendor ID 0001h, Subtype 08h (Figure 2-52)
  end

  logic ic_valid, ic_ready;
  tl_hdr_t ic_hdr;
  logic [63:0] ic_data;

  // ------------------------------------------------------------------ power management
  // In D3Hot the Function sends no Requests of its own but PM_PME and error messages (§5.3.1.4.1)
  logic pm_msg_valid, pm_msg_ready, pm_msg_ack, pm_nak, turn_off, tx_pending, max_ok, app_go, irq_go;
  tl_hdr_t pm_hdr;
  assign app_go = !pm_d3 || !app_tx_sop;
  assign irq_go = irq_valid && !pm_d3;
  p6_pm #(
      .FAST_SIM(FAST_SIM)
  ) u_pm (
      .clk            (pclk),
      .rst_n          (tl_rst_n),
      .rate_i         (rate),
      .in_l0_i        (ltssm_state == ST_L0),
      .in_low_i       (ltssm_state inside {ST_L1, ST_L2}),
      .normal_i       (flit_phase == 2'd2 && dl_state == 3'd4),
      .tl_pend_i      (tx_pending || ic_valid || !drs_q || msg_valid || irq_go || (app_tx_valid && app_go)),
      .retry_empty_i  (retry_empty),
      .busy_i         (l0p_busy || l0p_req_q),
      .credits_ok_i   (max_ok),
      .rx_dllp_valid_i(rx_dllp_valid),
      .rx_dllp_i      (rx_ofc[31:24]),
      .dllp_take_i    (pm_dllp_take),
      .block_o        (pm_block),
      .dllp_ov_o      (pm_dllp_ov),
      .dllp_o         (pm_dllp),
      .low_o          (pm_low),
      .wake_o         (pm_wake),
      .aspm_l1_i      (aspm_l1),
      .d3_i           (pm_d3),
      .pme_en_i       (pme_en),
      .pme_sts_i      (pme_sts),
      .nak_i          (pm_nak),
      .turn_off_i     (turn_off),
      .msg_valid_o    (pm_msg_valid),
      .msg_ready_i    (pm_msg_ready),
      .msg_ack_o      (pm_msg_ack)
  );
  // PM_PME: to the Root Complex. PME_TO_Ack: gathered and routed to the Root Complex (Table 2-23)
  always_comb begin
    pm_hdr = '0;
    pm_hdr.kind = K_MSG;
    pm_hdr.tlp_type = pm_msg_ack ? TLP_MSG_GATHER : TLP_MSG_RC;
    pm_hdr.tag = pm_msg_ack ? 14'h1B : 14'h18;
  end

  // order of the core's Posted TLPs: DRS, error messages, power management, interrupts
  assign msg_ready = cp_ready && drs_q;
  assign pm_msg_ready = cp_ready && drs_q && !msg_valid;
  assign irq_ready = cp_ready && drs_q && !msg_valid && !pm_msg_valid && !pm_d3;

  // ------------------------------------------------------------------ L0p: one request at a time (§4.2.6.7)
  // Hardware Autonomous Width Disable: nothing narrower, and back to the configured width
  logic [2:0] cfg_wl, cur_wl;
  always_comb begin
    cfg_wl = '0;
    cur_wl = '0;
    for (int w = 0; w < 5; w++) begin
      if ($countones(lanes_cfg) == (1 << w)) cfg_wl = 3'(w);
      if (32'(link_width) == (1 << w)) cur_wl = 3'(w);
    end
  end
  always_ff @(posedge pclk or negedge tl_rst_n) begin
    if (!tl_rst_n) begin
      l0p_req_q  <= 1'b0;
      l0p_wl_q   <= '0;
      l0p_prio_q <= 1'b0;
    end else if (app_l0p_done) l0p_req_q <= 1'b0;
    else if (!l0p_req_q) begin
      if (l0p_sw && l0p_en && !(width_dis && l0p_sw_wl < cur_wl)) begin
        l0p_req_q  <= 1'b1;
        l0p_wl_q   <= l0p_sw_wl;
        l0p_prio_q <= 1'b0;
      end else if (app_l0p_req && !(width_dis && app_l0p_wl < cur_wl)) begin
        l0p_req_q  <= 1'b1;
        l0p_wl_q   <= app_l0p_wl;
        l0p_prio_q <= app_l0p_prio;
      end else if (width_dis && l0p_en && cur_wl < cfg_wl && ltssm_state == ST_L0 && !l0p_busy && !pm_block) begin
        l0p_req_q  <= 1'b1;
        l0p_wl_q   <= cfg_wl;
        l0p_prio_q <= 1'b0;
      end
    end
  end

  // ------------------------------------------------------------------ transmit
  dllp_fc_t [2:0] init_shared;
  assign init_shared[0] = remote_fc[32*3+:32];
  assign init_shared[1] = remote_fc[32*4+:32];
  assign init_shared[2] = remote_fc[32*5+:32];

  logic tx_app_ready;
  assign app_tx_ready = tx_app_ready && app_go;

  // memory reads of the application, until they are completed or time out
  logic rd_free, rd_take, rd_sent, cpl_chk, cpl_ok;
  logic [13:0] rd_sent_tag;
  tl_hdr_t cpl_hdr;
  p6_tl_cpl_track #(
      .FAST_SIM(FAST_SIM)
  ) u_track (
      .clk        (pclk),
      .rst_n      (tl_rst_n),
      .rate_i     (rate),
      .disable_i  (cto_dis),
      .req_i      (app_tx_hdr),
      .req_free_o (rd_free),
      .req_take_i (rd_take),
      .sent_i     (rd_sent),
      .sent_tag_i (rd_sent_tag),
      .cpl_valid_i(cpl_chk),
      .cpl_i      (cpl_hdr),
      .own_id_i   (own_id),
      .cpl_ok_o   (cpl_ok),
      .pending_o  (rd_pending),
      .tmo_o      (app_cpl_tmo),
      .tmo_tag_o  (app_cpl_tmo_tag)
  );

  /* verilator lint_off PINCONNECTEMPTY */
  p6_tl_tx u_tx (
      .clk           (pclk),
      .rst_n         (tl_rst_n),
      .dl_up_i       (dl_up),
      .own_id_i      (own_id),
      .own_seg_i     (own_seg),
      .bme_i         (bme),
      .app_valid_i   (app_tx_valid && app_go),
      .app_ready_o   (tx_app_ready),
      .app_sop_i     (app_tx_sop),
      .app_eop_i     (app_tx_eop),
      .app_hdr_i     (app_tx_hdr),
      .app_data_i    (app_tx_data),
      .rd_free_i     (rd_free),
      .rd_take_o     (rd_take),
      .rd_sent_o     (rd_sent),
      .rd_sent_tag_o (rd_sent_tag),
      .ic_valid_i    (ic_valid),
      .ic_ready_o    (ic_ready),
      .ic_hdr_i      (ic_hdr),
      .ic_data_i     (ic_data),
      .cp_valid_i    (!drs_q || msg_valid || pm_msg_valid || irq_go),
      .cp_ready_o    (cp_ready),
      .cp_hdr_i      (!drs_q ? drs_hdr : msg_valid ? cp_hdr : pm_msg_valid ? pm_hdr : irq_hdr),
      .cp_data_i     ((!drs_q || msg_valid || pm_msg_valid) ? 32'd0 : irq_data),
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
      .pending_o     (tx_pending),
      .max_ok_o      (max_ok),
      .mps_i         (mps),
      .sent_o        (tx_tlp_count)
  );
  /* verilator lint_on PINCONNECTEMPTY */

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
      .mps_i         (MPS_SUPPORTED),        // Rx_MPS_Fixed: not the Max_Payload_Size field (§2.2.2)
      .bar0_base_i   (bar0_base),
      .bar2_base_i   (bar2_base),
      .bar4_base_i   (bar4_base),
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
      .cfg_seg_o     (cfg_seg),
      .d3_i          (pm_d3),
      .pm_nak_o      (pm_nak),
      .turn_off_o    (turn_off),
      .cfg_go_i      (drs_q),
      .cfg_ack_i     (cfg_ack),
      .cfg_rdata_i   (cfg_rdata),
      .reg_valid_o   (reg_valid),
      .reg_wr_o      (reg_wr),
      .reg_addr_o    (reg_addr),
      .reg_dw_o      (reg_dw),
      .reg_be_o      (reg_be),
      .reg_wdata_o   (reg_wdata),
      .reg_rdata_i   (reg_rdata),
      .ic_valid_o    (ic_valid),
      .ic_ready_i    (ic_ready),
      .ic_hdr_o      (ic_hdr),
      .ic_data_o     (ic_data),
      .alloc_h_o     (alloc_h),
      .alloc_d_o     (alloc_d),
      .fi2_o         (),
      .cpl_chk_o     (cpl_chk),
      .cpl_hdr_o     (cpl_hdr),
      .cpl_ok_i      (cpl_ok),
      .err_valid_o   (tlp_err_valid),
      .err_o         (tlp_err),
      .poison_rx_o   (poison_rx),
      .poison_cpl_o  (poison_cpl),
      .cpl_ur_o      (cpl_ur),
      .cpl_ca_o      (cpl_ca),
      .spl_valid_o   (spl_valid),
      .spl_o         (spl),
      .ev_malformed_o(ev_malformed),
      .ev_ur_o       (ev_ur),
      .ev_msg_o      (ev_msg),
      .ev_overflow_o (ev_rx_overflow),
      .ev_prefix_o   (ev_prefix)
  );
  /* verilator lint_on PINCONNECTEMPTY */

  // dedicated InitFC values (Zero, per Table 3-2 row 4) are not used: only shared credits are
  logic unused;
  assign unused = ^remote_fc[95:0];

  assign cfg_own_id = own_id;
  assign cfg_mse = mse;
  assign cfg_bme = bme;
  assign cfg_mps = mps;
  assign cfg_mrrs = mrrs;

endmodule
