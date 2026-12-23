// p6_err connected to p6_cfg, as in p6_core. Errors come in as pulses, software through the config request port.
module tb_err
  import p6_err_pkg::*;
(
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic                    por_n,
    // software
    input  logic                    req_valid,
    input  logic                    req_wr,
    input  logic [9:0]              req_reg,
    input  logic [3:0]              req_be,
    input  logic [31:0]             req_wdata,
    output logic                    ack,
    output logic [31:0]             rdata,
    // errors: {completion timeout, replay timeout, rollover, receiver, FC protocol, overflow, DL protocol}
    input  logic [6:0]              pulse,
    input  logic                    tlp_valid,
    input  logic [4:0]              tlp_bit,
    input  logic                    tlp_adv,
    input  logic [3:0]              tlp_dw,
    input  logic [32*LOG_DW-1:0]    tlp_hdr,
    input  logic                    poison_rx,
    input  logic                    poison_cpl,
    input  logic                    cpl_ur,
    input  logic                    cpl_ca,
    // messages
    output logic                    msg_valid,
    input  logic                    msg_ready,
    output logic [7:0]              msg_code
);
  err_regs_t regs;
  err_set_t  set;
  tlp_err_t  te;
  assign te = '{err_bit: tlp_bit, advisory: tlp_adv, hdr_dw: tlp_dw, hdr: tlp_hdr};

  p6_err dut (
      .clk         (clk),
      .rst_n       (rst_n),
      .rx_err_i    (pulse[3]),
      .rollover_i  (pulse[4]),
      .replay_tmo_i(pulse[5]),
      .dl_proto_i  (pulse[0]),
      .fc_proto_i  (pulse[2]),
      .overflow_i  (pulse[1]),
      .cpl_tmo_i   (pulse[6]),
      .tlp_valid_i (tlp_valid),
      .tlp_err_i   (te),
      .regs_i      (regs),
      .set_o       (set),
      .msg_valid_o (msg_valid),
      .msg_ready_i (msg_ready),
      .msg_code_o  (msg_code)
  );

  /* verilator lint_off PINCONNECTEMPTY */
  p6_cfg u_cfg (
      .clk         (clk),
      .rst_n       (rst_n),
      .por_n       (por_n),
      .req_valid_i (req_valid),
      .req_wr_i    (req_wr),
      .req_reg_i   (req_reg),
      .req_be_i    (req_be),
      .req_wdata_i (req_wdata),
      .req_dest_i  (16'h0100),
      .ack_o       (ack),
      .rdata_o     (rdata),
      .link_speed_i(4'd6),
      .link_width_i(6'd4),
      .flit_mode_i (1'b1),
      .tx_pending_i(1'b0),
      .pme_set_i   (1'b0),
      .ext_synch_o (),
      .l0p_en_o    (),
      .width_dis_o (),
      .l0p_req_o   (),
      .l0p_wl_o    (),
      .remote_l0p_i(1'b0),
      .pme_sts_o   (),
      .pme_en_o    (),
      .d3_o        (),
      .aspm_l1_o   (),
      .err_regs_o  (regs),
      .err_set_i   (set),
      .poison_rx_i (poison_rx),
      .poison_cpl_i(poison_cpl),
      .cpl_ur_i    (cpl_ur),
      .cpl_ca_i    (cpl_ca),
      .spl_valid_i (1'b0),
      .spl_i       (10'd0),
      .req_seg_i   ('0),
      .dl_up_i     (1'b1),
      .link_sts_i  ('0),
      .eq_request_i('0),
      .flog_i      ('0),
      .flog_o      (),
      .eq_byp_dis_o(),
      .eq_noeq_dis_o(),
      .own_seg_o   (),
      .own_id_o    (),
      .mse_o       (),
      .bme_o       (),
      .mps_o       (),
      .mrrs_o      (),
      .bar0_base_o (),
      .bar2_base_o (),
      .bar4_base_o (),
      .intr_regs_o (),
      .msi_pend_i  ('0),
      .intx_status_i(1'b0),
      .cto_dis_o   (),
      .ext_tag_en_o(),
      .tag10_en_o  (),
      .tag14_en_o  (),
      .ro_en_o     (),
      .ns_en_o     (),
      .rcb128_o    ()
  );
  /* verilator lint_on PINCONNECTEMPTY */
endmodule
