// The PIPE handshakes of both ends together: the MAC side of the controller (p6_pipe_ctrl) with the PHY side
// (p6_phy_ctrl) and the message bus end of one Lane (p6_phy_pipe_regs). PCLK comes from the test (dv/vip/pipe/pclk.py).
module tb_phy_ctrl #(
    parameter int unsigned NL = 4
) (
    input logic pclk,
    input logic rst_n,

    // MAC side
    input  logic            want_p0_i,
    input  logic            tx_idle_i,
    input  logic [3:0]      want_rate_i,
    input  logic            bus_idle_i,
    input  logic            cfg_ok_i,
    input  logic            det_req_i,
    output logic            ready_o,
    output logic            cfg_req_o,
    output logic            rate_ok_o,
    output logic            pwr_ok_o,
    output logic            det_done_o,
    output logic [NL-1:0]   det_mask_o,
    output logic [4:0]      pclk_sel,
    input  logic [4:0]      pclk_cur,

    // PIPE, for the checks of the test
    output logic            pipe_reset_n,
    output logic [3:0]      power_down,
    output logic            tx_detect_rx,
    output logic [3:0]      rate,
    output logic            rx_standby,
    output logic            pclk_change_ok,
    output logic            pclk_change_ack,
    output logic            phy_status,
    output logic [NL*3-1:0] rx_status,
    input  logic [7:0]      m2p_i,
    output logic [7:0]      p2m_o,

    // PHY side
    output logic [3:0]      rate_o,
    output logic            p0_o,
    output logic            dp_rst_n_o,
    output logic            new_rate_o,
    output logic            cal_go_o,
    input  logic            cal_done_i,
    input  logic            pll_lock_i,
    output logic            rxdet_go_o,
    input  logic            rxdet_done_i,
    input  logic [NL-1:0]   rxdet_i,
    output logic [NL-1:0]   abort_o,
    output logic            err_o,
    output logic            bus_err_o
);

  logic [4:0] pclk_rate;
  logic limits_go, bus_busy;
  logic [NL-1:0] stby_status;

  p6_pipe_ctrl #(
      .NL(NL)
  ) u_mac (
      .clk              (pclk),
      .rst_n            (rst_n),
      .pipe_reset_n_o   (pipe_reset_n),
      .power_down_o     (power_down),
      .tx_detect_rx_o   (tx_detect_rx),
      .rate_o           (rate),
      .pclk_rate_o      (pclk_rate),
      .rx_standby_o     (rx_standby),
      .pclk_change_ok_i (pclk_change_ok),
      .pclk_change_ack_o(pclk_change_ack),
      .pclk_sel_o       (pclk_sel),
      .pclk_cur_i       (pclk_cur),
      .phy_status_i     (phy_status),
      .rx_status_i      (rx_status),
      .ready_o          (ready_o),
      .want_p0_i        (want_p0_i),
      .tx_idle_i        (tx_idle_i),
      .want_rate_i      (want_rate_i),
      .bus_idle_i       (bus_idle_i),
      .cfg_req_o        (cfg_req_o),
      .cfg_ok_i         (cfg_ok_i),
      .rate_ok_o        (rate_ok_o),
      .pwr_ok_o         (pwr_ok_o),
      .det_req_i        (det_req_i),
      .det_done_o       (det_done_o),
      .det_mask_o       (det_mask_o)
  );

  p6_phy_ctrl #(
      .NL(NL)
  ) u_phy (
      .clk                (pclk),
      .rst_n              (pipe_reset_n),
      .power_down_i       (power_down),
      .rate_i             (rate),
      .pclk_rate_i        (pclk_rate),
      .tx_detect_rx_i     (tx_detect_rx),
      .rx_standby_i       ({NL{rx_standby}}),
      .pclk_change_ack_i  (pclk_change_ack),
      .phy_status_o       (phy_status),
      .rx_status_o        (rx_status),
      .pclk_change_ok_o   (pclk_change_ok),
      .rx_standby_status_o(stby_status),
      .rate_o             (rate_o),
      .p0_o               (p0_o),
      .dp_rst_n_o         (dp_rst_n_o),
      .new_rate_o         (new_rate_o),
      .limits_go_o        (limits_go),
      .bus_busy_i         (bus_busy),
      .cal_go_o           (cal_go_o),
      .cal_done_i         (cal_done_i),
      .pll_lock_i         (pll_lock_i),
      .rxdet_go_o         (rxdet_go_o),
      .rxdet_done_i       (rxdet_done_i),
      .rxdet_i            (rxdet_i),
      .abort_o            (abort_o),
      .err_o              (err_o)
  );

  /* verilator lint_off PINCONNECTEMPTY */
  p6_phy_pipe_regs u_regs (
      .clk          (pclk),
      .rst_n        (pipe_reset_n),
      .rate_i       (rate_o),
      .new_rate_i   (new_rate_o),
      .limits_go_i  (limits_go),
      .busy_o       (bus_busy),
      .err_o        (bus_err_o),
      .m2p_i        (m2p_i),
      .p2m_o        (p2m_o),
      .cm2_o        (),
      .cm1_o        (),
      .c0_o         (),
      .cp1_o        (),
      .restricted_o (),
      .far_fs_o     (),
      .far_lf_o     (),
      .eval_o       (),
      .eval_start_o (),
      .invalid_o    (),
      .in_progress_o(),
      .abort_i      (abort_o[0]),
      .fom_valid_i  (1'b0),
      .fom_i        (8'd0),
      .train_start_o(),
      .train_done_i (1'b0)
  );
  /* verilator lint_on PINCONNECTEMPTY */

  a_standby : assert property (@(posedge pclk) disable iff (!pipe_reset_n) stby_status == $past({NL{rx_standby}}));

endmodule
