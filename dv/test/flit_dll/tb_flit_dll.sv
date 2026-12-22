// Block test top: flit layer (p6_flit_link) + Data Link Layer (p6_dll) without the MAC, so flits
// are exchanged directly with the VIP FlitLink (dv/test/flit_dll/test_flit_dll.py).
module tb_flit_dll
  import p6_fields_pkg::*;
#(
    parameter int unsigned DEPTH          = 16,
    parameter int unsigned RX_DEPTH       = 16,
    parameter int unsigned REPLAY_TIMEOUT = 1500
) (
    input  logic             clk,
    input  logic             rst_n,
    input  logic [3:0]       rate,             // PIPE Rate code
    input  logic             link_up,
    input  logic             in_l0,
    input  logic             idle_hs,          // LTSSM enters Configuration.Idle / Recovery.Idle
    input  logic             tx_take,
    output logic [8*256-1:0] tx_flit,
    input  logic             rx_flit_valid,
    input  logic [8*256-1:0] rx_flit,
    input  logic             tx_tlp_valid,
    input  logic [8*236-1:0] tx_tlp,
    output logic             tx_tlp_ready,
    output logic             rx_tlp_valid,
    input  logic             rx_tlp_ready,
    output logic [8*236-1:0] rx_tlp,
    output logic [2:0]       dl_state,
    output logic [1:0]       flit_phase,
    output logic [6*32-1:0]  remote_fc,
    output logic             ev_replay,
    output logic             ev_timeout,
    output logic             ev_nak_tx,
    output logic             ev_sel_nak,
    output logic             ev_sel_replay,
    output logic             ev_rx_invalid,
    output logic             ev_protocol_err,
    output logic             ev_rollover,
    output logic             ev_seq_tmo
);

  logic [8*14-1:0] idle_tail;
  p6_idle_flit u_idle (.tail_o(idle_tail));

  logic [31:0] dllp, rx_dllp;
  logic dllp_take, rx_dllp_valid, rx_fi2, dl_active;
  dllp_fc_t [5:0] rfc;

  /* verilator lint_off PINCONNECTEMPTY */
  p6_flit_link #(
      .DEPTH         (DEPTH),
      .RX_DEPTH      (RX_DEPTH),
      .REPLAY_TIMEOUT(REPLAY_TIMEOUT)
  ) u_flit (
      .clk              (clk),
      .rst_n            (rst_n),
      .rate_i           (rate),
      .link_up_i        (link_up),
      .in_l0_i          (in_l0),
      .idle_hs_i        (idle_hs),
      .idle_tail_i      (idle_tail),
      .tx_take_i        (tx_take),
      .tx_flit_o        (tx_flit),
      .rx_flit_valid_i  (rx_flit_valid),
      .rx_flit_i        (rx_flit),
      .tx_tlp_valid_i   (tx_tlp_valid),
      .tx_tlp_i         (tx_tlp),
      .tx_tlp_ready_o   (tx_tlp_ready),
      .rx_tlp_valid_o   (rx_tlp_valid),
      .rx_tlp_ready_i   (rx_tlp_ready),
      .rx_tlp_o         (rx_tlp),
      .dllp_i           (dllp),
      .dllp_take_o      (dllp_take),
      .dl_active_i      (dl_active),
      .rx_dllp_valid_o  (rx_dllp_valid),
      .rx_dllp_o        (rx_dllp),
      .rx_ofc_valid_o   (),
      .rx_fi2_o         (rx_fi2),
      .phase_o          (flit_phase),
      .ev_replay_o      (ev_replay),
      .ev_timeout_o     (ev_timeout),
      .ev_nak_tx_o      (ev_nak_tx),
      .ev_sel_nak_o     (ev_sel_nak),
      .ev_sel_replay_o  (ev_sel_replay),
      .ev_rx_invalid_o  (ev_rx_invalid),
      .ev_protocol_err_o(ev_protocol_err),
      .rollover_o       (ev_rollover),
      .seq_tmo_o        (ev_seq_tmo)
  );

  p6_dll u_dll (
      .clk                   (clk),
      .rst_n                 (rst_n),
      .link_up_i             (link_up),
      .dllp_o                (dllp),
      .dllp_take_i           (dllp_take),
      .rx_dllp_valid_i       (rx_dllp_valid),
      .rx_dllp_i             (rx_dllp),
      .rx_fi2_i              (rx_fi2),
      .fc_alloc_h_i          ({8'd32, 8'd32, 8'd32}),
      .fc_alloc_d_i          ({12'd256, 12'd4, 12'd256}),
      .rx_upd_valid_o        (),
      .rx_upd_o              (),
      .dl_state_o            (dl_state),
      .dl_up_o               (),
      .dl_active_o           (dl_active),
      .remote_feature_valid_o(),
      .remote_feature_o      (),
      .remote_fc_o           (rfc)
  );
  /* verilator lint_on PINCONNECTEMPTY */
  assign remote_fc = rfc;

endmodule
