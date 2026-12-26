// Two p6_flit_link back to back (dv/formal/p6_flit_pair.sby). Side A sends TLPs, side B only NOP Flits with Acks and Naks.
// The channel may damage any flit in either direction; a damaged flit is always seen (CRC and FEC are models here: the real
// ones are compared with the reference code by make formal-ref). TLP number n carries n. Checked: B gets 0, 1, 2, ... :
// nothing doubled, out of order or changed. Bounded: from reset, both sides start in the IDLE Flit Handshake.
module p6_flit_crc (
    input  logic [8*242-1:0] data_i,
    output logic [     63:0] crc_o
);
  assign crc_o = '0;
  logic unused;
  assign unused = ^data_i;
endmodule
module p6_fec_enc (
    input  logic [8*250-1:0] data_i,
    output logic [     47:0] ecc_o
);
  assign ecc_o = '0;
  logic unused;
  assign unused = ^data_i;
endmodule
module p6_fec_dec (
    input  logic [8*256-1:0] flit_i,
    output logic [8*250-1:0] data_o,
    output logic [      2:0] no_err_o,
    output logic [      2:0] single_err_o,
    output logic [      2:0] unc_err_o,
    output logic [  3*7-1:0] err_idx_o,
    output logic [  3*8-1:0] synd_check_o,
    output logic [  3*8-1:0] synd_parity_o
);
  assign data_o = flit_i[8*250-1:0];
  assign unc_err_o = {3{flit_i[8*250]}};      // set by the channel below
  assign no_err_o = '0;
  assign single_err_o = '0;
  assign err_idx_o = '0;
  assign synd_check_o = '0;
  assign synd_parity_o = '0;
endmodule

module p6_flit_pair #(
    parameter int unsigned DEPTH = 4,
    parameter int unsigned RTO   = 8       // replay timeout in flits; shorter than an Ack round trip: more replays
) (
    input logic clk,
    input logic rst_n,
    input logic tlp_i,      // A has a TLP
    input logic bad_ab_i,   // the flit from A to B is damaged
    input logic bad_ba_i,
    input logic rec_i,      // both sides go to Recovery: no flits for some clocks, then the handshake starts again
    input logic extra_i     // with it B gets one more invalid flit that was never sent (FV-11: a flit cut by a TS1)
);
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb assume (rst_n == f_past);

  logic [1:0][2047:0] tx, rx_q;
  logic [1:0] rxv_q, take, ready, rxv, nak, replay, perr;
  logic [1:0][8*236-1:0] rx_tlp;
  logic [3:0] n_tx, n_rx;
  logic [2:0] rec_q;                        // clocks to the handshake
  logic [2:0] idl_q;                        // IDLE Flits still to send before L0 (Configuration.Idle, Recovery.Idle)
  logic hs_i, stop, n_ex;
  assign stop = rec_i || rec_q != '0;
  assign hs_i = rec_q == 3'd1;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rxv_q <= '0;
      rx_q  <= '0;
      rec_q <= '0;
      idl_q <= 3'd4;
      n_ex  <= 1'b0;
      n_tx  <= '0;
      n_rx  <= '0;
    end else begin
      if (hs_i) idl_q <= 3'd4;
      else if (take[0] && idl_q != '0) idl_q <= idl_q - 3'd1;
      if (rec_q != '0) rec_q <= rec_q - 3'd1;
      else if (rec_i) rec_q <= 3'd5;
      rxv_q <= take;
      rx_q[1] <= {tx[0][2047:2001], bad_ab_i, tx[0][1999:0]};
      if (rec_q == 3'd5 && extra_i) begin
        rxv_q[1] <= 1'b1;
        rx_q[1]  <= {47'd0, 1'b1, 2000'd0};
        n_ex     <= 1'b1;
      end
      rx_q[0] <= {tx[1][2047:2001], bad_ba_i, tx[1][1999:0]};
      if (ready[0]) n_tx <= n_tx + 4'd1;
      if (rxv[1]) n_rx <= n_rx + 4'd1;
    end
  end
  assign take = {2{!stop}};
  for (genvar s = 0; s < 2; s++) begin : g_side
    /* verilator lint_off PINCONNECTEMPTY */
    p6_flit_link #(
        .DEPTH         (DEPTH),
        .REPLAY_TIMEOUT(RTO),
        .NAK_IGNORE    (2),
        .RX_DEPTH      (4)
    ) u_link (
        .clk              (clk),
        .rst_n            (rst_n),
        .rate_i           (4'd5),
        .link_up_i        (1'b1),
        .in_l0_i          (idl_q == '0),
        .idle_hs_i        (hs_i),
        .idle_tail_i      ('0),
        .tx_take_i        (take[s]),
        .tx_flit_o        (tx[s]),
        .rx_flit_valid_i  (rxv_q[s]),
        .rx_flit_i        (rx_q[s]),
        .tx_tlp_valid_i   (s == 0 && tlp_i),
        .tx_tlp_i         ({1884'd0, n_tx}),
        .tx_tlp_ready_o   (ready[s]),
        .rx_tlp_valid_o   (rxv[s]),
        .rx_tlp_ready_i   (1'b1),
        .rx_tlp_o         (rx_tlp[s]),
        .dllp_i           ('0),
        .dllp_take_o      (),
        .dl_active_i      (s == 0),
        .rx_dllp_valid_o  (),
        .rx_dllp_o        (),
        .rx_ofc_valid_o   (),
        .rx_fi2_o         (),
        .retry_empty_o    (),
        .phase_o          (),
        .ev_replay_o      (replay[s]),
        .ev_timeout_o     (),
        .ev_nak_tx_o      (nak[s]),
        .ev_sel_nak_o     (),
        .ev_sel_replay_o  (),
        .ev_rx_invalid_o  (),
        .chk_o            (),
        .ev_protocol_err_o(perr[s]),
        .rollover_o       (),
        .seq_tmo_o        ()
    );
    /* verilator lint_on PINCONNECTEMPTY */
  end

  always_comb begin
    if (rst_n && rxv[1]) assert (rx_tlp[1][3:0] == n_rx && n_rx != n_tx);
    if (rst_n) assert (!rxv[0]);
`ifdef CLEAN
    // no flit is damaged: the flit that was never sent causes no Nak, no replay and no error, before or after the Recovery
    if (rst_n) assert (nak == '0 && replay == '0 && perr == '0);
`endif
  end
  logic f_bad;                              // a flit was damaged after A had sent a TLP
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) f_bad <= 1'b0;
    else if (n_tx != '0 && take[0] && bad_ab_i) f_bad <= 1'b1;
  always_ff @(posedge clk) begin
    cover (rst_n && f_bad && n_rx == 4'd3);
    cover (rst_n && n_ex && rec_q == '0 && n_rx >= 4'd3 && n_tx == n_rx);     // all delivered after a Recovery with it
  end
endmodule
