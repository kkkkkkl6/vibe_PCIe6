// PIPE command handshakes on the MAC side (PIPE 7.1 §8.2, §8.3, §8.7; phy_arch.md §7).
//   Reset: Reset# low for RESET_CYCLES with PowerDown = P1, then wait for PhyStatus to drop.
//   Power: the LTSSM asks for P0 or P1; PowerDown changes, done at the next PhyStatus pulse. P0 is left
//          only when every transmitter is in Electrical Idle (the unit in progress and its EIOS are out).
//   Rate (§8.4.1, PCLK as PHY input): want_rate_i differs from Rate and every transmitter is in Electrical
//          Idle: RxStandby (in P0), then Rate and PCLK Rate change together; PclkChangeOk; the clock
//          generator moves PCLK (pclk_sel_o, done when pclk_cur_i is equal); PclkChangeAck; PhyStatus;
//          PclkChangeOk low ends PclkChangeAck; then cfg_req_o: the settings of the new rate are written over
//          the message bus (TxDeemph, PAM4RestrictedLevels, PIPE Table 7-6) before RxStandby ends.
//          A Rate change goes before a PowerDown change. The LTSSM asks for a new Rate only when the receive Lanes are in Electrical Idle, and keeps the
//          transmitters in Electrical Idle until rate_ok_o.
//   Receiver detection: in P1, TxDetectRx high until PhyStatus; RxStatus = 011b means detected.
module p6_pipe_ctrl
  import p6_mac_pkg::*;
#(
    parameter int unsigned NL = 4,
    parameter int unsigned RESET_CYCLES = 16
) (
    input  logic            clk,
    input  logic            rst_n,
    // PIPE
    output logic            pipe_reset_n_o,
    output logic [3:0]      power_down_o,
    output logic            tx_detect_rx_o,
    output logic [3:0]      rate_o,
    output logic [4:0]      pclk_rate_o,
    output logic            rx_standby_o,
    input  logic            pclk_change_ok_i,
    output logic            pclk_change_ack_o,
    // to the PCLK generator (codes of PCLK Rate)
    output logic [4:0]      pclk_sel_o,
    input  logic [4:0]      pclk_cur_i,   // the rate PCLK runs at now
    input  logic            phy_status_i,
    input  logic [NL*3-1:0] rx_status_i,
    // to the LTSSM
    output logic            ready_o,      // PHY out of reset
    input  logic            want_p0_i,    // 1: P0, 0: P1
    input  logic            tx_idle_i,    // TxElecIdle is all 1 on every Lane
    input  logic [3:0]      want_rate_i,  // RATE_2G5, RATE_32G or RATE_64G
    input  logic            bus_idle_i,   // no message bus activity: PCLK may change
    output logic            cfg_req_o,    // level: PHY registers of the new rate can be written
    input  logic            cfg_ok_i,     // they are written
    output logic            rate_ok_o,    // Rate matches want_rate_i and no change is pending
    output logic            pwr_ok_o,     // PowerDown matches want_p0_i and no change is pending
    input  logic            det_req_i,    // pulse: start receiver detection (in P1)
    output logic            det_done_o,   // pulse
    output logic [NL-1:0]   det_mask_o    // lanes with a receiver, valid with det_done_o
);

  typedef enum logic [1:0] {
    S_RESET,
    S_WAIT_PHY,
    S_RUN
  } st_t;

  typedef enum logic [2:0] {
    R_NONE,
    R_STBY,   // RxStandby is out; Rate changes next
    R_OK,     // waiting for PclkChangeOk
    R_SWITCH, // the clock generator moves PCLK
    R_ACK,    // PclkChangeAck; waiting for PhyStatus
    R_END,    // waiting for PclkChangeOk to go low
    R_CFG     // PHY registers of the new rate are written
  } rch_t;

  st_t st_q;
  rch_t rch_q;
  logic [7:0] cnt_q;
  logic is_p0_q, pd_pend_q, det_pend_q, det_active_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      st_q           <= S_RESET;
      rch_q          <= R_NONE;
      rate_o         <= RATE_2G5;
      pclk_rate_o    <= pclk_rate_of(RATE_2G5);
      pclk_sel_o     <= pclk_rate_of(RATE_2G5);
      rx_standby_o   <= 1'b0;
      pclk_change_ack_o <= 1'b0;
      cnt_q          <= '0;
      pipe_reset_n_o <= 1'b0;
      power_down_o   <= PD_P1;
      tx_detect_rx_o <= 1'b0;
      is_p0_q        <= 1'b0;
      pd_pend_q      <= 1'b0;
      det_pend_q     <= 1'b0;
      det_active_q   <= 1'b0;
      det_done_o     <= 1'b0;
      det_mask_o     <= '0;
    end else begin
      det_done_o <= 1'b0;
      if (det_req_i) det_pend_q <= 1'b1;
      case (st_q)
        S_RESET: begin
          cnt_q <= cnt_q + 8'd1;
          if (32'(cnt_q) == RESET_CYCLES) begin  // Reset# low for RESET_CYCLES PCLKs after reset
            pipe_reset_n_o <= 1'b1;
            st_q <= S_WAIT_PHY;
          end
        end
        S_WAIT_PHY: if (!phy_status_i) st_q <= S_RUN;
        default: begin
          if (pd_pend_q) begin
            if (phy_status_i) begin
              pd_pend_q <= 1'b0;
              is_p0_q   <= power_down_o == PD_P0;
            end
          end else if (det_active_q) begin
            if (phy_status_i) begin
              det_active_q   <= 1'b0;
              tx_detect_rx_o <= 1'b0;
              det_done_o     <= 1'b1;
              for (int l = 0; l < int'(NL); l++) det_mask_o[l] <= rx_status_i[3*l+:3] == 3'b011;
            end
          end else if (rch_q != R_NONE) begin
            case (rch_q)
              R_STBY:
              if (want_rate_i == rate_o) begin  // the request was taken back: nothing changed yet
                rx_standby_o <= 1'b0;
                rch_q        <= R_NONE;
              end else if (tx_idle_i && bus_idle_i) begin
                rate_o      <= want_rate_i;
                pclk_rate_o <= pclk_rate_of(want_rate_i);
                rch_q       <= R_OK;
              end
              R_OK:
              if (pclk_change_ok_i) begin
                pclk_sel_o <= pclk_rate_o;
                rch_q      <= R_SWITCH;
              end
              R_SWITCH:
              if (pclk_cur_i == pclk_sel_o) begin
                pclk_change_ack_o <= 1'b1;
                rch_q             <= R_ACK;
              end
              R_ACK: if (phy_status_i) rch_q <= R_END;
              R_END:
              if (!pclk_change_ok_i) begin
                pclk_change_ack_o <= 1'b0;
                rch_q             <= R_CFG;
              end
              default:
              if (cfg_ok_i) begin
                rx_standby_o <= 1'b0;
                rch_q        <= R_NONE;
              end
            endcase
          end else if (want_rate_i != rate_o) begin
            if (tx_idle_i && bus_idle_i) begin
              rx_standby_o <= is_p0_q;  // only used in P0
              rch_q        <= R_STBY;
            end
          end else if (want_p0_i != is_p0_q && (want_p0_i || tx_idle_i)) begin
            power_down_o <= want_p0_i ? PD_P0 : PD_P1;
            pd_pend_q    <= 1'b1;
          end else if (det_pend_q && !is_p0_q) begin
            det_pend_q     <= 1'b0;
            det_active_q   <= 1'b1;
            tx_detect_rx_o <= 1'b1;
          end
        end
      endcase
    end
  end

  assign ready_o  = st_q == S_RUN;
  assign cfg_req_o = rch_q == R_CFG;
  assign rate_ok_o = ready_o && rch_q == R_NONE && rate_o == want_rate_i;
  assign pwr_ok_o = ready_o && rch_q == R_NONE && !pd_pend_q && is_p0_q == want_p0_i;

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_mac_ctrl.sby): the PIPE rules the VIP monitor checks ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);
  logic [3:0] f_pd;
  logic f_pend, f_rst, f_txi, f_stby, f_ok, f_ack, f_phys;
  logic [3:0] f_rate;
  logic [4:0] f_prate, f_sel;
  rch_t f_rch;
  always_comb assume (want_rate_i inside {RATE_2G5, RATE_32G, RATE_64G});
  always_ff @(posedge clk) begin
    f_pd   <= power_down_o;
    f_pend <= pd_pend_q;
    f_rst  <= rst_n;
    f_txi  <= tx_idle_i;
    f_stby  <= rx_standby_o;
    f_ok    <= pclk_change_ok_i;
    f_ack   <= pclk_change_ack_o;
    f_phys  <= phy_status_i;
    f_rate  <= rate_o;
    f_prate <= pclk_rate_o;
    f_sel   <= pclk_sel_o;
    f_rch   <= rch_q;
  end
  always_comb begin
    if (rst_n) begin
      assert (st_q inside {S_RESET, S_WAIT_PHY, S_RUN});
      assert (power_down_o inside {PD_P0, PD_P1});
      // with no change pending, PowerDown is what the controller believes it is
      if (!pd_pend_q && st_q == S_RUN) assert (is_p0_q == (power_down_o == PD_P0));
      if (det_active_q) assert (tx_detect_rx_o && !is_p0_q && !pd_pend_q && st_q == S_RUN);
      if (!det_active_q) assert (!tx_detect_rx_o);
      if (st_q != S_RUN) assert (!pd_pend_q && !det_active_q && power_down_o == PD_P1 && !is_p0_q);
      // Rate change (PIPE §8.4.1): nothing else pending; PCLK Rate always fits Rate; the clock moves
      // only after PclkChangeOk; PclkChangeAck only once PCLK runs at the new rate; RxStandby all through
      assert (rch_q <= R_CFG);
      assert (rate_o inside {RATE_2G5, RATE_32G, RATE_64G} && pclk_rate_o == pclk_rate_of(rate_o));
      if (rch_q != R_NONE) assert (st_q == S_RUN && !pd_pend_q && !det_active_q && rx_standby_o == is_p0_q);
      if (rch_q != R_OK) assert (rch_q == R_NONE || rch_q == R_STBY || pclk_sel_o == pclk_rate_o);
      if (rch_q inside {R_NONE, R_STBY}) assert (pclk_sel_o == pclk_rate_o);
      assert (pclk_change_ack_o == (rch_q inside {R_ACK, R_END}));
      if (rch_q == R_NONE) assert (!rx_standby_o);
      if (st_q != S_RUN) assert (rch_q == R_NONE && rate_o == RATE_2G5);
      if (cfg_req_o) assert (!pclk_change_ack_o && pclk_sel_o == pclk_rate_o && rx_standby_o == is_p0_q);
      if (rate_ok_o) assert (rate_o == want_rate_i && !pclk_change_ack_o);
      // TxDetectRx only in P1 with no PowerDown change pending (PIPE §8.7)
      if (tx_detect_rx_o) assert (!is_p0_q && !pd_pend_q && power_down_o == PD_P1 && det_active_q);
      // Reset# held low until the reset count is done (PIPE §8.2)
      if (st_q == S_RESET) assert (!pipe_reset_n_o && !tx_detect_rx_o);
      // a detection result only for a detection that was running
      if (det_done_o) assert (!det_active_q && st_q == S_RUN);
    end
    if (rst_n && f_past && f_rst) begin
      // Rate changes only in Electrical Idle and after RxStandby; the PHY is waited for only after a change
      if (rate_o != f_rate) assert (f_txi && f_rch == R_STBY && f_stby == is_p0_q);
      if (rch_q == R_OK && f_rch != R_OK) assert (rate_o != f_rate);
      if (pclk_rate_o != f_prate) assert (rate_o != f_rate);          // together with Rate
      if (rch_q == R_END && f_rch == R_ACK) assert (f_phys);          // done only at PhyStatus
      if (pclk_sel_o != f_sel) assert (f_ok && f_rch == R_OK);
      if (!pclk_change_ack_o && f_ack) assert (!f_ok);
    end
    // PowerDown changes only when no change is pending (PIPE §8.3)
    if (rst_n && f_past && f_rst && power_down_o != f_pd) begin
      assert (!f_pend && pd_pend_q);
      if (power_down_o == PD_P1) assert (f_txi);  // P0 is left only in Electrical Idle
    end
  end

  // a detection that was asked for is made, and its result is what the PHY said (RxStatus 011b: receiver, PIPE Table
  // 6-9)
  logic f_dreq, f_det;
  logic [NL-1:0] f_found;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_dreq  <= 1'b0;
      f_det   <= 1'b0;
      f_found <= '0;
    end else begin
      f_dreq <= det_req_i || (f_dreq && !(det_active_q && phy_status_i));
      f_det  <= det_active_q && phy_status_i;
      for (int l = 0; l < int'(NL); l++) f_found[l] <= rx_status_i[3*l+:3] == 3'd3;
    end
  end
  always_comb begin
    if (rst_n && f_past) begin
      if (f_dreq) assert (det_pend_q || det_active_q);
      assert (det_done_o == f_det);
      if (det_done_o) assert (det_mask_o == f_found);
    end
  end
`endif

endmodule
