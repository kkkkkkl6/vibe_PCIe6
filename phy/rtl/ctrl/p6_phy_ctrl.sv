// PIPE command handshakes on the PHY side, shared by all Lanes, in PCLK (PIPE 7.1 §8.2, §8.3.1, §8.4.1, §8.7;
// phy_arch.md §7). PCLK is an input of the PHY and changes between PclkChangeOk and PclkChangeAck.
//   Reset      PhyStatus = 1 from Reset# until the PLL is locked and the calibration is done
//   Power      a new PowerDown: PhyStatus for one PCLK after POWER_WAIT
//   Detection  TxDetectRx in P1: rxdet_go_o, then PhyStatus for one PCLK with RxStatus = 3 on Lanes with a receiver
//   Rate       a new Rate: the data path goes to reset; PclkChangeOk; the MAC moves PCLK and sets PclkChangeAck; the new
//              rate takes effect (rate_o, new_rate_o); calibration (cal_go_o, cal_done_i); FS and LF go to the MAC
//              (limits_go_o); then PhyStatus for one PCLK, and PclkChangeOk drops with its end. Done when the MAC has
//              dropped PclkChangeAck
// One command at a time; a Rate change goes before a PowerDown change that comes with it (§8.4.1).
// abort_o: PowerDown or RxStandby changed, so a training or an evaluation ends (PIPE 7.1 Table 6-7).
module p6_phy_ctrl #(
    parameter int unsigned NL = 4,
    parameter int unsigned POWER_WAIT = 4,
    parameter int unsigned QUIET_WAIT = 8           // PCLKs for the data path to empty before PclkChangeOk
) (
    input  logic            clk,                    // PCLK
    input  logic            rst_n,                  // Reset#, released in PCLK
    // PIPE
    input  logic [3:0]      power_down_i,
    input  logic [3:0]      rate_i,
    input  logic [4:0]      pclk_rate_i,
    input  logic            tx_detect_rx_i,
    input  logic [NL-1:0]   rx_standby_i,
    input  logic            pclk_change_ack_i,
    output logic            phy_status_o,
    output logic [NL*3-1:0] rx_status_o,
    output logic            pclk_change_ok_o,
    output logic [NL-1:0]   rx_standby_status_o,
    // to the rest of the PHY
    output logic [3:0]      rate_o,                 // the rate in effect
    output logic            p0_o,                   // in P0, no change pending
    output logic            dp_rst_n_o,             // data path reset
    output logic            new_rate_o,             // pulse
    output logic            limits_go_o,            // pulse
    input  logic            bus_busy_i,             // a message bus write of ours is not finished
    output logic            cal_go_o,               // pulse: calibrate for rate_o
    input  logic            cal_done_i,             // pulse, from the clock of cal_go_o on
    input  logic            pll_lock_i,
    output logic            rxdet_go_o,             // pulse
    input  logic            rxdet_done_i,           // pulse
    input  logic [NL-1:0]   rxdet_i,                // with rxdet_done_i: a receiver is there
    output logic            abort_o,                // pulse
    output logic            err_o                   // pulse: a command that phy_arch.md §4 and §5 do not allow
);

  localparam logic [3:0] PD_P0 = 4'd0;
  localparam logic [3:0] PD_P1 = 4'd2;
  localparam logic [3:0] PD_P2 = 4'd3;

  typedef enum logic [3:0] {
    S_RESET,      // PhyStatus = 1: PLL lock
    S_CAL,        // PhyStatus = 1: first calibration
    S_IDLE,
    S_POWER,
    S_DET,        // receiver detection runs
    S_DET_END,    // until TxDetectRx drops
    S_QUIET,      // rate change: the data path is in reset
    S_OK,         // PclkChangeOk, waiting for PclkChangeAck
    S_RATE_CAL,   // calibration at the new rate
    S_BUS,        // FS and LF are on their way
    S_STATUS,     // PhyStatus for one clock
    S_RATE_END    // until PclkChangeAck drops
  } st_t;

  st_t st_q;
  logic [3:0] cnt_q;
  logic [3:0] pd_q;
  logic [NL-1:0] stby_q;
  logic rate_ok, pd_ok, limits_q;

  assign rate_ok = (rate_i == 4'd0 && pclk_rate_i == 5'd0) || (rate_i == 4'd4 && pclk_rate_i == 5'd3)
                   || (rate_i == 4'd5 && pclk_rate_i == 5'd4);
  assign pd_ok = power_down_i == PD_P0 || power_down_i == PD_P1 || power_down_i == PD_P2;
  assign p0_o = pd_q == PD_P0 && power_down_i == PD_P0 && st_q == S_IDLE;
  assign rx_standby_status_o = stby_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      st_q             <= S_RESET;
      cnt_q            <= '0;
      pd_q             <= PD_P1;
      stby_q           <= '0;
      rate_o           <= '0;
      phy_status_o     <= 1'b1;
      rx_status_o      <= '0;
      pclk_change_ok_o <= 1'b0;
      dp_rst_n_o       <= 1'b0;
      new_rate_o       <= 1'b0;
      limits_go_o      <= 1'b0;
      limits_q         <= 1'b0;
      cal_go_o         <= 1'b0;
      rxdet_go_o       <= 1'b0;
      abort_o          <= 1'b0;
      err_o            <= 1'b0;
    end else begin
      new_rate_o  <= 1'b0;
      limits_go_o <= 1'b0;
      cal_go_o    <= 1'b0;
      rxdet_go_o  <= 1'b0;
      err_o       <= 1'b0;
      rx_status_o <= '0;
      stby_q      <= rx_standby_i;
      abort_o     <= stby_q != rx_standby_i;
      if (cnt_q != '0) cnt_q <= cnt_q - 4'd1;
      case (st_q)
        S_RESET:
        if (pll_lock_i) begin
          cal_go_o <= 1'b1;
          st_q     <= S_CAL;
        end
        S_CAL:
        if (cal_done_i) begin
          phy_status_o <= 1'b0;
          dp_rst_n_o   <= 1'b1;
          st_q         <= S_IDLE;
        end
        S_IDLE: begin
          phy_status_o <= 1'b0;
          if (rate_i != rate_o) begin
            // in P0 or P1, with every receiver in standby if in P0 (§8.4.1)
            err_o      <= !rate_ok || pd_q == PD_P2 || (pd_q == PD_P0 && rx_standby_i != '1);
            dp_rst_n_o <= 1'b0;
            cnt_q      <= 4'(QUIET_WAIT - 1);
            st_q       <= S_QUIET;
          end else if (power_down_i != pd_q) begin
            err_o   <= !pd_ok;
            abort_o <= 1'b1;
            cnt_q   <= 4'(POWER_WAIT - 1);
            st_q    <= S_POWER;
          end else if (tx_detect_rx_i) begin
            err_o      <= pd_q != PD_P1;             // loopback is in the MAC
            rxdet_go_o <= pd_q == PD_P1;
            st_q       <= pd_q == PD_P1 ? S_DET : S_DET_END;
          end
        end
        S_POWER:
        if (cnt_q == '0) begin
          pd_q         <= power_down_i;
          phy_status_o <= 1'b1;
          st_q         <= S_IDLE;
        end
        S_DET:
        if (rxdet_done_i) begin
          for (int l = 0; l < int'(NL); l++) rx_status_o[3*l+:3] <= rxdet_i[l] ? 3'd3 : 3'd0;
          phy_status_o <= 1'b1;
          st_q         <= S_DET_END;
        end
        S_DET_END: begin
          phy_status_o <= 1'b0;
          if (!tx_detect_rx_i) st_q <= S_IDLE;
        end
        S_QUIET:
        if (cnt_q == '0 && !bus_busy_i) begin
          pclk_change_ok_o <= 1'b1;
          st_q             <= S_OK;
        end
        S_OK:
        if (pclk_change_ack_i) begin
          rate_o     <= rate_i;
          new_rate_o <= 1'b1;
          cal_go_o   <= 1'b1;
          st_q       <= S_RATE_CAL;
        end
        S_RATE_CAL:
        if (cal_done_i) begin
          dp_rst_n_o  <= 1'b1;
          limits_go_o <= 1'b1;
          limits_q    <= 1'b1;
          st_q        <= S_BUS;
        end
        S_BUS: begin
          limits_q <= 1'b0;                          // the bus shows busy from the next clock on
          if (!limits_q && !limits_go_o && !bus_busy_i) begin
            phy_status_o <= 1'b1;
            st_q         <= S_STATUS;
          end
        end
        S_STATUS: begin
          phy_status_o     <= 1'b0;
          pclk_change_ok_o <= 1'b0;                  // with the end of PhyStatus (§8.4.1)
          st_q             <= S_RATE_END;
        end
        default: if (!pclk_change_ack_i) st_q <= S_IDLE;     // S_RATE_END
      endcase
    end
  end

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_phy_ctrl.sby): the MAC side is unconstrained ---
  logic f_past;
  logic f_status, f_ok, f_ack, f_rst;
  logic [3:0] f_rate;
  initial f_past = 1'b0;
  always_ff @(posedge clk) begin
    f_past   <= 1'b1;
    f_status <= phy_status_o;
    f_ok     <= pclk_change_ok_o;
    f_ack    <= pclk_change_ack_i;
    f_rate   <= rate_o;
    f_rst    <= rst_n;
  end
  always_comb if (!f_past) assume (!rst_n);
  logic f_pulse;                                     // PhyStatus was set for one clock on the way to this state
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_pulse <= 1'b0;
    else f_pulse <= (st_q == S_POWER && cnt_q == '0) || (st_q == S_DET && rxdet_done_i);
  end
  always_comb begin
    if (rst_n) begin
      assert (st_q <= S_RATE_END);
      assert (phy_status_o == (st_q == S_RESET || st_q == S_CAL || st_q == S_STATUS
              || (f_pulse && (st_q == S_IDLE || st_q == S_DET_END))));
      assert (pclk_change_ok_o == (st_q == S_OK || st_q == S_RATE_CAL || st_q == S_BUS || st_q == S_STATUS));
      // the data path never runs while PCLK may change
      assert (dp_rst_n_o == !(st_q == S_RESET || st_q == S_CAL || st_q == S_QUIET || st_q == S_OK
              || st_q == S_RATE_CAL));
      if (p0_o) assert (dp_rst_n_o && !pclk_change_ok_o);
      // after reset, PhyStatus is a pulse of one clock
      if (f_rst && f_status && phy_status_o) assert (st_q == S_RESET || st_q == S_CAL);
      // the rate in effect changes only after PclkChangeAck, with PclkChangeOk = 1
      if (f_rst && rate_o != f_rate) assert (f_ok && f_ack);
      assert (cnt_q < 4'(QUIET_WAIT));
    end
  end
`endif

endmodule
