// PIPE command handshakes on the MAC side (PIPE 7.1 §8.2, §8.3, §8.7; phy_arch.md §7).
//   Reset: Reset# low for RESET_CYCLES with PowerDown = P1, then wait for PhyStatus to drop.
//   Power: the LTSSM asks for P0 or P1; PowerDown changes, done at the next PhyStatus pulse.
//   Receiver detection: in P1, TxDetectRx high until PhyStatus; RxStatus = 011b means detected.
module p6_pipe_ctrl #(
    parameter int unsigned NL = 4,
    parameter int unsigned RESET_CYCLES = 16
) (
    input  logic            clk,
    input  logic            rst_n,
    // PIPE
    output logic            pipe_reset_n_o,
    output logic [3:0]      power_down_o,
    output logic            tx_detect_rx_o,
    input  logic            phy_status_i,
    input  logic [NL*3-1:0] rx_status_i,
    // to the LTSSM
    output logic            ready_o,      // PHY out of reset
    input  logic            want_p0_i,    // 1: P0, 0: P1
    output logic            pwr_ok_o,     // PowerDown matches want_p0_i and no change is pending
    input  logic            det_req_i,    // pulse: start receiver detection (in P1)
    output logic            det_done_o,   // pulse
    output logic [NL-1:0]   det_mask_o    // lanes with a receiver, valid with det_done_o
);

  import p6_mac_pkg::PD_P0;
  import p6_mac_pkg::PD_P1;

  typedef enum logic [1:0] {
    S_RESET,
    S_WAIT_PHY,
    S_RUN
  } st_t;

  st_t st_q;
  logic [7:0] cnt_q;
  logic is_p0_q, pd_pend_q, det_pend_q, det_active_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      st_q           <= S_RESET;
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
          if (32'(cnt_q) == RESET_CYCLES - 1) begin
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
          end else if (want_p0_i != is_p0_q) begin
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
  assign pwr_ok_o = ready_o && !pd_pend_q && is_p0_q == want_p0_i;

endmodule
