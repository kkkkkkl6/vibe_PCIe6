// Receiver side of Flit Mode shared Flow Control for VC0 (§2.6.1.2), classes 0 P, 1 NP, 2 Cpl,
// scale 01b (Field Size 8 for headers, 12 for data, Table 2-47).
//   CREDITS_RECEIVED: counted as TLPs arrive (rx_*), checked with Equation 2-14 (ovf_o).
//   CREDITS_ALLOCATED: starts at the advertised value; when a TLP has been processed (free_*), the
//   credits the sender took for it are added back. The sender takes credits in blocks of 4 and uses
//   the rest of a block for the next TLP of the same type (§2.6.1, Flit Mode, not merged); TLPs are
//   freed in the order received, so repeating that block math here returns exactly the blocks the
//   sender took. Released credits are always whole blocks of 4.
module p6_tl_fc_rx #(
    parameter logic [7:0]  P_HDR    = 8'd32,
    parameter logic [11:0] P_DATA   = 12'd128,
    parameter logic [7:0]  NP_HDR   = 8'd32,
    parameter logic [11:0] NP_DATA  = 12'd4,
    parameter logic [7:0]  CPL_HDR  = 8'd32,
    parameter logic [11:0] CPL_DATA = 12'd128
) (
    input  logic             clk,
    input  logic             rst_n,
    input  logic             rx_valid_i,      // TLPs arrived this clock (sums per class)
    input  logic [2:0][5:0]  rx_h_i,
    input  logic [2:0][9:0]  rx_d_i,
    input  logic             free_i,          // one TLP processed: 1 header credit + free_d_i
    input  logic [1:0]       free_class_i,
    input  logic [8:0]       free_d_i,
    output logic [2:0][7:0]  alloc_h_o,       // CREDITS_ALLOCATED, for UpdateFC
    output logic [2:0][11:0] alloc_d_o,
    output logic             ovf_o            // Receiver Overflow (Equation 2-14) on this arrival
);

  localparam logic [7:0]  ADV_H[3] = '{P_HDR, NP_HDR, CPL_HDR};
  localparam logic [11:0] ADV_D[3] = '{P_DATA, NP_DATA, CPL_DATA};

  logic [2:0][7:0]  rcv_h_q, alloc_h_q;
  logic [2:0][11:0] rcv_d_q, alloc_d_q;
  logic [2:0][1:0]  remh_q, remd_q;    // unused part of the sender's last block, per class

  // credits the sender took for a TLP needing `need`, with `rem` left in its last block
  function automatic logic [9:0] charge(input logic [1:0] rem, input logic [8:0] need);
    logic [9:0] s;
    if (10'(need) <= 10'(rem)) charge = '0;
    else begin
      s = 10'(need) - 10'(rem);
      charge = (s + 10'd3) & ~10'd3;
    end
  endfunction

  always_comb begin
    ovf_o = 1'b0;
    for (int c = 0; c < 3; c++) begin
      // Equation 2-14 on the new CREDITS_RECEIVED
      if (8'(alloc_h_q[c] - (rcv_h_q[c] + 8'(rx_h_i[c]))) >= 8'd128) ovf_o = rx_valid_i;
      if (12'(alloc_d_q[c] - (rcv_d_q[c] + 12'(rx_d_i[c]))) >= 12'd2048) ovf_o = rx_valid_i;
    end
  end

  logic [9:0] ch, cd;
  assign ch = charge(remh_q[free_class_i], 9'd1);
  assign cd = charge(remd_q[free_class_i], free_d_i);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (int c = 0; c < 3; c++) begin
        alloc_h_q[c] <= ADV_H[c];
        alloc_d_q[c] <= ADV_D[c];
      end
      rcv_h_q <= '0;
      rcv_d_q <= '0;
      remh_q  <= '0;
      remd_q  <= '0;
    end else begin
      if (rx_valid_i)
        for (int c = 0; c < 3; c++) begin
          rcv_h_q[c] <= rcv_h_q[c] + 8'(rx_h_i[c]);
          rcv_d_q[c] <= rcv_d_q[c] + 12'(rx_d_i[c]);
        end
      if (free_i) begin
        alloc_h_q[free_class_i] <= alloc_h_q[free_class_i] + 8'(ch);
        alloc_d_q[free_class_i] <= alloc_d_q[free_class_i] + 12'(cd);
        remh_q[free_class_i] <= 2'(10'(remh_q[free_class_i]) + ch - 10'd1);
        remd_q[free_class_i] <= 2'(10'(remd_q[free_class_i]) + cd - 10'(free_d_i));
      end
    end
  end

  assign alloc_h_o = alloc_h_q;
  assign alloc_d_o = alloc_d_q;

`ifdef P6_CHECKS  // defined by the formal jobs and by the TL / core simulations
  // --- Formal properties (dv/formal/p6_tl_fc_rx.sby): credit conservation and wrap-around ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);
  always_comb assume (free_class_i != 2'd3);

  // wide shadow counters: credits freed (actual) and released (blocks), per class
  logic [2:0][15:0] f_fh, f_rh, f_fd, f_rd;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_fh <= '0;
      f_rh <= '0;
      f_fd <= '0;
      f_rd <= '0;
    end else if (free_i) begin
      f_fh[free_class_i] <= f_fh[free_class_i] + 16'd1;
      f_rh[free_class_i] <= f_rh[free_class_i] + 16'(ch);
      f_fd[free_class_i] <= f_fd[free_class_i] + 16'(free_d_i);
      f_rd[free_class_i] <= f_rd[free_class_i] + 16'(cd);
    end
  end
  // the shadows stay far from wrapping during the proof
  always_comb for (int c = 0; c < 3; c++) assume (f_fd[c] < 16'hF000 && f_fh[c] < 16'hF000);

  always_comb begin
    if (rst_n) begin
      for (int c = 0; c < 3; c++) begin
        // released = whole blocks; released - freed = the unused part of the last block (0..3)
        assert (f_rh[c][1:0] == 2'd0 && f_rd[c][1:0] == 2'd0);
        assert (f_rh[c] - f_fh[c] == 16'(remh_q[c]) && f_rd[c] - f_fd[c] == 16'(remd_q[c]));
        // CREDITS_ALLOCATED = advertised + released, modulo 2^[Field Size]
        assert (alloc_h_q[c] == 8'(ADV_H[c] + f_rh[c][7:0]));
        assert (alloc_d_q[c] == 12'(ADV_D[c] + f_rd[c][11:0]));
      end
    end
  end

`ifdef FORMAL
  // ---- Receiver Overflow (§2.6.1.2): reported exactly when more credits come than the sender had. f_sh, f_sd: credits
  // received, wide; the sender may have used all that was advertised and released
  logic [2:0][15:0] f_sh, f_sd;
  logic f_bad;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_sh <= '0;
      f_sd <= '0;
    end else if (rx_valid_i) begin
      for (int c = 0; c < 3; c++) begin
        f_sh[c] <= f_sh[c] + 16'(rx_h_i[c]);
        f_sd[c] <= f_sd[c] + 16'(rx_d_i[c]);
      end
    end
  end
  always_comb begin
    f_bad = 1'b0;
    for (int c = 0; c < 3; c++) begin
      // no wrap of the wide counters during the proof; and what is freed was received before (p6_tl_rx), without
      // overflow
      assume (f_sh[c] < 16'hF000 && f_sd[c] < 16'hF000 && f_rh[c] < 16'hF000 && f_rd[c] < 16'hF000);
      assume (f_sh[c] <= 16'(ADV_H[c]) + f_rh[c] && f_sd[c] <= 16'(ADV_D[c]) + f_rd[c]);
      assume (f_fh[c] <= f_sh[c] && f_fd[c] <= f_sd[c]);
      if (17'(f_sh[c]) + 17'(rx_h_i[c]) > 17'(ADV_H[c]) + 17'(f_rh[c])) f_bad = rx_valid_i;
      if (17'(f_sd[c]) + 17'(rx_d_i[c]) > 17'(ADV_D[c]) + 17'(f_rd[c])) f_bad = rx_valid_i;
    end
    if (rst_n) begin
      for (int c = 0; c < 3; c++) begin
        assert (rcv_h_q[c] == f_sh[c][7:0] && rcv_d_q[c] == f_sd[c][11:0]);
        assert (alloc_h_o[c] == 8'(ADV_H[c] + f_rh[c][7:0]) && alloc_d_o[c] == 12'(ADV_D[c] + f_rd[c][11:0]));
      end
      assert (ovf_o == f_bad);
    end
  end
`endif
`endif

endmodule
