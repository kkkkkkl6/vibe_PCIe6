// 64 GT/s PAM4 coding for one Lane, 8 symbols (32 UIs) per clock (PCIe 6.0 §4.2.3.1).
// Input: symbols after scrambling (byte 0 first in time), and per symbol how it is coded:
//   PK_RAW   unscrambled symbol: each UI pair is sent as it is (no Gray coding, no precoding)
//   PK_SCR   scrambled symbol: Gray coded (P1 = G1, P0 = G1 ^ G0, §4.2.3.1.3), then precoded when
//           precode_i is set: T = (P - T_prev) mod 4, T_prev = 0 after a UI that was not precoded
//           (§4.2.3.1.4, Table 4-7)
//   PK_HALF  TS0 symbol 1-7 ("half scrambled", §4.2.3.1.2): each UI is level 0 or 3, from the odd bit
// UI j of a symbol carries bits [2j+1:2j] (bit 0 first); the odd bit is the MSB of the pair.
// Output: 32 PAM4 levels, level of UI u in bits [2u+1:2u] (PIPE TxData at 64 GT/s, phy_arch.md §4),
// and the sum of their DC balance values (-3, -1, +1, +3 for levels 0..3, Figure 4-24).
module p6_pam4_enc
  import p6_mac_pkg::*;
(
    input  logic             clk,
    input  logic             rst_n,
    input  logic             valid_i,
    input  logic             precode_i,
    input  logic [63:0]      sym_i,
    input  pam_kind_t [7:0]  kind_i,
    output logic [63:0]      level_o,
    output logic signed [7:0] dc_o
);

  logic [1:0] t_prev_q;
  logic pre_q;            // the last UI sent was precoded

  always_comb begin
    logic [1:0] tp, g, p, t;
    logic pr;
    tp = t_prev_q;
    pr = pre_q;
    dc_o = '0;
    for (int u = 0; u < 32; u++) begin
      g = sym_i[2*u+:2];
      p = g;                                          // in every branch: no feedback from the last value
      case (kind_i[u/4])
        PK_HALF: begin
          t = {g[1], g[1]};
          pr = 1'b0;
        end
        PK_SCR: begin
          p = {g[1], g[1] ^ g[0]};
          if (precode_i) begin
            t = p - (pr ? tp : 2'd0);   // mod 4
            pr = 1'b1;
          end else begin
            t = p;
            pr = 1'b0;
          end
        end
        default: begin
          t = g;
          pr = 1'b0;
        end
      endcase
      tp = t;
      level_o[2*u+:2] = t;
      case (t)  // DC balance value of the level
        2'd0: dc_o = dc_o - 8'sd3;
        2'd1: dc_o = dc_o - 8'sd1;
        2'd2: dc_o = dc_o + 8'sd1;
        default: dc_o = dc_o + 8'sd3;
      endcase
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      t_prev_q <= '0;
      pre_q    <= 1'b0;
    end else if (valid_i) begin
      t_prev_q <= level_o[63:62];
      pre_q    <= kind_i[7] == PK_SCR && precode_i;
    end
  end

endmodule
