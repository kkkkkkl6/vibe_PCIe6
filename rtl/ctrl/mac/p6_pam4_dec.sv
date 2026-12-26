// 64 GT/s PAM4 decoding for one Lane, 8 symbols (32 UIs) per clock (PCIe 6.0 §4.2.3.1), the inverse of
// p6_pam4_enc. Input: received levels, level of UI u in bits [2u+1:2u]; per symbol how it was coded:
//   PK_RAW   unscrambled: the UI pair is the symbol bits
//   PK_SCR   scrambled: precoding undone when precode_i (P' = (R + R_prev) mod 4, R_prev = 0 after a UI
//            that was not precoded, Table 4-8), then Gray decoding (G1 = P1, G0 = P1 ^ P0, §4.2.3.1.3)
//   PK_HALF  TS0 half scrambled: level 3 gives 10b, level 0 gives 00b; the even bit carries nothing
// Output: the symbols before descrambling.
module p6_pam4_dec
  import p6_mac_pkg::*;
(
    input  logic            clk,
    input  logic            rst_n,
    input  logic            valid_i,
    input  logic            precode_i,
    input  logic [63:0]     level_i,
    input  pam_kind_t [7:0] kind_i,
    output logic [63:0]     sym_o
);

  logic [1:0] r_prev_q;
  logic pre_q;

  always_comb begin
    logic [1:0] rp, r, p;
    logic pr;
    rp = r_prev_q;
    pr = pre_q;
    for (int u = 0; u < 32; u++) begin
      r = level_i[2*u+:2];
      p = r;                                          // in every branch: no feedback from the last value
      case (kind_i[u/4])
        PK_SCR: begin
          p = precode_i ? r + (pr ? rp : 2'd0) : r;   // mod 4
          sym_o[2*u+:2] = {p[1], p[1] ^ p[0]};
          pr = precode_i;
        end
        PK_HALF: begin
          sym_o[2*u+:2] = {r[1], 1'b0};
          pr = 1'b0;
        end
        default: begin
          sym_o[2*u+:2] = r;
          pr = 1'b0;
        end
      endcase
      rp = r;
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      r_prev_q <= '0;
      pre_q    <= 1'b0;
    end else if (valid_i) begin
      r_prev_q <= level_i[63:62];
      pre_q    <= kind_i[7] == PK_SCR && precode_i;
    end
  end

endmodule
