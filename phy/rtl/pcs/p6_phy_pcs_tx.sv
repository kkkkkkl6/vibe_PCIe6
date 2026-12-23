// TX level map: bits of a block of 32 symbols to level numbers 0..3 (PCIe 6.0 Figure 4-24).
//   PAM4: symbol j is bits [2j+1:2j], and the pair is the level number (Gray coding is done in the MAC).
//   NRZ:  0 = level 0, 1 = level 3.
module p6_phy_pcs_tx (
    input  logic        pam4_i,
    input  logic [63:0] bits_i,
    output logic [63:0] level_o   // 2 bits per symbol, symbol 0 (first in time) in [1:0]
);

  always_comb begin
    for (int s = 0; s < 32; s++) level_o[2*s+:2] = pam4_i ? bits_i[2*s+:2] : {2{bits_i[s]}};
  end

endmodule
