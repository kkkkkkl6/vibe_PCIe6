// Flit CRC: 8 CRC bytes over flit bytes 0..241 (PCIe 6.0 §4.2.3.4.3). Purely combinational.
//
// Code: GF(2^8) with x^8+x^5+x^3+x+1, generator g(x) = (x+a)(x+a^2)...(x+a^8). Flit byte 0 is the
// highest-degree coefficient of the message a(x); CRC = a(x)*x^8 mod g(x), and its x^k coefficient
// is flit byte 242+k. Same convention as refmodel/flit_crc.py and the generator matrix of Appendix K.
//
// The CRC is linear, so each input bit adds a fixed 64-bit pattern. The patterns (ROWS) are worked
// out at elaboration time: a 1 in bit b of byte i is the term a^b * x^(241-i), whose CRC is
// a^b * (x^(249-i) mod g(x)).
// Byte i of a bus is bits [8*i+7 : 8*i].
module p6_flit_crc
  import p6_gf256_pkg::*;
(
    input  logic [8*242-1:0] data_i,
    output logic [  8*8-1:0] crc_o
);

  localparam int unsigned NIN = 242;

  // ROWS[64*(8*i+b) +: 64] = CRC contribution of data bit b of byte i.
  function automatic logic [64*8*NIN-1:0] crc_rows();
    logic [7:0] g[8];       // g(x) coefficients x^0..x^7 (g is monic)
    logic [7:0] rem[8];     // x^k mod g(x), coefficients x^0..x^7
    logic [7:0] top;
    logic [64*8*NIN-1:0] rows;
    logic [7:0] gp[9];
    // Build g(x) = prod (x + a^i), i = 1..8. gp[j] = coefficient of x^j.
    for (int j = 0; j < 9; j++) gp[j] = (j == 0) ? 8'h01 : 8'h00;
    for (int i = 1; i <= 8; i++) begin
      logic [7:0] root;
      root = gf_pow_alpha(i, POLY_CRC);
      for (int j = 8; j >= 1; j--) gp[j] = gp[j-1] ^ gf_mul(gp[j], root, POLY_CRC);
      gp[0] = gf_mul(gp[0], root, POLY_CRC);
    end
    for (int j = 0; j < 8; j++) g[j] = gp[j];
    // x^8 mod g = g[0..7] (characteristic 2: minus is plus).
    for (int j = 0; j < 8; j++) rem[j] = g[j];
    /* verilator lint_off WIDTHCONCAT */
    rows = '0;  // every row is written below; this only avoids an X start value
    /* verilator lint_on WIDTHCONCAT */
    for (int k = 8; k <= 249; k++) begin
      // rem = x^k mod g. The input byte i with 249 - i == k uses it.
      if (k >= 8 && 249 - k >= 0 && 249 - k < int'(NIN)) begin
        for (int b = 0; b < 8; b++) begin
          for (int j = 0; j < 8; j++) begin
            rows[64*(8*(249-k)+b)+8*j+:8] = gf_mul(8'(1 << b), rem[j], POLY_CRC);
          end
        end
      end
      // rem = x * rem mod g
      top = rem[7];
      for (int j = 7; j >= 1; j--) rem[j] = rem[j-1] ^ gf_mul(top, g[j], POLY_CRC);
      rem[0] = gf_mul(top, g[0], POLY_CRC);
    end
    crc_rows = rows;
  endfunction

  localparam logic [64*8*NIN-1:0] ROWS = crc_rows();

  always_comb begin
    crc_o = '0;
    for (int n = 0; n < 8 * int'(NIN); n++) begin
      if (data_i[n]) crc_o = crc_o ^ ROWS[64*n+:64];
    end  end

endmodule
