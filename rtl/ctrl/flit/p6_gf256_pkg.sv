// GF(2^8) helpers for the flit CRC and FEC (PCIe 6.0 §4.2.3.4.3, §4.2.3.4.4).
//   CRC field: x^8 + x^5 + x^3 + x + 1      (POLY_CRC = 12Bh)
//   FEC field: x^8 + x^4 + x^3 + x^2 + 1    (POLY_FEC = 11Dh)
// A byte is the polynomial in alpha with bit k as the coefficient of alpha^k.
// Used with constant arguments, gf_mul folds into a fixed XOR network.
package p6_gf256_pkg;
  // A package exports parameters that not every user needs.
  // verilator lint_off UNUSEDPARAM

  localparam logic [8:0] POLY_CRC = 9'h12B;
  localparam logic [8:0] POLY_FEC = 9'h11D;

  function automatic logic [7:0] gf_mul(input logic [7:0] a, input logic [7:0] b, input logic [8:0] poly);
    logic [8:0] acc, x;
    acc = '0;
    x = {1'b0, a};
    for (int i = 0; i < 8; i++) begin
      if (b[i]) acc = acc ^ x;
      x = x << 1;
      if (x[8]) x = x ^ poly;
    end
    gf_mul = acc[7:0];
  endfunction

  function automatic logic [7:0] gf_pow_alpha(input int unsigned n, input logic [8:0] poly);
    logic [7:0] r;
    r = 8'h01;
    for (int unsigned i = 0; i < (n % 255); i++) r = gf_mul(r, 8'h02, poly);
    gf_pow_alpha = r;
  endfunction

  // verilator lint_on UNUSEDPARAM
endpackage : p6_gf256_pkg
