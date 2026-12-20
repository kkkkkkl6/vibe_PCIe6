// Shared FEC pieces for p6_fec_enc / p6_fec_dec (PCIe 6.0 §4.2.3.4.4).
package p6_fec_pkg;
  // A package exports parameters that not every user needs.
  // verilator lint_off UNUSEDPARAM
  import p6_gf256_pkg::*;

  localparam int unsigned FEC_IN = 250;  // flit bytes covered by the ECC

  // Check-byte contribution of data bit b of flit byte p (group p mod 3, index p div 3):
  //   data[p] * a^(84 - p div 3) = XOR over set bits b of a^(84 - p div 3 + b).
  // CHECK_ROWS[8*(8*p+b) +: 8] holds that constant.
  function automatic logic [8*8*FEC_IN-1:0] check_rows();
    logic [8*8*FEC_IN-1:0] r;
    logic [7:0] apow[255];
    apow[0] = 8'h01;
    for (int i = 1; i < 255; i++) apow[i] = gf_mul(apow[i-1], 8'h02, POLY_FEC);
    for (int p = 0; p < int'(FEC_IN); p++) begin
      for (int b = 0; b < 8; b++) begin
        r[8*(8*p+b)+:8] = apow[(84-p/3+b)%255];
      end
    end
    check_rows = r;
  endfunction

  localparam logic [8*8*FEC_IN-1:0] CHECK_ROWS = check_rows();

  // {check2, check1, check0} and {parity2, parity1, parity0} over flit bytes 0..249.
  function automatic logic [47:0] group_ecc(input logic [8*FEC_IN-1:0] d);
    logic [7:0] check[3], parity[3];
    for (int g = 0; g < 3; g++) begin
      check[g] = '0;
      parity[g] = '0;
    end
    for (int p = 0; p < int'(FEC_IN); p++) begin
      parity[p%3] = parity[p%3] ^ d[8*p+:8];
      for (int b = 0; b < 8; b++) begin
        if (d[8*p+b]) check[p%3] = check[p%3] ^ CHECK_ROWS[8*(8*p+b)+:8];
      end
    end
    group_ecc = {check[2], check[1], check[0], parity[2], parity[1], parity[0]};
  endfunction

  // verilator lint_on UNUSEDPARAM
endpackage : p6_fec_pkg
