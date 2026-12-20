// Flit FEC encoder (PCIe 6.0 §4.2.3.4.4): 6 ECC bytes for flit bytes 0..249. Combinational.
//
// 3 interleaved groups: flit byte p belongs to group p mod 3 at index p div 3 (byte 249 is index 83
// of group 0; groups 1 and 2 have a zero at index 83). For each group, over GF(2^8) with
// x^8+x^4+x^3+x^2+1:  check = sum data[i] * a^(84-i),  parity = XOR of data[i].
// Output order (flit bytes 250..255): check1, check2, check0, parity1, parity2, parity0.
// Byte k of a bus is bits [8*k+7 : 8*k].
module p6_fec_enc
  import p6_fec_pkg::*;
(
    input  logic [8*250-1:0] data_i,
    output logic [  8*6-1:0] ecc_o
);

  logic [47:0] e;  // {check2, check1, check0, parity2, parity1, parity0}

  assign e = group_ecc(data_i);
  // ecc_o bytes 0..5 = flit bytes 250..255 = check1, check2, check0, parity1, parity2, parity0
  assign ecc_o = {e[7:0], e[23:16], e[15:8], e[31:24], e[47:40], e[39:32]};

endmodule
