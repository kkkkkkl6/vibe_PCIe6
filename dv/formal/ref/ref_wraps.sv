// verilog_lint: waive-start module-filename
// Wrappers that give the PCI-SIG reference RTL (spec attachments, local only) the same ports as our
// blocks, for gate-level equivalence checking (scripts/formal_ref.sh). Byte k = bits [8*k+7 : 8*k].

module ref_crc (
    input  logic [8*242-1:0] data_i,
    output logic [  8*8-1:0] crc_o
);
  // verilog_lint: waive-start unpacked-dimensions-range-ordering
  logic [7:0] din[241:0];
  logic [7:0] dout[249:0];
  // verilog_lint: waive-stop unpacked-dimensions-range-ordering
  for (genvar i = 0; i < 242; i++) begin : g_in
    assign din[i] = data_i[8*i+:8];
  end
  for (genvar k = 0; k < 8; k++) begin : g_out
    assign crc_o[8*k+:8] = dout[242+k];
  end
  pci_sig_8B_crc u_ref (
      .data_in (din),
      .data_out(dout)
  );
endmodule

module ref_fec_enc (
    input  logic [8*250-1:0] data_i,
    output logic [  8*6-1:0] ecc_o
);
  // verilog_lint: waive-start unpacked-dimensions-range-ordering
  logic [7:0] din[249:0];
  logic [7:0] dout[255:0];
  // verilog_lint: waive-stop unpacked-dimensions-range-ordering
  for (genvar i = 0; i < 250; i++) begin : g_in
    assign din[i] = data_i[8*i+:8];
  end
  for (genvar k = 0; k < 6; k++) begin : g_out
    assign ecc_o[8*k+:8] = dout[250+k];
  end
  ecc_250to256_encoder u_ref (
      .data_in (din),
      .data_out(dout)
  );
endmodule

module ref_fec_dec (
    input  logic [8*256-1:0] flit_i,
    output logic [8*250-1:0] data_o,
    output logic [      2:0] no_err_o,
    output logic [      2:0] single_err_o,
    output logic [      2:0] unc_err_o,
    output logic [     20:0] err_idx_o,  // only meaningful with single_err (masked to 0 otherwise)
    output logic [     23:0] synd_check_o,
    output logic [     23:0] synd_parity_o
);
  // verilog_lint: waive-start unpacked-dimensions-range-ordering
  logic [7:0] din[255:0];
  logic [7:0] dout[249:0];
  // verilog_lint: waive-stop unpacked-dimensions-range-ordering
  logic [7:0] sc0, sp0, sc1, sp1, sc2, sp2, em0, em1, em2;
  logic [6:0] eb0, eb1, eb2;
  for (genvar i = 0; i < 256; i++) begin : g_in
    assign din[i] = flit_i[8*i+:8];
  end
  for (genvar i = 0; i < 250; i++) begin : g_out
    assign data_o[8*i+:8] = dout[i];
  end
  ecc_256to250_decoder u_ref (
      .data_in(din), .data_out(dout),
      .synd_check0(sc0), .synd_parity0(sp0), .synd_check1(sc1), .synd_parity1(sp1),
      .synd_check2(sc2), .synd_parity2(sp2),
      .error_magnitude0(em0), .error_byte0(eb0), .no_error0(no_err_o[0]),
      .single_error0(single_err_o[0]), .unc_error0(unc_err_o[0]),
      .error_magnitude1(em1), .error_byte1(eb1), .no_error1(no_err_o[1]),
      .single_error1(single_err_o[1]), .unc_error1(unc_err_o[1]),
      .error_magnitude2(em2), .error_byte2(eb2), .no_error2(no_err_o[2]),
      .single_error2(single_err_o[2]), .unc_error2(unc_err_o[2])
  );
  assign err_idx_o = {eb2 & {7{single_err_o[2]}}, eb1 & {7{single_err_o[1]}}, eb0 & {7{single_err_o[0]}}};
  assign synd_check_o = {sc2, sc1, sc0};
  assign synd_parity_o = {sp2, sp1, sp0};
endmodule

// Our decoder with the same output masking as ref_fec_dec.
module our_fec_dec (
    input  logic [8*256-1:0] flit_i,
    output logic [8*250-1:0] data_o,
    output logic [      2:0] no_err_o,
    output logic [      2:0] single_err_o,
    output logic [      2:0] unc_err_o,
    output logic [     20:0] err_idx_o,
    output logic [     23:0] synd_check_o,
    output logic [     23:0] synd_parity_o
);
  logic [20:0] idx;
  p6_fec_dec u_dec (
      .flit_i(flit_i), .data_o(data_o), .no_err_o(no_err_o), .single_err_o(single_err_o),
      .unc_err_o(unc_err_o), .err_idx_o(idx), .synd_check_o(synd_check_o), .synd_parity_o(synd_parity_o)
  );
  assign err_idx_o = {idx[20:14] & {7{single_err_o[2]}}, idx[13:7] & {7{single_err_o[1]}},
                      idx[6:0] & {7{single_err_o[0]}}};
endmodule
// verilog_lint: waive-stop module-filename
