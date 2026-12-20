// Wrapper around the PCI-SIG reference FEC RTL (attached to the PCIe 6.0 spec, kept locally in
// pcie6_base_spec/attachments/, never committed). Flattens its unpacked byte arrays into vectors
// so cocotb can drive them: byte i of a buffer is bits [8*i+7 : 8*i].
module ref_fec_wrap (
    input  logic [8*250-1:0] enc_in,
    output logic [8*256-1:0] enc_out,
    input  logic [8*256-1:0] dec_in,
    output logic [8*250-1:0] dec_out,
    output logic [      2:0] no_error,
    output logic [      2:0] single_error,
    output logic [      2:0] unc_error,
    output logic [      6:0] err_byte0,
    output logic [      6:0] err_byte1,
    output logic [      6:0] err_byte2,
    // Our decoder (rtl/ctrl/flit/p6_fec_dec.sv) on the same dec_in, for side-by-side comparison.
    output logic [8*250-1:0] our_dec_out,
    output logic [      2:0] our_no_error,
    output logic [      2:0] our_single_error,
    output logic [      2:0] our_unc_error,
    output logic [     20:0] our_err_idx
);

  logic [23:0] our_sc, our_sp;

  p6_fec_dec u_ours (
      .flit_i       (dec_in),
      .data_o       (our_dec_out),
      .no_err_o     (our_no_error),
      .single_err_o (our_single_error),
      .unc_err_o    (our_unc_error),
      .err_idx_o    (our_err_idx),
      .synd_check_o (our_sc),
      .synd_parity_o(our_sp)
  );

  // The reference RTL declares its ports as [N-1:0]; these arrays must match it.
  // verilog_lint: waive-start unpacked-dimensions-range-ordering
  logic [7:0] ei[249:0];
  logic [7:0] eo[255:0];
  logic [7:0] di[255:0];
  logic [7:0] dout[249:0];
  // verilog_lint: waive-stop unpacked-dimensions-range-ordering
  logic [7:0] sc0, sp0, sc1, sp1, sc2, sp2, em0, em1, em2;

  for (genvar i = 0; i < 256; i++) begin : g_256
    assign enc_out[8*i+:8] = eo[i];
    assign di[i] = dec_in[8*i+:8];
  end
  for (genvar i = 0; i < 250; i++) begin : g_250
    assign ei[i] = enc_in[8*i+:8];
    assign dec_out[8*i+:8] = dout[i];
  end

  ecc_250to256_encoder u_enc (
      .data_in (ei),
      .data_out(eo)
  );

  ecc_256to250_decoder u_dec (
      .data_in         (di),
      .data_out        (dout),
      .synd_check0     (sc0),
      .synd_parity0    (sp0),
      .synd_check1     (sc1),
      .synd_parity1    (sp1),
      .synd_check2     (sc2),
      .synd_parity2    (sp2),
      .error_magnitude0(em0),
      .error_byte0     (err_byte0),
      .no_error0       (no_error[0]),
      .single_error0   (single_error[0]),
      .unc_error0      (unc_error[0]),
      .error_magnitude1(em1),
      .error_byte1     (err_byte1),
      .no_error1       (no_error[1]),
      .single_error1   (single_error[1]),
      .unc_error1      (unc_error[1]),
      .error_magnitude2(em2),
      .error_byte2     (err_byte2),
      .no_error2       (no_error[2]),
      .single_error2   (single_error[2]),
      .unc_error2      (unc_error[2])
  );

endmodule
