// Test wrapper: flit CRC, FEC encoder and FEC decoder side by side (independent).
module tb_flit_ecc (
    input  logic [8*242-1:0] crc_data_i,
    output logic [  8*8-1:0] crc_o,
    input  logic [8*250-1:0] enc_data_i,
    output logic [  8*6-1:0] ecc_o,
    input  logic [8*256-1:0] dec_flit_i,
    output logic [8*250-1:0] dec_data_o,
    output logic [      2:0] no_err_o,
    output logic [      2:0] single_err_o,
    output logic [      2:0] unc_err_o,
    output logic [     20:0] err_idx_o,
    output logic [     23:0] synd_check_o,
    output logic [     23:0] synd_parity_o
);

  p6_flit_crc u_crc (
      .data_i(crc_data_i),
      .crc_o (crc_o)
  );

  p6_fec_enc u_enc (
      .data_i(enc_data_i),
      .ecc_o (ecc_o)
  );

  p6_fec_dec u_dec (
      .flit_i       (dec_flit_i),
      .data_o       (dec_data_o),
      .no_err_o     (no_err_o),
      .single_err_o (single_err_o),
      .unc_err_o    (unc_err_o),
      .err_idx_o    (err_idx_o),
      .synd_check_o (synd_check_o),
      .synd_parity_o(synd_parity_o)
  );

endmodule
