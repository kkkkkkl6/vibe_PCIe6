// Test wrapper: an 8b/10b encoder and decoder side by side (not connected to each other).
module tb_8b10b #(
    parameter int unsigned NSYM = 4
) (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               enc_valid_i,
    input  logic [ 8*NSYM-1:0] enc_data_i,
    input  logic [   NSYM-1:0] enc_k_i,
    output logic               enc_valid_o,
    output logic [10*NSYM-1:0] enc_code_o,
    output logic               enc_rd_o,
    input  logic               dec_valid_i,
    input  logic [10*NSYM-1:0] dec_code_i,
    input  logic               rd_set_i,
    input  logic               rd_val_i,
    output logic               dec_valid_o,
    output logic [ 8*NSYM-1:0] dec_data_o,
    output logic [   NSYM-1:0] k_o,
    output logic [   NSYM-1:0] code_err_o,
    output logic [   NSYM-1:0] disp_err_o,
    output logic               dec_rd_o
);

  p6_enc_8b10b #(.NSYM(NSYM)) u_enc (
      .clk    (clk),
      .rst_n  (rst_n),
      .valid_i(enc_valid_i),
      .data_i (enc_data_i),
      .k_i    (enc_k_i),
      .valid_o(enc_valid_o),
      .code_o (enc_code_o),
      .rd_o   (enc_rd_o)
  );

  p6_dec_8b10b #(.NSYM(NSYM)) u_dec (
      .clk       (clk),
      .rst_n     (rst_n),
      .valid_i   (dec_valid_i),
      .code_i    (dec_code_i),
      .rd_set_i  (rd_set_i),
      .rd_val_i  (rd_val_i),
      .valid_o   (dec_valid_o),
      .data_o    (dec_data_o),
      .k_o       (k_o),
      .code_err_o(code_err_o),
      .disp_err_o(disp_err_o),
      .rd_o      (dec_rd_o)
  );

endmodule
