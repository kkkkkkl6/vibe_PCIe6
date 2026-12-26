// FV-10: what p6_rx_lane takes for a SKP Ordered Set at 2.5 GT/s, with the real 8b/10b encoder and decoder.
// Every word: COM, 1 to 5 SKP (§4.2.8.1), a data Symbol with at most one wrong bit, then data Symbols with any errors, so that
// the running disparity of the decoder can be wrong when the next COM comes.
module p6_skp_disp
  import p6_mac_pkg::*;
(
    input logic             clk,
    input logic             rst_n,
    input logic             valid_i,
    input logic [2:0]       len_i,              // number of SKP Symbols
    input logic [7:0][7:0]  data_i,
    input logic [9:0]       flip_i,             // the wrong bit of the Symbol behind the SKPs
    input logic [79:0]      noise_i             // errors of the Symbols after that one
);
  logic [7:0][7:0] tx_d;
  logic [7:0] tx_k;
  always_comb begin
    assume (len_i >= 3'd1 && len_i <= 3'd5);
    assume ((flip_i & (flip_i - 10'd1)) == '0);
    for (int i = 0; i < 8; i++) begin
      tx_k[i] = i <= int'(len_i);
      tx_d[i] = i == 0 ? K_COM : i <= int'(len_i) ? K_SKP : data_i[i];
    end
  end

  logic e_valid, d_valid;
  logic [79:0] e_code, r_code;
  logic [2:0] len1_q, len2_q;
  logic [9:0] flip_q;
  logic [79:0] noise_q;
  logic [7:0][7:0] d_data;
  logic [7:0] d_k, d_cerr, d_derr;
  /* verilator lint_off PINCONNECTEMPTY */
  p6_enc_8b10b #(.NSYM(8)) u_enc (
      .clk(clk), .rst_n(rst_n), .valid_i(valid_i), .data_i(tx_d), .k_i(tx_k),
      .valid_o(e_valid), .code_o(e_code), .rd_o()
  );
  always_comb begin
    r_code = e_code;
    for (int i = 0; i < 8; i++) begin
      if (i == int'(len1_q) + 1) r_code[10*i+:10] = e_code[10*i+:10] ^ flip_q;
      if (i > int'(len1_q) + 1) r_code[10*i+:10] = e_code[10*i+:10] ^ noise_q[10*i+:10];
    end
  end
  p6_dec_8b10b #(.NSYM(8)) u_dec (
      .clk(clk), .rst_n(rst_n), .valid_i(e_valid), .code_i(r_code), .rd_set_i(1'b0), .rd_val_i(1'b0),
      .valid_o(d_valid), .data_o(d_data), .k_o(d_k), .code_err_o(d_cerr), .disp_err_o(d_derr), .rd_o()
  );
  /* verilator lint_on PINCONNECTEMPTY */
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      len1_q  <= 3'd1;
      len2_q  <= 3'd1;
      flip_q  <= '0;
      noise_q <= '0;
    end else begin
      if (valid_i) begin
        len1_q  <= len_i;
        flip_q  <= flip_i;
        noise_q <= noise_i;
      end
      len2_q <= len1_q;
    end
  end

  always_comb begin
    if (rst_n && f_past && d_valid) begin
      for (int i = 0; i < 8; i++) begin
        // a real SKP is never marked, whatever came before the COM
        if (i >= 1 && i <= int'(len2_q)) assert (d_k[i] && d_data[i] == K_SKP && !d_cerr[i] && !d_derr[i]);
        // the Symbol behind them is never a SKP without a mark
        if (i == int'(len2_q) + 1) assert (!(d_k[i] && d_data[i] == K_SKP && !d_cerr[i]) || d_derr[i]);
      end
      cover (d_k[2] && d_data[2] == K_SKP && d_derr[2] && len2_q == 3'd1);  // it does happen
    end
    if (rst_n && f_past) assert (len1_q >= 3'd1 && len1_q <= 3'd5 && len2_q >= 3'd1 && len2_q <= 3'd5);
    if (rst_n && f_past) assert ((flip_q & (flip_q - 10'd1)) == '0);
  end
endmodule
