// Flit FEC decoder (PCIe 6.0 §4.2.3.4.4): corrects up to one bad byte per ECC group. Combinational.
//
// Per group g: Sp = parity ^ received parity, Sc = check ^ received check (recomputed over the
// received data). One bad data byte at index j with error e gives Sp = e, Sc = e * a^(84-j), so
// j = 84 - ((log Sc - log Sp) mod 255).
//   Sp = Sc = 0          no error
//   only Sp != 0         the parity byte itself is bad (index 85); data is fine
//   only Sc != 0         the check byte itself is bad (index 84); data is fine
//   both != 0, j < 84    single error at index j: data byte corrected by XOR with Sp
//   both != 0, else      uncorrectable (left to the flit CRC)
// The syndromes are outputs for Flit Error Logging. Byte k of a bus is bits [8*k+7 : 8*k].
module p6_fec_dec
  import p6_gf256_pkg::*;
  import p6_fec_pkg::*;
(
    input  logic [8*256-1:0] flit_i,
    output logic [8*250-1:0] data_o,      // corrected flit bytes 0..249
    output logic [      2:0] no_err_o,
    output logic [      2:0] single_err_o,
    output logic [      2:0] unc_err_o,
    output logic [    3*7-1:0] err_idx_o,  // group g at [7*g +: 7]: 0..83 data, 84 check, 85 parity
    output logic [    3*8-1:0] synd_check_o,
    output logic [    3*8-1:0] synd_parity_o
);

  // log table of the FEC field: LOG[8*v +: 8] = i with a^i = v (v = 0 unused).
  function automatic logic [8*256-1:0] log_table();
    logic [8*256-1:0] t;
    logic [7:0] v;
    t = '0;
    v = 8'h01;
    for (int i = 0; i < 255; i++) begin
      t[8*v+:8] = 8'(i);
      v = gf_mul(v, 8'h02, POLY_FEC);
    end
    log_table = t;
  endfunction

  localparam logic [8*256-1:0] LOG = log_table();
  localparam int CHECK_POS[3] = '{252, 250, 251};
  localparam int PARITY_POS[3] = '{255, 253, 254};

  logic [7:0] check[3], parity[3], sc[3], sp[3];
  logic [6:0] idx[3];
  logic corr[3];
  logic [47:0] e;  // recomputed {check2, check1, check0, parity2, parity1, parity0}

  assign e = group_ecc(flit_i[8*250-1:0]);

  always_comb begin
    for (int g = 0; g < 3; g++) begin
      check[g] = e[24+8*g+:8];
      parity[g] = e[8*g+:8];
    end
    for (int g = 0; g < 3; g++) begin
      logic [7:0] lc, lp, d;
      sc[g] = check[g] ^ flit_i[8*CHECK_POS[g]+:8];
      sp[g] = parity[g] ^ flit_i[8*PARITY_POS[g]+:8];
      lc = LOG[8*sc[g]+:8];
      lp = LOG[8*sp[g]+:8];
      d = (lc >= lp) ? (lc - lp) : (lc + 8'd255 - lp);  // (log Sc - log Sp) mod 255
      no_err_o[g] = (sc[g] == 0) && (sp[g] == 0);
      corr[g] = 1'b0;
      idx[g] = '0;
      if (sc[g] == 0 && sp[g] != 0) begin
        single_err_o[g] = 1'b1;
        unc_err_o[g] = 1'b0;
        idx[g] = 7'd85;
      end else if (sc[g] != 0 && sp[g] == 0) begin
        single_err_o[g] = 1'b1;
        unc_err_o[g] = 1'b0;
        idx[g] = 7'd84;
      end else if (sc[g] != 0 && sp[g] != 0 && d >= 8'd1 && d <= 8'd84) begin
        single_err_o[g] = 1'b1;
        unc_err_o[g] = 1'b0;
        idx[g] = 7'(8'd84 - d);
        corr[g] = 1'b1;
      end else begin
        single_err_o[g] = 1'b0;
        unc_err_o[g] = !no_err_o[g];
      end
      err_idx_o[7*g+:7] = idx[g];
      synd_check_o[8*g+:8] = sc[g];
      synd_parity_o[8*g+:8] = sp[g];
    end
    // Flit byte p is group p mod 3, index p div 3 (byte 249 = group 0 index 83).
    for (int p = 0; p < 250; p++) begin
      data_o[8*p+:8] = flit_i[8*p+:8] ^ ((corr[p%3] && idx[p%3] == 7'(p / 3)) ? sp[p%3] : 8'h00);
    end
  end

endmodule
