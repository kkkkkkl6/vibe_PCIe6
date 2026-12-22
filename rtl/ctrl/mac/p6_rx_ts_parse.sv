// TS1 / TS2 receiver for one lane at 2.5 GT/s (§4.2.5.1). Input words come from p6_rx_symalign, so a
// TS is two words: word 0 = COM, Link, Lane, N_FTS, rate ID, control, symbol 6, identifier;
// word 1 = eight identifiers. Symbol 6 is not checked; with bit 7 = 1 it is an EQ TS1/TS2.
//   ts_valid_o:  a well-formed TS was received (one pulse, at its second word)
//   pol_o:       a TS arrived with inverted identifiers (D21.5 / D26.5): flip the lane (§4.2.5.5)
//   ts0_o:       combinational, the current input word looks like the first word of a TS
module p6_rx_ts_parse
  import p6_mac_pkg::*;
(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        valid_i,
    input  sym_t  [7:0] syms_i,
    output logic        ts0_o,
    output logic        ts_valid_o,
    output ts_t         ts_o,
    output logic        pol_o
);

  logic pend_q, pend_inv_q;
  logic [7:0] pend_id_q;
  ts_t pend_ts_q;

  logic hdr_ok, id_norm, id_inv, word1_ok;

  function automatic logic num_ok(input sym_t s);
    num_ok = is_d(s) || is_k(s, K_PAD);
  endfunction

  assign hdr_ok = is_k(syms_i[0], K_COM) && num_ok(syms_i[1]) && num_ok(syms_i[2]) && is_d(syms_i[3]) &&
                  is_d(syms_i[4]) && is_d(syms_i[5]) && is_d(syms_i[6]) && is_d(syms_i[7]);
  assign id_norm = syms_i[7].d == TS1_ID || syms_i[7].d == TS2_ID;
  assign id_inv = syms_i[7].d == TS1_ID_INV || syms_i[7].d == TS2_ID_INV;
  assign ts0_o = valid_i && hdr_ok && id_norm;

  always_comb begin
    word1_ok = 1'b1;
    for (int i = 0; i < 8; i++) begin
      if (!is_d(syms_i[i]) || syms_i[i].d != pend_id_q) word1_ok = 1'b0;
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      pend_q     <= 1'b0;
      pend_inv_q <= 1'b0;
      pend_id_q  <= '0;
      pend_ts_q  <= '0;
      ts_valid_o <= 1'b0;
      ts_o       <= '0;
      pol_o      <= 1'b0;
    end else begin
      ts_valid_o <= 1'b0;
      pol_o      <= 1'b0;
      if (valid_i) begin
        if (pend_q && word1_ok) begin
          if (pend_inv_q) pol_o <= 1'b1;
          else begin
            ts_valid_o <= 1'b1;
            ts_o       <= pend_ts_q;
          end
        end
        // an inverted lane only needs COM and the identifier to be recognized
        pend_q <= (hdr_ok && id_norm) || (is_k(syms_i[0], K_COM) && is_d(syms_i[7]) && id_inv);
        pend_inv_q <= id_inv;
        pend_id_q <= syms_i[7].d;
        pend_ts_q.ts2 <= syms_i[7].d == TS2_ID;
        pend_ts_q.link_pad <= syms_i[1].k;
        pend_ts_q.link <= syms_i[1].d;
        pend_ts_q.lane_pad <= syms_i[2].k;
        pend_ts_q.lane <= syms_i[2].d;
        pend_ts_q.rate_id <= syms_i[4].d;
        pend_ts_q.ctrl <= syms_i[5].d;
        // EQ TS1 / EQ TS2 (Tables 4-25, 4-26): Transmitter Preset [6:3], Transmitter Precode Request [0]
        pend_ts_q.eq_ts <= syms_i[6].d[7];
        pend_ts_q.eq.preset <= syms_i[6].d[7] ? syms_i[6].d[6:3] : 4'd0;
        pend_ts_q.eq.precode <= syms_i[6].d[7] && syms_i[6].d[0];
      end
    end
  end

endmodule
