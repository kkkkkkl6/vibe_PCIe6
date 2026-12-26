// Receive data after deskew (§4.2.1.3 scrambling, §4.2.3 flit byte order, §4.2.7.3.6 IDLE Flits):
//   * descrambles data words (one LFSR for the Link: all lanes are in step after deskew);
//   * Flit Mode: puts the bytes of each word back in flit order (flit byte k comes from logical
//     lane k mod width), collects 256 bytes and hands the flit up (flit_o, flit_valid_o). A flit
//     starts after an Ordered Set; an Ordered Set in the middle of a flit is reported (cut_o).
//     Flits are also classified as IDLE or not for the LTSSM (Configuration.Idle -> L0).
//   * plain_i = 1 (32 and 64 GT/s): the words are descrambled already, Ordered Sets have the K flag
//     and SKP Ordered Sets are not in the stream.
//   * In a Data Stream in Flit Mode at 2.5 GT/s (stream_i) a K symbol or a code error inside a flit is one wrong byte for the
//     FEC (§4.2.1.1.3). An Ordered Set comes on all Lanes at once: its COM is symbol 0 on every Lane. (x1: also a K symbol
//     behind it; the TS1 of a partner that goes to Recovery look like data here until the LTSSM leaves L0.) An Ordered Set
//     in the middle of a flit, also a false one: lost_o tells the flit layer that this flit is invalid, so none is missed.
//   * Non-Flit Mode: reports words of Idle data (00h on all lanes).
module p6_rx_data
  import p6_mac_pkg::*;
#(
    parameter int unsigned NL = 4
) (
    input  logic                     clk,
    input  logic                     rst_n,
    input  logic                     valid_i,
    input  sym_t       [NL-1:0][7:0] word_i,
    input  logic                     skp_i,
    input  logic                     plain_i,
    input  logic                     stream_i,    // 2.5 GT/s, L0 in Flit Mode
    input  logic       [NL-1:0]      mask_i,
    input  logic       [NL-1:0][3:0] logical_i,   // logical lane of each physical lane
    input  logic       [     2:0]    wlog2_i,     // Link width = 1 << wlog2_i
    input  logic                     flit_mode_i,
    input  logic       [8*14-1:0]    idle_tail_i,
    output logic       [8*256-1:0]   flit_o,      // received flit (descrambled), byte k = bits [8k+7:8k]
    output logic                     flit_valid_o,
    output logic                     idle_flit_o, // pulse: the flit was an IDLE Flit
    output logic                     bad_flit_o,  // pulse: a flit that is not an IDLE Flit
    output logic                     cut_o,       // pulse: an Ordered Set cut a flit short
    output logic                     lost_o,      // pulse: ... in L0 at 2.5 GT/s: count an invalid flit
    output logic                     idle_word_o, // pulse: a word of Idle data (Non-Flit Mode)
    output logic                     data_err_o   // pulse: non-idle data in Non-Flit Mode
);

  // ---- word type, from the first configured lane
  sym_t [7:0] w0;
  always_comb begin
    w0 = '0;
    for (int l = NL - 1; l >= 0; l--) if (mask_i[l]) w0 = word_i[l];
  end

  logic prev_marker_q;  // the previous word was the first word of a TS
  logic in_os, data_word, os_start, os_any;
  logic [7:0] init, adv;

  always_comb begin
    os_start = wlog2_i != '0 || w0[1].k;
    for (int l = 0; l < int'(NL); l++) if (mask_i[l] && !is_k(word_i[l][0], K_COM)) os_start = 1'b0;
    os_any = !stream_i || os_start;       // a K symbol of this word belongs to an Ordered Set
    in_os = prev_marker_q && !plain_i;
    for (int b = 0; b < 8; b++) if (w0[b].k && os_any) in_os = 1'b1;
    for (int b = 0; b < 8; b++) begin
      init[b] = is_k(w0[b], K_COM) && os_any;       // COM: the LFSR is initialized after it
      adv[b]  = !(is_k(w0[b], K_SKP) && os_any);    // every symbol but SKP advances it
    end
    data_word = 1'b1;
    for (int l = 0; l < int'(NL); l++) begin
      for (int b = 0; b < 8; b++) if (mask_i[l] && !is_d(word_i[l][b]) && !stream_i) data_word = 1'b0;
    end
    data_word = data_word && !in_os;
  end

  logic [63:0] ks;
  /* verilator lint_off PINCONNECTEMPTY */  // the LFSR value is only used at 64 GT/s
  p6_scrambler #(
      .NBYTES(8),
      .GEN3  (1'b0)
  ) u_lfsr (
      .clk       (clk),
      .rst_n     (rst_n),
      .seed_i    ('0),
      .load_i    (valid_i && skp_i),  // a removed SKP Ordered Set: COM reset the LFSR, SKPs did not move it
      .valid_i   (valid_i),
      .data_i    ('0),
      .scramble_i('1),
      .advance_i (adv),
      .init_i    (init),
      .data_o    (ks),
      .lfsr_o    ()
  );
  /* verilator lint_on PINCONNECTEMPTY */

  // ---- this word's bytes in flit order: byte b * width + l comes from logical lane l, symbol b
  localparam int unsigned IW = 3 + $clog2(NL);
  logic [64*NL-1:0] chunk;
  logic all_zero;
  always_comb begin
    chunk = '0;
    all_zero = 1'b1;
    for (int l = 0; l < int'(NL); l++) begin
      for (int b = 0; b < 8; b++) begin
        logic [7:0] got;
        got = word_i[l][b].d ^ (plain_i ? 8'h00 : ks[8*b+:8]);
        if (mask_i[l]) chunk[8*IW'((b<<wlog2_i)+32'(logical_i[l]))+:8] = got;
        if (mask_i[l] && got != 8'h00) all_zero = 1'b0;
      end
    end
  end

  // ---- flit assembly: shift down by one word, new bytes at the top
  logic [4:0] fw_q;  // word index inside the current flit
  logic [5:0] flit_words;
  logic [8*256-1:0] asm_d;
  logic [8*256-1:64] asm_q;  // the lowest word is complete only together with the last one
  logic last;
  assign flit_words = 6'd32 >> wlog2_i;
  assign last = 6'(fw_q) == flit_words - 6'd1;
  logic [$clog2(NL):0][8*256-1:0] asm_w;  // for each Link width
  for (genvar w = 0; w <= $clog2(NL); w++) begin : g_asm
    assign asm_w[w] = {chunk[(64<<w)-1:0], asm_q[8*256-1:64<<w]};
  end
  always_comb begin
    asm_d = asm_w[0];
    for (int w = 1; w <= $clog2(NL); w++) if (wlog2_i == 3'(w)) asm_d = asm_w[w];
  end

  logic is_idle;
  assign is_idle = asm_d[0+:8*242] == '0 && asm_d[8*242+:8*14] == idle_tail_i;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      prev_marker_q <= 1'b0;
      fw_q          <= '0;
      asm_q         <= '0;
      flit_o        <= '0;
      flit_valid_o  <= 1'b0;
      idle_flit_o   <= 1'b0;
      bad_flit_o    <= 1'b0;
      cut_o         <= 1'b0;
      lost_o        <= 1'b0;
      idle_word_o   <= 1'b0;
      data_err_o    <= 1'b0;
    end else begin
      flit_valid_o <= 1'b0;
      idle_flit_o  <= 1'b0;
      bad_flit_o   <= 1'b0;
      cut_o        <= 1'b0;
      lost_o       <= 1'b0;
      idle_word_o  <= 1'b0;
      data_err_o   <= 1'b0;
      if (valid_i) begin
        // first word of a TS1/TS2: COM followed by a Link number, not by SKP or IDL
        prev_marker_q <= is_k(w0[0], K_COM) && os_any && !is_k(w0[1], K_SKP) && !is_k(w0[1], K_IDL);
        if ((!data_word || skp_i) && fw_q != 0) begin
          cut_o  <= flit_mode_i;  // an Ordered Set in the middle of a flit
          lost_o <= flit_mode_i && stream_i;
          fw_q  <= '0;
        end
        if (data_word) begin
          if (flit_mode_i) begin
            asm_q <= asm_d[8*256-1:64];
            if (!skp_i && last) begin
              fw_q         <= '0;
              flit_o       <= asm_d;
              flit_valid_o <= 1'b1;
              idle_flit_o  <= is_idle;
              bad_flit_o   <= !is_idle;
            end else begin
              fw_q <= (skp_i ? 5'd0 : fw_q) + 5'd1;
            end
          end else begin
            idle_word_o <= all_zero;
            data_err_o  <= !all_zero;
          end
        end
      end
    end
  end

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_mac_ctrl.sby): flit word counter ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);
  logic [2:0] f_w;
  always_ff @(posedge clk) f_w <= f_w;  // width: constant while a flit is being collected
  always_comb assume (wlog2_i == f_w && f_w <= 3'd4);
  always_comb begin
    if (rst_n) begin
      assert (6'(fw_q) < flit_words);
      if (flit_valid_o) assert (!cut_o);
    end
  end

  // One byte of the flit, chosen freely, is the one received at its place: byte (8 x width) x word + width x symbol +
  // logical Lane (§4.2.3), descrambled. Lane f_l is the one with that logical number.
  localparam int unsigned FW = NL > 1 ? $clog2(NL) : 1;
  logic [7:0] f_k, f_kr, f_kw, f_byte;
  logic [FW-1:0] f_l;
  logic [NL-1:0] f_mask;
  logic [NL-1:0][3:0] f_log;
  logic f_mine, f_has, f_out;
  logic [8:0] f_pos;                           // its place in asm_q
  logic [7:0] f_oute;
  always_ff @(posedge clk) begin
    f_k    <= f_k;
    f_l    <= f_l;
    f_mask <= f_mask;                          // the Lanes of the Link do not change while flits come (p6_ltssm)
    f_log  <= f_log;
  end
  assign f_kr = f_k & 8'((9'd8 << wlog2_i) - 9'd1);
  assign f_kw = f_k >> (3 + wlog2_i);
  assign f_mine = valid_i && data_word && flit_mode_i && 8'(skp_i ? 5'd0 : fw_q) == f_kw;
  assign f_pos = 9'd256 - (9'd8 << wlog2_i) * 9'(9'(fw_q) - 9'(f_kw)) + 9'(f_kr);
  logic [7:0] f_now;
  assign f_now = word_i[f_l][f_kr>>wlog2_i].d ^ (plain_i ? 8'h00 : ks[8*(f_kr>>wlog2_i)+:8]);
  always_comb begin
    assume (mask_i == f_mask && logical_i == f_log && 32'(f_l) < NL && 32'(f_w) <= $clog2(NL));
    assume (f_mask[f_l] && 8'(f_log[f_l]) == (f_kr & 8'((9'd1 << f_w) - 9'd1)));
    for (int l = 0; l < int'(NL); l++) begin
      if (f_mask[l]) assume (32'(f_log[l]) < (1 << f_w));
      if (f_mask[l] && l != int'(f_l)) assume (f_log[l] != f_log[f_l]);
    end
  end
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_out <= 1'b0;
    else f_out <= valid_i && data_word && flit_mode_i && !skp_i && last;
  end
  always_ff @(posedge clk) begin
    if (f_mine) f_byte <= f_now;
    f_oute <= f_mine ? f_now : f_byte;
  end
  always_comb begin
    if (rst_n && f_past) begin
      if (8'(fw_q) > f_kw) assert (f_pos >= 9'd8 && f_pos < 9'd256 && asm_q[8*f_pos[7:0]+:8] == f_byte);
      assert (flit_valid_o == f_out);
      if (flit_valid_o) assert (flit_o[8*f_k+:8] == f_oute && idle_flit_o == !bad_flit_o);
    end
  end

  // A flit that is cut in the Data Stream at 2.5 GT/s is always reported to the flit layer (FV-11), also by a false
  // Ordered Set
  logic f_str;
  always_ff @(posedge clk) f_str <= stream_i && flit_mode_i && valid_i && rst_n;
  always_comb if (rst_n && f_past) assert (lost_o == (cut_o && f_str));

  // ANY words, no limit on the damage (Data Stream at 2.5 GT/s): every data word belongs to exactly one flit, which
  // goes up
  // complete or is reported lost. A new flit starts only at an Ordered Set or behind the last word of a flit; if that
  // is not
  // where the flit in progress ends, cut_o and lost_o come. Places counted here, word kinds from §4.2.8.1 / 4.2.1.1.3
  logic f_allc, f_osw, f_mk;                      // COM on all Lanes; an Ordered Set word; the word before started a TS
  logic f_ev_v, f_ev_l;
  logic [5:0] f_wc;                               // data words of the flit in progress
  always_comb begin
    f_allc = 1'b1;
    for (int l = 0; l < int'(NL); l++) if (mask_i[l] && !(word_i[l][0].k && !word_i[l][0].err
        && word_i[l][0].d == K_COM)) f_allc = 1'b0;
    f_osw = (f_allc && (wlog2_i != '0 || w0[1].k)) || f_mk;
  end
  logic f_sm;                                     // stream_i, flit_mode_i and 2.5 GT/s all the time
  always_ff @(posedge clk) f_sm <= f_sm;
  always_comb if (f_sm) assume (stream_i && flit_mode_i && !plain_i && mask_i != '0);
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_wc   <= '0;
      f_mk   <= 1'b0;
      f_ev_v <= 1'b0;
      f_ev_l <= 1'b0;
    end else begin
      f_ev_v <= 1'b0;
      f_ev_l <= 1'b0;
      if (valid_i) begin
        f_mk <= f_allc && (wlog2_i != '0 || w0[1].k) && !is_k(w0[1], K_SKP) && !is_k(w0[1], K_IDL);
        if (f_osw) begin
          f_ev_l <= f_wc != '0;
          f_wc   <= '0;
        end else if (skp_i) begin
          f_ev_l <= f_wc != '0;
          f_wc   <= 6'd1;
        end else if (f_wc == (6'd32 >> f_w) - 6'd1) begin
          f_ev_v <= 1'b1;
          f_wc   <= '0;
        end else f_wc <= f_wc + 6'd1;
      end
    end
  end
  always_comb
    if (rst_n && f_past && f_sm)
      assert (flit_valid_o == f_ev_v && lost_o == f_ev_l && 6'(fw_q) == f_wc && prev_marker_q == f_mk);

  // The same at 32 and 64 GT/s (plain_i: descrambled words, everything that is not flit data has the K flag): a flit
  // goes up
  // only after 32 / width data words in a row, all Lanes data in each; any other word in between ends it, and cut_o
  // comes
  logic f_pm, f_alld, f_pv, f_pc;
  logic [5:0] f_pw;
  always_ff @(posedge clk) f_pm <= f_pm;
  always_comb begin
    if (f_pm) assume (plain_i && !stream_i && !skp_i && flit_mode_i && mask_i != '0);
    f_alld = 1'b1;
    for (int l = 0; l < int'(NL); l++) for (int b = 0; b < 8; b++)
      if (mask_i[l] && (word_i[l][b].k || word_i[l][b].err)) f_alld = 1'b0;
  end
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_pw <= '0;
      f_pv <= 1'b0;
      f_pc <= 1'b0;
    end else begin
      f_pv <= valid_i && f_alld && f_pw == (6'd32 >> f_w) - 6'd1;
      f_pc <= valid_i && !f_alld && f_pw != '0;
      if (valid_i) f_pw <= !f_alld || f_pw == (6'd32 >> f_w) - 6'd1 ? '0 : f_pw + 6'd1;
    end
  end
  always_comb
    if (rst_n && f_past && f_pm) assert (flit_valid_o == f_pv && cut_o == f_pc && 6'(fw_q) == f_pw);

`endif

endmodule
