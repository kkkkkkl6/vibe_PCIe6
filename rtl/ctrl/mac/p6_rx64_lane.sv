// Receive path of one Lane at 64 GT/s (1b/1b, PAM4), after the elastic buffer: one raw word of 32
// levels (8 symbols) per PCLK, level of UI u in bits [2u+1:2u].
//
// Block alignment (§4.2.3.1.6): while Unaligned, every even bit offset is searched for an exact
// EIEOS (32 UIs of level 0 then 32 UIs of level 3, Table 4-38); a hit sets the alignment (Aligned).
// In Aligned, an exact EIEOS at another offset moves the alignment when shift_ok_i (Recovery.RcvrLock).
// In a Data Stream (Locked) the alignment does not move. Electrical Idle goes back to Unaligned.
//
// Units are parsed one word late, so that both words of a 16-byte Block are seen at its first word. The first word of a
// unit waits for the next one, also over clocks without a word; the others do not (nothing may follow an EIOS):
//   outside a Data Stream (§4.2.3.1.5):
//     EIEOS  2 words: >= 5 of the first 8 bytes 00h, >= 5 of the next 8 FFh, symbol 0 or 8 matching
//     SKP    >= 5 of the first 8 bytes match F0h 0Fh F0h 0Fh .., and symbol 0 = F0h or symbol 8 =
//            F0h / FFh; each next 8-byte chunk: >= 5 bytes of SKP_END (FFh F0h 00h F0h) or the 5th
//            chunk -> one more chunk (the PHY payload) ends it (24 to 56 bytes, §4.2.8.3)
//     EIOS   2 words, >= 5 of the first 8 bytes match 0Fh F0h .. and symbol 0 or 8 = 0Fh
//     SDS    2 words, >= 5 of the first 8 bytes match B1h C6h C6h C6h ..; an SDS followed by a SKP
//            starts the Data Stream (§4.2.5.7)
//     TS     any other Block: TS0 / TS1 / TS2, checked per half (§4.2.5.1)
//   in a Data Stream: slot_words_i words of flits, then an Ordered Set slot
//     (§4.2.3.2): SKP (the stream goes on), EIEOS or EIOS (the stream ends), anything else is a
//     Framing Error (the stream ends, framing_err_o); so is a SKP whose 5th chunk is not SKP_END either
// Decoding: p6_pam4_dec (precoding, Gray code, half scrambling), then p6_scrambler (per-Lane LFSR;
// not advanced by SKP and EIEOS, re-seeded after an EIEOS, §4.2.2.4).
// TS: a half is valid when its symbol 0 is a TS0/TS1/TS2 identifier, symbols 0-7 pass the parity
// check (TS0: odd bits) and symbol 7 was not a DC Balance pattern (00h / FFh) on the wire; the TS
// is reported when either half is valid, from the valid half (half 0 first). After recover_i TS
// are ignored until an EIEOS (§4.2.3.1.6).
// Deskew output: every word but SKP words, decoded (sym_t.k = 1 outside the Data Stream), marked at
// the first word after an EIEOS or a group of back-to-back EIEOS (so a Lane that locks on the last one
// marks the same word as the others), with its arrival time in symbol times (clocks x 8 + offset).
module p6_rx64_lane
  import p6_mac_pkg::*;
(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        valid_i,
    input  logic [63:0] word_i,
    input  logic        mark_i,        // 8 bytes of a SKP Ordered Set were left out here (p6_rx_skp_drop)
    input  logic        idle_i,
    input  logic        precode_i,
    input  logic [22:0] seed_i,
    input  logic [10:0] slot_words_i,  // words between two Ordered Set slots of a Data Stream (Table 4-21)
    input  logic        shift_ok_i,    // Recovery.RcvrLock: realign on an EIEOS at another offset
    input  logic        recover_i,     // pulse: the LTSSM entered Recovery
    // status and events
    output logic        aligned_o,
    output logic        stream_o,
    output logic        ts_valid_o,
    output ts64_t       ts_o,
    output logic        eieos_o,
    output logic        eios_o,
    output logic        sds_o,
    output logic        skp_o,
    output logic        framing_err_o,
    // to the deskew logic
    output logic        out_valid_o,
    output sym_t  [7:0] out_o,
    output logic        out_marker_o,
    output logic        out_first_o,   // first word of the Data Stream after a SKP Ordered Set
    output logic [2:0]  out_len_o,     // with out_first_o: length of this SKP Ordered Set as sent, in 8 bytes, minus 1
    output logic        out_eios_o,    // this word is part of an EIOS
    output logic [10:0] out_stamp_o
);

  typedef enum logic [2:0] {
    R_TS    = 3'd0,
    R_EIEOS = 3'd1,
    R_SKP   = 3'd2,
    R_EIOS  = 3'd3,
    R_SDS   = 3'd4,
    R_FLIT  = 3'd5,
    R_BAD   = 3'd6
  } runit_t;

  // ---------------------------------------------------------------- alignment
  logic [63:0] w1_q, w2_q;
  logic v1_q;
  logic [4:0] off_q;                 // UI offset of the Block boundary in the raw words
  logic aligned_q, stream_q;
  logic [31:0] ei_hit;
  logic [4:0] hit_off;
  logic any_hit;
  logic [7:0] cnt_q;                 // clocks: the arrival time, the same on every Lane

  always_comb begin
    logic [127:0] lo_w, hi_w;
    ei_hit = '0;
    hit_off = '0;
    any_hit = 1'b0;
    lo_w = {w1_q, w2_q};
    hi_w = {word_i, w1_q};
    for (int o = 31; o >= 0; o--) begin
      ei_hit[o] = (lo_w[2*o+:64] == 64'h0) && (hi_w[2*o+:64] == '1);
      if (ei_hit[o]) begin
        hit_off = 5'(o);
        any_hit = 1'b1;
      end
    end
  end

  // realign: Unaligned, or Aligned with shift_ok_i and the EIEOS at another offset (never Locked)
  logic realign;
  assign realign = valid_i && v1_q && any_hit && !stream_q && (!aligned_q || (shift_ok_i && hit_off != off_q));

  logic [63:0] a_d;                  // the aligned word of this clock
  logic a_dv;
  logic [127:0] aw;
  assign aw = {word_i, w1_q};
  assign a_d = aw[2*off_q+:64];
  assign a_dv = valid_i && aligned_q && !realign;

  // ---------------------------------------------------------------- parser (one word late)
  logic [63:0] a_q;                  // the word being parsed; a_d is the next one
  logic a_qv, skip_q;
  logic a_m_q;                       // mark_i of the later one of the two raw words it is cut from
  logic [7:0] a_cnt_q;               // the clock after its arrival
  runit_t ut_q, ut;
  logic [2:0] pos_q, pos;
  logic last_q;                      // SKP: the next word is the last one
  logic short_q, short_d;            // SKP: marked as shortened, in a word so far
  logic [2:0] len_q;
  logic [1:0] tsk_q, tsk;            // TS kind of the current Block (from its valid half)
  logic [10:0] words_q;              // words since the last Ordered Set of the Data Stream
  logic first_q;
  logic sds_seen_q;
  logic ign_ts_q;
  logic mk_q;                    // the last unit (SKP not counted) is an EIEOS

  function automatic logic m5(input logic [63:0] w, input logic [63:0] pat);
    int n;
    n = 0;
    for (int k = 0; k < 8; k++) if (w[8*k+:8] == pat[8*k+:8]) n++;
    return n >= 5;
  endfunction

  localparam logic [63:0] P_EI0  = 64'h0;
  localparam logic [63:0] P_EI1  = '1;
  localparam logic [63:0] P_SKP  = {2{32'h0FF00FF0}};   // F0h 0Fh F0h 0Fh
  localparam logic [63:0] P_SKE  = {2{32'hF000F0FF}};   // FFh F0h 00h F0h
  localparam logic [63:0] P_EIOS = {4{16'hF00F}};       // 0Fh F0h
  localparam logic [63:0] P_SDS  = {2{32'hC6C6C6B1}};   // B1h C6h C6h C6h

  function automatic logic [1:0] ts_kind(input logic [7:0] b);
    case (b)
      8'h1B:   ts_kind = 2'd1;
      8'h39:   ts_kind = 2'd2;
      8'h33:   ts_kind = 2'd3;
      default: ts_kind = 2'd0;
    endcase
  endfunction

  // what the word a_q is, and the next parser state
  logic unit_start, stream_end, frame_err, eieos_ev, eios_ev, sds_ev, skp_end;
  always_comb begin
    runit_t c;
    unit_start = pos_q == 3'd0 && !last_q;
    ut = ut_q;
    pos = pos_q;
    tsk = tsk_q;
    stream_end = 1'b0;
    frame_err = 1'b0;
    eieos_ev = 1'b0;
    eios_ev = 1'b0;
    sds_ev = 1'b0;
    skp_end = 1'b0;
    // classify an Ordered Set Block from its first 8 bytes (a_q) and the next 8 (a_d)
    if (m5(a_q, P_EI0) && m5(a_d, P_EI1) && (a_q[7:0] == 8'h00 || a_d[7:0] == 8'hFF)) c = R_EIEOS;
    else if (m5(a_q, P_SKP) && (a_q[7:0] == 8'hF0 || a_d[7:0] == 8'hF0 || a_d[7:0] == 8'hFF)) c = R_SKP;
    else if (m5(a_q, P_EIOS) && (a_q[7:0] == 8'h0F || a_d[7:0] == 8'h0F)) c = R_EIOS;
    else if (m5(a_q, P_SDS)) c = R_SDS;
    else c = R_TS;
    if (unit_start) begin
      if (stream_q && words_q != slot_words_i) ut = R_FLIT;
      else if (stream_q) begin
        // Ordered Set slot of the Data Stream (§4.2.3.2)
        if (c == R_SKP || c == R_EIEOS || c == R_EIOS) ut = c;
        else begin
          ut = R_BAD;
          frame_err = 1'b1;
        end
        if (c != R_SKP) stream_end = 1'b1;
      end else ut = c;
      if (ut == R_TS) tsk = ts_kind(a_q[7:0]) != 0 ? ts_kind(a_q[7:0]) : ts_kind(a_d[7:0]);
    end
    // position in the unit; events at the last word
    if (ut == R_SKP) begin
      if (last_q) begin
        pos = '0;
        skp_end = 1'b1;
      end else begin
        pos = pos_q + 3'd1;
        if (stream_q && pos_q == 3'd5 && !m5(a_q, P_SKE)) begin  // it ends without SKP_END (§4.2.3.2)
          stream_end = 1'b1;
          frame_err = 1'b1;
        end
      end
    end else begin
      pos = (pos_q == 3'd1) ? '0 : 3'd1;
      if (pos_q == 3'd1) begin
        eieos_ev = ut == R_EIEOS;
        eios_ev = ut == R_EIOS;
        sds_ev = ut == R_SDS;
      end
    end
  end

  // ---------------------------------------------------------------- decoding
  pam_kind_t [7:0] kind;
  logic [7:0] scr, adv, init;
  logic [63:0] pre_desc, dec;
  always_comb begin
    logic tsdc;
    tsdc = a_q[63:56] == 8'h00 || a_q[63:56] == 8'hFF;   // symbol 7/15: DC Balance pattern
    for (int k = 0; k < 8; k++) kind[k] = PK_RAW;
    scr = '0;
    adv = '1;
    init = '0;
    case (ut)
      R_TS, R_BAD: begin
        for (int k = 1; k < 8; k++) kind[k] = (tsk == 2'd3) ? PK_HALF : PK_SCR;
        if (tsdc) kind[7] = PK_RAW;
        scr = {!tsdc, 6'b111111, 1'b0};
      end
      R_FLIT: begin
        for (int k = 0; k < 8; k++) kind[k] = PK_SCR;
        scr = '1;
      end
      R_SKP: adv = '0;
      R_EIEOS: begin
        adv = '0;
        init = (pos_q == 3'd1) ? 8'h80 : 8'h00;  // re-seed after the last symbol
      end
      default: ;
    endcase
  end

  // The marked word comes 12 to 19 bytes behind the start of the SKP Ordered Set (p6_rx_skp_drop), so a_m_q is set in its
  // first or second word, whatever off_q is. A marker in flit data does not count
  assign short_d = ut == R_SKP && (a_m_q || (short_q && !unit_start));

  logic dec_v;
  assign dec_v = a_qv && !skip_q && (valid_i || !unit_start);

  p6_pam4_dec u_dec (
      .clk      (clk),
      .rst_n    (rst_n),
      .valid_i  (dec_v),
      .precode_i(precode_i),
      .level_i  (a_q),
      .kind_i   (kind),
      .sym_o    (pre_desc)
  );

  /* verilator lint_off PINCONNECTEMPTY */
  p6_scrambler #(
      .NBYTES(8),
      .GEN3  (1'b1)
  ) u_desc (
      .clk       (clk),
      .rst_n     (rst_n),
      .seed_i    (seed_i),
      .load_i    (realign || idle_i),
      .valid_i   (dec_v && !realign && !idle_i),  // re-seeded instead
      .data_i    (pre_desc),
      .scramble_i(scr),
      .advance_i (adv),
      .init_i    (init),
      .data_o    (dec),
      .lfsr_o    ()
  );
  /* verilator lint_on PINCONNECTEMPTY */

  // ---------------------------------------------------------------- TS check (§4.2.5.1)
  logic [63:0] h0_q;          // decoded first half
  logic h0dc_q;               // its symbol 7 was a DC Balance pattern
  logic ts_done;
  logic [1:0] v_kind;
  logic [47:0] v_sym;
  always_comb begin
    logic [7:0] x0, x1, m;
    logic v0, v1, dc1;
    logic [1:0] k0, k1;
    dc1 = a_q[63:56] == 8'h00 || a_q[63:56] == 8'hFF;
    k0 = ts_kind(h0_q[7:0]);
    k1 = ts_kind(dec[7:0]);
    x0 = '0;
    x1 = '0;
    for (int b = 0; b < 7; b++) begin
      x0 = x0 ^ h0_q[8*b+:8];
      x1 = x1 ^ dec[8*b+:8];
    end
    m = (tsk_q == 2'd3) ? 8'hAA : 8'hFF;
    v0 = k0 != 0 && !h0dc_q && ((x0 ^ h0_q[63:56]) & m) == 0;
    v1 = k1 != 0 && !dc1 && ((x1 ^ dec[63:56]) & m) == 0;
    ts_done = dec_v && ut_q == R_TS && pos_q == 3'd1 && !ign_ts_q && (v0 || v1);
    v_kind = v0 ? k0 : k1;
    v_sym = (v0 ? h0_q[55:8] : dec[55:8]) & {6{m}};
  end

  // ---------------------------------------------------------------- registers
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      w1_q       <= '0;
      w2_q       <= '0;
      v1_q       <= 1'b0;
      off_q      <= '0;
      aligned_q  <= 1'b0;
      stream_q   <= 1'b0;
      cnt_q      <= '0;
      a_q        <= '0;
      a_m_q      <= 1'b0;
      short_q    <= 1'b0;
      len_q      <= '0;
      a_qv       <= 1'b0;
      a_cnt_q    <= '0;
      skip_q     <= 1'b0;
      ut_q       <= R_TS;
      pos_q      <= '0;
      last_q     <= 1'b0;
      tsk_q      <= '0;
      words_q    <= '0;
      first_q    <= 1'b0;
      sds_seen_q <= 1'b0;
      mk_q       <= 1'b0;
      ign_ts_q   <= 1'b0;
      h0_q       <= '0;
      h0dc_q     <= 1'b0;
    end else begin
      cnt_q <= cnt_q + 8'd1;
      if (valid_i) begin
        w1_q  <= word_i;
        w2_q  <= w1_q;
        v1_q  <= 1'b1;
      end
      // alignment
      if (idle_i) begin
        aligned_q <= 1'b0;
        stream_q  <= 1'b0;
        v1_q      <= 1'b0;
      end else if (realign) begin
        aligned_q <= 1'b1;
        off_q     <= hit_off;
      end
      // parser input: the aligned word, one clock late. After a realign the next aligned word is the
      // second half of the EIEOS that was found: it is skipped and parsing restarts after it.
      if (valid_i || realign || idle_i) begin
        a_q     <= a_d;
        a_m_q   <= mark_i;
        a_qv    <= a_dv;
        a_cnt_q <= cnt_q + 8'd1;
      end else if (dec_v) a_qv <= 1'b0;
      skip_q <= realign;
      if (realign || idle_i) begin
        pos_q      <= '0;
        last_q     <= 1'b0;
        stream_q   <= 1'b0;
        sds_seen_q <= 1'b0;
        ign_ts_q   <= 1'b0;
        mk_q       <= realign;
      end else if (dec_v) begin
        if (eieos_ev) mk_q <= 1'b1;
        else if (unit_start && ut != R_EIEOS && ut != R_SKP) mk_q <= 1'b0;
        ut_q  <= ut;
        tsk_q <= tsk;
        // SKP length: after its first chunk, a chunk of SKP_END or the 5th chunk means one more
        if (ut == R_SKP) last_q <= !last_q && pos_q != 3'd0 && (m5(a_q, P_SKE) || pos_q == 3'd5);  // bytes 40-47
        else last_q <= 1'b0;
        pos_q <= pos;
        short_q <= short_d;
        if (skp_end) len_q <= pos_q + 3'(short_d);
        if (ut == R_FLIT) begin
          words_q <= words_q + 11'd1;
          first_q <= 1'b0;
        end
        if (ut == R_TS && pos_q == 3'd0) begin
          h0_q   <= dec;
          h0dc_q <= a_q[63:56] == 8'h00 || a_q[63:56] == 8'hFF;
        end
        // Data Stream: an SDS then a SKP start it; an Ordered Set slot other than SKP ends it
        if (sds_ev) sds_seen_q <= 1'b1;
        else if (eieos_ev || eios_ev || (unit_start && ut == R_TS)) sds_seen_q <= 1'b0;
        if (skp_end) begin
          words_q <= '0;
          first_q <= 1'b1;
          // Not in Recovery.RcvrLock: the partner has not seen our TS yet and may still finish an L0p width change on this
          // Lane. Its stream ends with an EIEOS at the slot of that width, which slot_words_i does not follow any more
          if (sds_seen_q && !stream_q && !shift_ok_i) stream_q <= 1'b1;
          sds_seen_q <= 1'b0;
        end
        if (stream_end) stream_q <= 1'b0;
        if (eieos_ev) ign_ts_q <= 1'b0;
      end
      if (recover_i) begin
        stream_q <= 1'b0;
        ign_ts_q <= 1'b1;
      end
    end
  end

  // ---------------------------------------------------------------- outputs
  assign aligned_o     = aligned_q;
  assign stream_o      = stream_q;
  assign ts_valid_o    = ts_done;
  assign ts_o          = '{kind: v_kind, sym: v_sym};
  assign eieos_o       = dec_v && eieos_ev;
  assign eios_o        = dec_v && eios_ev;
  assign sds_o         = dec_v && sds_ev;
  assign skp_o         = dec_v && skp_end;
  assign framing_err_o = dec_v && frame_err;
  assign out_valid_o   = dec_v && ut != R_SKP;
  assign out_marker_o  = mk_q && unit_start && ut != R_EIEOS && ut != R_SKP;
  assign out_first_o   = first_q && ut == R_FLIT;
  assign out_len_o     = len_q;
  assign out_eios_o    = ut == R_EIOS;
  assign out_stamp_o   = {a_cnt_q, 3'b000} + 11'(off_q[4:2]);
  always_comb begin
    for (int k = 0; k < 8; k++) out_o[k] = '{err: 1'b0, k: ut != R_FLIT, d: dec[8*k+:8]};
  end

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_rx_hs_lanes.sby, rx64): received words are free ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);

  // An aligned word is taken with valid_i while aligned (a_dv), and is parsed once (dec_v), later. Words are
  // numbered from the alignment on, modulo 256; word f_n, chosen freely, is followed.
  logic f_take, f_flush;
  assign f_flush = realign || idle_i;
  assign f_take = a_dv && !idle_i;
  logic [7:0] f_n, f_in, f_out;
  logic [63:0] f_raw, f_word;                   // the last word that came; the word followed, cut from the raw words
  logic [7:0] f_time;                           // clock of its arrival
  always_ff @(posedge clk) f_n <= f_n;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_in  <= '0;
      f_out <= '0;
      f_raw <= '0;
    end else begin
      if (valid_i) f_raw <= word_i;
      if (f_flush) begin
        f_in  <= '0;
        f_out <= '0;
      end else begin
        if (f_take) f_in <= f_in + 8'd1;
        if (dec_v) f_out <= f_out + 8'd1;
      end
    end
  end
  always_ff @(posedge clk) begin
    if (f_take && f_in == f_n) begin
      for (int i = 0; i < 64; i++) f_word[i] <= (i + 2 * int'(off_q) < 64) ?
                                             f_raw[6'(i)+{off_q, 1'b0}] : word_i[6'(i)+{off_q, 1'b0}];
      f_time <= cnt_q + 8'd1;
    end
  end
  always_comb begin
    if (rst_n && f_past) begin
      assert (w1_q == f_raw);
      // one word waits at most; the words are parsed one by one, unchanged, with the time of their arrival
      if (aligned_q) assert (8'(f_in - f_out) == 8'(a_qv));
      if (skip_q) assert (!a_qv);
      if (a_qv && aligned_q && f_out == f_n) assert (a_q == f_word && a_cnt_q == f_time);
      if (dec_v) assert (a_qv);
      // the first word of a unit waits for the next word, and nothing is reported before
      if (!valid_i && unit_start) assert (!dec_v && !out_valid_o && !framing_err_o);
      if (!valid_i && unit_start) assert (!(ts_valid_o || eieos_o || eios_o || sds_o || skp_o));
      // no word is left behind: it is parsed with the next word at the latest, and a new one never comes over it
      if (a_qv && valid_i) assert (dec_v);
      if (f_take && a_qv) assert (dec_v);
      // the other words of a unit do not wait, also when Electrical Idle begins: a complete EIOS always gives eios_o (FV-6)
      if (a_qv && !unit_start) assert (dec_v);
      if (a_qv && aligned_q && pos_q == 3'd1 && ut_q == R_EIOS) assert (eios_o);
    end
  end

  logic f_gap;                                  // a word has waited over a clock without a word
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) f_gap <= 1'b0;
    else f_gap <= !dec_v && (f_gap || (a_qv && !valid_i));
  always_ff @(posedge clk) if (rst_n && f_past) cover (f_gap && dec_v && f_out == 8'd2);

  // A SKP Ordered Set in a Data Stream ends with the chunk behind SKP_END, 5 of 8 bytes of it, or behind the 5th
  // chunk after the
  // first one; without SKP_END until then it is a Framing Error, and the stream ends (§4.2.3.2, DV-14). The chunks
  // and the
  // matching bytes are counted here on their own
  logic [2:0] f_ch;                             // chunks of this SKP Ordered Set so far, 0: not in one
  logic f_ske, f_es, f_str;                     // this chunk is SKP_END; one was seen; a Data Stream before this word
  logic [3:0] f_nb;
  assign f_str = stream_q;
  always_comb begin
    f_nb = '0;
    for (int k = 0; k < 8; k++)
      if (a_q[8*k+:8] == (k % 4 == 0 ? 8'hFF : k % 4 == 2 ? 8'h00 : 8'hF0)) f_nb = f_nb + 4'd1;     // Table 4-54
    f_ske = f_nb >= 4'd5;
  end
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_ch <= '0;
      f_es <= 1'b0;
    end else if (realign || idle_i) begin
      f_ch <= '0;
      f_es <= 1'b0;
    end else if (dec_v) begin
      if (f_ch == '0) begin
        f_ch <= 3'(ut == R_SKP);
        f_es <= 1'b0;
      end else if (f_es || f_ch == 3'd6) f_ch <= '0;                                                // the last chunk
      else begin
        f_ch <= f_ch + 3'd1;
        f_es <= f_ske;
      end
    end
  end
  always_comb begin
    if (rst_n && f_past && aligned_q) begin
      if (dec_v && f_ch == 3'd5 && !f_es && !f_ske && f_str) assert (framing_err_o && stream_end);
      if (dec_v && f_ch != '0 && !(f_ch == 3'd5 && !f_es && !f_ske && f_str)) assert (!framing_err_o);
      if (framing_err_o) assert (f_str && (f_ch == 3'd5 || (f_ch == '0 && ut == R_BAD)));
      // invariants
      assert (f_ch <= 3'd6);
      if (f_ch != '0) assert (ut_q == R_SKP && pos_q == f_ch && last_q == (f_es || f_ch == 3'd6));
      if (f_ch == '0) assert (!last_q && (pos_q == '0 || ut_q != R_SKP));
    end
  end
  always_ff @(posedge clk) if (rst_n && f_past) cover (framing_err_o && f_ch == 3'd5);

  // Length of a SKP Ordered Set as sent (DE-2): the chunks counted here, one more if one of its words had the marker of
  // p6_rx_skp_drop, minus 1. It goes with the first flit word behind it. fl_m: marker of the word that waits
  logic fl_m, fl_sh;
  logic [2:0] fl_len;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) {fl_m, fl_sh, fl_len} <= '0;
    else begin
      if (f_take) fl_m <= mark_i;
      if (dec_v) fl_sh <= fl_m || (f_ch != '0 && fl_sh);
      if (skp_o && !realign && !idle_i) fl_len <= f_ch + 3'(fl_m || fl_sh);
    end
  end
  always_comb begin
    if (rst_n && f_past) begin
      if (out_valid_o && out_first_o) assert (out_len_o == fl_len);
      // invariants
      assert (len_q == fl_len);
      if (a_qv && aligned_q) assert (a_m_q == fl_m);
      if (aligned_q && f_ch != '0) assert (short_q == fl_sh);
    end
  end

  // ANY received words: in a Data Stream exactly slot_words_i words of flits come between two Ordered Sets (Table
  // 4-21), counted
  // here; and the stream ends only for a reason: a Framing Error, an EIEOS or EIOS in a slot, Electrical Idle or
  // Recovery.
  // An EIEOS in a slot, also a false one, gives eieos_o only; p6_rx_deskew reports it (stream_end_o, FV-12)
  logic f_rec, f_start, f_sds;                  // f_sds: an SDS came; no TS, EIEOS, EIOS or SKP since
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) {f_rec, f_start, f_sds} <= '0;
    else begin
      f_rec   <= recover_i;
      f_start <= skp_o && f_sds;
      if (idle_i || realign) f_sds <= 1'b0;
      else if (sds_o) f_sds <= 1'b1;
      else if (eieos_o || eios_o || skp_o || (dec_v && unit_start && ut == R_TS)) f_sds <= 1'b0;
    end
  end
  logic [10:0] f_nw, f_slot;                    // words of flits since the last Ordered Set of the stream
  logic f_st, f_end;
  always_ff @(posedge clk) f_slot <= slot_words_i;
  // the width in use changes in a slot (L0p)
  always_comb if (f_past && stream_q) assume (slot_words_i == f_slot);
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_nw  <= '0;
      f_st  <= 1'b0;
      f_end <= 1'b0;
    end else begin
      f_st  <= stream_q;
      f_end <= idle_i || recover_i || (dec_v && (framing_err_o || (unit_start && (ut == R_EIEOS || ut == R_EIOS))));
      if (skp_o) f_nw <= '0;
      else if (dec_v && ut == R_FLIT) f_nw <= f_nw + 11'd1;
    end
  end
  always_comb begin
    if (rst_n && f_past) begin
      if (stream_q && aligned_q) assert (f_nw == words_q);
      if (stream_q) assert (aligned_q);
      if (ut_q != R_SKP) assert (pos_q <= 3'd1);
      if (dec_v && stream_q && unit_start && f_nw != slot_words_i) assert (ut == R_FLIT && out_valid_o);
      if (dec_v && stream_q && unit_start && f_nw == slot_words_i) assert (ut != R_FLIT);
      if (dec_v && ut == R_FLIT) assert (stream_q || pos_q == 3'd1);       // recover_i can fall into a unit of 2 words
      if (f_st && !stream_q) assert (f_end);
      if (f_st && aligned_q == 1'b0) assert (!stream_q);
      // it starts only at the end of a SKP Ordered Set with an SDS before it and no TS, EIEOS or EIOS in between, and
      // not
      // while recover_i is 1. LIMIT: the SDS may be from before recover_i, and a broken Ordered Set may be in between
      assert (f_sds == sds_seen_q);
      if (!f_st && stream_q) assert (f_start);
      if (f_rec) assert (!stream_q);
    end
  end

  // First alignment, with an own search: position fa_e in the received bits is chosen freely, and the 128 bits from
  // there on
  // are compared with an EIEOS as they come. fa_tot: bits received; fa_fresh: bits since Electrical Idle or reset
  logic [13:0] fa_e, fa_tot, fa_since;
  logic [8:0] fa_fresh;
  logic fa_mis_q, fa_mis, fa_run, fa_done, fa_own, fa_mine;
  logic [127:0] fa_h;                           // the last two words
  always_ff @(posedge clk) fa_e <= fa_e;
  assign fa_since = fa_tot - fa_e;              // bits from fa_e to the end of the last word (negative: not begun)
  function automatic logic fa_bit(input logic [13:0] r);   // bit r of an EIEOS (§4.2.5.3)
    fa_bit = r >= 14'd64;
  endfunction
  logic fa_begin;
  assign fa_begin = fa_since == '0 || fa_since > 14'd16320;                    // fa_e is in the word that comes
  always_comb begin
    fa_mis = fa_mis_q && !fa_begin;
    for (int i = 0; i < 64; i++)
      if (14'(fa_since + 14'(i)) < 14'd128 && word_i[i] != fa_bit(14'(fa_since + 14'(i)))) fa_mis = 1'b1;
  end
  assign fa_done = valid_i && fa_run && !fa_e[0] && fa_since >= 14'd66 && fa_since <= 14'd128 && !fa_mis;
  assign fa_own = fa_done && 14'(fa_fresh) >= fa_since;                        // no bit from before Electrical Idle
  assign fa_mine = fa_e == 14'(fa_tot + 14'(hit_off) * 14'd2 - 14'd128);             // the place the RTL aligns to
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      fa_tot   <= '0;
      fa_fresh <= '0;
      fa_mis_q <= 1'b0;
      fa_run   <= 1'b0;
      fa_h     <= '0;
    end else begin
      if (idle_i) fa_fresh <= '0;
      else if (valid_i) fa_fresh <= fa_fresh >= 9'd256 ? fa_fresh : fa_fresh + 9'd64;
      if (valid_i) begin
        fa_tot   <= fa_tot + 14'd64;
        fa_mis_q <= fa_mis;
        fa_h     <= {word_i, fa_h[127:64]};
        if (fa_begin) fa_run <= 1'b1;
        else if (fa_since > 14'd192) fa_run <= 1'b0;
      end
    end
  end
  logic fa_hm;                                  // the same comparison, over the last two words
  always_comb begin
    fa_hm = 1'b0;
    for (int j = 0; j < 128; j++)
      if (14'(fa_since - 14'd128 + 14'(j)) < 14'd128
          && fa_h[j] != fa_bit(14'(fa_since - 14'd128 + 14'(j)))) fa_hm = 1'b1;
  end
  logic fa_one, fa_two;                         // at least one, two words since reset
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) {fa_one, fa_two} <= '0;
    else if (valid_i) {fa_one, fa_two} <= {1'b1, fa_one};
  end
  logic [13:0] fa_next;                         // where the next word of the parser has to start
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) fa_next <= '0;
    else if (realign) fa_next <= fa_tot + 14'(hit_off) * 14'd2;
    else if (f_take) fa_next <= fa_next + 14'd64;
  end
  always_comb begin
    if (rst_n && f_past) begin
      // aligned only to an EIEOS that was received whole. One case is left out: in the second word after reset the
      // zeros
      // of the EIEOS can be the reset value of w2_q; the ones have come. LIMIT: after Electrical Idle the zeros can be
      // from a word before it (v1_q asks for one word only)
      if (realign && fa_mine && fa_two) assert (fa_done);
      if (realign && fa_mine) assert (fa_done || (fa_tot == 14'd64 && fa_h[127:64] >> {hit_off,
          1'b0} == '1 >> {hit_off, 1'b0}));
      // the first one is not missed, at any offset
      if (fa_own && !aligned_q && !idle_i) assert (realign && fa_mine);
      // the first word is cut right behind the EIEOS, then one after the other
      if (aligned_q) assert (14'(fa_tot - 14'd64 + 14'(off_q) * 14'd2) == fa_next);
      // invariants
      assert ({w1_q, w2_q} == fa_h && (fa_fresh != '0) == v1_q);
      if (fa_run && fa_since >= 14'd1 && fa_since <= 14'd128) assert (fa_mis_q == fa_hm);
      if (fa_two && fa_since >= 14'd1 && fa_since <= 14'd128) assert (fa_run);
      if (fa_two) assert (fa_one);
      if (!fa_one) assert (fa_h == '0);
      assert (fa_tot[5:0] == '0 && fa_fresh[5:0] == '0);
      if (!fa_two) assert (fa_tot == (fa_one ? 14'd64 : 14'd0) && fa_h[63:0] == '0);
      if (fa_one && fa_since >= 14'd1 && fa_since <= 14'd64) assert (fa_run);
      if (fa_fresh != '0) assert (fa_one);
    end
  end

`endif

endmodule
