// Receive path of one Lane at 64 GT/s (1b/1b, PAM4), after the elastic buffer: one raw word of 32
// levels (8 symbols) per PCLK, level of UI u in bits [2u+1:2u].
//
// Block alignment (§4.2.3.1.6): while Unaligned, every even bit offset is searched for an exact
// EIEOS (32 UIs of level 0 then 32 UIs of level 3, Table 4-38); a hit sets the alignment (Aligned).
// In Aligned, an exact EIEOS at another offset moves the alignment when shift_ok_i (Recovery.RcvrLock).
// In a Data Stream (Locked) the alignment does not move. Electrical Idle goes back to Unaligned.
//
// Units are parsed one word late, so that both words of a 16-byte Block are seen at its first word:
//   outside a Data Stream (§4.2.3.1.5):
//     EIEOS  2 words: >= 5 of the first 8 bytes 00h, >= 5 of the next 8 FFh, symbol 0 or 8 matching
//     SKP    >= 5 of the first 8 bytes match F0h 0Fh F0h 0Fh .., and symbol 0 = F0h or symbol 8 =
//            F0h / FFh; each next 8-byte chunk: >= 5 bytes of SKP_END (FFh F0h 00h F0h) or the 5th
//            chunk -> one more chunk (the PHY payload) ends it (24 to 56 bytes, §4.2.8.3)
//     EIOS   2 words, >= 5 of the first 8 bytes match 0Fh F0h .. and symbol 0 or 8 = 0Fh
//     SDS    2 words, >= 5 of the first 8 bytes match B1h C6h C6h C6h ..; an SDS followed by a SKP
//            starts the Data Stream (§4.2.5.7)
//     TS     any other Block: TS0 / TS1 / TS2, checked per half (§4.2.5.1)
//   in a Data Stream: flits of flit_words_i words; after os_flits_i flits an Ordered Set slot
//     (§4.2.3.2): SKP (the stream goes on), EIEOS or EIOS (the stream ends), anything else is a
//     Framing Error (the stream ends, framing_err_o)
// Decoding: p6_pam4_dec (precoding, Gray code, half scrambling), then p6_scrambler (per-Lane LFSR;
// not advanced by SKP and EIEOS, re-seeded after an EIEOS, §4.2.2.4).
// TS: a half is valid when its symbol 0 is a TS0/TS1/TS2 identifier, symbols 0-7 pass the parity
// check (TS0: odd bits) and symbol 7 was not a DC Balance pattern (00h / FFh) on the wire; the TS
// is reported when either half is valid, from the valid half (half 0 first). After recover_i TS
// are ignored until an EIEOS (§4.2.3.1.6).
// Deskew output: every word but SKP words, decoded (sym_t.k = 1 outside the Data Stream), marked at
// the first word after an EIEOS or a group of back-to-back EIEOS (so a Lane that locks on the last one
// marks the same word as the others), with its arrival time in symbol times (word count x 8 + offset).
module p6_rx64_lane
  import p6_mac_pkg::*;
(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        valid_i,
    input  logic [63:0] word_i,
    input  logic        idle_i,
    input  logic        precode_i,
    input  logic [22:0] seed_i,
    input  logic [9:0]  os_flits_i,    // flits between Ordered Sets (Table 4-21)
    input  logic [5:0]  flit_words_i,  // words per flit per Lane (32 / width)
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
  logic [10:0] cnt_q;                // raw words received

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
  runit_t ut_q, ut;
  logic [2:0] pos_q, pos;
  logic last_q;                      // SKP: the next word is the last one
  logic [1:0] tsk_q, tsk;            // TS kind of the current Block (from its valid half)
  logic [9:0] flits_q;
  logic [5:0] fw_q;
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
      if (stream_q && flits_q != os_flits_i) ut = R_FLIT;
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
      end else pos = pos_q + 3'd1;
    end else if (ut == R_FLIT) begin
      pos = (6'(pos_q) == fw_q - 6'd1) ? '0 : pos_q + 3'd1;
    end else begin
      pos = (pos_q == 3'd1) ? '0 : 3'd1;
      if (pos_q == 3'd1) begin
        eieos_ev = ut == R_EIEOS;
        eios_ev = ut == R_EIOS;
        sds_ev = ut == R_SDS;
      end
    end
  end

  // flit words: pos counts words of a flit up to 32 (x1), wider than the 3-bit pos of other units
  logic [5:0] fpos_q;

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

  logic dec_v;
  assign dec_v = a_qv && !skip_q;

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
      a_qv       <= 1'b0;
      skip_q     <= 1'b0;
      ut_q       <= R_TS;
      pos_q      <= '0;
      fpos_q     <= '0;
      last_q     <= 1'b0;
      tsk_q      <= '0;
      flits_q    <= '0;
      fw_q       <= 6'd8;
      sds_seen_q <= 1'b0;
      mk_q       <= 1'b0;
      ign_ts_q   <= 1'b0;
      h0_q       <= '0;
      h0dc_q     <= 1'b0;
    end else begin
      if (valid_i) begin
        w1_q  <= word_i;
        w2_q  <= w1_q;
        v1_q  <= 1'b1;
        cnt_q <= cnt_q + 11'd1;
      end
      fw_q <= flit_words_i;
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
      a_q    <= a_d;
      a_qv   <= a_dv;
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
        if (ut == R_FLIT) begin
          fpos_q <= (fpos_q == fw_q - 6'd1) ? '0 : fpos_q + 6'd1;
          pos_q  <= (fpos_q == fw_q - 6'd1) ? '0 : 3'd1;
          if (fpos_q == fw_q - 6'd1) flits_q <= flits_q + 10'd1;
        end else begin
          pos_q  <= pos;
          fpos_q <= '0;
        end
        if (ut == R_TS && pos_q == 3'd0) begin
          h0_q   <= dec;
          h0dc_q <= a_q[63:56] == 8'h00 || a_q[63:56] == 8'hFF;
        end
        // Data Stream: an SDS then a SKP start it; an Ordered Set slot other than SKP ends it
        if (sds_ev) sds_seen_q <= 1'b1;
        else if (eieos_ev || eios_ev || (unit_start && ut == R_TS)) sds_seen_q <= 1'b0;
        if (skp_end) begin
          flits_q <= '0;
          if (sds_seen_q && !stream_q) stream_q <= 1'b1;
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
  assign out_stamp_o   = {cnt_q[7:0], 3'b000} + 11'(off_q[4:2]);
  always_comb begin
    for (int k = 0; k < 8; k++) out_o[k] = '{err: 1'b0, k: ut != R_FLIT, d: dec[8*k+:8]};
  end

endmodule
