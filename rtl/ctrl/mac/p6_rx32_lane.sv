// Receive path of one Lane at 32 GT/s (128b/130b, NRZ), after the elastic buffer: 64 raw serial bits
// per word, bit 0 first in time, at most one word per clock.
//
// Block alignment (§4.2.2.2.1): the exact 130-bit EIEOS Block (Sync Header 01b, then 32 zeros, 32 ones,
// 32 zeros, 32 ones; Table 4-37) is searched at every bit offset. Unaligned: a hit sets the alignment.
// Aligned: a hit that is not on the current Block boundary moves it. Locked (Data Stream): never moved.
// Electrical Idle, an undefined Sync Header (00b, 11b) or a SKP without an end goes back to Unaligned.
//
// A bit buffer turns the words into Blocks, taken in halves of 8 symbols (66 bits with the Sync Header,
// then 64). A SKP Ordered Set is 8, 12, 16, 20 or 24 symbols long (§4.2.8.2): its SKP_END / SKP_END_CTL
// is looked for at symbols 4, 8, 12, 16 and 20, and its last part may be only 4 symbols.
// Outside a Data Stream symbol 0 gives the kind of Ordered Set (EIOS: symbols 0-3, §4.2.5.3); an SDS
// followed by a Control SKP starts a Data Stream (§4.2.3.4.5). In a Data Stream:
// slot_blks_i Data Blocks, then an Ordered Set slot (Table 4-21): a SKP (the stream goes on), an EIEOS or an EIOS
// (it ends). Anything else is a Framing Error (§4.2.2.3.4): framing_err_o, and the stream ends.
// Decoding: precoding undone (Figure 4-20, previous bit 1b at each Block boundary), then the per-Lane
// scrambler (not advanced by a SKP, re-seeded after an EIEOS, §4.2.2.4).
// A TS1 is valid with the right parity bit (Table 4-25) and a TS1 / TS2 with its identifier in symbols
// 10-13. After recover_i TS are ignored until an EIEOS (§4.2.2.2.1).
// Deskew outputs: every half Block except SKP; the marker is the first one after an EIEOS or a group of
// back-to-back EIEOS, so a Lane that locks on the last EIEOS of a group marks the same word as the others.
module p6_rx32_lane
  import p6_mac_pkg::*;
  import p6_fields_pkg::*;
(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        valid_i,
    input  logic [63:0] word_i,
    input  logic        idle_i,
    input  logic        precode_i,
    input  logic [22:0] seed_i,
    input  logic [8:0]  slot_blks_i,  // Data Blocks between two Ordered Set slots (Table 4-21)
    input  logic        recover_i,    // pulse: the LTSSM entered Recovery
    // status and events
    output logic        aligned_o,
    output logic        stream_o,
    output logic        ts_valid_o,
    output ts32_t       ts_o,
    output logic        eieos_o,
    output logic        eios_o,
    output logic        sds_o,
    output logic        skp_o,
    output logic        framing_err_o,
    // to the deskew logic
    output logic        out_valid_o,
    output sym_t  [7:0] out_o,
    output logic        out_marker_o,
    output logic        out_first_o,  // first word of the Data Stream after a SKP Ordered Set
    output logic        out_eios_o,   // this word is part of an EIOS
    output logic [10:0] out_stamp_o   // arrival time in symbol times
);

  typedef enum logic [2:0] {
    R_TS    = 3'd0,
    R_EIEOS = 3'd1,
    R_SKP   = 3'd2,
    R_EIOS  = 3'd3,
    R_SDS   = 3'd4,
    R_DATA  = 3'd5,
    R_OTHER = 3'd6   // not a known Ordered Set, or data outside a Data Stream: ignored
  } runit_t;

  localparam int unsigned BW = 256;  // bit buffer

  // ---------------------------------------------------------------- EIEOS search
  localparam logic [129:0] EIEOS_BLK = {{2{32'hFFFF_FFFF, 32'h0}}, SYNC_OS};
  logic [63:0] p1_q, p2_q;
  logic p3_q;                        // the last bit of the word before p2_q
  logic [1:0] pv_q;                  // words seen since Electrical Idle (up to 2)
  logic [192:0] win;
  logic hit;
  logic [5:0] hit_s;                 // start of the EIEOS in win
  assign win = {word_i, p1_q, p2_q, p3_q};
  always_comb begin
    hit = 1'b0;
    hit_s = '0;
    for (int s = 0; s < 64; s++) begin
      if (win[s+:130] == EIEOS_BLK) begin
        hit = valid_i && pv_q[1] && !idle_i;
        hit_s = 6'(s);
      end
    end
  end

  // ---------------------------------------------------------------- bit buffer
  logic [BW-1:0] buf_q, buf_d;
  logic [8:0] lvl_q, lvl_d;          // bits in the buffer
  logic [13:0] tail_q, tail_d;       // bits received (modulo 2^14)
  logic [13:0] head;                 // position of the first bit in the buffer
  logic [6:0] use_n;                 // bits taken this clock: 66, 64, 32 or 0
  logic aligned_q, stream_q;
  logic realign, lose;
  assign head = tail_q - 14'(lvl_q);
  assign tail_d = tail_q + (valid_i ? 14'd64 : 14'd0);

  // Is the hit on the parser's Block boundaries? All its bits have just arrived, so the parser is in the
  // EIEOS already, right before it, or in the Block before it. During a SKP the end is not known: no
  // move then (the second EIEOS of the pair is checked 130 bits later).
  logic [13:0] hit_pos, blk_q;       // start of the EIEOS / of the current Block
  logic second_q;                    // the next half is not the first one of a Block
  runit_t ut_q, ut;
  logic on_grid;
  assign hit_pos = tail_d - 14'd193 + 14'(hit_s);
  always_comb begin
    if (!second_q) on_grid = hit_pos == head || hit_pos == head + 14'd130;
    else on_grid = hit_pos == blk_q || hit_pos == blk_q + 14'd130 || ut_q == R_SKP;
  end
  assign realign = hit && !stream_q && (!aligned_q || !on_grid);

  // ---------------------------------------------------------------- parser
  logic go;                          // a half Block is taken this clock
  logic [1:0] hdr;
  logic [63:0] raw;                  // its symbols
  logic [8:0] blks_q;                // Data Blocks since the last Ordered Set of the Data Stream
  logic first_q;
  logic [4:0] skpn_q;                // SKP: symbols taken so far
  logic sds_q, ign_ts_q, mk_q;       // prior Block: SDS; TS ignored; prior Block (but SKP): EIEOS
  logic slot, bad, frame_err, last, ctl;

  assign go = aligned_q && lvl_q >= (second_q ? 9'd64 : 9'd66);
  assign hdr = buf_q[1:0];
  assign raw = second_q ? buf_q[63:0] : buf_q[65:2];
  assign slot = stream_q && blks_q == slot_blks_i;

  function automatic logic is_end(input logic [7:0] b);
    is_end = b == SKP_END || b == SKP_END_CTL;
  endfunction

  always_comb begin
    ut = ut_q;
    bad = 1'b0;
    frame_err = 1'b0;
    last = second_q;
    ctl = 1'b0;
    use_n = second_q ? 7'd64 : 7'd66;
    if (!second_q) begin
      if (hdr == SYNC_DATA) ut = stream_q && !slot ? R_DATA : R_OTHER;
      else if (raw[7:0] == SKP_32G) ut = R_SKP;
      else if (raw[7:0] == 8'h00) ut = R_EIEOS;
      else if (raw[31:0] == {4{EIOS_128B}}) ut = R_EIOS;
      else if (raw[7:0] == SDS_32G_ID) ut = R_SDS;
      else if (raw[7:0] == TS1_ID_128B || raw[7:0] == TS2_ID_128B) ut = R_TS;
      else ut = R_OTHER;
      bad = hdr[0] == hdr[1];                                    // undefined Sync Header
      if (stream_q) begin
        if (slot) frame_err = bad || !(ut inside {R_SKP, R_EIEOS, R_EIOS});
        else frame_err = ut != R_DATA || bad;
      end
    end
    if (ut == R_SKP) begin
      last = 1'b0;
      if (!second_q) begin
        if (is_end(raw[39:32])) begin                            // 8 symbols
          last = 1'b1;
          ctl = raw[39:32] == SKP_END_CTL;
        end
      end else if (is_end(raw[7:0])) begin                       // 12 or 20: 4 more symbols
        last = 1'b1;
        ctl = raw[7:0] == SKP_END_CTL;
        use_n = 7'd32;
      end else if (is_end(raw[39:32])) begin                     // 16 or 24: 8 more
        last = 1'b1;
        ctl = raw[39:32] == SKP_END_CTL;
      end else if (skpn_q == 5'd16) begin                        // no end by symbol 20
        bad = 1'b1;
        frame_err = stream_q;
      end
    end
    if (!go) use_n = '0;
  end
  // Unaligned again: undefined Sync Header, SKP without an end, or a buffer overrun (only SKPs in a row
  // that no Transmitter sends can cause it)
  assign lose = (go && bad) || lvl_q > 9'(BW - 64);

  always_comb begin
    logic [5:0] rem;
    rem = 6'd63 - hit_s;                                         // bits after the EIEOS
    buf_d = buf_q >> use_n;
    lvl_d = lvl_q - 9'(use_n);
    if (valid_i) begin
      buf_d = buf_d | (BW'(word_i) << lvl_d);
      lvl_d = lvl_d + 9'd64;
    end
    if (realign) begin
      buf_d = BW'(word_i >> (7'd64 - 7'(rem)));
      lvl_d = 9'(rem);
    end else if (!aligned_q || lose || idle_i) begin
      buf_d = '0;
      lvl_d = '0;
    end
  end

  // ---------------------------------------------------------------- decoding
  logic [63:0] ks, dec, h0_q;
  logic prev_q, prev_d;
  logic valid_go;
  assign valid_go = go && !realign && !lose && !idle_i;

  /* verilator lint_off PINCONNECTEMPTY */
  p6_scrambler #(
      .NBYTES(8),
      .GEN3  (1'b1)
  ) u_desc (
      .clk       (clk),
      .rst_n     (rst_n),
      .seed_i    (seed_i),
      .load_i    (realign || idle_i),
      .valid_i   (valid_go),
      .data_i    ('0),
      .scramble_i('1),
      .advance_i ((ut == R_SKP || ut == R_EIEOS) ? 8'h00 : 8'hFF),
      .init_i    ((ut == R_EIEOS && second_q) ? 8'h80 : 8'h00),
      .data_o    (ks),
      .lfsr_o    ()
  );
  /* verilator lint_on PINCONNECTEMPTY */

  always_comb begin
    logic p;
    p = second_q ? prev_q : 1'b1;
    dec = raw;
    for (int k = 0; k < 8; k++) begin
      if (ut == R_DATA || (ut == R_TS && (second_q || k != 0))) begin
        for (int j = 0; j < 8; j++) begin
          dec[8*k+j] = raw[8*k+j] ^ ks[8*k+j] ^ (precode_i && p);
          p = raw[8*k+j];
        end
      end
    end
    prev_d = p;
  end

  // ---------------------------------------------------------------- TS check
  logic ts_ok, ts2;
  always_comb begin
    logic [7:0] id;
    ts2 = h0_q[7:0] == TS2_ID_128B;
    id = ts2 ? TS2_ID_SYM : TS1_ID_SYM;
    ts_ok = dec[47:16] == {4{id}};                               // symbols 10-13
    if (!ts2 && ^{h0_q[63:48], dec[15:0]}) ts_ok = 1'b0;         // TS1: even parity, symbols 6-9
  end

  // ---------------------------------------------------------------- registers
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      p1_q      <= '0;
      p2_q      <= '0;
      p3_q      <= 1'b0;
      pv_q      <= '0;
      buf_q     <= '0;
      lvl_q     <= '0;
      tail_q    <= '0;
      blk_q     <= '0;
      aligned_q <= 1'b0;
      stream_q  <= 1'b0;
      second_q  <= 1'b0;
      ut_q      <= R_TS;
      blks_q    <= '0;
      first_q   <= 1'b0;
      skpn_q    <= '0;
      sds_q     <= 1'b0;
      ign_ts_q  <= 1'b0;
      mk_q      <= 1'b0;
      prev_q    <= 1'b1;
      h0_q      <= '0;
    end else begin
      if (valid_i) begin
        p1_q <= word_i;
        p2_q <= p1_q;
        p3_q <= p2_q[63];
        pv_q <= {|pv_q, 1'b1};
      end
      buf_q  <= buf_d;
      lvl_q  <= lvl_d;
      tail_q <= tail_d;
      if (valid_go) begin
        ut_q   <= ut;
        prev_q <= prev_d;
        if (!second_q) begin
          h0_q  <= dec;
          blk_q <= head;
        end
        second_q <= !last;
        skpn_q   <= second_q ? skpn_q + 5'd8 : 5'd8;
        if (last) begin
          sds_q  <= ut == R_SDS;
          if (ut != R_SKP) mk_q <= ut == R_EIEOS;
          if (ut == R_EIEOS) ign_ts_q <= 1'b0;
          if (ut == R_SKP) begin
            blks_q  <= '0;
            first_q <= 1'b1;
            if (sds_q && ctl) stream_q <= 1'b1;
          end
          if (ut == R_DATA) blks_q <= blks_q + 9'd1;
        end
        if (ut == R_DATA) first_q <= 1'b0;
        if (!second_q && slot && ut != R_SKP) stream_q <= 1'b0;
      end
      if (go && frame_err) stream_q <= 1'b0;
      if (realign) begin
        aligned_q <= 1'b1;
        second_q  <= 1'b0;
        sds_q     <= 1'b0;
        mk_q      <= 1'b1;
        ign_ts_q  <= 1'b0;
      end else if (idle_i || lose) begin
        aligned_q <= 1'b0;
        stream_q  <= 1'b0;
        second_q  <= 1'b0;
        sds_q     <= 1'b0;
        mk_q      <= 1'b0;
      end
      if (idle_i) pv_q <= '0;
      if (recover_i) begin
        stream_q <= 1'b0;
        ign_ts_q <= 1'b1;
      end
    end
  end

  // ---------------------------------------------------------------- outputs
  assign aligned_o     = aligned_q;
  assign stream_o      = stream_q;
  assign ts_valid_o    = valid_go && ut == R_TS && last && ts_ok && !ign_ts_q;
  assign ts_o          = '{ts2: ts2, sym: {dec[15:0], h0_q[63:8]}};
  assign eieos_o       = realign || (valid_go && ut == R_EIEOS && last);
  assign eios_o        = valid_go && ut == R_EIOS && last;
  assign sds_o         = valid_go && ut == R_SDS && last;
  assign skp_o         = valid_go && ut == R_SKP && last;
  assign framing_err_o = go && frame_err && !idle_i;
  assign out_valid_o   = valid_go && ut != R_SKP;
  assign out_marker_o  = mk_q && !second_q && ut != R_EIEOS && ut != R_SKP;
  assign out_first_o   = first_q && ut == R_DATA;
  assign out_eios_o    = ut == R_EIOS;
  assign out_stamp_o   = head[13:3];
  always_comb begin
    for (int k = 0; k < 8; k++) out_o[k] = '{err: 1'b0, k: ut != R_DATA, d: dec[8*k+:8]};
  end

endmodule
