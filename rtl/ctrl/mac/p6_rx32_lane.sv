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
// Electrical Idle right behind an EIOS: the Transmitter may stop in symbols 14-15 (§4.2.5.3), and p6_rx_skp_drop takes out
// 32 bits and may drop the last 32. The first half may then be incomplete, or still wait in the buffer when idle_i comes.
// Its Sync Header and symbols 0-3 are enough: eios_o comes in the first clock of idle_i.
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
  logic [7:0] now_q;                 // clocks: the arrival time, the same on every Lane
  logic [10:0] adj_q;                // arrival time (symbol times) of a bit minus its position / 8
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
  logic eios_left;                   // an EIOS not taken yet: at the head of the buffer, or behind the half there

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

  assign eios_left = (go ? last : !second_q) && lvl_q >= 9'(use_n) + 9'd34 &&
                     34'(buf_q >> use_n) == {{4{EIOS_128B}}, SYNC_OS};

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
      now_q     <= '0;
      adj_q     <= '0;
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
      now_q <= now_q + 8'd1;
      if (valid_i) begin
        p1_q <= word_i;
        p2_q <= p1_q;
        p3_q <= p2_q[63];
        pv_q <= {|pv_q, 1'b1};
        adj_q <= {now_q, 3'b000} - tail_d[13:3];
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
        ut_q      <= R_TS;                                       // no Block yet (eios_o looks at the last one)
        second_q  <= 1'b0;
        sds_q     <= 1'b0;
        mk_q      <= 1'b1;
        ign_ts_q  <= 1'b0;
      end else if (idle_i || lose) begin
        aligned_q <= 1'b0;
        ut_q      <= R_TS;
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
  assign eios_o        = (valid_go && ut == R_EIOS && !second_q) ||
                         (idle_i && aligned_q && !lose && ut_q != R_EIOS &&
                          (eios_left || (go && ut == R_EIOS && !second_q)));
  assign sds_o         = valid_go && ut == R_SDS && last;
  assign skp_o         = valid_go && ut == R_SKP && last;
  assign framing_err_o = go && frame_err && !idle_i;
  assign out_valid_o   = valid_go && ut != R_SKP;
  assign out_marker_o  = mk_q && !second_q && ut != R_EIEOS && ut != R_SKP;
  assign out_first_o   = first_q && ut == R_DATA;
  assign out_eios_o    = ut == R_EIOS;
  assign out_stamp_o   = head[13:3] + adj_q;
  always_comb begin
    for (int k = 0; k < 8; k++) out_o[k] = '{err: 1'b0, k: ut != R_DATA, d: dec[8*k+:8]};
  end

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_rx_hs_lanes.sby, rx32): received bits are free; the scrambler is a black box ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);

  // 34 received bits from position f_p (chosen freely) on: Sync Header and symbols 0-3 of a Block that starts there. They are
  // taken from word_i, apart from the buffer.
  localparam logic [33:0] F_EIOS = {{4{8'h66}}, 2'b01};      // Tables 4-15 and 4-32: Ordered Set Block, EIOS
  logic [13:0] f_p;
  always_ff @(posedge clk) f_p <= f_p;
  logic [33:0] f_bits;
  // f_p from the end of the bits received; bits received from f_p on; f_p in the buffer; all 34 have come (and not longer
  // ago than 2^13 bits)
  logic [13:0] f_in, f_come, f_at;
  logic f_all;
  assign f_in = f_p - tail_q;
  assign f_come = tail_q - f_p;
  assign f_at = f_p - head;
  assign f_all = f_come >= 14'd34 && f_come <= 14'd8192;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_bits <= '0;
    else if (valid_i) begin
      if (f_in < 14'd64) f_bits <= 34'(word_i >> f_in[5:0]);
      else if (f_come < 14'd34) f_bits <= f_bits | 34'(98'(word_i) << f_come[5:0]);
    end
  end

  logic [13:0] f_claim;                         // start of the Block that eios_o is for
  assign f_claim = !second_q && 34'(buf_q) == F_EIOS && lvl_q >= 9'd34 ? head : head + 14'(use_n);
  logic f_rep, f_after;                         // eios_o was given for this Block; for the Block before the next one
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_rep   <= 1'b0;
      f_after <= 1'b0;
    end else begin
      if (eios_o && f_claim == f_p) f_rep <= 1'b1;
      else if (14'(tail_d - f_p) > 14'd8192 || tail_d == f_p) f_rep <= 1'b0;       // the position comes again
      if (realign || !aligned_q || idle_i || lose) f_after <= 1'b0;
      else if (valid_go && !second_q) f_after <= eios_o;
    end
  end
  // Block starts the parser knows of: the head of the buffer, or the end of the half that is taken now
  logic f_start;
  assign f_start = aligned_q && !lose && ((!second_q && f_p == head) || (go && last && f_p == head + 14'(use_n)));
  logic [33:0] f_mask;
`ifdef BUF_ONLY
  localparam bit F_BUF = 1'b1;
`else
  localparam bit F_BUF = 1'b0;
`endif
  logic [255:0] f_sh;
  always_comb begin
    f_mask = f_come >= 14'd34 ? '1 : (34'd1 << f_come[5:0]) - 34'd1;
    f_sh = buf_q >> f_at[7:0];
    if (rst_n && f_past && !F_BUF) begin
      // no eios_o without the Sync Header and symbols 0-3 of an EIOS at a Block boundary, all received
      if (eios_o) assert (aligned_q && (f_claim == head ? !second_q : last));
      if (eios_o && f_claim == f_p) assert (f_all && f_bits == F_EIOS && f_start);
      // one for each EIOS
      if (eios_o && f_claim == f_p) assert (!f_rep);
      // with Electrical Idle, an EIOS that has come and is next is never missed (a second one right behind the first one
      // gives no pulse of its own)
      if (idle_i && f_start && f_all && f_bits == F_EIOS && !f_rep && !f_after) assert (eios_o);
      // invariants
      if (f_rep) assert (f_come >= 14'd1 && f_come <= 14'd8192);
      if (f_rep && aligned_q && !second_q) assert (f_p != head && f_at >= 14'd8192);
      if (f_rep && aligned_q && second_q) assert (f_p == blk_q || 14'(f_p - blk_q) >= 14'd8192);
      if (aligned_q && second_q) assert (skpn_q == 5'd8 || (skpn_q == 5'd16 && ut_q == R_SKP));
      if (aligned_q && second_q) assert (14'(head - blk_q) == (skpn_q == 5'd8 ? 14'd66 : 14'd130));
      if (!aligned_q) assert (lvl_q == '0 && !second_q);
      if (aligned_q) assert (f_after == (ut_q == R_EIOS));
      if (!aligned_q) assert (!f_after);
    end
  end

  // The EIEOS search is cut out of the proof: any hit, at any offset, in a clock in which there can be one. The .sby file
  // connects f_hit to hit and f_hit_s to hit_s.
  (* keep *) logic f_hit;
  (* keep *) logic [5:0] f_hit_s;
  always_comb if (f_hit) assume (valid_i && pv_q[1] && !idle_i);

`ifdef BUF_ONLY
  // Task rx32buf: one received bit, position chosen freely, is at its place in the buffer; behind the last one all is 0.
  // Every position is covered, so this gives the assumption of the other task below, bit by bit.
  logic f_bit;
  always_ff @(posedge clk) if (valid_i && f_in < 14'd64) f_bit <= word_i[f_in[5:0]];
  always_comb begin
    if (rst_n && f_past) begin
      assert (lvl_q <= 9'd255);
      if (f_at < 14'(lvl_q)) assert (buf_q[f_at[7:0]] == f_bit);
      if (f_at >= 14'(lvl_q) && f_at < 14'd256) assert (!buf_q[f_at[7:0]]);
    end
  end
`else
  // Proven in task rx32buf: the buffer holds the received bits
  always_comb begin
    if (rst_n && f_past) begin
      assume (lvl_q <= 9'd255);
      if (f_at < 14'(lvl_q)) assume (((34'(f_sh) ^ f_bits) & f_mask) == '0);
      assume ((buf_q >> lvl_q) == '0);
      if (f_come < 14'd34 && f_come != '0) assert ((f_bits & ~f_mask) == '0);
    end
  end
`endif

  always_ff @(posedge clk) begin
    if (rst_n && f_past) begin
      cover (eios_o && idle_i && go);
      cover (eios_o && idle_i && !go);
      cover (eios_o && !idle_i);
    end
  end

`ifndef BUF_ONLY
  // ANY received bits: in a Data Stream exactly slot_blks_i Data Blocks come between two Ordered Sets (Table 4-21),
  // counted here;
  // and the stream ends only for a reason: a Framing Error, an EIEOS or EIOS in a slot, loss of Block alignment
  // (aligned_o),
  // Electrical Idle or Recovery. An EIEOS in a slot, also a false one, gives eieos_o only; p6_rx_deskew reports it
  // (stream_end_o, FV-12)
  logic f_rec, f_start2, f_sds;                 // f_sds: the Ordered Set before this one was an SDS
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) {f_rec, f_start2, f_sds} <= '0;
    else begin
      f_rec    <= recover_i;
      f_start2 <= skp_o && f_sds;
      if (idle_i || realign || lose) f_sds <= 1'b0;
      else if (sds_o) f_sds <= 1'b1;
      else if (valid_go && last) f_sds <= 1'b0;
    end
  end
  logic [8:0] f_nb, f_slb;
  logic f_str, f_ends;
  always_ff @(posedge clk) f_slb <= slot_blks_i;
  // the width in use changes in a slot (L0p)
  always_comb if (f_past && stream_q) assume (slot_blks_i == f_slb);
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_nb   <= '0;
      f_str  <= 1'b0;
      f_ends <= 1'b0;
    end else begin
      f_str  <= stream_q;
      f_ends <= idle_i || recover_i || lose || framing_err_o || (valid_go && !second_q && (ut == R_EIEOS
          || ut == R_EIOS));
      if (skp_o) f_nb <= '0;
      else if (valid_go && last && ut == R_DATA) f_nb <= f_nb + 9'd1;
    end
  end
  always_comb begin
    if (rst_n && f_past) begin
      if (stream_q) assert (f_nb == blks_q && aligned_q);
      if (valid_go && stream_q && !second_q && f_nb != slot_blks_i && !framing_err_o) assert (ut == R_DATA
          && out_valid_o);
      if (valid_go && stream_q && !second_q && f_nb == slot_blks_i) assert (ut != R_DATA);
      if (f_str && !stream_q) assert (f_ends);
      // it starts only at the end of a SKP Ordered Set right behind an SDS, and not while recover_i is 1.
      // LIMIT: the SDS may be from before recover_i
      assert (f_sds == sds_q);
      if (!f_str && stream_q) assert (f_start2);
      if (f_rec) assert (!stream_q);
    end
  end
`endif

`ifdef P6_F_ALIGN      // task rx32al: the real search
  // First alignment, with an own search: position fa_e in the received bits is chosen freely, and the 130 bits from
  // there on
  // are compared with an EIEOS as they come. fa_tot: bits received; fa_fresh: bits since Electrical Idle or reset
  logic [13:0] fa_e, fa_tot, fa_since;
  logic [8:0] fa_fresh;
  logic fa_mis_q, fa_mis, fa_run, fa_done, fa_own, fa_mine;
  logic [127:0] fa_h;                           // the last two words
  always_ff @(posedge clk) fa_e <= fa_e;
  assign fa_since = fa_tot - fa_e;              // bits from fa_e to the end of the last word (negative: not begun)
  function automatic logic fa_bit(input logic [13:0] r);   // bit r of an EIEOS (§4.2.5.3)
    fa_bit = r == 14'd0 || (r > 14'd1 && ((r - 14'd2) & 14'd32) != '0);
  endfunction
  logic fa_begin;
  assign fa_begin = fa_since == '0 || fa_since > 14'd16320;                    // fa_e is in the word that comes
  always_comb begin
    fa_mis = fa_mis_q && !fa_begin;
    for (int i = 0; i < 64; i++)
      if (14'(fa_since + 14'(i)) < 14'd130 && word_i[i] != fa_bit(14'(fa_since + 14'(i)))) fa_mis = 1'b1;
  end
  assign fa_done = valid_i && fa_run && fa_since >= 14'd66 && fa_since <= 14'd129 && !fa_mis;
  assign fa_own = fa_done && 14'(fa_fresh) >= fa_since;                        // no bit from before Electrical Idle
  assign fa_mine = fa_e == hit_pos;             // the place the RTL aligns to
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
      if (14'(fa_since - 14'd128 + 14'(j)) < 14'd130
          && fa_h[j] != fa_bit(14'(fa_since - 14'd128 + 14'(j)))) fa_hm = 1'b1;
  end
  logic [1:0] fa_nw;                            // words since reset, up to 3
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) fa_nw <= '0;
    else if (valid_i && fa_nw != 2'd3) fa_nw <= fa_nw + 2'd1;
  logic [13:0] fa_end;
  logic fa_rl;                                  // aligned with the last clock, behind the EIEOS
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) {fa_rl, fa_end} <= '0;
    else begin
      fa_rl  <= realign && !idle_i;
      fa_end <= hit_pos + 14'd130;
    end
  end
  always_comb begin
    if (rst_n && f_past) begin
      // aligned only to an EIEOS that was received whole, with its Sync Header
      if (realign && fa_mine) assert (fa_done);
      // the first one is not missed, at any offset
      if (fa_own && !aligned_q && !idle_i) assert (realign && fa_mine);
      // the first Block starts right behind the EIEOS
      if (fa_rl) assert (aligned_q && !second_q && head == fa_end);
      // invariants
      assert (tail_q == fa_tot && {p1_q, p2_q} == fa_h);
      assert (pv_q == {fa_fresh >= 9'd128, fa_fresh != '0} && fa_fresh[5:0] == '0);
      if (fa_run && fa_since >= 14'd1 && fa_since <= 14'd128) assert (fa_mis_q == fa_hm);
      if (fa_run && fa_since == 14'd129) assert (fa_mis_q == (fa_hm || !p3_q));
      if (!aligned_q) assert (!second_q && !stream_q);
      if (fa_nw < 2'd3) assert (fa_tot == 14'(fa_nw) * 14'd64 && !p3_q);
      if (fa_nw < 2'd2) assert (fa_h[63:0] == '0 && (fa_nw != '0 || fa_h == '0));
      assert (fa_tot[5:0] == '0);
      if (fa_since >= 14'd1 && fa_since <= 14'(fa_nw) * 14'd64) assert (fa_run);
      assert (14'(fa_fresh) <= 14'(fa_nw) * 14'd64 || fa_nw == 2'd3);
    end
  end
`endif
`endif

endmodule
