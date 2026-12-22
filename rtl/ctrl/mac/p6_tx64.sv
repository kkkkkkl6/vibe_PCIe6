// Transmit path at 64 GT/s (1b/1b encoding, PAM4): one word of 8 symbols per Lane every PCLK
// (1 GHz, 80-bit PIPE width, 8 bits used per 10-bit slice; TxDataValid always 1).
// Units (whole 16-byte Blocks, chosen at unit boundaries):
//   EI     Electrical Idle (TxElecIdle = 11 for both 4-symbol halves), entered through one EIOS and kept
//          for at least 20 ns (TTX-IDLE-MIN, Table 8-7)
//   EIOS   2 words, 0Fh F0h x 8 (Table 4-33), before Electrical Idle (§4.2.5.3); in a Data Stream only at
//          an Ordered Set slot (§4.2.3.4.5)
//   TS     2 words: TS1 / TS2 / TS0, symbols 0-7 sent twice (§4.2.5.1, Tables 4-28, 4-29). Symbol 0
//          is the identifier, symbols 1-6 come from ts_sym_i per Lane, symbol 7/15 is the XOR of
//          symbols 0-6, or a DC Balance symbol 00h / FFh (unscrambled) when the running DC Balance at
//          the start of the TS is > +47 / < -47
//   EIEOS  2 words, 8 x 00h then 8 x FFh (Table 4-38); the LFSR is re-seeded after it (§4.2.2.4). Before TS
//          four back to back while eieos4_i is 1 (EIEOSQ on entry to Recovery.RcvrLock from Recovery.Speed).
//          Sent before the first TS when eieos_req_i was pulsed, after every 32 TS (§4.2.5.3), and
//          to end a Data Stream at its Ordered Set slot (§4.2.3.4.5)
//   SDS    4 words: two SDS Ordered Sets (Table 4-43) to start a Data Stream (§4.2.5.7)
//   SKP    5 words, Control SKP (Table 4-54) with the LFSR PHY payload (Figure 4-58): every 745
//          Blocks outside a Data Stream (§4.2.8.4), right after the SDS pair, in each Ordered Set slot
//          of a Data Stream, and right after the EIEOS that ends one (§4.2.3.4.5)
//   FLIT   (32 >> wlog2) words: one flit striped over the configured Lanes (flit byte k on logical
//          Lane k mod width, §4.2.3). After OS_FLITS(width) flits a Data Stream has an Ordered Set
//          slot (Table 4-21, common clock)
// Scrambling: p6_scrambler per Lane, seeded from the logical Lane number; PAM4 coding: p6_pam4_enc.
module p6_tx64
  import p6_mac_pkg::*;
#(
    parameter int unsigned NL         = 4,
    parameter int unsigned SKP_BLOCKS = 745   // Blocks between SKP Ordered Sets outside a Data Stream
) (
    input  logic                    clk,
    input  logic                    rst_n,
    input  tx_mode_t                mode_i,       // TX_EI, TX_TS1, TX_TS2, TX_TS0, TX_FLIT
    input  logic [NL-1:0]           lane_on_i,
    input  logic [NL-1:0][47:0]     ts_sym_i,     // symbols 1-6 of the TS (byte 0 = symbol 1)
    input  logic                    eieos_req_i,  // pulse: an EIEOS goes before the next TS
    input  logic                    eieos4_i,     // level: an EIEOSQ is four EIEOS (§4.2.5.3)
    input  logic                    ts_cnt_clr_i, // pulse: restart the count of 32 TS (§4.2.5.3)
    input  logic [NL-1:0]           precode_i,    // per Lane: precoding on (§4.2.3.1.4)
    input  logic [NL-1:0][3:0]      logical_i,
    input  logic [2:0]              wlog2_i,
    input  logic [8*256-1:0]        flit_i,
    output logic                    flit_take_o,  // pulse: flit_i was taken (a FLIT unit started)
    // PIPE
    output logic [NL*80-1:0]        tx_data_o,
    output logic [NL*4-1:0]         tx_elec_idle_o,
    output logic                    tx_data_valid_o,
    // status pulses (when a unit starts) and level
    output logic                    ts_sent_o,
    output logic                    eieos_sent_o,
    output logic                    skp_sent_o,
    output logic                    stream_o      // a Data Stream is in progress
);

  typedef enum logic [2:0] {
    U_EI    = 3'd0,
    U_TS    = 3'd1,
    U_EIEOS = 3'd2,
    U_SDS   = 3'd3,
    U_SKP   = 3'd4,
    U_FLIT  = 3'd5,
    U_EIOS  = 3'd6
  } unit_t;

  localparam logic [5:0] EI_MIN = 6'd20;  // words of 1 ns in Electrical Idle after an EIOS

  unit_t unit_q, unit;
  logic [4:0] widx_q, widx;
  logic [5:0] ulen_q, ulen;
  logic start;
  tx_mode_t mode_q, mode;
  logic [NL-1:0] on_q, on;
  logic [NL-1:0][47:0] tsym_q, tsym;
  logic stream_q, stream_d;          // Data Stream in progress
  logic skp_pend_q, skp_pend_d;      // a SKP must follow (after SDS, after the EIEOS ending a stream)
  logic eieos_pend_q, eieos_pend_d;  // an EIEOS goes before the next TS
  logic [9:0] flits_q, flits_d;      // flits since the last Ordered Set of the Data Stream
  logic [10:0] blocks_q, blocks_d;   // Blocks since the last SKP (outside a Data Stream)
  logic [5:0] ts_cnt_q, ts_cnt_d;    // TS since the last EIEOS
  logic was_stream_q, was_stream_d;  // the last unit before this EIEOS was part of a Data Stream

  // ---- unit sequencing
  always_comb begin
    start = 6'(widx_q) == ulen_q - 6'd1;
    unit = unit_q;
    widx = widx_q + 5'd1;
    ulen = ulen_q;
    mode = mode_q;
    on = on_q;
    tsym = tsym_q;
    stream_d = stream_q;
    skp_pend_d = skp_pend_q;
    eieos_pend_d = eieos_pend_q || eieos_req_i;
    flits_d = flits_q;
    blocks_d = blocks_q;
    ts_cnt_d = ts_cnt_clr_i && ts_cnt_q < 6'd32 ? '0 : ts_cnt_q;   // after 32 TS the EIEOS is due
    was_stream_d = was_stream_q;
    if (start) begin
      widx = '0;
      mode = mode_i;
      on = lane_on_i;
      tsym = ts_sym_i;
      // Blocks since the last SKP: the unit that ends now (EI does not count, §4.2.8.4)
      if (unit_q == U_SKP || unit_q == U_EI) blocks_d = '0;
      else if (!stream_q && blocks_d != '1) blocks_d = blocks_d + 11'(ulen_q >> 1);
      if (unit_q == U_EIOS) begin
        unit = U_EI;             // always Electrical Idle after an EIOS (§4.2.5.3)
        ulen = EI_MIN;
      end else if (mode_i == TX_EI && (!stream_q || flits_q == os_flits64(wlog2_i))) begin
        unit = unit_q == U_EI ? U_EI : U_EIOS;
        ulen = unit_q == U_EI ? 6'd1 : 6'd2;
        stream_d = 1'b0;
        skp_pend_d = 1'b0;
        flits_d = '0;
      end else if (stream_q && flits_q == os_flits64(wlog2_i)) begin
        // Ordered Set slot of the Data Stream: SKP, or an EIEOS that ends the stream (and a SKP after)
        flits_d = '0;
        if (mode_i == TX_FLIT) begin
          unit = U_SKP;
          ulen = 6'd5;
        end else begin
          unit = U_EIEOS;
          ulen = 6'd2;
          stream_d = 1'b0;
          skp_pend_d = 1'b1;
          eieos_pend_d = 1'b0;
          was_stream_d = 1'b1;
        end
      end else if (stream_q) begin
        unit = U_FLIT;
        ulen = 6'd32 >> wlog2_i;
        flits_d = flits_q + 10'd1;
      end else if (skp_pend_q) begin
        unit = U_SKP;
        ulen = 6'd5;
        skp_pend_d = 1'b0;
        if (unit_q == U_SDS) begin
          stream_d = 1'b1;       // flits follow the SKP after the SDS pair, also when the mode has changed since
          flits_d = '0;
        end
      end else if (mode_i == TX_FLIT) begin
        unit = U_SDS;
        ulen = 6'd4;
        skp_pend_d = 1'b1;
      end else if (32'(blocks_d) >= SKP_BLOCKS) begin
        unit = U_SKP;
        ulen = 6'd5;
      end else if (eieos_pend_d || ts_cnt_d >= 6'd32) begin
        unit = U_EIEOS;
        ulen = eieos4_i ? 6'd8 : 6'd2;
        eieos_pend_d = 1'b0;
        was_stream_d = 1'b0;
      end else begin
        unit = U_TS;
        ulen = 6'd2;
        ts_cnt_d = ts_cnt_d + 6'd1;
      end
      if (unit == U_EIEOS) ts_cnt_d = '0;
      // the Lanes that were sending go on up to and with the EIOS, also when lane_on_i is cleared
      // together with the mode
      if (mode_i == TX_EI || unit_q == U_EIOS) on = on_q;
    end
  end

  // ---- the flit being sent, shifted down one word (8 x width bytes) per word
  logic [8*256-1:0] flit_sr_q, flit_cur;
  assign flit_cur = (start && unit == U_FLIT) ? flit_i : flit_sr_q;
  // the bytes of one word are among the lowest 8 x NL of the flit: byte (symbol k, logical Lane) = k x width + Lane
  localparam int unsigned IW = 3 + $clog2(NL);
  logic [64*NL-1:0] flit_beat;
  assign flit_beat = flit_cur[64*NL-1:0];
  assign flit_take_o = start && unit == U_FLIT;

  // ---- symbols and how each is coded, per Lane
  logic [NL-1:0][63:0] sym;
  logic [NL-1:0][7:0] scr, adv, init;
  pam_kind_t [NL-1:0][7:0] kind;
  logic [NL-1:0][22:0] lfsr;
  logic [NL-1:0] par_q;                     // Data Parity since the last SDS / SKP (§4.2.8.3)
  logic signed [NL-1:0][9:0] dc_q;          // running DC Balance of TS0/TS1/TS2 (§4.2.5.1)
  logic [NL-1:0][1:0] dcsel_q, dcsel;       // Symbol 7/15 of this TS: 0 parity, 1 00h, 2 FFh
  logic [NL-1:0][63:0] scr_out;

  function automatic logic [7:0] ts_id(input tx_mode_t m);
    case (m)
      TX_TS2:  ts_id = 8'h39;
      TX_TS0:  ts_id = 8'h33;
      default: ts_id = 8'h1B;
    endcase
  endfunction

  // LFSR PHY payload of a Control SKP (Figure 4-58), 64 bits, bit k = Phy Payload[k]
  function automatic logic [63:0] lfsr_payload(input logic p, input logic [22:0] l);
    logic [63:0] v;
    logic pl;
    pl = ^l;
    v = '0;
    for (int b = 0; b < 4; b++) v[20*b+:4] = {p, p, p, 1'b1};
    v[19:4] = l[15:0];
    v[30:24] = l[22:16];
    v[31] = pl;
    v[39:32] = l[7:0];
    v[58:44] = l[22:8];
    v[59] = pl;
    return v;
  endfunction

  always_comb begin
    for (int l = 0; l < int'(NL); l++) begin
      logic [7:0] id, last, x;
      logic dcb;
      id = ts_id(mode);
      x = id;
      for (int k = 0; k < 6; k++) x = x ^ tsym[l][8*k+:8];
      // decided from the running DC Balance at the start of the TS, used for both halves
      if (widx == 0) dcsel[l] = $signed(dc_q[l]) > 10'sd47 ? 2'd1 : ($signed(dc_q[l]) < -10'sd47 ? 2'd2 : 2'd0);
      else dcsel[l] = dcsel_q[l];
      dcb = dcsel[l] != 2'd0;
      last = dcsel[l] == 2'd1 ? 8'h00 : (dcsel[l] == 2'd2 ? 8'hFF : x);
      sym[l] = '0;
      scr[l] = '0;
      adv[l] = '1;
      init[l] = '0;
      for (int k = 0; k < 8; k++) kind[l][k] = PK_RAW;
      case (unit)
        U_TS: begin
          sym[l] = {last, tsym[l], id};
          scr[l] = {!dcb, 6'b111111, 1'b0};
          for (int k = 1; k < 7; k++) kind[l][k] = (mode == TX_TS0) ? PK_HALF : PK_SCR;
          kind[l][7] = dcb ? PK_RAW : ((mode == TX_TS0) ? PK_HALF : PK_SCR);
        end
        U_EIEOS: begin
          sym[l] = widx[0] ? '1 : 64'h0;
          adv[l] = '0;
          init[l] = widx[0] ? 8'h80 : 8'h00;   // re-seed after the last symbol
        end
        U_SDS: sym[l] = {2{32'hC6C6C6B1}};
        U_EIOS: sym[l] = {4{16'hF00F}};
        U_SKP: begin
          adv[l] = '0;
          if (widx < 3) sym[l] = {2{32'h0FF00FF0}};               // F0h 0Fh F0h 0Fh
          else if (widx == 3) sym[l] = {2{32'hF000F0FF}};          // FFh F0h 00h F0h
          else sym[l] = (mode == TX_TS0) ? {8{8'hF0}} : lfsr_payload(par_q[l], lfsr[l]);
        end
        U_FLIT: begin
          for (int k = 0; k < 8; k++) sym[l][8*k+:8] = flit_beat[8*IW'((k << wlog2_i) + int'(logical_i[l]))+:8];
          scr[l] = '1;
          for (int k = 0; k < 8; k++) kind[l][k] = PK_SCR;
        end
        default: adv[l] = '0;    // EI
      endcase
    end
  end

  // ---- per Lane: scrambler, PAM4 coding, DC Balance, Data Parity
  logic [NL-1:0][63:0] lv;
  logic signed [NL-1:0][7:0] dcw;
  for (genvar l = 0; l < int'(NL); l++) begin : g_lane
    p6_scrambler #(
        .NBYTES(8),
        .GEN3  (1'b1)
    ) u_scr (
        .clk       (clk),
        .rst_n     (rst_n),
        .seed_i    (LANE_SEEDS[logical_i[l][2:0]]),
        .load_i    (unit == U_EI),
        .valid_i   (unit != U_EI),
        .data_i    (sym[l]),
        .scramble_i(scr[l]),
        .advance_i (adv[l]),
        .init_i    (init[l]),
        .data_o    (scr_out[l]),
        .lfsr_o    (lfsr[l])
    );
    p6_pam4_enc u_enc (
        .clk      (clk),
        .rst_n    (rst_n),
        .valid_i  (1'b1),
        .precode_i(precode_i[l]),
        .sym_i    (scr_out[l]),
        .kind_i   (kind[l]),
        .level_o  (lv[l]),
        .dc_o     (dcw[l])
    );
  end

  always_comb begin
    for (int l = 0; l < int'(NL); l++) begin
      for (int k = 0; k < 8; k++) tx_data_o[80*l+10*k+:10] = {2'b00, lv[l][8*k+:8]};
      tx_elec_idle_o[4*l+:4] = (unit == U_EI || !on[l]) ? 4'b0011 : 4'b0000;
    end
  end
  assign tx_data_valid_o = 1'b1;

  // running DC Balance after this word, saturating at +/-511 (§4.2.5.1)
  logic signed [NL-1:0][9:0] dc_nx;
  always_comb begin
    for (int l = 0; l < int'(NL); l++) begin
      logic signed [10:0] sm;
      sm = 11'($signed(dc_q[l])) + 11'($signed(dcw[l]));  // elements of a packed array are unsigned
      dc_nx[l] = sm > 11'sd511 ? 10'sd511 : (sm < -11'sd511 ? -10'sd511 : 10'(sm));
    end
  end

  // ---- registers
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      unit_q       <= U_EI;
      widx_q       <= '0;
      ulen_q       <= 6'd1;
      mode_q       <= TX_EI;
      on_q         <= '0;
      tsym_q       <= '0;
      stream_q     <= 1'b0;
      skp_pend_q   <= 1'b0;
      eieos_pend_q <= 1'b0;
      flits_q      <= '0;
      blocks_q     <= '0;
      ts_cnt_q     <= '0;
      was_stream_q <= 1'b0;
      flit_sr_q    <= '0;
      par_q        <= '0;
      dc_q         <= '0;
      dcsel_q      <= '0;
    end else begin
      dcsel_q      <= dcsel;
      unit_q       <= unit;
      widx_q       <= widx;
      ulen_q       <= ulen;
      mode_q       <= mode;
      on_q         <= on;
      tsym_q       <= tsym;
      stream_q     <= stream_d;
      skp_pend_q   <= skp_pend_d;
      eieos_pend_q <= eieos_pend_d;
      flits_q      <= flits_d;
      blocks_q     <= blocks_d;
      ts_cnt_q     <= ts_cnt_d;
      was_stream_q <= was_stream_d;
      for (int w = 0; w <= $clog2(NL); w++) if (wlog2_i == 3'(w)) flit_sr_q <= flit_cur >> (64 << w);
      for (int l = 0; l < int'(NL); l++) begin
        // Data Parity: even parity of the scrambled Data Block bits, from the last SDS / SKP; cleared in
        // Electrical Idle, so also in Recovery.Speed (§4.2.8.2)
        if (unit == U_SKP && widx == 4 || unit == U_SDS || unit == U_EI) par_q[l] <= 1'b0;
        else if (unit == U_FLIT) par_q[l] <= par_q[l] ^ (^scr_out[l]);
        // running DC Balance of TS0 / TS1 / TS2, saturating at +/-511; reset on Electrical Idle and
        // by an EIEOS that follows a Data Stream
        if (unit == U_EI || (unit == U_EIEOS && was_stream_d)) dc_q[l] <= '0;
        else if (unit == U_TS) dc_q[l] <= dc_nx[l];
      end
    end
  end

  assign ts_sent_o    = start && unit == U_TS;
  assign eieos_sent_o = start && unit == U_EIEOS;
  assign skp_sent_o   = start && unit == U_SKP;
  assign stream_o     = stream_q;

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_tx64.sby): unit sequencing and counters ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);
  // the configured width does not change while the Link runs
  logic [2:0] f_wl;
  always_ff @(posedge clk) f_wl <= f_wl;
  always_comb assume (wlog2_i == f_wl && wlog2_i <= 3'd4);

  always_comb begin
    if (rst_n) begin
      assert (unit_q <= U_EIOS);
      assert (6'(widx_q) < ulen_q);
      // unit lengths (whole 16-byte Blocks, SKP 40 bytes, a flit 256 / width bytes per Lane)
      case (unit_q)
        U_EI:    assert (ulen_q == 6'd1 || ulen_q == EI_MIN);
        U_TS, U_EIOS: assert (ulen_q == 6'd2);
        U_EIEOS: assert (ulen_q == 6'd2 || (ulen_q == 6'd8 && !skp_pend_q));
        U_SDS:   assert (ulen_q == 6'd4);
        U_SKP:   assert (ulen_q == 6'd5);
        default: assert (ulen_q == 6'd32 >> f_wl);
      endcase
      // at most 32 TS between EIEOS (§4.2.5.3); a SKP starts at most SKP_BLOCKS + 5 = 750 Blocks after the one
      // before (§4.2.8.4: four EIEOS from SKP_BLOCKS - 1 on, then the SDS pair); + 1 for an EIOS
      assert (ts_cnt_q <= 6'd32);
      assert (32'(blocks_q) <= SKP_BLOCKS + 6);
      if (unit_q == U_EIOS || unit_q == U_SKP) assert (32'(blocks_q) <= SKP_BLOCKS + 5);
      // helper invariants: a TS / EIEOS starts only below the SKP limit, an SDS at most 3 above it; the
      // counter stays 0 in a Data Stream; a pending SKP follows the SDS pair or the EIEOS that ended one
      if (unit_q == U_TS || unit_q == U_EIEOS) assert (32'(blocks_q) < SKP_BLOCKS);
      if (unit_q == U_SDS) assert (32'(blocks_q) <= SKP_BLOCKS + 3);
      if (stream_q && unit_q == U_FLIT) assert (blocks_q == 0);
      if (skp_pend_q) assert (unit_q == U_SDS || unit_q == U_EIEOS);
      // an Ordered Set slot after exactly os_flits flits of a Data Stream (Table 4-21)
      if (stream_q) assert (flits_q <= os_flits64(f_wl));
      // flits only inside a Data Stream; a Data Stream only after the SDS pair and its SKP
      if (unit_q == U_FLIT) assert (stream_q);
      if (stream_q) assert (unit_q inside {U_FLIT, U_SKP});
      // a flit is taken only when a FLIT unit starts
      if (flit_take_o) assert (stream_q && start);
      // Electrical Idle ends any Data Stream
      if (unit_q == U_EI) assert (!stream_q);
    end
  end
  // Electrical Idle only after an EIOS, and always after one (§4.2.5.3)
  always_ff @(posedge clk) begin
    if (f_past && rst_n && $past(rst_n)) begin
      if (unit_q == U_EI) assert ($past(unit_q) inside {U_EI, U_EIOS});
      if ($past(unit_q) == U_EIOS) assert (unit_q inside {U_EIOS, U_EI});
      // the SKP after an SDS pair starts a Data Stream (§4.2.3.1.6), whatever the mode is by then
      if ($past(unit_q) == U_SDS && unit_q == U_SKP) assert (stream_q);
    end
  end
`endif

endmodule
