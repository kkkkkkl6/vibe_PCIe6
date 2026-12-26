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
// L0p: when dn_i is 1 the Lanes that go away get an EIOS in the slot instead of the SKP. With side_i idle Lanes send
// EIEOS, TS1 and TS2 on the Block grid of the Data Stream; SKPs go out on all Lanes at the same time, an EIEOSQ is not
// started if the slot would cut it, and the SDS ends right before the slot in which the Lanes join.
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
    // L0p (§4.2.6.7): the Data Stream may use fewer Lanes than configured
    input  logic                    dn_i,         // from the next Ordered Set slot on: width dn_wl_i
    input  logic [2:0]              dn_wl_i,
    input  logic                    side_i,       // train the Lanes up to width side_wl_i beside the Data Stream
    input  logic [2:0]              side_wl_i,
    input  logic                    side_ts2_i,   // ... with TS2 instead of TS1
    input  logic                    side_done_i,  // they are trained: SDS, then all together from the next slot on
    input  logic                    side_eieos4_i,    // an EIEOSQ on them is four EIEOS (§4.2.5.3)
    output logic                    side_ts2_sent_o,  // pulse: a TS2 started on them
    output logic [2:0]              wl_o,         // present width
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

  // ---- L0p: width in use, and what each Lane does
  typedef enum logic [1:0] {
    L_MAIN = 2'd0,   // follows the unit sequencer
    L_IDLE = 2'd1,   // Electrical Idle
    L_SIDE = 2'd2    // being activated: follows the second sequencer during flits
  } lane_t;
  lane_t [NL-1:0] lm_q, lm;
  logic [NL-1:0] ldrop_q, ldrop;     // this slot: EIOS
  logic [2:0] wl_q, wl_d;
  logic [10:0] sw_q, sw_d;           // words of flits since the slot
  logic side_run_q, side_run;        // the second sequencer runs (from the first flit after a slot on)
  logic sds_q, sds_d;                // its SDS is out: the Lanes join at this slot
  logic sfirst_q, sfirst_d;          // no EIEOSQ sent yet
  unit_t su_q, su;
  logic [3:0] sidx_q, sidx, slen_q, slen;
  logic [5:0] scnt_q, scnt_d;        // TS since its last EIEOSQ
  logic sts2_q, sts2, sstart;
  assign wl_o = wl_q;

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
    lm = lm_q;
    ldrop = ldrop_q;
    wl_d = stream_q ? wl_q : wlog2_i;
    side_run = side_run_q;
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
      end else if (mode_i == TX_EI && (!stream_q || flits_q == os_flits64(wl_q))) begin
        unit = unit_q == U_EI ? U_EI : U_EIOS;
        ulen = unit_q == U_EI ? 6'd1 : 6'd2;
        stream_d = 1'b0;
        skp_pend_d = 1'b0;
        flits_d = '0;
      end else if (stream_q && flits_q == os_flits64(wl_q)) begin
        // Ordered Set slot of the Data Stream: SKP, or an EIEOS that ends the stream (and a SKP after)
        flits_d = '0;
        if (mode_i == TX_FLIT) begin
          unit = U_SKP;
          ulen = 6'd5;
          if (dn_i && !side_run_q) begin
            wl_d = dn_wl_i;
            for (int l = 0; l < int'(NL); l++)
              ldrop[l] = lm_q[l] == L_MAIN && lane_on_i[l] && 32'(logical_i[l]) >= (1 << dn_wl_i);
          end else if (side_run_q && sds_q) begin
            wl_d = side_wl_i;
            side_run = 1'b0;
            for (int l = 0; l < int'(NL); l++) if (lm_q[l] == L_SIDE) lm[l] = L_MAIN;
          end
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
        ulen = 6'd32 >> wl_q;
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
      // L0p: the first flit after a slot. Outside a Data Stream all configured Lanes are in use
      if (unit == U_FLIT && unit_q == U_SKP) begin
        for (int l = 0; l < int'(NL); l++) begin
          if (ldrop_q[l]) lm[l] = L_IDLE;
          else if (lm_q[l] == L_IDLE && side_i && 32'(logical_i[l]) < (1 << side_wl_i)) begin
            lm[l] = L_SIDE;
            side_run = 1'b1;
          end
        end
        ldrop = '0;
      end
      if (!stream_d && unit != U_EIOS) begin
        lm = '0;
        ldrop = '0;
      end
      if (!stream_d) side_run = 1'b0;
    end
  end

  // ---- second sequencer: units of 2, 4 or 8 words in step with the flits (always an even number of words)
  always_comb begin
    logic [10:0] left;
    logic [3:0] el;
    sw_d = unit == U_FLIT ? (unit_q == U_FLIT ? sw_q + 11'd1 : 11'd1) : '0;   // with this word
    left = slot_words64(wl_q) - (sw_d - 11'd1);                              // from this word on
    el = side_eieos4_i ? 4'd8 : 4'd2;
    sstart = side_run && unit == U_FLIT && (!side_run_q || unit_q != U_FLIT || sidx_q == slen_q - 4'd1);
    su = su_q;
    sidx = sidx_q + 4'd1;
    slen = slen_q;
    sts2 = sts2_q;
    scnt_d = scnt_q;
    sds_d = sds_q && side_run;
    sfirst_d = side_run ? sfirst_q : 1'b1;
    if (sstart) begin
      sidx = '0;
      slen = 4'd2;
      sts2 = side_ts2_i;
      if (side_done_i && left == 11'd4) begin
        su = U_SDS;
        slen = 4'd4;
        sds_d = 1'b1;
      end else if ((!side_run_q || sfirst_q || scnt_q >= 6'd32) && left >= 11'(el) &&
                   !(side_done_i && left < 11'(el) + 11'd4)) begin
        su = U_EIEOS;
        slen = el;
        scnt_d = '0;
        sfirst_d = 1'b0;
      end else begin
        su = U_TS;
        scnt_d = scnt_q + 6'(scnt_q != '1);
      end
    end
  end
  assign side_ts2_sent_o = sstart && su == U_TS && sts2;

  // ---- what each Lane sends in this word
  unit_t [NL-1:0] lu;
  logic [NL-1:0][3:0] li;            // word in the unit
  tx_mode_t [NL-1:0] lmode;
  logic [NL-1:0][47:0] stsym_q, ltsym;
  always_comb begin
    for (int l = 0; l < int'(NL); l++) begin
      lu[l] = unit;
      li[l] = widx[3:0];
      lmode[l] = mode;
      ltsym[l] = tsym[l];
      if (lm[l] == L_IDLE) lu[l] = U_EI;
      else if (ldrop[l]) lu[l] = widx < 5'd2 ? U_EIOS : U_EI;
      else if (lm[l] == L_SIDE && unit == U_FLIT) begin
        lu[l] = su;
        li[l] = sidx;
        lmode[l] = sts2 ? TX_TS2 : TX_TS1;
        ltsym[l] = sstart ? ts_sym_i[l] : stsym_q[l];
      end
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
      id = ts_id(lmode[l]);
      x = id;
      for (int k = 0; k < 6; k++) x = x ^ ltsym[l][8*k+:8];
      // decided from the running DC Balance at the start of the TS, used for both halves
      if (li[l] == 0) dcsel[l] = $signed(dc_q[l]) > 10'sd47 ? 2'd1 : ($signed(dc_q[l]) < -10'sd47 ? 2'd2 : 2'd0);
      else dcsel[l] = dcsel_q[l];
      dcb = dcsel[l] != 2'd0;
      last = dcsel[l] == 2'd1 ? 8'h00 : (dcsel[l] == 2'd2 ? 8'hFF : x);
      sym[l] = '0;
      scr[l] = '0;
      adv[l] = '1;
      init[l] = '0;
      for (int k = 0; k < 8; k++) kind[l][k] = PK_RAW;
      case (lu[l])
        U_TS: begin
          sym[l] = {last, ltsym[l], id};
          scr[l] = {!dcb, 6'b111111, 1'b0};
          for (int k = 1; k < 7; k++) kind[l][k] = (lmode[l] == TX_TS0) ? PK_HALF : PK_SCR;
          kind[l][7] = dcb ? PK_RAW : ((lmode[l] == TX_TS0) ? PK_HALF : PK_SCR);
        end
        U_EIEOS: begin
          sym[l] = li[l][0] ? '1 : 64'h0;
          adv[l] = '0;
          init[l] = li[l][0] ? 8'h80 : 8'h00;   // re-seed after the last symbol
        end
        U_SDS: sym[l] = {2{32'hC6C6C6B1}};
        U_EIOS: sym[l] = {4{16'hF00F}};
        U_SKP: begin
          adv[l] = '0;
          if (li[l] < 3) sym[l] = {2{32'h0FF00FF0}};               // F0h 0Fh F0h 0Fh
          else if (li[l] == 3) sym[l] = {2{32'hF000F0FF}};          // FFh F0h 00h F0h
          else sym[l] = (lmode[l] == TX_TS0) ? {8{8'hF0}} : lfsr_payload(par_q[l], lfsr[l]);
        end
        U_FLIT: begin
          for (int k = 0; k < 8; k++) sym[l][8*k+:8] = flit_beat[8*IW'((k << wl_q) + 32'(logical_i[l]))+:8];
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
        .load_i    (lu[l] == U_EI),
        .valid_i   (lu[l] != U_EI),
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
      tx_elec_idle_o[4*l+:4] = (lu[l] == U_EI || !on[l]) ? 4'b0011 : 4'b0000;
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
      lm_q         <= '0;
      ldrop_q      <= '0;
      wl_q         <= '0;
      sw_q         <= '0;
      side_run_q   <= 1'b0;
      sds_q        <= 1'b0;
      sfirst_q     <= 1'b1;
      su_q         <= U_TS;
      sidx_q       <= '0;
      slen_q       <= 4'd2;
      scnt_q       <= '0;
      sts2_q       <= 1'b0;
      stsym_q      <= '0;
    end else begin
      dcsel_q      <= dcsel;
      lm_q         <= lm;
      ldrop_q      <= ldrop;
      wl_q         <= wl_d;
      sw_q         <= sw_d;
      side_run_q   <= side_run;
      sds_q        <= sds_d;
      sfirst_q     <= sfirst_d;
      su_q         <= su;
      sidx_q       <= sidx;
      slen_q       <= slen;
      scnt_q       <= scnt_d;
      sts2_q       <= sts2;
      if (sstart) stsym_q <= ts_sym_i;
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
      for (int w = 0; w <= $clog2(NL); w++) if (wl_q == 3'(w)) flit_sr_q <= flit_cur >> (64 << w);
      for (int l = 0; l < int'(NL); l++) begin
        // Data Parity: even parity of the scrambled Data Block bits, from the last SDS / SKP; cleared in
        // Electrical Idle, so also in Recovery.Speed (§4.2.8.2)
        if (lu[l] == U_SKP && li[l] == 4 || lu[l] == U_SDS || lu[l] == U_EI) par_q[l] <= 1'b0;
        else if (lu[l] == U_FLIT) par_q[l] <= par_q[l] ^ (^scr_out[l]);
        // running DC Balance of TS0 / TS1 / TS2, saturating at +/-511; reset on Electrical Idle and
        // by an EIEOS that follows a Data Stream
        if (lu[l] == U_EI || (lu[l] == U_EIEOS && was_stream_d && lm[l] == L_MAIN)) dc_q[l] <= '0;
        else if (lu[l] == U_TS) dc_q[l] <= dc_nx[l];
      end
    end
  end

  assign ts_sent_o    = start && unit == U_TS;
  assign eieos_sent_o = start && unit == U_EIEOS;
  assign skp_sent_o   = start && unit == U_SKP;
  assign stream_o     = stream_q;

`ifdef P6_CHECKS
  // L0p: the second sequencer has finished its unit when the slot comes: a SKP never cuts an EIEOSQ or a TS
  always_ff @(posedge clk)
    if (rst_n && side_run_q && unit_q == U_FLIT && unit != U_FLIT) assert (sidx_q == slen_q - 4'd1);
`endif

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_tx64.sby): unit sequencing and counters ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);
  // the configured width does not change while the Link runs; L0p: to a smaller width, to a larger one
  logic [2:0] f_wl;
  always_ff @(posedge clk) f_wl <= f_wl;
  always_comb begin
    assume (wlog2_i == f_wl && wlog2_i <= 3'd4);
    assume (!(dn_i && side_i));
    if (dn_i) assume (dn_wl_i < wl_q);
    if (side_i || side_run_q) assume (side_wl_i > wl_q && side_wl_i <= f_wl);
    if (!side_i) assume (!side_run_q || !stream_q);    // held until the Lanes have joined
  end

`ifndef P6_F_BYTES                         // task x16: only the place of the flit bytes
  always_comb begin
    if (rst_n) begin
      assert (unit_q <= U_EIOS);
      assert (6'(widx_q) < ulen_q);
      assert (wl_q <= 3'd4 && (!stream_q || wl_q <= f_wl));
      if (side_run_q) assert (stream_q);
      // unit lengths (whole 16-byte Blocks, SKP 40 bytes, a flit 256 / width bytes per Lane)
      case (unit_q)
        U_EI:    assert (ulen_q == 6'd1 || ulen_q == EI_MIN);
        U_TS, U_EIOS: assert (ulen_q == 6'd2);
        U_EIEOS: assert (ulen_q == 6'd2 || (ulen_q == 6'd8 && !skp_pend_q));
        U_SDS:   assert (ulen_q == 6'd4);
        U_SKP:   assert (ulen_q == 6'd5);
        default: assert (ulen_q == 6'd32 >> wl_q);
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
      if (stream_q) assert (flits_q <= os_flits64(wl_q));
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
`else
  always_comb begin
    if (rst_n) begin
      assert (6'(widx_q) < ulen_q && wl_q <= 3'd4 && (!stream_q || wl_q <= f_wl));
      if (side_run_q || unit_q == U_FLIT) assert (stream_q);
      if (unit_q == U_FLIT) assert (ulen_q == 6'd32 >> wl_q);
    end
  end
`endif

  // ---- one byte of a flit, chosen freely, goes out on its Lane: byte (8 x width) x word + width x symbol + logical
  // Lane
  // (§4.2.3), before scrambling; and a flit is asked for exactly when its unit starts
`ifdef P6_F_BYTES                          // the Lanes are copies: Lane 0, with any logical number, stands for all
  localparam int F_LANES = 1;
`else
  localparam int F_LANES = int'(NL);
`endif
  logic [7:0] f_k, f_kr, f_kw;               // the byte; its place in the word; the word
  logic [7:0] f_byte;
  logic [15:0] f_kpos;                       // its place in the register that shifts the flit down, after this word
  logic f_know;
  always_ff @(posedge clk) f_k <= f_k;
  assign f_kr = f_k & 8'((9'd8 << wl_q) - 9'd1);
  assign f_kw = f_k >> (3 + wl_q);
  assign f_kpos = 16'(f_k) - (16'(widx_q) + 16'd1) * (16'd8 << wl_q);
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) f_know <= 1'b0;
    else if (flit_take_o) f_know <= 1'b1;
  always_ff @(posedge clk) if (flit_take_o) f_byte <= flit_i[8*f_k+:8];
  always_comb begin
    if (rst_n && f_past) begin
      assert (flit_take_o == (start && unit == U_FLIT));
      if (unit_q == U_FLIT) assert (f_know);
      if (unit_q == U_FLIT && 8'(widx_q) < f_kw && 32'(wl_q) <= $clog2(NL))
          assert (flit_sr_q[8*f_kpos[7:0]+:8] == f_byte);
      for (int l = 0; l < F_LANES; l++) begin
        if (lu[l] == U_FLIT && 32'(wl_q) <= $clog2(NL) && 8'(widx) == f_kw
            && 8'(logical_i[l]) == (f_kr & 8'((9'd1 << wl_q) - 9'd1)))
          assert (sym[l][8*(f_kr>>wl_q)+:8] == (flit_take_o ? flit_i[8*f_k+:8] : f_byte));
      end
    end
  end

`ifndef P6_F_BYTES
  // a Lane is in Electrical Idle only without a unit to send, or when it is not in use; the levels go out as they are
  always_comb begin
    for (int l = 0; l < int'(NL); l++) begin
      assert (tx_elec_idle_o[4*l+:4] == ((on[l] && lu[l] != U_EI) ? 4'b0000 : 4'b0011));
      for (int k = 0; k < 8; k++) assert (tx_data_o[80*l+10*k+:10] == {2'b00, lv[l][8*k+:8]});
    end
  end

  // ---- contents of the SDS pair (Table 4-43) and of the SKP Ordered Set (Tables 4-54, 4-55), byte for byte; none of
  // it is
  // scrambled, and a SKP does not move the LFSR. f_par: Port Parity, Data Block bits after scrambling since the last
  // one
  logic f_par;
  logic [63:0] f_pay;                        // PHY Payload with the LFSR: {parity, LFSR} twice
  logic [23:0] f_l24;
  logic [7:0] f_c;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_par <= 1'b0;
    else if (lu[0] inside {U_SDS, U_EI} || (lu[0] == U_SKP && li[0] == 4'd4)) f_par <= 1'b0;
    else if (lu[0] == U_FLIT) f_par <= f_par ^ (^scr_out[0]);
  end
  assign f_l24 = {^lfsr[0], lfsr[0]};
  assign f_pay = {{3{f_par}}, 1'b1, f_l24[23:8], {3{f_par}}, 1'b1, f_l24[7:0], f_l24[23:16], {3{f_par}}, 1'b1,
                  f_l24[15:0], {3{f_par}}, 1'b1};
  always_comb begin
    f_c = '0;
    if (rst_n && f_past) begin
      assert (par_q[0] == f_par);
      for (int k = 0; k < 8; k++) begin
        if (lu[0] == U_SDS) begin
          f_c = k % 4 == 0 ? 8'hB1 : 8'hC6;
          assert (sym[0][8*k+:8] == f_c && !scr[0][k] && kind[0][k] == PK_RAW && adv[0][k]);
        end
        if (lu[0] == U_SKP) begin
          if (li[0] < 4'd3) f_c = k % 2 == 0 ? 8'hF0 : 8'h0F;                                 // symbols 0 .. 23
          else if (li[0] == 4'd3) f_c = k % 4 == 0 ? 8'hFF : k % 4 == 2 ? 8'h00 : 8'hF0;      // 24 .. 31: SKP_END
          else f_c = lmode[0] == TX_TS0 ? 8'hF0 : f_pay[8*k+:8];                              // 32 .. 39
          assert (sym[0][8*k+:8] == f_c && !scr[0][k] && kind[0][k] == PK_RAW && !adv[0][k] && !init[0][k]);
        end
      end
      if (lu[0] == U_SKP) assert (li[0] <= 4'd4);
      assert (su_q inside {U_TS, U_EIEOS, U_SDS});              // units of the second sequencer
    end
  end
`endif
`endif

endmodule
