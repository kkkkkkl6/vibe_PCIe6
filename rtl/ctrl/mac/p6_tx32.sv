// Transmit path at 32 GT/s (128b/130b encoding, NRZ): 64 serial bits per Lane every PCLK (500 MHz,
// 80-bit PIPE width, 8 bits used per 10-bit slice; TxDataValid always 1).
//
// Blocks (Sync Header {H1,H0} and 16 symbols, §4.2.2.1) are built in two halves of 8 symbols; a gearbox
// packs the 130-bit Blocks into 64-bit words. It gains 2 bits per Block, so once every 32 Blocks it
// holds a full word and the Block logic waits one clock.
// Units (whole Blocks, chosen at unit boundaries):
//   EI     Electrical Idle. Entered through one EIOS (Table 4-32, §4.2.5.3), in a Data Stream only at an
//          Ordered Set slot (§4.2.3.4.5), and kept for at least 20 ns (TTX-IDLE-MIN, Table 8-7)
//   TS     TS1 / TS2 (Tables 4-25, 4-26): symbols 1-9 from ts_sym_i per Lane, the parity bit of a TS1
//          (symbol 9 bit 7) is computed here, symbols 10-13 identifiers, 14-15 identifiers or DC
//          Balance symbols from the running DC Balance at the end of symbol 11 (§4.2.5.1)
//   EIEOS  EIEOSQ = two EIEOS back to back (Table 4-37, §4.2.5.3); the LFSR is re-seeded after each.
//          Sent before the first TS when eieos_req_i was pulsed, after every 32 TS, and to end a Data
//          Stream at its Ordered Set slot
//   SDS    one SDS (Table 4-42) to start a Data Stream (§4.2.5.7), a Control SKP follows
//   SKP    16 symbols, Standard (Table 4-52) or Control (Table 4-53). Outside a Data Stream a Standard
//          SKP every SKP_BLOCKS Blocks and right after the EIEOSQ that ends a stream. In a Data Stream
//          the slots alternate, Standard first (the one after the SDS is a Control SKP, §4.2.8.4)
//   FLIT   16 / width Blocks: one flit striped over the configured Lanes. After os_flits(width) flits a
//          Data Stream has an Ordered Set slot (Table 4-21, common clock)
// L0p: when dn_i is 1 the Lanes that go away get an EIOS in the slot instead of the SKP. With side_i idle Lanes send
// EIEOS, TS1 and TS2 on the Block grid of the Data Stream; SKPs go out on all Lanes at the same time, an EIEOSQ is not
// started if the slot would cut it, and the SDS ends right before the slot in which the Lanes join.
// Per Lane: scrambler (§4.2.2.4), Data Parity (§4.2.8.2), precoding (§4.2.2.5.1), DC Balance.
module p6_tx32
  import p6_mac_pkg::*;
  import p6_fields_pkg::*;
#(
    parameter int unsigned NL         = 4,
    parameter int unsigned SKP_BLOCKS = 371   // Blocks between SKP Ordered Sets outside a Data Stream
) (
    input  logic                clk,
    input  logic                rst_n,
    input  tx_mode_t            mode_i,        // TX_EI, TX_TS1, TX_TS2 or TX_FLIT
    input  logic [NL-1:0]       lane_on_i,
    input  logic [NL-1:0][71:0] ts_sym_i,      // symbols 1-9 of the TS (byte 0 = symbol 1)
    input  logic                eieos_req_i,   // pulse: an EIEOSQ goes before the next TS
    input  logic                ts_cnt_clr_i,  // pulse: restart the count of 32 TS (§4.2.5.3)
    input  logic [NL-1:0]       precode_i,     // per Lane: precoding on (§4.2.2.5)
    input  logic [NL-1:0][3:0]  logical_i,
    input  logic [2:0]          wlog2_i,
    // L0p (§4.2.6.7): the Data Stream may use fewer Lanes than configured
    input  logic                dn_i,         // from the next Ordered Set slot on: width dn_wl_i
    input  logic [2:0]          dn_wl_i,
    input  logic                side_i,       // train the Lanes up to width side_wl_i beside the Data Stream
    input  logic [2:0]          side_wl_i,
    input  logic                side_ts2_i,   // ... with TS2 instead of TS1
    input  logic                side_done_i,  // they are trained: SDS, then all together from the next slot on
    output logic                side_ts2_sent_o,  // pulse: a TS2 started on them
    output logic [2:0]          wl_o,         // present width
    input  logic [8*256-1:0]    flit_i,
    output logic                flit_take_o,   // pulse: flit_i was taken (a FLIT unit started)
    // PIPE
    output logic [NL*80-1:0]    tx_data_o,
    output logic [NL*4-1:0]     tx_elec_idle_o,
    output logic                tx_data_valid_o,
    // status pulses (when a unit starts) and level
    output logic                ts_sent_o,
    output logic                eieos_sent_o,
    output logic                skp_sent_o,
    output logic                idle_o,        // the Transmitter is in Electrical Idle
    output logic                stream_o       // a Data Stream is in progress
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

  // Clocks in Electrical Idle after an EIOS: 20 ns (TTX-IDLE-MIN, Table 8-7) at 2 ns each, and one for
  // the word that still carries the end of the EIOS
  localparam logic [5:0] EI_MIN = 6'd11;

  // ---- gearbox occupancy (same for all Lanes): bits left over from earlier Blocks
  logic [6:0] fill_q, fill_d;
  logic take;                        // the Block logic moves on this clock
  assign take = !fill_q[6];          // 64 bits held: they go out alone

  unit_t unit_q, unit;
  logic [4:0] widx_q, widx;          // half-Block index in the unit
  logic [5:0] ulen_q, ulen;          // unit length in half Blocks
  logic start;
  tx_mode_t mode_q, mode;
  logic [NL-1:0] on_q, on;
  logic [NL-1:0][71:0] tsym_q, tsym;
  logic stream_q, stream_d;          // Data Stream in progress
  logic skp_pend_q, skp_pend_d;      // a SKP must follow (after the SDS, after the EIEOSQ ending a stream)
  logic ctl_q, ctl_d;                // the current SKP is a Control SKP
  logic eieos_pend_q, eieos_pend_d;  // an EIEOSQ goes before the next TS
  logic [8:0] flits_q, flits_d;      // flits since the last Ordered Set of the Data Stream
  logic [9:0] blocks_q, blocks_d;    // Blocks since the last SKP (outside a Data Stream)
  logic [5:0] ts_cnt_q, ts_cnt_d;    // TS since the last EIEOS
  logic after_data_q, after_data_d;  // the prior Block is a Data Block

  // ---- L0p: width in use, and what each Lane does
  typedef enum logic [1:0] {
    L_MAIN = 2'd0,   // follows the unit sequencer
    L_IDLE = 2'd1,   // Electrical Idle
    L_SIDE = 2'd2    // being activated: follows the second sequencer during flits
  } lane_t;
  lane_t [NL-1:0] lm_q, lm;
  logic [NL-1:0] ldrop_q, ldrop;     // this slot: EIOS
  logic [2:0] wl_q, wl_d;
  logic [9:0] sw_q, sw_d;            // half Blocks of flits since the slot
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
    ctl_d = ctl_q;
    eieos_pend_d = eieos_pend_q || eieos_req_i;
    flits_d = flits_q;
    blocks_d = blocks_q;
    ts_cnt_d = ts_cnt_clr_i && ts_cnt_q < 6'd32 ? '0 : ts_cnt_q;   // after 32 TS the EIEOS is due
    after_data_d = after_data_q;
    lm = lm_q;
    ldrop = ldrop_q;
    wl_d = stream_q ? wl_q : wlog2_i;
    side_run = side_run_q;
    if (start) begin
      widx = '0;
      mode = mode_i;
      on = lane_on_i;
      tsym = ts_sym_i;
      after_data_d = unit_q == U_FLIT;
      // Blocks since the last SKP: the unit that ends now (Electrical Idle does not count, §4.2.8.4)
      if (unit_q == U_SKP || unit_q == U_EI) blocks_d = '0;
      else if (!stream_q) blocks_d = blocks_d + 10'(ulen_q >> 1);
      if (unit_q == U_EIOS) begin
        unit = U_EI;                 // always Electrical Idle after an EIOS (§4.2.5.3)
        ulen = EI_MIN;
      end else if (stream_q && flits_q != os_flits32(wl_q)) begin
        unit = U_FLIT;
        ulen = 6'd32 >> wl_q;
        flits_d = flits_q + 9'd1;
      end else if (stream_q && mode_i == TX_FLIT) begin
        unit = U_SKP;                // Ordered Set slot, the stream goes on
        ulen = 6'd2;
        ctl_d = !ctl_q;
        flits_d = '0;
        if (dn_i && !side_run_q) begin
          wl_d = dn_wl_i;
          for (int l = 0; l < int'(NL); l++)
            ldrop[l] = lm_q[l] == L_MAIN && lane_on_i[l] && 32'(logical_i[l]) >= (1 << dn_wl_i);
        end else if (side_run_q && sds_q) begin
          wl_d = side_wl_i;
          side_run = 1'b0;
          ctl_d = 1'b1;              // the wider Link starts with a Control SKP (§4.2.8.4)
          for (int l = 0; l < int'(NL); l++) if (lm_q[l] == L_SIDE) lm[l] = L_MAIN;
        end
      end else if (mode_i == TX_EI) begin
        unit = unit_q == U_EI ? U_EI : U_EIOS;
        ulen = unit == U_EI ? 6'd1 : 6'd2;
        stream_d = 1'b0;
        skp_pend_d = 1'b0;
        flits_d = '0;
      end else if (stream_q) begin
        unit = U_EIEOS;              // Ordered Set slot, the stream ends: EIEOSQ, then a SKP
        ulen = 6'd4;
        stream_d = 1'b0;
        skp_pend_d = 1'b1;
        ctl_d = 1'b0;
        eieos_pend_d = 1'b0;
        flits_d = '0;
      end else if (skp_pend_q) begin
        unit = U_SKP;
        ulen = 6'd2;
        skp_pend_d = 1'b0;
        stream_d = unit_q == U_SDS;  // flits follow the Control SKP after the SDS
      end else if (mode_i == TX_FLIT) begin
        unit = U_SDS;
        ulen = 6'd2;
        skp_pend_d = 1'b1;
        ctl_d = 1'b1;
      end else if (32'(blocks_d) >= SKP_BLOCKS) begin
        unit = U_SKP;
        ulen = 6'd2;
        ctl_d = 1'b0;
      end else if (eieos_pend_d || ts_cnt_d >= 6'd32) begin
        unit = U_EIEOS;
        ulen = 6'd4;
        eieos_pend_d = 1'b0;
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

  // ---- second sequencer: units of 2 or 4 half Blocks in step with the flits
  always_comb begin
    logic [9:0] left;
    sw_d = unit == U_FLIT ? (unit_q == U_FLIT ? sw_q + 10'd1 : 10'd1) : '0;   // with this half Block
    left = {slot_blks32(wl_q), 1'b0} - (sw_d - 10'd1);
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
      if (side_done_i && left == 10'd2) begin
        su = U_SDS;
        sds_d = 1'b1;
      end else if ((!side_run_q || sfirst_q || scnt_q >= 6'd32) && left >= 10'd4 &&
                   !(side_done_i && left < 10'd6)) begin
        su = U_EIEOS;
        slen = 4'd4;
        scnt_d = '0;
        sfirst_d = 1'b0;
      end else begin
        su = U_TS;
        scnt_d = scnt_q + 6'(scnt_q != '1);
      end
    end
  end
  assign side_ts2_sent_o = take && sstart && su == U_TS && sts2;

  // ---- what each Lane sends in this half Block
  unit_t [NL-1:0] lu;
  logic [NL-1:0][3:0] li;            // half Block in the unit
  tx_mode_t [NL-1:0] lmode;
  logic [NL-1:0][71:0] stsym_q, ltsym;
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

  // ---- the flit being sent, shifted down one word (8 x width bytes) per half Block
  logic [8*256-1:0] flit_sr_q, flit_cur;
  assign flit_cur = (start && unit == U_FLIT) ? flit_i : flit_sr_q;
  // the bytes of one word are among the lowest 8 x NL of the flit: byte (symbol k, logical Lane) = k x width + Lane
  localparam int unsigned IW = 3 + $clog2(NL);
  logic [64*NL-1:0] flit_beat;
  assign flit_beat = flit_cur[64*NL-1:0];
  assign flit_take_o = take && start && unit == U_FLIT;

  // ---- per Lane
  // No Command margin fields of a Control SKP (§4.2.18.1): symbol 4N+3 = 9Ch, symbol 4N+2 = Margin
  // Parity 0 and 38h, Margin CRC 19h (§4.2.8.2)
  localparam logic [4:0] MCRC_NOCMD = 5'h19;
  localparam logic [15:0] MARGIN_NOCMD = 16'h9C38;

  logic [NL-1:0][65:0] half;                // to the gearbox: a half Block, Sync Header in [1:0]
  for (genvar l = 0; l < int'(NL); l++) begin : g_lane
    logic [63:0] ks;                        // scrambler output for these 8 symbols
    logic [22:0] lfsr;
    logic [63:0] sym, coded, wire_w;
    logic [7:0] scr;
    logic par_q, prev_q, prev_d;
    logic signed [9:0] dc_q, dc_d;
    logic [63:0] res_q;                     // gearbox: bits left over
    logic [129:0] gb;
    logic second;                           // second half of a Block
    logic eios_q, was_ei_q;                 // the last half Block taken: end of an EIOS, Electrical Idle
    assign second = li[l][0];

    p6_scrambler #(
        .NBYTES(8),
        .GEN3  (1'b1)
    ) u_scr (
        .clk       (clk),
        .rst_n     (rst_n),
        .seed_i    (LANE_SEEDS[logical_i[l][2:0]]),
        .load_i    (lu[l] == U_EI),
        .valid_i   (take && lu[l] != U_EI),
        .data_i    ('0),
        .scramble_i('1),
        .advance_i ((lu[l] == U_SKP || lu[l] == U_EIEOS) ? 8'h00 : 8'hFF),
        .init_i    ((lu[l] == U_EIEOS && second) ? 8'h80 : 8'h00),
        .data_o    (ks),
        .lfsr_o    (lfsr)
    );

    // symbols before scrambling, and which of them are scrambled
    always_comb begin
      logic [7:0] id, s9;
      id = (lmode[l] == TX_TS2) ? TS2_ID_SYM : TS1_ID_SYM;
      s9 = ltsym[l][71:64];
      if (lmode[l] != TX_TS2) s9[7] = ^{ltsym[l][70:64], ltsym[l][63:40]};   // symbols 6-9 (Table 4-25)
      scr = '0;
      case (lu[l])
        U_TS: begin
          if (!second) begin
            sym = {ltsym[l][55:0], (lmode[l] == TX_TS2) ? TS2_ID_128B : TS1_ID_128B};
            scr = 8'hFE;
          end else begin
            sym = {{6{id}}, s9, ltsym[l][63:56]};
            scr = 8'hFF;                    // symbols 14 and 15 may change below
          end
        end
        U_EIEOS: sym = {32'hFFFF_FFFF, 32'h0};
        U_SDS:   sym = second ? {8{SDS_32G_BODY}} : {{7{SDS_32G_BODY}}, SDS_32G_ID};
        U_SKP: begin
          if (!second) sym = {8{SKP_32G}};
          else if (ctl_d) sym = {MARGIN_NOCMD, {3{par_q}}, MCRC_NOCMD, SKP_END_CTL, {4{SKP_32G}}};
          else sym = {lfsr[7:0], lfsr[15:8], (after_data_d && lm[l] == L_MAIN) ? par_q : ~lfsr[22], lfsr[22:16],
                      SKP_END, {4{SKP_32G}}};
        end
        U_FLIT: begin
          for (int k = 0; k < 8; k++) sym[8*k+:8] = flit_beat[8*IW'((k << wl_q) + 32'(logical_i[l]))+:8];
          scr = '1;
        end
        default: sym = {8{EIOS_128B}};      // EIOS (not used in EI)
      endcase
    end

    // scrambling, precoding and the DC Balance choice. Symbols are coded in order; symbols 14 and 15
    // depend on the balance of the coded symbols up to 11.
    always_comb begin
      logic signed [10:0] dc, dc11;
      logic p;
      dc = 11'(dc_q);
      dc11 = '0;
      p = second ? prev_q : 1'b1;           // 1b at every Block boundary (§4.2.2.5.1)
      coded = '0;
      wire_w = '0;
      for (int k = 0; k < 8; k++) begin
        logic raw;
        logic [7:0] b;
        raw = !scr[k];
        b = sym[8*k+:8];
        if (lu[l] == U_TS && second && k == 4) dc11 = dc;    // end of symbol 11
        if (lu[l] == U_TS && second && k == 6 && (dc11 > 11'sd31 || dc11 < -11'sd31)) begin
          raw = 1'b1;
          b = dc11 > 0 ? DCB14_LESS1 : DCB14_LESS0;
        end
        if (lu[l] == U_TS && second && k == 7 && (dc11 > 11'sd15 || dc11 < -11'sd15)) begin
          raw = 1'b1;
          b = dc11 > 0 ? DCB15_LESS1 : DCB15_LESS0;
        end
        if (!raw) b = b ^ ks[8*k+:8];
        coded[8*k+:8] = b;
        if (!raw && precode_i[l]) begin
          for (int j = 0; j < 8; j++) begin
            b[j] = b[j] ^ p;
            p = b[j];
          end
        end
        wire_w[8*k+:8] = b;
        for (int j = 0; j < 8; j++) dc = b[j] ? dc + 11'sd1 : dc - 11'sd1;
      end
      prev_d = p;
      // running DC Balance of TS1 / TS2 only, saturating at +/-511; reset in Electrical Idle and by an
      // EIEOS that follows a Data Block (§4.2.5.1)
      if (lu[l] == U_EI || (lu[l] == U_EIEOS && after_data_d && lm[l] == L_MAIN)) dc_d = '0;
      else if (lu[l] != U_TS) dc_d = dc_q;
      else dc_d = dc > 11'sd511 ? 10'sd511 : (dc < -11'sd511 ? -10'sd511 : 10'(dc));
    end

    assign half[l] = {wire_w, lu[l] == U_FLIT ? SYNC_DATA : SYNC_OS};

    // gearbox: a first half brings 66 bits, a second half 64
    always_comb begin
      logic [129:0] in;
      in = second ? {66'h0, half[l][65:2]} : {64'h0, half[l]};
      if (!take || lu[l] == U_EI) in = '0;
      gb = {66'h0, res_q} | (in << fill_q);
      for (int k = 0; k < 8; k++) tx_data_o[80*l+10*k+:10] = {2'b00, on[l] ? gb[8*k+:8] : 8'h00};
      // one bit per two symbols; the word after an EIOS can end partly idle (PIPE Table 6-5, 8.20)
      for (int k = 0; k < 4; k++) begin
        // a Lane that goes idle first sends the end of its EIOS; one that comes back starts inside the word
        tx_elec_idle_o[4*l+k] = !on[l] || (lu[l] == U_EI && !(eios_q && 7'(16 * k) < fill_q)) ||
                                (was_ei_q && lu[l] != U_EI && 7'(16 * k + 16) <= fill_q);
      end
    end

    always_ff @(posedge clk or negedge rst_n) begin
      if (!rst_n) begin
        par_q  <= 1'b0;
        prev_q <= 1'b1;
        dc_q   <= '0;
        res_q  <= '0;
        eios_q <= 1'b0;
        was_ei_q <= 1'b1;
      end else begin
        res_q <= 64'(gb >> 64);
        if (take || lu[l] == U_EI) eios_q <= take && lu[l] == U_EIOS;
        if (take) was_ei_q <= lu[l] == U_EI;
        if (take) begin
          prev_q <= prev_d;
          dc_q   <= dc_d;
          // Data Parity: scrambled Data Block bits before precoding, from the last SDS / Control SKP
          if (lu[l] == U_SDS || lu[l] == U_EI || (lu[l] == U_SKP && ctl_d && second)) par_q <= 1'b0;
          else if (lu[l] == U_FLIT) par_q <= par_q ^ (^coded);
        end
      end
    end
  end

  always_comb begin
    if (!take || unit == U_EI) fill_d = '0;     // the held word goes out; EI drops nothing (padded)
    else fill_d = widx[0] ? fill_q : fill_q + 7'd2;
  end

  assign tx_data_valid_o = 1'b1;

  // ---- registers
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      fill_q       <= '0;
      unit_q       <= U_EI;
      widx_q       <= '0;
      ulen_q       <= 6'd1;
      mode_q       <= TX_EI;
      on_q         <= '0;
      tsym_q       <= '0;
      stream_q     <= 1'b0;
      skp_pend_q   <= 1'b0;
      ctl_q        <= 1'b0;
      eieos_pend_q <= 1'b0;
      flits_q      <= '0;
      blocks_q     <= '0;
      ts_cnt_q     <= '0;
      after_data_q <= 1'b0;
      flit_sr_q    <= '0;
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
      fill_q <= fill_d;
      if (take) begin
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
        ctl_q        <= ctl_d;
        eieos_pend_q <= eieos_pend_d;
        flits_q      <= flits_d;
        blocks_q     <= blocks_d;
        ts_cnt_q     <= ts_cnt_d;
        after_data_q <= after_data_d;
        for (int w = 0; w <= $clog2(NL); w++) if (wl_q == 3'(w)) flit_sr_q <= flit_cur >> (64 << w);
      end else begin                            // pulses that arrive while the Block logic waits
        eieos_pend_q <= eieos_pend_q || eieos_req_i;
        if (ts_cnt_clr_i && ts_cnt_q < 6'd32) ts_cnt_q <= '0;
      end
    end
  end

  assign ts_sent_o    = take && start && unit == U_TS;
  assign eieos_sent_o = take && start && unit == U_EIEOS;
  assign skp_sent_o   = take && start && unit == U_SKP;
  assign idle_o       = unit_q == U_EI && fill_q == '0;
  assign stream_o     = stream_q;

`ifdef P6_CHECKS
  // L0p: the second sequencer has finished its unit when the slot comes: a SKP never cuts an EIEOSQ or a TS
  always_ff @(posedge clk)
    if (rst_n && take && side_run_q && unit_q == U_FLIT && unit != U_FLIT) assert (sidx_q == slen_q - 4'd1);
`endif

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_tx32.sby): unit sequencing, gearbox and counters ---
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
  // Blocks taken by the gearbox minus words sent: the occupancy never passes one word
  always_comb begin
    if (rst_n) begin
      assert (fill_q <= 7'd64 && !fill_q[0]);
      assert (unit_q <= U_EIOS);
      assert (6'(widx_q) < ulen_q);
      assert (wl_q <= 3'd4 && (!stream_q || wl_q <= f_wl));
      if (side_run_q) assert (stream_q);
      // unit lengths in half Blocks
      case (unit_q)
        U_EI:    assert (ulen_q == 6'd1 || ulen_q == EI_MIN);
        U_EIEOS: assert (ulen_q == 6'd4);           // EIEOSQ: two, uninterrupted (§4.2.5.3)
        U_FLIT:  assert (ulen_q == 6'd32 >> wl_q);
        default: assert (ulen_q == 6'd2);
      endcase
      if (unit_q == U_EI) assert (fill_q == '0);
      // at most 32 TS between EIEOS; SKP spacing counter bounded (370 to 375 Blocks, §4.2.8.4)
      assert (ts_cnt_q <= 6'd32);
      // counted Blocks: < 371 before a TS / EIEOSQ, + 2 for the EIEOSQ, + 1 each for an SDS and an EIOS
      assert (32'(blocks_q) <= SKP_BLOCKS + 3);
      if (unit_q == U_SDS) assert (32'(blocks_q) <= SKP_BLOCKS + 1);
      if (unit_q == U_EIOS) assert (32'(blocks_q) <= SKP_BLOCKS + 2);
      if (unit_q == U_TS || unit_q == U_EIEOS) assert (32'(blocks_q) < SKP_BLOCKS);
      if (stream_q && unit_q == U_FLIT) assert (blocks_q == 0);
      if (skp_pend_q) assert (unit_q == U_SDS || unit_q == U_EIEOS);
      if (unit_q == U_SDS) assert (skp_pend_q && ctl_q);
      // an Ordered Set slot after exactly os_flits flits of a Data Stream (Table 4-21)
      if (stream_q) assert (flits_q <= os_flits32(wl_q));
      else assert (flits_q == '0);
      // flits only inside a Data Stream; a Data Stream only after the SDS and its Control SKP
      if (unit_q == U_FLIT) assert (stream_q);
      if (stream_q) assert (unit_q inside {U_FLIT, U_SKP});
      if (stream_q && unit_q == U_SKP) assert (flits_q == '0);
      if (flit_take_o) assert (stream_q && start);
      if (unit_q == U_EI) assert (!stream_q);
    end
  end
  // Electrical Idle is entered only after an EIOS (§4.2.5.3)
  always_ff @(posedge clk) begin
    if (f_past && rst_n && $past(rst_n) && unit_q == U_EI) assert ($past(unit_q) inside {U_EI, U_EIOS});
    if (f_past && rst_n && $past(rst_n) && $past(unit_q) == U_EIOS) assert (unit_q inside {U_EIOS, U_EI});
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
  logic [NL-1:0][63:0] f_sym;
  for (genvar g = 0; g < int'(NL); g++) begin : g_f_sym
    assign f_sym[g] = g_lane[g].sym;
  end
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
      assert (flit_take_o == (take && start && unit == U_FLIT));
      if (unit_q == U_FLIT) assert (f_know);
      if (unit_q == U_FLIT && 8'(widx_q) < f_kw && 32'(wl_q) <= $clog2(NL))
          assert (flit_sr_q[8*f_kpos[7:0]+:8] == f_byte);
      for (int l = 0; l < F_LANES; l++) begin
        if (take && lu[l] == U_FLIT && 32'(wl_q) <= $clog2(NL) && 8'(widx) == f_kw
            && 8'(logical_i[l]) == (f_kr & 8'((9'd1 << wl_q) - 9'd1)))
          assert (f_sym[l][8*(f_kr>>wl_q)+:8] == (flit_take_o ? flit_i[8*f_k+:8] : f_byte));
      end
    end
  end

`ifndef P6_F_BYTES
  // ---- the gearbox: one bit of a half Block, chosen freely, goes out in its word: this one, or the next one
  // 0 .. 65 of the first half with its Sync Header, 0 .. 63 of the second one
  logic [6:0] f_g;
  logic [7:0] f_gp;
  logic f_gin, f_gnext, f_gbit;
  logic [5:0] f_gq;
  always_ff @(posedge clk) f_g <= f_g;
  always_comb assume (f_g < 7'd66);
  assign f_gp = 8'(fill_q) + 8'(f_g);
  assign f_gin = take && lu[0] != U_EI && (!li[0][0] || f_g < 7'd64);
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) f_gnext <= 1'b0;
    else f_gnext <= f_gin && f_gp >= 8'd64 && f_gp < 8'd128;
  always_ff @(posedge clk) begin
    f_gbit <= li[0][0] ? half[0][f_g+7'd2] : half[0][f_g];
    f_gq   <= f_gp[5:0];
  end
  logic [63:0] f_word;
  always_comb for (int k = 0; k < 8; k++) f_word[8*k+:8] = tx_data_o[10*k+:8];
  always_comb begin
    if (rst_n && f_past && on[0]) begin
      if (f_gin && f_gp < 8'd64 && 7'(f_gp) >= fill_q) assert (f_word[f_gp[5:0]] == (li[0][0] ? half[0][f_g+7'd2]
          : half[0][f_g]));
      if (f_gnext) assert (f_word[f_gq] == f_gbit && 7'(f_gq) < fill_q);
    end
    if (rst_n && f_past) assert ((g_lane[0].res_q >> fill_q) == '0);
    // helper invariants: a Lane follows the second sequencer only while that runs, in step with the half Blocks of
    // the flits
    if (rst_n && stream_q) for (int l = 0; l < int'(NL); l++) if (lm_q[l] == L_SIDE) assert (side_run_q);
    if (rst_n && side_run_q && unit_q == U_FLIT) assert (sidx_q[0] == widx_q[0] && !slen_q[0] && sidx_q < slen_q);
  end

  // ---- contents of an SDS (Table 4-42) and of a SKP Ordered Set, Standard and Control (Tables 4-52, 4-53), 16
  // symbols, not
  // scrambled. f_par: Data Parity, Data Block bits after scrambling and before precoding, since the last SDS or
  // Control SKP
  logic f_par;
  logic [7:0] f_c;
  logic [14:0] f_d;                          // Margin payload of No Command: d[14:7] = symbol 15, d[6:0] = symbol 14
  logic [4:0] f_crc;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_par <= 1'b0;
    else if (take) begin
      if (lu[0] inside {U_SDS, U_EI} || (lu[0] == U_SKP && ctl_d && li[0][0])) f_par <= 1'b0;
      else if (lu[0] == U_FLIT) f_par <= f_par ^ (^g_lane[0].coded);
    end
  end
  assign f_d = {8'h9C, 7'h38};               // §4.2.18.1: Receiver Number 000b, Margin Type 111b, payload 9Ch
  always_comb begin
    f_crc[0] = f_d[0] ^ f_d[3] ^ f_d[5] ^ f_d[6] ^ f_d[9] ^ f_d[10] ^ f_d[11] ^ f_d[12] ^ f_d[13];
    f_crc[1] = f_d[1] ^ f_d[4] ^ f_d[6] ^ f_d[7] ^ f_d[10] ^ f_d[11] ^ f_d[12] ^ f_d[13] ^ f_d[14];
    f_crc[2] = f_d[0] ^ f_d[2] ^ f_d[3] ^ f_d[6] ^ f_d[7] ^ f_d[8] ^ f_d[9] ^ f_d[10] ^ f_d[14];
    f_crc[3] = f_d[1] ^ f_d[3] ^ f_d[4] ^ f_d[7] ^ f_d[8] ^ f_d[9] ^ f_d[10] ^ f_d[11];
    f_crc[4] = f_d[2] ^ f_d[4] ^ f_d[5] ^ f_d[8] ^ f_d[9] ^ f_d[10] ^ f_d[11] ^ f_d[12];
  end
  always_comb begin
    f_c = '0;
    if (rst_n && f_past) begin
      assert (g_lane[0].par_q == f_par);
      for (int k = 0; k < 8; k++) begin
        if (take && lu[0] == U_SDS) begin
          f_c = k == 0 && !li[0][0] ? 8'hE1 : 8'h87;
          assert (g_lane[0].coded[8*k+:8] == f_c && half[0][2+8*k+:8] == f_c);
        end
        if (take && lu[0] == U_SKP) begin
          if (!li[0][0] || k < 4) f_c = 8'h99;                                                 // symbols 0 .. 11
          else if (k == 4) f_c = ctl_d ? 8'h78 : 8'hE1;
          else if (k == 5) f_c = ctl_d ? {{3{f_par}}, f_crc} :
                                 {after_data_d && lm[0] == L_MAIN ? f_par : ~g_lane[0].lfsr[22], g_lane[0].lfsr[22:16]};
          else if (k == 6) f_c = ctl_d ? {^{f_crc, f_d}, f_d[6:0]} : g_lane[0].lfsr[15:8];
          else f_c = ctl_d ? f_d[14:7] : g_lane[0].lfsr[7:0];
          assert (g_lane[0].coded[8*k+:8] == f_c && half[0][2+8*k+:8] == f_c);
        end
      end
      if (take && lu[0] inside {U_SKP, U_SDS}) assert (half[0][1:0] == 2'b01);                 // Ordered Set Block
      if (take && lu[0] == U_FLIT) assert (half[0][1:0] == 2'b10);                             // Data Block
    end
  end
`endif
`endif

endmodule
