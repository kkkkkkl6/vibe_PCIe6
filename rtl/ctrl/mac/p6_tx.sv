// Transmit path at 2.5 GT/s: 8 symbols per lane per word, one word every other PCLK (tick_i),
// TxDataValid high on the PCLK after each tick (PIPE Table 3-1, 80-bit width).
// Units, chosen at unit boundaries from mode_i and sent whole:
//   EI    1 word (32 ns, more than TTX-IDLE-MIN), Electrical Idle (TxElecIdle = 1111), entered through an EIOS
//   EIOS  1 word: COM IDL IDL IDL (Table 4-31), then 4 symbol times idle (TxElecIdle = 1100), §4.2.5.3
//   SKP   1 word: two SKP Ordered Sets back to back (COM SKP SKP SKP x2), every SKP_INTERVAL
//         symbol times (§4.2.8.4). Two keep the word boundary; back-to-back SKP OS are allowed.
//   TS    2 words: TS1 or TS2 with per-lane Link / Lane numbers (§4.2.5.1)
//   FLIT  (32 >> wlog2) words: one flit (flit_i, taken when the unit starts) striped over the
//         configured lanes: flit byte k on logical lane k mod width (§4.2.3)
//   IDLE  1 word of Idle data 00h (Non-Flit Mode)
// Data symbols are scrambled (§4.2.1.3): COM resets the LFSR, SKP does not advance it.
module p6_tx
  import p6_mac_pkg::*;
#(
    parameter int unsigned NL = 4
) (
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic                    tick_i,
    input  tx_mode_t                mode_i,
    input  logic [NL-1:0]           lane_on_i,
    input  logic [NL-1:0]           link_pad_i,
    input  logic [7:0]              link_i,
    input  logic [NL-1:0]           lane_pad_i,
    input  logic [NL-1:0][7:0]      lane_num_i,
    input  logic [7:0]              rate_id_i,
    input  logic [7:0]              ctrl_i,
    input  logic                    eq_i,         // EQ TS2: symbol 6 = eq_sym_i (Table 4-26)
    input  logic [NL-1:0][7:0]      eq_sym_i,
    input  logic [NL-1:0][3:0]      logical_i,
    input  logic [2:0]              wlog2_i,
    input  logic [8*256-1:0]        flit_i,       // next flit to send (from the flit layer)
    output logic                    flit_take_o,  // pulse: flit_i was taken (a FLIT unit started)
    // PIPE
    output logic [NL*80-1:0]        tx_data_o,
    output logic [NL*4-1:0]         tx_elec_idle_o,
    output logic                    tx_data_valid_o,
    // to the LTSSM (pulses on the tick a unit starts)
    output logic                    ts_sent_o,
    output logic                    ts2_sent_o,
    output logic                    flit_sent_o,
    output logic                    idle_sent_o
);

  typedef enum logic [2:0] {
    U_EI   = 3'd0,
    U_SKP  = 3'd1,
    U_TS   = 3'd2,
    U_FLIT = 3'd3,
    U_IDLE = 3'd4,
    U_EIOS = 3'd5
  } unit_t;

  unit_t unit_q, unit;
  logic [4:0] widx_q, widx;
  logic [5:0] ulen_q, ulen;  // words in the unit: 1 .. 32 (a flit on x1 is 32 words)
  logic [10:0] since_skp_q;
  // fields latched at the start of a unit
  tx_mode_t mode_q, mode;
  logic [NL-1:0] on_q, on;
  logic [NL-1:0] link_pad_q, link_pad;
  logic [7:0] link_q, link;
  logic [NL-1:0] lpad_q, lpad;
  logic [NL-1:0][7:0] lnum_q, lnum;
  logic start;

  // ---- unit sequencing
  always_comb begin
    start = 6'(widx_q) == ulen_q - 6'd1;
    unit = unit_q;
    widx = widx_q + 5'd1;
    ulen = ulen_q;
    mode = mode_q;
    on = on_q;
    link_pad = link_pad_q;
    link = link_q;
    lpad = lpad_q;
    lnum = lnum_q;
    if (start) begin
      widx = '0;
      mode = mode_i;
      on = lane_on_i;
      link_pad = link_pad_i;
      link = link_i;
      lpad = lane_pad_i;
      lnum = lane_num_i;
      if (mode_i == TX_EI || unit_q == U_EIOS) begin  // always Electrical Idle after an EIOS
        unit = (unit_q == U_EI || unit_q == U_EIOS) ? U_EI : U_EIOS;
        ulen = 6'd1;
      end else if (32'(since_skp_q) >= SKP_INTERVAL) begin
        unit = U_SKP;
        ulen = 6'd1;
      end else if (mode_i == TX_TS1 || mode_i == TX_TS2) begin
        unit = U_TS;
        ulen = 6'd2;
      end else if (mode_i == TX_FLIT) begin
        unit = U_FLIT;
        ulen = 6'd32 >> wlog2_i;
      end else begin
        unit = U_IDLE;
        ulen = 6'd1;
      end
      // the Lanes that were sending go on up to and with the EIOS, also when lane_on_i is cleared
      // together with the mode
      if (mode_i == TX_EI || unit_q == U_EIOS) on = on_q;
    end
  end

  // ---- symbols of this word
  logic [7:0] ks_init, ks_adv, ks_scr;
  logic [NL-1:0][63:0] bytes;
  logic [NL-1:0][7:0] kflag;
  logic [63:0] ks;

  // The flit being sent: loaded from flit_i when a FLIT unit starts, then shifted down by one word
  // (8 x width bytes) per word, so the bytes of the current word are always at the bottom.
  logic [8*256-1:0] flit_sr_q, flit_cur;
  assign flit_cur = (start && unit == U_FLIT) ? flit_i : flit_sr_q;
  // the bytes of one word are among the lowest 8 x NL of the flit: byte (symbol k, logical Lane) = k x width + Lane
  localparam int unsigned IW = 3 + $clog2(NL);
  logic [64*NL-1:0] flit_beat;
  assign flit_beat = flit_cur[64*NL-1:0];
  assign flit_take_o = tick_i && start && unit == U_FLIT;

  always_comb begin
    logic [7:0] id;
    id = (mode == TX_TS2) ? TS2_ID : TS1_ID;
    ks_init = '0;
    ks_adv = '1;
    ks_scr = '0;
    bytes = '0;
    kflag = '0;
    case (unit)
      U_SKP: begin
        ks_init = 8'b0001_0001;
        ks_adv  = '0;
        for (int l = 0; l < int'(NL); l++) begin
          bytes[l] = {K_SKP, K_SKP, K_SKP, K_COM, K_SKP, K_SKP, K_SKP, K_COM};
          kflag[l] = '1;
        end
      end
      U_TS: begin
        ks_init = (widx == 0) ? 8'b0000_0001 : 8'b0;
        for (int l = 0; l < int'(NL); l++) begin
          if (widx == 0) begin
            bytes[l] = {id, eq_i ? eq_sym_i[l] : id, ctrl_i, rate_id_i, 8'h00, lpad[l] ? K_PAD : lnum[l],
                        link_pad[l] ? K_PAD : link, K_COM};
            kflag[l] = {5'b0, lpad[l], link_pad[l], 1'b1};
          end else begin
            bytes[l] = {8{id}};
          end
        end
      end
      U_FLIT: begin
        ks_scr = '1;
        // symbol b of logical lane l is byte b * width + l of this word
        for (int l = 0; l < int'(NL); l++) begin
          for (int b = 0; b < 8; b++) begin
            bytes[l][8*b+:8] = flit_beat[8*IW'((b<<wlog2_i)+32'(logical_i[l]))+:8];
          end
        end
      end
      U_IDLE: ks_scr = '1;
      U_EIOS: begin
        ks_init = 8'b0000_0001;
        for (int l = 0; l < int'(NL); l++) begin
          bytes[l] = {32'h0, K_IDL, K_IDL, K_IDL, K_COM};
          kflag[l] = 8'b0000_1111;
        end
      end
      default: ;
    endcase
  end

  /* verilator lint_off PINCONNECTEMPTY */  // the LFSR value is only used at 64 GT/s
  p6_scrambler #(
      .NBYTES(8),
      .GEN3  (1'b0)
  ) u_lfsr (
      .clk       (clk),
      .rst_n     (rst_n),
      .seed_i    ('0),
      .load_i    (1'b0),
      .valid_i   (tick_i && unit != U_EI),
      .data_i    ('0),
      .scramble_i('1),
      .advance_i (ks_adv),
      .init_i    (ks_init),
      .data_o    (ks),
      .lfsr_o    ()
  );
  /* verilator lint_on PINCONNECTEMPTY */

  // ---- 8b/10b per lane
  /* verilator lint_off UNUSEDSIGNAL */  // all lanes share one valid; lane 0's is used
  logic [NL-1:0] enc_valid;
  /* verilator lint_on UNUSEDSIGNAL */
  for (genvar l = 0; l < int'(NL); l++) begin : g_lane
    logic [63:0] d;
    always_comb begin
      for (int b = 0; b < 8; b++) d[8*b+:8] = bytes[l][8*b+:8] ^ (ks_scr[b] ? ks[8*b+:8] : 8'h00);
    end
    /* verilator lint_off PINCONNECTEMPTY */
    p6_enc_8b10b #(
        .NSYM(8)
    ) u_enc (
        .clk    (clk),
        .rst_n  (rst_n),
        .valid_i(tick_i),
        .data_i (d),
        .k_i    (kflag[l]),
        .valid_o(enc_valid[l]),
        .code_o (tx_data_o[80*l+:80]),
        .rd_o   ()
    );
    /* verilator lint_on PINCONNECTEMPTY */
  end

  assign tx_data_valid_o = enc_valid[0];

  // ---- registers
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      unit_q         <= U_EI;
      widx_q         <= '0;
      ulen_q         <= 6'd1;
      since_skp_q    <= '0;
      flit_sr_q      <= '0;
      mode_q         <= TX_EI;
      on_q           <= '0;
      link_pad_q     <= '1;
      link_q         <= '0;
      lpad_q         <= '1;
      lnum_q         <= '0;
      tx_elec_idle_o <= '1;
      ts_sent_o      <= 1'b0;
      ts2_sent_o     <= 1'b0;
      flit_sent_o    <= 1'b0;
      idle_sent_o    <= 1'b0;
    end else begin
      ts_sent_o   <= 1'b0;
      ts2_sent_o  <= 1'b0;
      flit_sent_o <= 1'b0;
      idle_sent_o <= 1'b0;
      if (tick_i) begin
        unit_q     <= unit;
        widx_q     <= widx;
        ulen_q     <= ulen;
        mode_q     <= mode;
        on_q       <= on;
        link_pad_q <= link_pad;
        if (unit == U_FLIT) begin  // next word's bytes to the bottom
          for (int w = 0; w <= $clog2(NL); w++) if (wlog2_i == 3'(w)) flit_sr_q <= flit_cur >> (64 << w);
        end
        link_q     <= link;
        lpad_q     <= lpad;
        lnum_q     <= lnum;
        if (unit == U_EI) since_skp_q <= '0;
        else if (unit == U_SKP) since_skp_q <= '0;
        else if (since_skp_q < 11'd2040) since_skp_q <= since_skp_q + 11'd8;
        for (int l = 0; l < int'(NL); l++)
        tx_elec_idle_o[4*l+:4] <= (unit == U_EI || !on[l]) ? 4'hF : (unit == U_EIOS ? 4'hC : 4'h0);
        if (start) begin
          ts_sent_o   <= unit == U_TS;
          ts2_sent_o  <= unit == U_TS && mode == TX_TS2;
          flit_sent_o <= unit == U_FLIT;
          idle_sent_o <= unit == U_IDLE;
        end
      end
    end
  end

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_mac_ctrl.sby): unit sequencing ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);
  // the LTSSM gives a width code 0..4 (x1..x16): wlog2_o in p6_ltssm
  always_comb assume (wlog2_i <= 3'd4);
  always_comb begin
    if (rst_n) begin
      assert (unit_q <= U_EIOS);
      assert (6'(widx_q) < ulen_q);
      assert (ulen_q >= 6'd1 && ulen_q <= 6'd32);
      if (unit_q == U_FLIT) assert (ulen_q inside {6'd2, 6'd4, 6'd8, 6'd16, 6'd32});
      if (unit_q inside {U_EI, U_SKP, U_IDLE, U_EIOS}) assert (ulen_q == 6'd1);
      if (unit_q == U_TS) assert (ulen_q == 6'd2);
      assert (since_skp_q[2:0] == 3'd0);  // counts in steps of 8 symbols
      assert (since_skp_q <= 11'd2040);
      // a flit is taken only when a FLIT unit starts
      if (flit_take_o) assert (start && unit == U_FLIT && tick_i);
    end
  end
  // Electrical Idle only after an EIOS, and always after one (§4.2.5.3)
  always_ff @(posedge clk) begin
    if (f_past && rst_n && $past(rst_n)) begin
      if (unit_q == U_EI) assert ($past(unit_q) inside {U_EI, U_EIOS});
      if ($past(unit_q) == U_EIOS) assert (unit_q inside {U_EIOS, U_EI});
    end
  end

  // every flit unit takes its flit
  always_comb if (rst_n) assert (flit_take_o == (tick_i && start && unit == U_FLIT));
`endif

endmodule
