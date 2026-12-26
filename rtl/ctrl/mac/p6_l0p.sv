// L0p (§4.2.6.7): Link width changes inside L0, at 32 and 64 GT/s.
//
// Negotiation with Link Management DLLPs (Table 4-44). req_i asks for the width req_wl_i.
//   S_IDLE  nothing in progress. A request of our own may start 1 µs after the last change
//   S_WAIT  our request is out. Asked again after 2 µs without an answer, three times at most. A smaller width: an EIOS
//           on just these Lanes counts as the Ack
//   S_DOWN  both ends agreed to a smaller width: the transmitter turns Lanes off at its next Ordered Set slot, the
//           receiver when their EIOS arrives
//   S_UP    a larger width: the end that asked starts training on the idle Lanes, the other one when it sees them leave
//           Electrical Idle. Eight TS1 or TS2 received: send TS2; eight TS2 received and 16 sent after the first one:
//           SDS, and the Lanes join at the next slot. 24 ms at most, then Recovery
// Requests of both ends at the same time: with priority set on both the lower width wins, on one that one; on none the
// higher width; the same width: the Downstream Port. The end that loses answers with an Ack.
// A request for less width without priority is refused with nak_dn_i = 1, every request with en_i = 0.
// Leaving L0 ends everything; Recovery uses the configured width.
module p6_l0p
  import p6_mac_pkg::*;
  import p6_fields_pkg::*;
#(
    parameter int unsigned NL       = 4,
    parameter bit          IS_DSP   = 1'b0,
    parameter bit          FAST_SIM = 1'b0
) (
    input  logic                clk,
    input  logic                rst_n,
    input  logic                tb_i,          // 16 ns time base
    input  logic                in_l0_i,
    input  logic                hs_i,          // 32 or 64 GT/s
    input  logic                capable_i,     // both ends have the L0p Capability (§4.2.7.3.5)
    input  logic                hold_i,        // the Link is going to L1 or L2: no answer, no request
    // configured Link and present widths
    input  logic [NL-1:0]       mask_i,
    input  logic [NL-1:0][3:0]  logical_i,
    input  logic [2:0]          cfg_wl_i,
    input  logic [2:0]          tx_wl_i,
    input  logic [2:0]          rx_wl_i,
    input  logic [7:0]          link_i,
    // control
    input  logic                en_i,          // L0p Enable (§7.7.9.3)
    input  logic                nak_dn_i,      // refuse to get narrower
    input  logic                req_i,         // level, until ack_o
    input  logic [2:0]          req_wl_i,
    input  logic                req_prio_i,
    output logic                ack_o,         // pulse: the request is over ...
    output logic                ok_o,          // ... with the width asked for
    output logic                busy_o,
    // DLLPs
    input  logic                rx_dllp_valid_i,
    input  logic [31:0]         rx_dllp_i,
    input  logic                dllp_take_i,
    output logic                dllp_ov_o,
    output logic [31:0]         dllp_o,
    // receive Lanes
    input  logic [NL-1:0]       rx_idle_i,
    input  logic [NL-1:0]       ts_valid_i,
    /* verilator lint_off UNUSEDSIGNAL */
    input  ts_t  [NL-1:0]       ts_i,
    /* verilator lint_on UNUSEDSIGNAL */
    output logic                rx_dn_o,       // an EIOS on the Lanes from rx_dn_wl_o on is expected
    output logic [2:0]          rx_dn_wl_o,
    output logic                rx_up_o,       // Lanes up to rx_up_wl_o may join
    output logic [2:0]          rx_up_wl_o,
    // transmitters
    output logic                tx_dn_o,
    output logic                tx_side_o,
    output logic [2:0]          tx_wl_o,       // width for tx_dn_o / tx_side_o
    output logic                side_ts2_o,
    output logic                side_done_o,
    output logic                side_eieos4_o,
    input  logic                side_ts2_sent_i,
    output logic                tmo_o          // pulse: the Lanes did not train in time: Recovery
);

  localparam int unsigned T_1US = 63;                              // in 16 ns units
  localparam int unsigned T_2US = 125;
  localparam int unsigned T_UP  = FAST_SIM ? 12_500 : 1_500_000;   // 24 ms
  localparam logic [3:0] C_REQ = 4'b0100, C_ACK = 4'b0110, C_NAK = 4'b0111;

  typedef enum logic [1:0] {
    S_IDLE = 2'd0,
    S_WAIT = 2'd1,
    S_DOWN = 2'd2,
    S_UP   = 2'd3
  } st_t;

  function automatic logic [3:0] wcode(input logic [2:0] wl);      // x16 is 0000b
    wcode = wl == 3'd4 ? 4'b0000 : 4'(4'b0001 << wl);
  endfunction
  function automatic logic [3:0] wdec(input logic [3:0] c);        // {valid, log2 width}
    case (c)
      4'b0001: wdec = {1'b1, 3'd0};
      4'b0010: wdec = {1'b1, 3'd1};
      4'b0100: wdec = {1'b1, 3'd2};
      4'b1000: wdec = {1'b1, 3'd3};
      4'b0000: wdec = {1'b1, 3'd4};
      default: wdec = 4'd0;
    endcase
  endfunction

  st_t st_q;
  logic mine_q, prio_q;                 // we asked; with priority
  logic [2:0] tgt_q;
  logic [21:0] t_q;                     // time in this state
  logic [6:0] cool_q;                   // time since the last change
  logic [1:0] try_q;
  logic snd_q;                          // a DLLP waits
  logic [3:0] scmd_q;
  logic [2:0] swl_q;
  logic sprio_q;
  logic run_q;                          // S_UP: the transmitter trains the Lanes
  logic [NL-1:0][3:0] c1_q, c2_q;       // TS1 / TS2 in a row, TS2 in a row
  logic seen2_q, got8_q;                // one, and eight, TS2 on every Lane (they join while ours still train)
  logic [4:0] sent2_q;
  logic ts2_q, done_q, exit_q;

  logic usable;
  assign usable = in_l0_i && hs_i && capable_i;

  // ---- DLLP received
  /* verilator lint_off UNUSEDSIGNAL */  // reserved bits
  dllp_link_mgmt_t rx;
  /* verilator lint_on UNUSEDSIGNAL */
  logic [3:0] rw;
  logic rx_req, rx_ack, rx_nak;
  assign rx = rx_dllp_i;
  assign rw = wdec(rx.l0p_cmd == C_REQ ? rx.link_width : rx.response_payload);
  always_comb begin
    logic v;
    v = rx_dllp_valid_i && usable && !hold_i && rx.dllp_type == DLLP_TYPE_LINK_MGMT && rx.lm_type == 8'h00 && rw[3];
    rx_req = v && rx.l0p_cmd == C_REQ && rw[2:0] <= cfg_wl_i;
    rx_ack = v && rx.l0p_cmd == C_ACK;
    rx_nak = v && rx.l0p_cmd == C_NAK;
  end

  // ---- Lanes being activated
  logic [NL-1:0] side;
  always_comb begin
    for (int l = 0; l < int'(NL); l++)
      side[l] = mask_i[l] && st_q == S_UP && 32'(logical_i[l]) >= (1 << rx_wl_i) && 32'(logical_i[l]) < (1 << tgt_q);
  end
  logic all8, all82, all2, any_exit, all_exit, any1;
  always_comb begin
    all8 = side != '0;
    all82 = side != '0;
    all2 = side != '0;
    any1 = 1'b0;
    for (int l = 0; l < int'(NL); l++) begin
      if (side[l]) begin
        if (c1_q[l] < 4'd8) all8 = 1'b0;
        if (c2_q[l] < 4'd8) all82 = 1'b0;
        if (c2_q[l] == '0) all2 = 1'b0;
        if (c1_q[l] >= 4'd2) any1 = 1'b1;
      end
    end
    any_exit = |(side & ~rx_idle_i);
    all_exit = (side & rx_idle_i) == '0;
  end

  // ---- both ends ask at the same time
  logic win;
  always_comb begin
    if (prio_q && rx.l0p_priority) win = tgt_q < rw[2:0] || (tgt_q == rw[2:0] && IS_DSP);
    else if (prio_q != rx.l0p_priority) win = prio_q;
    else win = tgt_q > rw[2:0] || (tgt_q == rw[2:0] && IS_DSP);
  end

  logic start, finish;                  // the change agreed starts now with start_wl
  logic [2:0] start_wl;
  assign finish = st_q inside {S_DOWN, S_UP} && tx_wl_i == tgt_q && rx_wl_i == tgt_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      st_q    <= S_IDLE;
      mine_q  <= 1'b0;
      prio_q  <= 1'b0;
      tgt_q   <= '0;
      t_q     <= '0;
      cool_q  <= '0;
      try_q   <= '0;
      snd_q   <= 1'b0;
      scmd_q  <= '0;
      swl_q   <= '0;
      sprio_q <= 1'b0;
      ack_o   <= 1'b0;
      ok_o    <= 1'b0;
      tmo_o   <= 1'b0;
    end else begin
      ack_o <= 1'b0;
      tmo_o <= 1'b0;
      if (dllp_take_i) snd_q <= 1'b0;
      if (tb_i && t_q != '1) t_q <= t_q + 22'd1;
      if (tb_i && cool_q != '1) cool_q <= cool_q + 7'd1;
      if (!usable) begin
        st_q   <= S_IDLE;
        snd_q  <= 1'b0;
        cool_q <= '0;
        // a request that cannot be done, or was done by Recovery
        if (req_i && !ack_o && in_l0_i) begin
          ack_o <= 1'b1;
          ok_o  <= req_wl_i == cfg_wl_i;
        end
      end else begin
        case (st_q)
          S_IDLE: begin
            if (req_i && !ack_o) begin
              if (!en_i || req_wl_i > cfg_wl_i || req_wl_i == rx_wl_i) begin
                ack_o <= 1'b1;
                ok_o  <= req_wl_i == rx_wl_i;
              end else if (32'(cool_q) > T_1US && !hold_i && !snd_q && !rx_req) begin
                st_q    <= S_WAIT;
                mine_q  <= 1'b1;
                prio_q  <= req_prio_i;
                tgt_q   <= req_wl_i;
                t_q     <= '0;
                try_q   <= '0;
                snd_q   <= 1'b1;
                scmd_q  <= C_REQ;
                swl_q   <= req_wl_i;
                sprio_q <= req_prio_i;
              end
            end
          end
          S_WAIT: begin
            if (rx_nak && rw[2:0] == tgt_q) begin
              st_q  <= S_IDLE;
              ack_o <= 1'b1;
              ok_o  <= 1'b0;
            end else if (32'(t_q) > T_2US && !snd_q) begin
              t_q   <= '0;
              try_q <= try_q + 2'd1;
              if (try_q == 2'd2 || hold_i) begin
                st_q  <= S_IDLE;
                ack_o <= 1'b1;
                ok_o  <= 1'b0;
              end else snd_q <= 1'b1;
            end
          end
          S_UP: begin
            if (32'(t_q) >= T_UP) begin
              t_q   <= '0;
              tmo_o <= 1'b1;
            end
          end
          default: ;
        endcase
        // --- a request of the other end
        // no answer: a change is in progress (only our own Ack is repeated, it was lost), or our own request wins
        if (rx_req && !(st_q inside {S_DOWN, S_UP} && (rw[2:0] != tgt_q || mine_q)) && !(st_q == S_WAIT && win)) begin
          snd_q   <= 1'b1;
          swl_q   <= rw[2:0];
          sprio_q <= 1'b0;
          scmd_q  <= (!en_i || (rw[2:0] < rx_wl_i && nak_dn_i && !rx.l0p_priority && st_q == S_IDLE)) ? C_NAK : C_ACK;
        end
        // L0p was disabled while our request was out: it is over too
        if (rx_req && st_q == S_WAIT && !win && !en_i) begin
          st_q  <= S_IDLE;
          ack_o <= 1'b1;
          ok_o  <= 1'b0;
        end
        if (start) begin
          tgt_q <= start_wl;
          t_q   <= '0;
          // (the receiver may be at the new width already, see S_WAIT)
          st_q  <= start_wl < tx_wl_i ? S_DOWN : start_wl > tx_wl_i ? S_UP : S_IDLE;
          if (rx_req) mine_q <= 1'b0;
          // our own request lost against the other one: it stays, and is made again later
        end
        if (finish) begin
          st_q   <= S_IDLE;
          cool_q <= '0;
          if (mine_q) begin
            ack_o <= 1'b1;
            ok_o  <= 1'b1;
          end
        end
      end
    end
  end

  always_comb begin
    start = 1'b0;
    start_wl = tgt_q;
    if (usable) begin
      if (st_q == S_WAIT && rx_ack && rw[2:0] == tgt_q) start = 1'b1;
      // the partner turned the Lanes off: the Ack was lost
      else if (st_q == S_WAIT && tgt_q < cfg_wl_i && rx_wl_i == tgt_q) start = 1'b1;
      else if (rx_req && en_i && (st_q == S_IDLE || (st_q == S_WAIT && !win)) &&
               !(rw[2:0] < rx_wl_i && nak_dn_i && !rx.l0p_priority && st_q == S_IDLE)) begin
        start = 1'b1;
        start_wl = rw[2:0];
      end
    end
  end

  // ---- training of the Lanes being activated
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      run_q   <= 1'b0;
      c1_q    <= '0;
      c2_q    <= '0;
      seen2_q <= 1'b0;
      got8_q  <= 1'b0;
      sent2_q <= '0;
      ts2_q   <= 1'b0;
      done_q  <= 1'b0;
      exit_q  <= 1'b0;
    end else if (st_q != S_UP || !usable) begin
      run_q   <= 1'b0;
      c1_q    <= '0;
      c2_q    <= '0;
      seen2_q <= 1'b0;
      got8_q  <= 1'b0;
      sent2_q <= '0;
      ts2_q   <= 1'b0;
      done_q  <= 1'b0;
      exit_q  <= 1'b0;
    end else begin
      if (mine_q || any_exit) run_q <= 1'b1;
      if (all_exit || any1) exit_q <= 1'b1;
      for (int l = 0; l < int'(NL); l++) begin
        if (side[l] && ts_valid_i[l]) begin
          if (ts_i[l].ts0 || ts_i[l].link_pad || ts_i[l].link != link_i || ts_i[l].lane_pad ||
              ts_i[l].lane != 8'(logical_i[l])) begin
            c1_q[l] <= '0;
            c2_q[l] <= '0;
          end else begin
            if (c1_q[l] != '1) c1_q[l] <= c1_q[l] + 4'd1;
            c2_q[l] <= !ts_i[l].ts2 ? '0 : c2_q[l] == '1 ? c2_q[l] : c2_q[l] + 4'd1;
          end
        end
      end
      if (run_q && all8) ts2_q <= 1'b1;
      if (ts2_q && all2) seen2_q <= 1'b1;
      if (seen2_q && side_ts2_sent_i && !sent2_q[4]) sent2_q <= sent2_q + 5'd1;
      if (ts2_q && all82) got8_q <= 1'b1;
      if (sent2_q[4] && got8_q) done_q <= 1'b1;
    end
  end

  assign busy_o = st_q != S_IDLE || snd_q;
  assign rx_dn_o = (st_q == S_DOWN || st_q == S_WAIT) && tgt_q < rx_wl_i;
  assign rx_dn_wl_o = tgt_q;
  assign rx_up_o = st_q == S_UP;
  assign rx_up_wl_o = tgt_q;
  assign tx_dn_o = st_q == S_DOWN && tx_wl_i != tgt_q;
  assign tx_side_o = st_q == S_UP && run_q && tx_wl_i != tgt_q;
  assign tx_wl_o = tgt_q;
  assign side_ts2_o = ts2_q && st_q == S_UP;
  assign side_done_o = done_q && ts2_q && st_q == S_UP;
  assign side_eieos4_o = !exit_q;

  dllp_link_mgmt_t tx;
  always_comb begin
    tx = '0;
    tx.dllp_type = DLLP_TYPE_LINK_MGMT;
    tx.l0p_cmd = scmd_q;
    tx.l0p_priority = sprio_q;
    if (scmd_q == C_REQ) tx.link_width = wcode(swl_q);
    else tx.response_payload = wcode(swl_q);
  end
  assign dllp_ov_o = snd_q && usable;
  assign dllp_o = tx;

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_l0p.sby) ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);
  logic [2:0] f_cfg;
  always_ff @(posedge clk) f_cfg <= f_cfg;
  always_comb begin
    assume (cfg_wl_i == f_cfg && f_cfg <= 3'd4 && tx_wl_i <= f_cfg && rx_wl_i <= f_cfg);
  end
  logic f_rst, f_sent, f_us;
  st_t f_st;
  always_ff @(posedge clk) begin
    f_rst  <= rst_n;
    f_st   <= st_q;
    f_us   <= usable;
    f_sent <= start;
  end
  // a larger width, counted again: has the other end left Electrical Idle; TS2 sent since one TS2 on every Lane
  logic f_exit, f_seen;
  logic [NL-1:0] f_l2;
  logic [4:0] f_n;
  always_ff @(posedge clk) begin
    if (!rst_n || st_q != S_UP || !usable) begin
      f_exit <= 1'b0;
      f_seen <= 1'b0;
      f_l2   <= '0;
      f_n    <= '0;
    end else begin
      if ((side & ~rx_idle_i) != '0) f_exit <= 1'b1;
      for (int l = 0; l < int'(NL); l++) if (side[l] && ts_valid_i[l] && ts_i[l].ts2) f_l2[l] <= 1'b1;
      if (side != '0 && (side & ~f_l2) == '0) f_seen <= 1'b1;
      if (f_seen && side_ts2_sent_i && f_n != '1) f_n <= f_n + 5'd1;
    end
  end
  always_comb begin
    if (rst_n && f_past && f_rst) begin
      if (tx_side_o && !mine_q) assert (f_exit);                // §4.2.6.7: the end that did not ask waits
      if (side_done_o) assert (f_n >= 5'd16);                   // at least 16 TS2 before the SDS
      if (run_q && !mine_q) assert (f_exit);
      for (int l = 0; l < int'(NL); l++) if (c2_q[l] != '0) assert (f_l2[l]);
      if (seen2_q) assert (f_seen);
      assert (sent2_q <= f_n && (!done_q || sent2_q[4]));
    end
  end
  always_comb begin
    if (rst_n) begin
      if (st_q != S_IDLE) assert (tgt_q <= f_cfg);
      // what is asked again is our own request
      if (st_q == S_WAIT) assert (scmd_q == C_REQ && swl_q == tgt_q && mine_q);
      // Lanes are turned off or on only in the state both ends agreed to, never both
      assert (!(tx_dn_o && tx_side_o));
      if (tx_dn_o || tx_side_o) assert (st_q inside {S_DOWN, S_UP});
      if (side_done_o) assert (side_ts2_o && st_q == S_UP);
      if (dllp_ov_o) assert (dllp_o[31:24] == DLLP_TYPE_LINK_MGMT && usable);
      if (snd_q) assert (scmd_q inside {C_REQ, C_ACK, C_NAK} && swl_q <= f_cfg);
    end
    if (rst_n && f_past && f_rst) begin
      if (!f_us) assert (st_q == S_IDLE);                       // outside L0 nothing is in progress
      if (st_q inside {S_DOWN, S_UP} && f_st != st_q) assert (f_sent);
    end
  end

  // ---- the answers, the rule for two requests at the same time, and the end of every request (§4.2.6.7)
  function automatic logic [3:0] f_w(input logic [3:0] c);                   // L0p width code: {legal, log2}
    f_w = c == 4'h0 ? 4'b1100 : c == 4'h1 ? 4'b1000 : c == 4'h2 ? 4'b1001 : c == 4'h4 ? 4'b1010
        : c == 4'h8 ? 4'b1011 : 4'b0000;
  endfunction
  dllp_link_mgmt_t f_tx;
  assign f_tx = dllp_o;
  logic f_req, f_other, f_nakd, f_ackd, f_en, f_mine, f_nakdn;               // the clock before
  logic [2:0] f_rw, f_tgt, f_rxw, f_txw;
  st_t f_s;
  logic [3:0] f_wr, f_wa;
  assign f_wr = f_w(rx.link_width);
  assign f_wa = f_w(rx.response_payload);
  logic f_lm;                                                                // a Link Management DLLP for L0p counts
  assign f_lm = rx_dllp_valid_i && rx.dllp_type == 8'h28 && rx.lm_type == 8'h00 && usable && !hold_i;
  logic f_owin;                                                              // the request received wins
  always_comb begin
    if (prio_q != rx.l0p_priority) f_owin = rx.l0p_priority;                 // the one with priority
    // both: lower; none: higher
    else if (f_wr[2:0] != tgt_q) f_owin = prio_q ? f_wr[2:0] < tgt_q : f_wr[2:0] > tgt_q;
    else f_owin = !IS_DSP;                                                   // the same width: the Downstream Port
  end
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      {f_req, f_other, f_nakd, f_ackd, f_en, f_mine, f_nakdn} <= '0;
      {f_rw, f_tgt, f_rxw, f_txw} <= '0;
      f_s <= S_IDLE;
    end else begin
      f_req   <= f_lm && rx.l0p_cmd == 4'b0100 && f_wr[3] && f_wr[2:0] <= cfg_wl_i;
      f_other <= f_owin;
      f_nakd  <= f_lm && rx.l0p_cmd == 4'b0111 && f_wa == {1'b1, tgt_q};
      f_ackd  <= f_lm && rx.l0p_cmd == 4'b0110 && f_wa == {1'b1, tgt_q};
      f_en    <= en_i;
      f_nakdn <= nak_dn_i && !rx.l0p_priority;
      f_mine  <= mine_q;
      f_rw    <= f_wr[2:0];
      f_tgt   <= tgt_q;
      f_rxw   <= rx_wl_i;
      f_txw   <= tx_wl_i;
      f_s     <= st_q;
    end
  end
  logic f_own;                                                               // a request of ours is out
  // its Ack was lost: the partner is there already
  logic f_lost;
  assign f_lost = f_tgt < f_cfg && f_rxw == f_tgt;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_own <= 1'b0;
    else f_own <= st_q != S_IDLE && mine_q;
  end
  always_comb begin
    if (rst_n && f_past && f_rst && f_us && usable) begin
      // a request while nothing is going on is always answered: Ack and the change starts, or Nak and it does not
      if (f_req && f_s == S_IDLE) begin
        assert (snd_q && f_w(f_tx.response_payload) == {1'b1, f_rw});
        if (!f_en || (f_rw < f_rxw && f_nakdn)) assert (f_tx.l0p_cmd == 4'b0111 && !(st_q inside {S_DOWN, S_UP}));
        else begin
          assert (f_tx.l0p_cmd == 4'b0110 && tgt_q == f_rw && !mine_q);
          assert (st_q == (f_rw < f_txw ? S_DOWN : f_rw > f_txw ? S_UP : S_IDLE));
        end
      end
      // both ask at once: exactly one side gives in
      // (not in the clock in which the partner has just turned its Lanes off for our own request: its next request
      // comes 1 µs
      // later at the earliest)
      if (f_req && f_s == S_WAIT && !f_ackd && !f_lost && f_en && f_other) assert (snd_q
          && f_tx.l0p_cmd == 4'b0110 && tgt_q == f_rw);
      if (f_req && f_s == S_WAIT && !f_other && !f_ackd && !f_nakd && !f_lost)
        assert (st_q inside {S_WAIT, S_IDLE} && scmd_q == C_REQ);
      // our own request: the change starts with its Ack, and it always ends with one ack_o
      if (f_ackd && f_s == S_WAIT) assert (st_q == (f_tgt < f_txw ? S_DOWN : f_tgt > f_txw ? S_UP : S_IDLE));
      if (f_own && f_s != S_IDLE && st_q == S_IDLE && !(f_ackd && f_tgt == f_txw) && mine_q && !(f_s == S_WAIT
          && f_sent))
        assert (ack_o);
      if (ack_o && ok_o && f_own) assert (f_tgt == f_rxw && f_tgt == f_txw);
    end
    if (rst_n && f_past) begin
      if (dllp_ov_o && f_tx.l0p_cmd == 4'b0100) assert (f_w(f_tx.link_width) == {1'b1, swl_q}
          && f_tx.l0p_priority == sprio_q);
      if (dllp_ov_o && f_tx.l0p_cmd != 4'b0100) assert (f_w(f_tx.response_payload) == {1'b1, swl_q});
      // no wait without an end: 24 ms for the training of Lanes, three requests of 2 µs
      if (st_q == S_UP) assert (32'(t_q) <= T_UP);
      if (st_q == S_WAIT) assert (try_q <= 2'd2);
      // the receiver is told which Lanes may leave or join
      assert (rx_dn_o == (st_q inside {S_DOWN, S_WAIT} && tgt_q < rx_wl_i) && rx_up_o == (st_q == S_UP));
      assert (rx_dn_wl_o == tgt_q && rx_up_wl_o == tgt_q && tx_wl_o == tgt_q);
      assert (busy_o == (st_q != S_IDLE || snd_q));
    end
  end
`endif

endmodule
