// Link equalization at 32 and 64 GT/s (§4.2.4, §4.2.7.4.2) and everything kept per Lane for it: the preset
// table of the PHY, the transmitter settings of each rate, precoding, and the PHY registers (p6_eq_bus).
// The LTSSM (p6_ltssm) enters and leaves Recovery.Equalization; this block runs the phases inside it.
//
//   Phase   Upstream Port (IS_DSP = 0)                         Downstream Port (IS_DSP = 1)
//   0       EC = 00b, the preset it was given                  -
//   1       EC = 01b, FS and LF                                EC = 01b, FS and LF (64 GT/s: 00b first)
//   2       makes requests (EC = 10b)                          answers them
//   3       answers requests (EC = 11b)                        makes requests
// A phase ends for all configured Lanes together; a timeout ends the state (fail_o).
//
// Requests: presets of PRE_LIST one after the other, all Lanes at the same time. For each one: hold the
// request, wait SETTLE, wait for the answer, RxEqEval, take the figure of merit (FOM). Then every Lane asks
// for its best preset again. The search stops at about 2/3 of the phase timeout. After a rejected request
// the last accepted setting is evaluated once more (InvalidRequest, PIPE Table 7-8).
// A Lane with no usable preset does not finish: the timeout leads to Recovery.Speed.
// Not built: coefficient requests of our own (the answers to them are), RxEqTraining, Retimer extension.
module p6_eq
  import p6_mac_pkg::*;
  import p6_link_regs_pkg::*;
#(
    parameter int unsigned NL         = 4,
    parameter bit          IS_DSP     = 1'b0,
    parameter bit          FAST_SIM   = 1'b0,
    parameter logic [3:0]  TX_PRE32   = 4'd4,       // our own setting if the partner gives no preset
    parameter logic [3:0]  TX_PRE64   = 4'd0,
    parameter logic [3:0]  PART_PRE32 = 4'd4,       // the preset given to the partner in EQ TS2
    parameter logic [3:0]  PART_PRE64 = 4'd0,
    parameter logic [1:0]  PRECODE    = 2'b00,      // ask the partner for precoding: {64 GT/s, 32 GT/s}
    parameter logic [10:0] PRE_LIST   = 11'h3FF     // presets to try (bit n = preset n)
) (
    input  logic                 clk,
    input  logic                 rst_n,
    input  logic                 tb_i,          // 16 ns time base
    // PHY
    input  logic                 phy_ready_i,
    output logic                 ready_o,       // the preset table is read
    input  logic [3:0]           rate_i,
    input  logic                 hold_i,        // a rate change is wanted or running
    output logic                 bus_idle_o,
    input  logic                 cfg_req_i,     // write the registers of the new rate now
    output logic                 cfg_ok_o,
    output logic [NL-1:0][7:0]   m2p_o,
    input  logic [NL-1:0][7:0]   p2m_i,
    output logic                 bus_err_o,
    // LTSSM
    input  logic                 detect_i,      // in Detect: forget all settings
    input  logic                 in_eq_i,       // in Recovery.Equalization
    input  logic                 eq_next_i,     // equalization is expected at the new rate
    input  logic [NL-1:0]        mask_i,
    input  logic                 take_i,        // pulse: speed change agreed, with EQ TS2 (below) ...
    input  logic                 take64_i,      // ... to 64 GT/s
    input  logic                 take_req_i,    // ... and we sent EQ TS2 ourselves
    input  logic [NL-1:0]        take_v_i,      // Lanes that received eight EQ TS2
    input  logic [NL-1:0][3:0]   take_pre_i,
    input  logic [NL-1:0]        take_prec_i,
    input  logic                 eq_ts2_i,      // sending EQ TS2 now
    output logic                 done_o,        // -> Recovery.RcvrLock
    output logic                 fail_o,        // -> Recovery.Speed
    output logic                 mismatch_o,    // the partner's TS1 do not show the setting we ended with
    // TS
    input  logic [NL-1:0]        ts_valid_i,
    input  ts_t [NL-1:0]         ts_i,
    input  logic                 ts_sent_i,
    input  logic                 eieos_sent_i,
    output logic                 ts0_o,         // send TS0 instead of TS1
    output eq_ts_t [NL-1:0]      eq_o,
    output logic                 cnt_clr_o,     // pulse: restart the count of 32 TS (§4.2.5.3)
    output logic                 eieos_req_o,   // pulse: 65536 TS without an EIEOS
    output logic [NL-1:0]        tx_precode_o,
    output logic                 rx_precode_o,
    // for the configuration space
    output eq_sts_t [1:0]        sts_o
);

  // ---- times in 16 ns units (1 ms = 62500)
  localparam int unsigned T_12 = FAST_SIM ? 6_250 : 750_000;
  localparam int unsigned T_24 = FAST_SIM ? 12_500 : 1_500_000;
  localparam int unsigned T_32 = FAST_SIM ? 16_700 : 2_000_000;
  localparam int unsigned T_48 = FAST_SIM ? 25_000 : 3_000_000;
  localparam int unsigned T_64 = FAST_SIM ? 33_400 : 4_000_000;
  localparam int unsigned T_SETTLE = 70;                              // 1.1 us: >= 1 us, >= 500 ns + round trip
  localparam int unsigned T_ECHO = FAST_SIM ? 400 : 12_500;           // 200 us for the answer
  localparam int unsigned T_EVAL = FAST_SIM ? 1_500 : 112_500;        // 1.8 ms of the 2 ms per request
  localparam int unsigned T_ABORT = FAST_SIM ? 100 : 6_250;           // 100 us for the end of an abort

  logic r64;
  assign r64 = rate_i == RATE_64G;

  // ---- preset table and limits, read from Lane 0 (all PHY Lanes must have the same)
  coef_t [1:0][NPRE-1:0] tab_q;
  logic [1:0][5:0] fs_q, lf_q;
  logic [4:0] rd_q;            // entry being read: 0-10 P0-P10, 11-21 Q0-Q10
  logic rd_wait_q;
  logic [3:0] got_q;
  logic [5:0] rd_idx;
  logic go_get;
  localparam int unsigned NTAB = 2 * NPRE;
  assign ready_o = 32'(rd_q) == NTAB;
  assign go_get = phy_ready_i && !ready_o && !rd_wait_q;
  // PIPE Table 7-17: P0-P10 = 22-32, Q0 = 33, Q1-Q10 = 35-44
  assign rd_idx = 6'd22 + 6'(rd_q) + (rd_q > 5'd11 ? 6'd1 : 6'd0);

  logic [NL-1:0][4:0] pend;
  logic [NL-1:0] bus_busy, bus_err, fom_v;
  logic [NL-1:0][7:0] fom;
  /* verilator lint_off UNUSEDSIGNAL */  // the table and the limits are taken from Lane 0
  logic [NL-1:0][3:0] ans_v, lim_v;
  coef_t [NL-1:0] ans;
  logic [NL-1:0][3:0][5:0] lim;
  /* verilator lint_on UNUSEDSIGNAL */
  logic [3:0] got_now;
  logic get_done;
  assign got_now = got_q | ans_v[0];
  assign get_done = rd_wait_q && !pend[0][4] && got_now[2:0] == 3'b111 && (rd_q < 5'(NPRE) || got_now[3]);

  coef_t ans_q, ans_d;
  always_comb begin
    ans_d = ans_q;
    if (ans_v[0][0]) ans_d.cm1 = ans[0].cm1;
    if (ans_v[0][1]) ans_d.c0 = ans[0].c0;
    if (ans_v[0][2]) ans_d.cp1 = ans[0].cp1;
    if (ans_v[0][3]) ans_d.cm2 = ans[0].cm2;
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      tab_q     <= '0;
      fs_q      <= '0;
      lf_q      <= '0;
      rd_q      <= '0;
      rd_wait_q <= 1'b0;
      got_q     <= '0;
      ans_q     <= '0;
    end else begin
      ans_q <= ans_d;
      if (go_get) begin
        rd_wait_q <= 1'b1;
        got_q     <= '0;
        ans_q     <= '0;
      end else begin
        got_q <= got_now;
        if (get_done) begin
          rd_wait_q <= 1'b0;
          rd_q      <= rd_q + 5'd1;
          for (int p = 0; p < int'(NPRE); p++) begin
            if (32'(rd_q) == p) tab_q[0][p] <= ans_d;
            if (32'(rd_q) == p + int'(NPRE)) tab_q[1][p] <= ans_d;
          end
        end
      end
      if (lim_v[0][0]) fs_q[0] <= lim[0][0];
      if (lim_v[0][1]) lf_q[0] <= lim[0][1];
      if (lim_v[0][2]) fs_q[1] <= lim[0][2];
      if (lim_v[0][3]) lf_q[1] <= lim[0][3];
    end
  end

  // ---- phases
  logic [1:0] ph_q, ph_d;
  logic [21:0] t_q;
  logic ph_new, is_req, is_rsp, all_done, leave;
  logic tmo, opt, guard;
  assign is_req = in_eq_i && ph_q == (IS_DSP ? 2'd3 : 2'd2);
  assign is_rsp = in_eq_i && ph_q == (IS_DSP ? 2'd2 : 2'd3);

  // received TS0 / TS1 per Lane: consecutive ones with the same EC, and with the same request or answer
  eq_ts_t [NL-1:0] last_q;
  logic [NL-1:0] last0_q;
  logic [NL-1:0][3:0] ec_n_q;
  logic [NL-1:0][1:0] rq_n_q, rst_n_q;
  logic [NL-1:0] got0_q;
  logic rq_clr;

  /* verilator lint_off UNUSEDSIGNAL */
  function automatic logic same_rq(input eq_ts_t a, input eq_ts_t b);
    same_rq = a.ec == b.ec && a.use_pre == b.use_pre && a.preset == b.preset && a.c == b.c && a.reject == b.reject;
  endfunction
  /* verilator lint_on UNUSEDSIGNAL */

  logic [NL-1:0] ec2, ec8, x0, t0;     // two / eight in a row; Retimer Equalization Extend = 0; TS0
  logic [NL-1:0][1:0] rec;
  always_comb begin
    for (int l = 0; l < int'(NL); l++) begin
      ec2[l] = ec_n_q[l] >= 4'd2;
      ec8[l] = ec_n_q[l] == 4'd8;
      x0[l]  = !last_q[l].ext;
      t0[l]  = last0_q[l];
      rec[l] = last_q[l].ec;
    end
  end

  function automatic logic all_ec(input logic [NL-1:0][1:0] e, input logic [NL-1:0] ok, input logic [NL-1:0] m,
                                  input logic [1:0] v);
    all_ec = m != '0;
    for (int l = 0; l < int'(NL); l++) if (m[l] && !(ok[l] && e[l] == v)) all_ec = 1'b0;
  endfunction

  logic [NL-1:0] sw_q;          // the Lane saw what lets us change from TS0 to TS1 (or from EC 00b to 01b)
  logic sw_all;
  assign sw_all = (sw_q & mask_i) == mask_i;

  always_comb begin
    ph_d = ph_q;
    all_done = 1'b0;
    if (in_eq_i) begin
      case (ph_q)
        2'd0: if (all_ec(rec, ec2 & (~t0 | x0), mask_i, 2'b01)) ph_d = 2'd1;
        2'd1:
        if (IS_DSP) begin
          if (all_ec(rec, ec2, mask_i, 2'b01)) ph_d = 2'd2;
        end else if (all_ec(rec, ec2, mask_i, 2'b10)) ph_d = 2'd2;
        else if (all_ec(rec, ec8, mask_i, 2'b00)) all_done = 1'b1;
        2'd2:
        if (IS_DSP) begin
          if (all_ec(rec, ec2, mask_i, 2'b11)) ph_d = 2'd3;
        end else if (opt && ((ec2 & x0 & ~t0) & mask_i) == mask_i) ph_d = 2'd3;
        default:
        if (IS_DSP) all_done = opt && ((ec2 & x0 & ~t0) & mask_i) == mask_i;
        else all_done = all_ec(rec, ec2 & ~t0, mask_i, 2'b00);
      endcase
    end
    case (ph_q)
      2'd0: tmo = 32'(t_q) >= T_12;
      2'd1: tmo = 32'(t_q) >= (IS_DSP ? T_24 : T_12);
      default: tmo = 32'(t_q) >= (is_req ? (r64 ? T_48 : T_24) : (r64 ? T_64 : T_32));
    endcase
    guard = 32'(t_q) >= (r64 ? T_48 : T_24) / 3 * 2;
  end
  assign ph_new = in_eq_i && ph_d != ph_q;
  assign done_o = in_eq_i && all_done;
  assign fail_o = in_eq_i && tmo && !all_done && !ph_new;
  assign leave = is_req && (ph_new || done_o || fail_o);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ph_q    <= IS_DSP ? 2'd1 : 2'd0;
      t_q     <= '0;
      last_q  <= '0;
      last0_q <= '0;
      ec_n_q  <= '0;
      rq_n_q  <= '0;
      rst_n_q <= '0;
      got0_q  <= '0;
      sw_q    <= '0;
    end else begin
      if (!in_eq_i) begin
        ph_q <= IS_DSP ? 2'd1 : 2'd0;
        t_q  <= '0;
      end else if (ph_new) begin
        ph_q <= ph_d;
        t_q  <= '0;
      end else if (tb_i && t_q != '1) t_q <= t_q + 22'd1;
      for (int l = 0; l < int'(NL); l++) begin
        if (ts_valid_i[l] && !ts_i[l].ts2) begin
          last_q[l]  <= ts_i[l].eq;
          last0_q[l] <= ts_i[l].ts0;
          if (ec_n_q[l] != '0 && ts_i[l].ts0 == last0_q[l] && ts_i[l].eq.ec == last_q[l].ec &&
              ts_i[l].eq.ext == last_q[l].ext) begin
            if (ec_n_q[l] != 4'd8) ec_n_q[l] <= ec_n_q[l] + 4'd1;
          end else ec_n_q[l] <= 4'd1;
          if (rq_n_q[l] != '0 && ts_i[l].ts0 == last0_q[l] && same_rq(ts_i[l].eq, last_q[l])) rq_n_q[l] <= 2'd2;
          else rq_n_q[l] <= 2'd1;
          rst_n_q[l] <= !ts_i[l].eq.rst_cnt ? 2'd0 : (rst_n_q[l] == '0 ? 2'd1 : 2'd2);
          if (ts_i[l].ts0) got0_q[l] <= 1'b1;
        end
        // DSP Phase 1: two TS0 without Extend; DSP Phase 2: two TS0 EC = 10b; USP Phase 3: two TS1 EC = 11b
        if (in_eq_i && ec2[l]) begin
          if (IS_DSP && ph_q == 2'd1 && t0[l] && x0[l]) sw_q[l] <= 1'b1;
          if (IS_DSP && ph_q == 2'd2 && t0[l] && rec[l] == 2'b10) sw_q[l] <= 1'b1;
          if (!IS_DSP && ph_q == 2'd3 && !t0[l] && rec[l] == 2'b11) sw_q[l] <= 1'b1;
        end
      end
      if (rq_clr) rq_n_q <= '0;
      if (!in_eq_i || ph_new) begin
        ec_n_q  <= '0;
        rq_n_q  <= '0;
        rst_n_q <= '0;
        sw_q    <= '0;
      end
      if (!in_eq_i) got0_q <= '0;
    end
  end

  // ---- count of TS between EIEOS (§4.2.5.3)
  logic [16:0] since_q;
  logic first1_q;            // the first TS1 after TS0 was seen
  logic first1, rst_two;
  always_comb begin
    first1 = 1'b0;
    rst_two = 1'b0;
    for (int l = 0; l < int'(NL); l++) begin
      if (mask_i[l] && ts_valid_i[l] && !ts_i[l].ts0 && !ts_i[l].ts2 && got0_q[l]) first1 = in_eq_i && !first1_q;
      if (mask_i[l] && rst_n_q[l] == 2'd2) rst_two = is_rsp;
    end
  end
  assign cnt_clr_o = first1 || rst_two;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      since_q     <= '0;
      first1_q    <= 1'b0;
      eieos_req_o <= 1'b0;
    end else begin
      eieos_req_o <= in_eq_i && ts_sent_i && since_q == 17'd65535;
      if (!in_eq_i || eieos_sent_i || eieos_req_o) since_q <= '0;
      else if (ts_sent_i) since_q <= since_q + 17'd1;
      if (!in_eq_i) first1_q <= 1'b0;
      else if (first1) first1_q <= 1'b1;
    end
  end

  // ---- partner's limits and starting preset
  logic [NL-1:0][5:0] pfs_q, plf_q;
  logic [NL-1:0][3:0] ppre_q;
  logic lim_take;                      // FS and LF are in the TS that end this phase
  assign lim_take = ph_new && (IS_DSP ? ph_q == 2'd1 : ph_q == 2'd0);
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      pfs_q  <= '0;
      plf_q  <= '0;
      ppre_q <= '0;
    end else if (lim_take) begin
      for (int l = 0; l < int'(NL); l++) begin
        pfs_q[l]  <= last_q[l].c.cm1;
        plf_q[l]  <= last_q[l].c.c0;
        ppre_q[l] <= last_q[l].preset;
      end
    end
  end

  // ---- our transmitter: setting of each rate, answers to requests, precoding
  coef_t [1:0][NL-1:0] cur_c_q;
  logic [1:0][NL-1:0][3:0] cur_p_q;
  logic [NL-1:0][3:0] show_p_q;        // Transmitter Preset, coefficients and Reject bit in the TS
  coef_t [NL-1:0] show_c_q;
  logic [NL-1:0] show_r_q;
  logic [NL-1:0][3:0] ans_p_q;         // the same, once the PHY has the new setting
  coef_t [NL-1:0] ans_c_q;
  logic [NL-1:0] ans_r_q;
  logic [NL-1:0] rqv_q, start_rej_q;
  eq_ts_t [NL-1:0] rq_q;               // the last request answered
  logic [NL-1:0][3:0] start_p_q;       // the unsupported preset given to us
  logic [1:0][NL-1:0] txpre_q;
  logic [1:0] rxpre_q;
  logic [NL-1:0] go_tx;
  logic [NL-1:0] rq_new, rq_ok;
  coef_t [NL-1:0] rq_c;
  localparam logic [1:0][3:0] OWN = {TX_PRE64, TX_PRE32};

  function automatic coef_t lookup(input coef_t [NPRE-1:0] t, input logic [3:0] p);
    lookup = '0;
    for (int i = 0; i < int'(NPRE); i++) if (32'(p) == i) lookup = t[i];
  endfunction

  always_comb begin
    for (int l = 0; l < int'(NL); l++) begin
      rq_new[l] = is_rsp && mask_i[l] && rq_n_q[l] == 2'd2 && last_q[l].ec == ph_q && (IS_DSP || !t0[l]) &&
                  !(rqv_q[l] && same_rq(rq_q[l], last_q[l]));
      rq_ok[l] = last_q[l].use_pre ? preset_ok(last_q[l].preset) : coef_ok(last_q[l].c, fs_q[r64], lf_q[r64]);
      rq_c[l] = last_q[l].use_pre ? lookup(tab_q[r64], last_q[l].preset) : last_q[l].c;
      go_tx[l] = rq_new[l] && rq_ok[l];
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      cur_c_q     <= '0;
      cur_p_q     <= '0;
      show_p_q    <= '0;
      show_c_q    <= '0;
      show_r_q    <= '0;
      ans_p_q     <= '0;
      ans_c_q     <= '0;
      ans_r_q     <= '0;
      rqv_q       <= '0;
      rq_q        <= '0;
      start_rej_q <= '0;
      start_p_q   <= '0;
      txpre_q     <= '0;
      rxpre_q     <= '0;
    end else begin
      for (int l = 0; l < int'(NL); l++) begin
        if (detect_i) begin
          for (int r = 0; r < 2; r++) begin
            cur_p_q[r][l] <= OWN[r];
            cur_c_q[r][l] <= lookup(tab_q[r], OWN[r]);
          end
        end else if (take_i) begin
          // the preset of eight EQ TS2, else our own (§4.2.7.4.2.1.1, §4.2.7.4.2.2.1)
          if (take_v_i[l] && preset_ok(take_pre_i[l])) begin
            cur_p_q[take64_i][l] <= take_pre_i[l];
            cur_c_q[take64_i][l] <= lookup(tab_q[take64_i], take_pre_i[l]);
          end else begin
            cur_p_q[take64_i][l] <= OWN[take64_i];
            cur_c_q[take64_i][l] <= lookup(tab_q[take64_i], OWN[take64_i]);
          end
          start_rej_q[l] <= !IS_DSP && take_v_i[l] && !preset_ok(take_pre_i[l]);
          start_p_q[l]   <= take_pre_i[l];
          if (take_v_i[l]) txpre_q[take64_i][l] <= take_prec_i[l];
        end else if (go_tx[l]) begin
          cur_c_q[r64][l] <= rq_c[l];
          if (last_q[l].use_pre) cur_p_q[r64][l] <= last_q[l].preset;
        end
        if (!is_rsp) begin
          rqv_q[l]   <= 1'b0;
          ans_p_q[l] <= cur_p_q[r64][l];
          ans_c_q[l] <= cur_c_q[r64][l];
          ans_r_q[l] <= 1'b0;
        end else if (rq_new[l]) begin
          rqv_q[l]   <= 1'b1;
          rq_q[l]    <= last_q[l];
          ans_r_q[l] <= !rq_ok[l];
          ans_p_q[l] <= last_q[l].use_pre ? last_q[l].preset : cur_p_q[r64][l];
          ans_c_q[l] <= (last_q[l].use_pre && !rq_ok[l]) ? cur_c_q[r64][l] : rq_c[l];
        end
        if (!pend[l][1]) begin
          show_p_q[l] <= ans_p_q[l];
          show_c_q[l] <= ans_c_q[l];
          show_r_q[l] <= ans_r_q[l];
        end
      end
      if (take_i && take_req_i) rxpre_q[take64_i] <= PRECODE[take64_i];
      if (detect_i) begin
        start_rej_q <= '0;
        txpre_q     <= '0;
        rxpre_q     <= '0;
      end else if (done_o) start_rej_q <= '0;
    end
  end
  // ---- 32.0 / 64.0 GT/s Status Registers (§7.7.6.4, §7.7.7.4) and the presets received (§7.7.6.9, §7.7.7.5)
  logic [1:0] sc_q, s1_q, s2_q, s3_q;
  logic [1:0][NL-1:0][3:0] upre_q;
  logic in_eq_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      sc_q    <= '0;
      s1_q    <= '0;
      s2_q    <= '0;
      s3_q    <= '0;
      upre_q  <= '1;
      in_eq_q <= 1'b0;
    end else begin
      in_eq_q <= in_eq_i;
      if (detect_i) begin                          // §4.2.7.1.1
        sc_q <= '0;
        s1_q <= '0;
        s2_q <= '0;
        s3_q <= '0;
      end else if (in_eq_i) begin
        if (!in_eq_q) begin                        // cleared on entry (§4.2.7.4.2.1.1, §4.2.7.4.2.2.1)
          sc_q[r64] <= 1'b0;
          s1_q[r64] <= 1'b0;
          s2_q[r64] <= 1'b0;
          s3_q[r64] <= 1'b0;
        end
        if (ph_new && ph_q == 2'd1) s1_q[r64] <= 1'b1;
        if (ph_new && ph_q == 2'd2) s2_q[r64] <= 1'b1;
        if (done_o) begin                          // from Phase 3, or (Upstream Port) already from Phase 1
          s1_q[r64] <= 1'b1;
          s3_q[r64] <= ph_q == 2'd3;
        end
        if (done_o || fail_o) sc_q[r64] <= 1'b1;
      end
      // captured from EQ TS2, and from requests with Use Preset = 1
      for (int l = 0; l < int'(NL); l++) begin
        if (take_i && take_v_i[l]) upre_q[take64_i][l] <= take_pre_i[l];
        else if (rq_new[l] && last_q[l].use_pre) upre_q[r64][l] <= last_q[l].preset;
      end
    end
  end
  always_comb begin
    for (int r = 0; r < 2; r++) begin
      sts_o[r].complete = sc_q[r];
      sts_o[r].ph1 = s1_q[r];
      sts_o[r].ph2 = s2_q[r];
      sts_o[r].ph3 = s3_q[r];
      sts_o[r].precode_on = txpre_q[r][0];
      sts_o[r].precode_req = PRECODE[r];
      sts_o[r].preset = '1;
      for (int l = 0; l < int'(NL); l++) sts_o[r].preset[l] = upre_q[r][l];
    end
  end

  assign tx_precode_o = rate_i == RATE_2G5 ? '0 : txpre_q[r64];
  assign rx_precode_o = rate_i != RATE_2G5 && rxpre_q[r64];

  // ---- our requests
  typedef enum logic [2:0] {
    Q_IDLE,
    Q_SEND,
    Q_ECHO,   // the partner answers
    Q_EVAL,   // the PHY evaluates
    Q_CLR,    // RxEqEval is cleared
    Q_HOLD    // every Lane has its best setting
  } q_t;
  typedef enum logic [1:0] {
    K_NEW,
    K_REDO,   // after a rejected request: the last accepted setting again
    K_FINAL
  } k_t;
  q_t sq_q;
  k_t kind_q;
  logic [3:0] step_q, step_nx;
  logic step_more;
  logic [21:0] w_q;
  logic [NL-1:0][3:0] req_q, best_p_q, ok_p_q;
  logic [NL-1:0][7:0] best_f_q;
  logic [NL-1:0] acc_q, rej_q, inv_q, wait_q;   // wait: FOM still to come
  logic [NL-1:0] echo, best_v;
  logic [NL-1:0][2:0] rx3_q;
  logic [NL-1:0] go_rx;
  coef_t [NL-1:0] end_c_q;
  logic abort_q, ended_q;
  logic echo_end;     // every Lane has its answer, or T_ECHO is over
  assign echo_end = ((acc_q | rej_q) & mask_i) == mask_i || (32'(w_q) >= T_ECHO && kind_q != K_FINAL);

  always_comb begin
    step_nx = '0;
    step_more = 1'b0;
    for (int p = NPRE - 1; p >= 0; p--)
      if (PRE_LIST[p] && (p > 32'(step_q))) {step_more, step_nx} = {1'b1, 4'(p)};
    for (int l = 0; l < int'(NL); l++) begin
      // two TS1 of this phase with the preset we ask for
      echo[l] = rq_n_q[l] == 2'd2 && !t0[l] && last_q[l].ec == ph_q && last_q[l].preset == req_q[l];
      best_v[l] = best_f_q[l] != '0 || !mask_i[l];
    end
  end
  function automatic logic [3:0] first_pre();
    first_pre = '0;
    for (int p = NPRE - 1; p >= 0; p--) if (PRE_LIST[p]) first_pre = 4'(p);
  endfunction

  logic rx_busy;
  always_comb begin
    rx_busy = 1'b0;
    for (int l = 0; l < int'(NL); l++) if (pend[l][3]) rx_busy = 1'b1;
  end
  assign opt = sq_q == Q_HOLD;
  assign rq_clr = sq_q == Q_SEND;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      sq_q     <= Q_IDLE;
      kind_q   <= K_NEW;
      step_q   <= '0;
      w_q      <= '0;
      req_q    <= '0;
      best_p_q <= '0;
      best_f_q <= '0;
      ok_p_q   <= '0;
      acc_q    <= '0;
      rej_q    <= '0;
      inv_q    <= '0;
      wait_q   <= '0;
      rx3_q    <= '0;
      go_rx    <= '0;
      end_c_q  <= '0;
      abort_q  <= 1'b0;
      ended_q  <= 1'b0;
    end else begin
      go_rx <= '0;
      if (tb_i && w_q != '1) w_q <= w_q + 22'd1;
      case (sq_q)
        Q_IDLE:
        if (is_req && !leave) begin
          sq_q     <= Q_SEND;
          kind_q   <= K_NEW;
          step_q   <= first_pre();
          best_f_q <= '0;
          inv_q    <= '0;
          rej_q    <= '0;
          req_q    <= ppre_q;
          ok_p_q   <= ppre_q;
        end
        Q_SEND: begin  // the new requests go out on all Lanes together
          for (int l = 0; l < int'(NL); l++) begin
            case (kind_q)
              K_NEW:  req_q[l] <= step_q;
              K_REDO: if (rej_q[l]) req_q[l] <= ok_p_q[l];
              default: req_q[l] <= best_p_q[l];
            endcase
          end
          acc_q <= '0;
          rej_q <= '0;
          w_q   <= '0;
          sq_q  <= Q_ECHO;
        end
        Q_ECHO: begin
          if (32'(w_q) >= T_SETTLE) begin
            if (echo_end) begin
              if (kind_q == K_FINAL) begin
                if ((acc_q & mask_i) == mask_i && &best_v) begin
                  sq_q <= Q_HOLD;
                  for (int l = 0; l < int'(NL); l++) end_c_q[l] <= last_q[l].c;
                end
              end else begin
                for (int l = 0; l < int'(NL); l++) begin
                  if (acc_q[l]) ok_p_q[l] <= req_q[l];
                  rx3_q[l] <= {(inv_q[l] || rej_q[l]) && !acc_q[l], 1'b1, acc_q[l]};
                end
                inv_q   <= (inv_q | rej_q) & ~acc_q;
                go_rx   <= mask_i;
                wait_q  <= acc_q;
                abort_q <= 1'b0;
                sq_q    <= Q_EVAL;
              end
            end
            // the answers are taken until the step ends: acc_q and rx3_q must agree. The final request waits on
            if (!echo_end || kind_q == K_FINAL) begin
              for (int l = 0; l < int'(NL); l++) begin
                if (echo[l] && mask_i[l]) begin
                  acc_q[l] <= !last_q[l].reject;
                  rej_q[l] <= last_q[l].reject;
                end
              end
            end
          end
        end
        Q_EVAL: begin
          for (int l = 0; l < int'(NL); l++) begin
            if (wait_q[l] && fom_v[l]) begin
              wait_q[l] <= 1'b0;
              if (fom[l] > best_f_q[l]) begin
                best_f_q[l] <= fom[l];
                best_p_q[l] <= req_q[l];
              end
            end
          end
          if (go_rx == '0 && (wait_q == '0 || 32'(w_q) >= T_EVAL)) begin
            for (int l = 0; l < int'(NL); l++) rx3_q[l][0] <= 1'b0;
            go_rx   <= acc_q;
            abort_q <= wait_q != '0;
            w_q     <= '0;
            sq_q    <= Q_CLR;
          end
        end
        Q_CLR: begin   // an aborted evaluation still ends with a (ignored) result (PIPE §8.21)
          for (int l = 0; l < int'(NL); l++) if (fom_v[l]) wait_q[l] <= 1'b0;
          if (go_rx == '0 && !rx_busy && (!abort_q || wait_q == '0 || 32'(w_q) >= T_ABORT)) begin
            sq_q <= Q_SEND;
            if (kind_q != K_REDO && rej_q != '0) kind_q <= K_REDO;
            else if (step_more && !guard) begin
              kind_q <= K_NEW;
              step_q <= step_nx;
            end else kind_q <= K_FINAL;
          end
        end
        default: ;
      endcase
      if (leave || !in_eq_i) begin
        sq_q <= Q_IDLE;
        if (leave || sq_q != Q_IDLE) begin
          rx3_q <= '0;     // end of the phase: RxEqInProgress = 0
          go_rx <= mask_i;
        end
      end
      if (leave && opt) ended_q <= 1'b1;
      if (detect_i || (in_eq_i && !is_req && ph_q <= 2'd1)) ended_q <= 1'b0;
    end
  end

  // §4.2.7.4.1: after equalization the TS1 of the partner must show the setting we asked for last
  always_comb begin
    mismatch_o = 1'b0;
    for (int l = 0; l < int'(NL); l++)
      if (mask_i[l] && ended_q && (last_q[l].preset != best_p_q[l] || last_q[l].c != end_c_q[l])) mismatch_o = 1'b1;
  end

  // ---- the TS we send
  always_comb begin
    ts0_o = 1'b0;
    if (in_eq_i && r64) begin
      case (ph_q)
        2'd0, 2'd1: ts0_o = 1'b1;
        2'd2: ts0_o = !IS_DSP || !sw_all;
        default: ts0_o = !IS_DSP && !sw_all;
      endcase
    end
    for (int l = 0; l < int'(NL); l++) begin
      eq_o[l] = '0;
      eq_o[l].precode = tx_precode_o[l];
      eq_o[l].preset = show_p_q[l];
      eq_o[l].c = show_c_q[l];
      if (eq_ts2_i) begin
        eq_o[l].precode = rate_i == RATE_32G ? PRECODE[1] : PRECODE[0];
        eq_o[l].preset = rate_i == RATE_32G ? PART_PRE64 : PART_PRE32;
      end else if (in_eq_i) begin
        eq_o[l].ec = ph_q;
        if (ph_q <= 2'd1) begin
          // DSP at 64 GT/s: 00b until two TS0 without Extend came in on every Lane
          if (IS_DSP && r64 && !sw_all) eq_o[l].ec = 2'b00;
          if (start_rej_q[l]) eq_o[l].preset = start_p_q[l];
          if (ph_q == 2'd1 || r64) begin
            eq_o[l].c.cm1 = fs_q[r64];
            eq_o[l].c.c0  = lf_q[r64];
            eq_o[l].c.cm2 = '0;
          end else eq_o[l].reject = start_rej_q[l];
        end else if (is_req) begin
          eq_o[l].use_pre = 1'b1;
          eq_o[l].preset = req_q[l];
          eq_o[l].c = '0;
        end else eq_o[l].reject = show_r_q[l];
      end
    end
  end

  // ---- PHY registers
  logic pam4r_q, cfg_go_q, cfg_done_q;
  logic all_idle;
  assign bus_idle_o = bus_busy == '0;
  assign bus_err_o = |bus_err;
  always_comb begin
    all_idle = 1'b1;
    for (int l = 0; l < int'(NL); l++) if (pend[l] != '0) all_idle = 1'b0;
  end
  assign cfg_ok_o = cfg_done_q && all_idle && !cfg_go_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      pam4r_q    <= 1'b0;
      cfg_go_q   <= 1'b0;
      cfg_done_q <= 1'b0;
    end else begin
      cfg_go_q   <= cfg_req_i && !cfg_done_q;
      cfg_done_q <= cfg_req_i;
      // PAM4RestrictedLevels: TS0 are expected. Cleared when we make the partner change to TS1
      if (cfg_req_i && !cfg_done_q) pam4r_q <= r64 && eq_next_i;
      else if (is_req) pam4r_q <= 1'b0;
    end
  end
  logic req_d_q, go_fs;
  assign go_fs = is_req && !req_d_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) req_d_q <= 1'b0;
    else req_d_q <= is_req;
  end

  for (genvar l = 0; l < int'(NL); l++) begin : g_bus
    logic [4:0] go;
    logic fs_d_q;
    always_ff @(posedge clk or negedge rst_n) begin
      if (!rst_n) fs_d_q <= 1'b0;
      else fs_d_q <= go_fs;          // after pam4r_q is cleared
    end
    assign go = {l == 0 && go_get, go_rx[l], fs_d_q && mask_i[l], go_tx[l], cfg_go_q};
    p6_eq_bus u_bus (
        .clk    (clk),
        .rst_n  (rst_n),
        .hold_i (hold_i && !cfg_req_i),
        .busy_o (bus_busy[l]),
        .err_o  (bus_err[l]),
        .m2p_o  (m2p_o[l]),
        .p2m_i  (p2m_i[l]),
        .go_i   (go),
        .pend_o (pend[l]),
        .lo_i   (rate_i == RATE_2G5),
        .coef_i (cur_c_q[r64][l]),
        .pam4r_i(pam4r_q),
        .fs_i   (pfs_q[l]),
        .lf_i   (plf_q[l]),
        .rx3_i  (rx3_q[l]),
        .idx_i  (rd_idx),
        .fom_v_o(fom_v[l]),
        .fom_o  (fom[l]),
        .ans_v_o(ans_v[l]),
        .ans_o  (ans[l]),
        .lim_v_o(lim_v[l]),
        .lim_o  (lim[l])
    );
  end

`ifdef FORMAL
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);
  // the LTSSM sends EQ TS2 only in Recovery.RcvrCfg (asserted in p6_ltssm)
  always_comb if (in_eq_i) assume (!eq_ts2_i);
`define P6_EQ_ASSERTS
`elsif P6_CHECKS
`define P6_EQ_ASSERTS
`endif
`ifdef P6_EQ_ASSERTS
  // --- Assertions, proven by dv/formal/p6_eq.sby and checked in simulation (P6_CHECKS) ---
  logic chk_in_q;        // the block was in the state one clock ago, and in which phase
  logic [1:0] chk_ph_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      chk_in_q <= 1'b0;
      chk_ph_q <= '0;
    end else begin
      chk_in_q <= in_eq_i;
      chk_ph_q <= ph_q;
    end
  end
  always_comb begin
    if (rst_n) begin
      // phases: a Downstream Port has no Phase 0; one step at a time (§4.2.7.4.2)
      if (IS_DSP) assert (ph_q != 2'd0);
      if (chk_in_q && in_eq_i) assert (ph_q == chk_ph_q || ph_q == chk_ph_q + 2'd1);
      if (ph_new) assert (ph_d == ph_q + 2'd1);
      // one way out at a time, only inside the state; a phase never outlives its time limit
      assert (32'(done_o) + 32'(fail_o) + 32'(ph_new) <= 1);
      if (!in_eq_i) assert (!done_o && !fail_o && !ph_new && !ts0_o);
      if (in_eq_i && tmo) assert (done_o || fail_o || ph_new);
      // TS0 only at 64 GT/s; Equalization Control = the phase (a Downstream Port starts with 00b at 64 GT/s)
      if (ts0_o) assert (r64);
      for (int l = 0; l < int'(NL); l++) begin
        if (in_eq_i) assert (eq_o[l].ec == ph_q || (IS_DSP && r64 && ph_q == 2'd1 && eq_o[l].ec == 2'b00));
        // RxEqEval only with RxEqInProgress, on an accepted request, while the evaluation runs (PIPE Table 7-8)
        if (rx3_q[l][0]) assert (rx3_q[l][1] && sq_q == Q_EVAL && acc_q[l]);
        if (sq_q == Q_IDLE) assert (rx3_q[l] == '0);
        // a new request is one of the presets we are allowed to ask for
        if (sq_q == Q_ECHO && kind_q == K_NEW) assert (32'(req_q[l]) < NPRE && PRE_LIST[req_q[l]]);
        // a transmitter setting is changed only by a legal request in the answering phase
        if (go_tx[l]) assert (is_rsp && mask_i[l] && rq_ok[l]);
      end
      assert (sq_q <= Q_HOLD && kind_q <= K_FINAL);
      if (sq_q != Q_IDLE) assert (32'(step_q) < NPRE && PRE_LIST[step_q]);
      assert (32'(rd_q) + 32'(rd_wait_q) <= NTAB);
    end
  end
`endif
`ifdef FORMAL
  // ---- the setting asked for in the end is the one with the best figure of merit, counted again for one Lane
  localparam int unsigned FW = NL > 1 ? $clog2(NL) : 1;
  logic [FW-1:0] f_l;
  logic [7:0] f_bf;
  logic [3:0] f_bp;
  logic f_wt;                                  // its figure of merit is still to come
  q_t f_sq;
  logic f_rst;
  always_ff @(posedge clk) f_l <= f_l;
  always_comb assume (32'(f_l) < NL);
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_bf  <= '0;
      f_bp  <= '0;
      f_wt  <= 1'b0;
      f_sq  <= Q_IDLE;
      f_rst <= 1'b0;
    end else begin
      f_rst <= 1'b1;
      f_sq  <= sq_q;
      if (sq_q == Q_IDLE) f_bf <= '0;
      else if (sq_q == Q_EVAL && f_wt && fom_v[f_l] && fom[f_l] > f_bf) {f_bf, f_bp} <= {fom[f_l], req_q[f_l]};
      if (sq_q == Q_ECHO) f_wt <= acc_q[f_l];
      else if (fom_v[f_l]) f_wt <= 1'b0;
    end
  end
  always_comb begin
    if (rst_n && f_past) begin
      if (sq_q != Q_IDLE) assert (best_f_q[f_l] == f_bf && (f_bf == '0 || best_p_q[f_l] == f_bp));
      if (sq_q == Q_ECHO && kind_q == K_FINAL && f_bf != '0) assert (req_q[f_l] == f_bp);
      if (sq_q == Q_EVAL) assert (wait_q[f_l] == f_wt);
      if (sq_q == Q_EVAL && rx3_q[f_l][0]) assert (acc_q[f_l]);
      // an evaluation is not left before its result has come, except after its time limit
      if (f_rst && f_sq == Q_EVAL && sq_q == Q_CLR && f_wt) assert (abort_q);
      if (f_rst && f_sq == Q_EVAL && sq_q == Q_EVAL) assert (rx3_q[f_l][0] == acc_q[f_l]);
    end
  end
`endif
`undef P6_EQ_ASSERTS

endmodule
