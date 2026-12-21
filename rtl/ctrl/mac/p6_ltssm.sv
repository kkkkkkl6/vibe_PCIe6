// Link Training and Status State Machine at 2.5 GT/s (§4.2.6, §4.2.7.1-4.2.7.3, §4.2.7.5).
// States: Detect.Quiet/Active, Polling.Active/Configuration, Configuration.Linkwidth.Start/Accept,
// Lanenum.Wait/Accept, Complete, Idle, L0. Downstream (IS_DSP = 1) or Upstream Port lanes.
// A path into a state that is not built yet (Polling.Compliance, Recovery, ...) goes to Detect.
//
// Received TS1/TS2 are counted per lane: cnt = number of consecutive, identical TS that match the
// condition of the current state (and lane); it restarts on every state change. Conditions that
// need "two/eight consecutive" TS compare cnt with 2 or 8.
module p6_ltssm
  import p6_mac_pkg::*;
#(
    parameter int unsigned NL            = 4,
    parameter bit          IS_DSP        = 1'b0,
    parameter logic [7:0]  LINK_NUM      = 8'd0,    // Link number a Downstream Port sends
    parameter bit          LANE_REVERSAL = 1'b1,    // optional lane reversal supported
    parameter bit          FLIT_MODE     = 1'b1,    // advertise Flit Mode
    parameter logic [4:0]  LINK_SPEEDS   = 5'h17,   // advertised Supported Link Speeds (up to 64 GT/s)
    parameter bit          FAST_SIM      = 1'b0,    // short timeouts for simulation
    parameter int unsigned SETTLE        = 32       // PCLKs to wait for late lanes before a width decision
) (
    input  logic                  clk,
    input  logic                  rst_n,
    // PIPE handshakes (p6_pipe_ctrl)
    input  logic                  phy_ready_i,
    output logic                  want_p0_o,
    input  logic                  pwr_ok_i,
    output logic                  det_req_o,
    input  logic                  det_done_i,
    input  logic [NL-1:0]         det_mask_i,
    // receive lanes
    input  logic [NL-1:0]         rx_idle_i,
    input  logic [NL-1:0]         ts_valid_i,
    input  ts_t  [NL-1:0]         ts_i,
    input  logic                  deskew_ok_i,
    input  logic                  idle_flit_i,
    input  logic                  bad_flit_i,
    input  logic                  idle_word_i,
    // transmit
    input  logic                  ts_sent_i,
    input  logic                  flit_sent_i,
    input  logic                  idle_sent_i,
    output tx_mode_t              tx_mode_o,
    output logic [NL-1:0]         tx_on_o,
    output logic [NL-1:0]         tx_link_pad_o,
    output logic [7:0]            tx_link_o,
    output logic [NL-1:0]         tx_lane_pad_o,
    output logic [NL-1:0][7:0]    tx_lane_o,
    output logic [7:0]            rate_id_o,
    // configured Link
    output logic [NL-1:0]         cfg_mask_o,
    output logic [NL-1:0][3:0]    logical_o,
    output logic [2:0]            wlog2_o,
    output logic                  flit_mode_o,
    output logic                  link_up_o,
    // lanes and status
    output logic                  pol_en_o,
    output logic                  pol_clr_o,
    output logic                  deskew_clear_o,
    output ltssm_t                state_o,
    output logic                  to_detect_o     // pulse: a timeout or failure sent the LTSSM to Detect
);

  // ---- timeouts in PCLKs (62.5 MHz at 2.5 GT/s: 1 ms = 62500)
  localparam int unsigned T_QUIET  = FAST_SIM ? 125 : 750_000;     // 12 ms
  localparam int unsigned T_RETRY  = FAST_SIM ? 125 : 750_000;     // 12 ms
  localparam int unsigned T_PA     = FAST_SIM ? 12_500 : 1_500_000;  // 24 ms
  localparam int unsigned T_PC     = FAST_SIM ? 25_000 : 3_000_000;  // 48 ms
  localparam int unsigned T_LWS    = FAST_SIM ? 12_500 : 1_500_000;  // 24 ms
  localparam int unsigned T_2MS    = FAST_SIM ? 2_500 : 125_000;     // 2 ms
  localparam int unsigned TS1_POLL = 1024;

  ltssm_t st_q, st_d;
  logic [21:0] timer_q;
  logic [7:0] settle_q;

  // per lane
  logic [NL-1:0][3:0] cnt_q;
  logic [NL-1:0][1:0] pad_cnt_q;
  ts_t [NL-1:0] last_q;
  logic [NL-1:0] flit_ok_q, rx_flit_ok_q;
  logic [NL-1:0][8:0] entry_lane_q;  // {pad, lane} received when Lanenum.Wait was entered
  logic [NL-1:0] ei_exit_q;

  logic [NL-1:0] active_q, cfg_q, lw_lanes_q, det_first_q;
  logic det_tried_q, det_retry_q, det_sent_q;
  logic [7:0] link_q;
  logic [NL-1:0][3:0] txl_q;     // transmitted Lane numbers (configured lanes)
  logic [NL-1:0][3:0] logical_q;
  logic flit_en_q, link_up_q;

  logic [10:0] ts_tx_q, ts_tx_rx_q, ts_tx_rx2_q;
  logic rx_any_q, rx_ts2_q;
  logic [3:0] idle_rx_q;
  logic idle_rx_any_q;
  logic [4:0] idle_tx_q;

  // ---- counting received TS (per lane)
  // "identical" TS: same type, Link and Lane numbers, data rate identifier (symbol 5 not compared)
  /* verilator lint_off UNUSEDSIGNAL */
  function automatic logic same_ts(input ts_t a, input ts_t b);
    same_ts = a.ts2 == b.ts2 && a.link_pad == b.link_pad && a.link == b.link && a.lane_pad == b.lane_pad &&
              a.lane == b.lane && a.rate_id == b.rate_id;
  endfunction
  /* verilator lint_on UNUSEDSIGNAL */

  logic [NL-1:0] match;
  /* verilator lint_off UNUSEDSIGNAL */  // the rate ID does not enter the per-state conditions
  always_comb begin
    for (int l = 0; l < int'(NL); l++) begin
      ts_t t;
      logic pad2;
      t = ts_i[l];
      pad2 = t.link_pad && t.lane_pad;
      case (st_q)
        ST_POLLING_ACTIVE: match[l] = pad2 && (t.ts2 || !t.ctrl[4] || t.ctrl[2]);
        ST_POLLING_CONFIG: match[l] = pad2 && t.ts2;
        ST_CFG_LW_START:
        match[l] = !t.ts2 && !t.link_pad && t.lane_pad && (!IS_DSP || t.link == LINK_NUM);
        ST_CFG_LW_ACCEPT: match[l] = !t.ts2 && !t.link_pad && t.link == link_q && (IS_DSP || !t.lane_pad);
        ST_CFG_LN_WAIT:
        match[l] = (!IS_DSP && t.ts2) || (!t.ts2 && !t.link_pad && {t.lane_pad, t.lane} != entry_lane_q[l]);
        ST_CFG_LN_ACCEPT:
        match[l] = IS_DSP ? (!t.ts2 && !t.link_pad && t.link == link_q && !t.lane_pad)
                          : (t.ts2 && !t.link_pad && t.link == link_q && !t.lane_pad && t.lane == 8'(txl_q[l]));
        ST_CFG_COMPLETE:
        match[l] = t.ts2 && !t.link_pad && t.link == link_q && !t.lane_pad && t.lane == 8'(logical_q[l]);
        default: match[l] = 1'b0;
      endcase
    end
  end
  /* verilator lint_on UNUSEDSIGNAL */

  logic [NL-1:0] c2, c8, pad_pad;
  always_comb begin
    for (int l = 0; l < int'(NL); l++) begin
      c2[l] = cnt_q[l] >= 4'd2;
      c8[l] = cnt_q[l] >= 4'd8;
      pad_pad[l] = pad_cnt_q[l] == 2'd2;
    end
  end

  // ---- Lane numbering
  // Downstream: Lane numbers 0..w-1 on the widest group of lanes that receive the Link number and
  // include lane 0 (or, with lane reversal, the top lane NL-1) (§4.2.7.3.2.1).
  logic [NL-1:0] dsp_mask;
  logic [NL-1:0][3:0] dsp_num;
  always_comb begin
    dsp_mask = '0;
    dsp_num  = '0;
    for (int w = 1; w <= int'(NL); w = w * 2) begin
      logic bot, top;
      bot = 1'b1;
      top = 1'b1;
      for (int l = 0; l < w; l++) begin
        if (!(c2[l] && active_q[l])) bot = 1'b0;
        if (!(c2[NL-1-l] && active_q[NL-1-l])) top = 1'b0;
      end
      if (bot) begin
        dsp_mask = '0;
        for (int l = 0; l < w; l++) begin
          dsp_mask[l] = 1'b1;
          dsp_num[l]  = 4'(l);
        end
      end else if (top && LANE_REVERSAL) begin
        dsp_mask = '0;
        for (int l = 0; l < w; l++) begin
          dsp_mask[NL-1-l] = 1'b1;
          dsp_num[NL-1-l]  = 4'(l);
        end
      end
    end
  end

  // Upstream: send back the received Lane numbers 0..m-1 (with lane reversal they may be in any
  // order), or the lane's own index when it cannot reverse (§4.2.7.3.2.2).
  logic [NL-1:0] usp_mask;
  logic [NL-1:0][3:0] usp_num;
  always_comb begin
    logic [15:0] present;
    int m;
    logic ident;
    present = '0;
    for (int l = 0; l < int'(NL); l++) begin
      if (c2[l] && active_q[l] && !last_q[l].lane_pad && last_q[l].lane < 8'(NL)) present[last_q[l].lane[3:0]] = 1'b1;
    end
    m = 0;
    for (int w = 1; w <= int'(NL); w = w * 2) if (&(present | ~((16'h1 << w) - 16'h1))) m = w;
    ident = 1'b1;
    usp_mask = '0;
    usp_num = '0;
    for (int l = 0; l < int'(NL); l++) begin
      if (c2[l] && active_q[l] && !last_q[l].lane_pad && 32'(last_q[l].lane) < m) begin
        usp_mask[l] = 1'b1;
        usp_num[l]  = last_q[l].lane[3:0];
        if (32'(last_q[l].lane) != l) ident = 1'b0;
      end
    end
    if (!LANE_REVERSAL && !ident) begin
      usp_mask = '0;
      for (int l = 0; l < m; l++) begin
        usp_mask[l] = 1'b1;
        usp_num[l]  = 4'(l);
      end
    end
  end

  // Downstream, Lanenum.Accept: compare received numbers with transmitted ones
  logic [NL-1:0] ok_cfg;
  logic match_same, match_rev;
  logic [NL-1:0] narrow_mask;
  logic [4:0] width_cfg;
  always_comb begin
    logic [15:0] good;
    int m;
    width_cfg = '0;
    for (int l = 0; l < int'(NL); l++) width_cfg = width_cfg + 5'(cfg_q[l]);
    ok_cfg = c2 & cfg_q;
    match_same = 1'b1;
    match_rev = LANE_REVERSAL;
    good = '0;
    for (int l = 0; l < int'(NL); l++) begin
      if (cfg_q[l]) begin
        if (last_q[l].lane != 8'(txl_q[l])) match_same = 1'b0;
        if (last_q[l].lane != 8'(width_cfg - 5'd1 - 5'(txl_q[l]))) match_rev = 1'b0;
        if (ok_cfg[l] && last_q[l].lane == 8'(txl_q[l])) good[txl_q[l]] = 1'b1;
      end
    end
    m = 0;
    for (int w = 1; w <= int'(NL); w = w * 2) begin
      if (w < int'(width_cfg) && &(good | ~((16'h1 << w) - 16'h1))) m = w;
    end
    narrow_mask = '0;
    for (int l = 0; l < int'(NL); l++) if (cfg_q[l] && 32'(txl_q[l]) < m) narrow_mask[l] = 1'b1;
  end

  // ---- next state
  logic tmo;
  logic settled_cond_any, settled_cond_all, settled;
  logic [NL-1:0] act_c2, act_c8;
  logic any_rx;

  always_comb begin
    act_c2 = c2 & active_q;
    act_c8 = c8 & active_q;
    any_rx = |(~rx_idle_i);
    case (st_q)
      ST_POLLING_ACTIVE: tmo = 32'(timer_q) >= T_PA;
      ST_POLLING_CONFIG: tmo = 32'(timer_q) >= T_PC;
      ST_CFG_LW_START:   tmo = 32'(timer_q) >= T_LWS;
      ST_CFG_LW_ACCEPT, ST_CFG_LN_WAIT, ST_CFG_LN_ACCEPT, ST_CFG_COMPLETE, ST_CFG_IDLE:
      tmo = 32'(timer_q) >= T_2MS;
      default: tmo = 1'b0;
    endcase
    // conditions that wait for late lanes (lane-to-lane skew)
    settled_cond_any = 1'b0;
    settled_cond_all = 1'b0;
    case (st_q)
      ST_CFG_LW_START: begin
        settled_cond_any = |act_c2;
        settled_cond_all = act_c2 == active_q;
      end
      ST_CFG_LW_ACCEPT: begin
        settled_cond_any = |act_c2;
        settled_cond_all = IS_DSP ? act_c2 == active_q : act_c2 == lw_lanes_q;
      end
      ST_CFG_LN_WAIT: begin
        settled_cond_any = |(c2 & cfg_q);
        settled_cond_all = IS_DSP ? (c2 & cfg_q) == cfg_q : 1'b1;
      end
      ST_CFG_LN_ACCEPT: begin
        settled_cond_any = |ok_cfg;
        settled_cond_all = ok_cfg == cfg_q;
      end
      default: ;
    endcase
    settled = settled_cond_all || (settled_cond_any && 32'(settle_q) >= SETTLE);
  end

  logic go_detect;
  always_comb begin
    st_d = st_q;
    go_detect = 1'b0;
    case (st_q)
      ST_DETECT_QUIET: if (phy_ready_i && pwr_ok_i && (32'(timer_q) >= T_QUIET || any_rx)) st_d = ST_DETECT_ACTIVE;
      ST_DETECT_ACTIVE: begin
        if (det_done_i) begin
          if (&det_mask_i) st_d = ST_POLLING_ACTIVE;
          else if (det_mask_i == '0) st_d = ST_DETECT_QUIET;
          else if (det_tried_q) st_d = (det_mask_i == det_first_q) ? ST_POLLING_ACTIVE : ST_DETECT_QUIET;
        end
      end
      ST_POLLING_ACTIVE: begin
        if (32'(ts_tx_q) >= TS1_POLL && act_c8 == active_q) st_d = ST_POLLING_CONFIG;
        else if (tmo) begin
          if (|act_c8 && 32'(ts_tx_rx_q) >= TS1_POLL && (ei_exit_q & active_q) == active_q) st_d = ST_POLLING_CONFIG;
          else go_detect = 1'b1;  // Polling.Compliance is not built: back to Detect
        end
      end
      ST_POLLING_CONFIG: begin
        if (|act_c8 && ts_tx_rx2_q >= 11'd16) st_d = ST_CFG_LW_START;
        else if (tmo) go_detect = 1'b1;
      end
      ST_CFG_LW_START: begin
        if (IS_DSP ? |act_c2 : settled) st_d = ST_CFG_LW_ACCEPT;
        else if (tmo) go_detect = 1'b1;
      end
      ST_CFG_LW_ACCEPT: begin
        if ((pad_pad & active_q) == active_q) go_detect = 1'b1;
        else if (settled) begin
          if ((IS_DSP ? dsp_mask : usp_mask) == '0) go_detect = 1'b1;
          else st_d = ST_CFG_LN_WAIT;
        end else if (tmo) go_detect = 1'b1;
      end
      ST_CFG_LN_WAIT: begin
        if ((pad_pad & active_q) == active_q) go_detect = 1'b1;
        else if (IS_DSP ? settled : |(c2 & active_q)) st_d = ST_CFG_LN_ACCEPT;
        else if (tmo) go_detect = 1'b1;
      end
      ST_CFG_LN_ACCEPT: begin
        if ((pad_pad & active_q) == active_q) go_detect = 1'b1;
        else if (settled) begin
          if (IS_DSP) begin
            if (ok_cfg == cfg_q && (match_same || match_rev)) st_d = ST_CFG_COMPLETE;
            else if (narrow_mask != '0) st_d = ST_CFG_LN_WAIT;
            else go_detect = 1'b1;
          end else begin
            if (ok_cfg == cfg_q) st_d = ST_CFG_COMPLETE;
            else go_detect = 1'b1;
          end
        end else if (tmo) go_detect = 1'b1;
      end
      ST_CFG_COMPLETE: begin
        if ((c8 & cfg_q) == cfg_q && ts_tx_rx2_q >= 11'd16 && deskew_ok_i) st_d = ST_CFG_IDLE;
        else if (tmo) go_detect = 1'b1;
      end
      ST_CFG_IDLE: begin
        if (flit_en_q ? (idle_rx_q >= 4'd2 && idle_tx_q >= 5'd4) : (idle_rx_q >= 4'd1 && idle_tx_q >= 5'd2))
          st_d = ST_L0;
        else if (tmo) go_detect = 1'b1;  // Recovery is not built yet
      end
      default: ;
    endcase
    if (go_detect) st_d = ST_DETECT_QUIET;
  end

  // ---- registers
  logic change;
  assign change = st_d != st_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      st_q          <= ST_DETECT_QUIET;
      timer_q       <= '0;
      settle_q      <= '0;
      cnt_q         <= '0;
      pad_cnt_q     <= '0;
      last_q        <= '0;
      flit_ok_q     <= '0;
      rx_flit_ok_q  <= '0;
      entry_lane_q  <= '0;
      ei_exit_q     <= '0;
      active_q      <= '0;
      cfg_q         <= '0;
      lw_lanes_q    <= '0;
      det_first_q   <= '0;
      det_tried_q   <= 1'b0;
      det_retry_q   <= 1'b0;
      det_sent_q    <= 1'b0;
      link_q        <= '0;
      txl_q         <= '0;
      logical_q     <= '0;
      flit_en_q     <= 1'b0;
      link_up_q     <= 1'b0;
      ts_tx_q       <= '0;
      ts_tx_rx_q    <= '0;
      ts_tx_rx2_q   <= '0;
      rx_any_q      <= 1'b0;
      rx_ts2_q      <= 1'b0;
      idle_rx_q     <= '0;
      idle_rx_any_q <= 1'b0;
      idle_tx_q     <= '0;
      to_detect_o   <= 1'b0;
    end else begin
      to_detect_o <= go_detect;
      // --- timers
      timer_q  <= change ? '0 : (timer_q == '1 ? timer_q : timer_q + 22'd1);
      settle_q <= (change || !settled_cond_any) ? '0 : (settle_q == '1 ? settle_q : settle_q + 8'd1);
      // --- received TS
      for (int l = 0; l < int'(NL); l++) begin
        if (!rx_idle_i[l]) ei_exit_q[l] <= 1'b1;
        if (ts_valid_i[l]) begin
          last_q[l] <= ts_i[l];
          if (match[l]) begin
            cnt_q[l] <= (cnt_q[l] != 0 && same_ts(ts_i[l], last_q[l])) ? (cnt_q[l] == 4'hF ? cnt_q[l] : cnt_q[l] + 4'd1)
                                                                       : 4'd1;
          end else cnt_q[l] <= '0;
          flit_ok_q[l] <= ts_i[l].rate_id[0];
          if (!ts_i[l].ts2 && ts_i[l].link_pad && ts_i[l].lane_pad)
            pad_cnt_q[l] <= pad_cnt_q[l] == 2'd2 ? pad_cnt_q[l] : pad_cnt_q[l] + 2'd1;
          else pad_cnt_q[l] <= '0;
          if (active_q[l]) begin
            rx_any_q <= 1'b1;
            if (ts_i[l].ts2) rx_ts2_q <= 1'b1;
          end
        end
      end
      // --- sent TS / flits
      if (ts_sent_i) begin
        ts_tx_q <= ts_tx_q == '1 ? ts_tx_q : ts_tx_q + 11'd1;
        if (rx_any_q && ts_tx_rx_q != '1) ts_tx_rx_q <= ts_tx_rx_q + 11'd1;
        if (rx_ts2_q && ts_tx_rx2_q != '1) ts_tx_rx2_q <= ts_tx_rx2_q + 11'd1;
      end
      if ((flit_sent_i || idle_sent_i) && idle_rx_any_q && idle_tx_q != '1) idle_tx_q <= idle_tx_q + 5'd1;
      if (st_q == ST_CFG_IDLE || st_q == ST_L0) begin
        if (flit_en_q) begin
          if (idle_flit_i) begin
            idle_rx_any_q <= 1'b1;
            if (idle_rx_q != '1) idle_rx_q <= idle_rx_q + 4'd1;
          end else if (bad_flit_i && idle_rx_q < 4'd2) idle_rx_q <= '0;  // once 2 in a row were seen, that part is met
        end else if (idle_word_i) begin
          idle_rx_any_q <= 1'b1;
          if (idle_rx_q != '1) idle_rx_q <= idle_rx_q + 4'd1;
        end
      end
      // --- Detect.Active receiver detection
      if (st_q == ST_DETECT_ACTIVE && det_done_i && !(&det_mask_i) && det_mask_i != '0 && !det_tried_q) begin
        det_first_q <= det_mask_i;
        det_tried_q <= 1'b1;
        det_retry_q <= 1'b1;
      end
      if (det_retry_q && 32'(timer_q) >= T_RETRY) begin
        det_retry_q <= 1'b0;
        det_sent_q  <= 1'b0;
      end else if (det_req_o) det_sent_q <= 1'b1;
      // --- state change
      if (change) begin
        st_q          <= st_d;
        cnt_q         <= '0;
        pad_cnt_q     <= '0;
        ts_tx_q       <= '0;
        ts_tx_rx_q    <= '0;
        ts_tx_rx2_q   <= '0;
        rx_any_q      <= 1'b0;
        rx_ts2_q      <= 1'b0;
        ei_exit_q     <= '0;
        idle_rx_q     <= '0;
        idle_rx_any_q <= 1'b0;
        idle_tx_q     <= '0;
        det_sent_q    <= 1'b0;
        case (st_d)
          ST_DETECT_QUIET: begin
            active_q    <= '0;
            cfg_q       <= '0;
            link_up_q   <= 1'b0;
            flit_en_q   <= 1'b0;
            det_tried_q <= 1'b0;
            det_retry_q <= 1'b0;
          end
          ST_POLLING_ACTIVE: active_q <= det_mask_i;
          ST_POLLING_CONFIG: if (st_q == ST_POLLING_ACTIVE && !(32'(ts_tx_q) >= TS1_POLL && act_c8 == active_q))
            active_q <= act_c8;  // timeout path: keep the lanes that trained
          ST_CFG_LW_START: begin
            // Flit Mode bit of the TS2s each lane received (a late lane may have fewer than 8)
            for (int l = 0; l < int'(NL); l++) rx_flit_ok_q[l] <= flit_ok_q[l] && cnt_q[l] != 0;
          end
          ST_CFG_LW_ACCEPT: begin
            if (IS_DSP) link_q <= LINK_NUM;
            else begin
              for (int l = NL - 1; l >= 0; l--) if (act_c2[l]) link_q <= last_q[l].link;
              lw_lanes_q <= act_c2;  // the lanes that received the selected Link number (lowest lane's)
            end
          end
          ST_CFG_LN_WAIT: begin
            for (int l = 0; l < int'(NL); l++) entry_lane_q[l] <= {last_q[l].lane_pad, last_q[l].lane};
            if (st_q == ST_CFG_LW_ACCEPT) begin
              cfg_q     <= IS_DSP ? dsp_mask : usp_mask;
              txl_q     <= IS_DSP ? dsp_num : usp_num;
              // Flit_Mode_Enabled (§4.2.7.3.2): both sides advertised Flit Mode in Polling.Configuration
              flit_en_q <= FLIT_MODE && (((IS_DSP ? dsp_mask : usp_mask) & ~rx_flit_ok_q) == '0);
            end else cfg_q <= narrow_mask;  // Downstream: narrower Link from Lanenum.Accept
          end
          ST_CFG_COMPLETE: begin
            for (int l = 0; l < int'(NL); l++) logical_q[l] <= IS_DSP ? last_q[l].lane[3:0] : txl_q[l];
          end
          ST_CFG_IDLE: link_up_q <= 1'b1;
          default: ;
        endcase
      end
    end
  end

  // ---- outputs
  assign det_req_o = st_q == ST_DETECT_ACTIVE && !det_sent_q && !det_retry_q && !change;
  assign want_p0_o = !(st_q == ST_DETECT_QUIET || st_q == ST_DETECT_ACTIVE);

  always_comb begin
    tx_mode_o = TX_EI;
    tx_on_o = active_q;
    tx_link_pad_o = '1;
    tx_link_o = '0;
    tx_lane_pad_o = '1;
    tx_lane_o = '0;
    case (st_q)
      ST_POLLING_ACTIVE: tx_mode_o = TX_TS1;
      ST_POLLING_CONFIG: tx_mode_o = TX_TS2;
      ST_CFG_LW_START: begin
        tx_mode_o = TX_TS1;
        tx_link_pad_o = IS_DSP ? '0 : '1;
        tx_link_o = LINK_NUM;
      end
      ST_CFG_LW_ACCEPT: begin
        tx_mode_o = TX_TS1;
        tx_link_pad_o = IS_DSP ? '0 : ~lw_lanes_q;  // USP: only lanes that got the Link number echo it
        tx_link_o = link_q;
      end
      ST_CFG_LN_WAIT, ST_CFG_LN_ACCEPT: begin
        tx_mode_o = TX_TS1;
        tx_link_pad_o = ~cfg_q;  // lanes left out of the Link send PAD / PAD
        tx_link_o = link_q;
        for (int l = 0; l < int'(NL); l++) begin
          tx_lane_pad_o[l] = !cfg_q[l];
          tx_lane_o[l] = 8'(txl_q[l]);
        end
      end
      ST_CFG_COMPLETE: begin
        tx_mode_o = TX_TS2;
        tx_on_o = cfg_q;
        tx_link_pad_o = '0;
        tx_link_o = link_q;
        for (int l = 0; l < int'(NL); l++) begin
          tx_lane_pad_o[l] = 1'b0;
          tx_lane_o[l] = 8'(logical_q[l]);
        end
      end
      ST_CFG_IDLE, ST_L0: begin
        tx_mode_o = flit_en_q ? TX_FLIT : TX_IDLE;
        tx_on_o = cfg_q;
      end
      default: ;
    endcase
    if (!pwr_ok_i || !want_p0_o) tx_mode_o = TX_EI;
  end

  // TS symbol 4: speed_change [7], autonomous change [6], Supported Link Speeds [5:1], Flit Mode [0]
  assign rate_id_o = {2'b00, LINK_SPEEDS, FLIT_MODE};
  assign cfg_mask_o = cfg_q;
  assign logical_o = logical_q;
  assign flit_mode_o = flit_en_q;
  assign link_up_o = link_up_q;
  assign pol_en_o = !link_up_q;
  assign pol_clr_o = st_q == ST_DETECT_QUIET;
  assign deskew_clear_o = change && st_d == ST_CFG_COMPLETE;
  assign state_o = st_q;

  always_comb begin
    wlog2_o = '0;
    for (int w = 0; w < 5; w++) if (32'(cfg_q == '0 ? 5'd0 : width_cfg) == (1 << w)) wlog2_o = 3'(w);
  end

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_ltssm.sby): safety only (§4.2.6, §4.2.7) ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);

  always_comb begin
    // legal states
    if (rst_n) assert (st_q <= ST_L0);
    // only the transitions of the substate machines (Figures 4-49 to 4-51); any timeout or failure
    // goes to Detect.Quiet
    if (rst_n && change) begin
      case (st_q)
        ST_DETECT_QUIET:   assert (st_d == ST_DETECT_ACTIVE);
        ST_DETECT_ACTIVE:  assert (st_d inside {ST_POLLING_ACTIVE, ST_DETECT_QUIET});
        ST_POLLING_ACTIVE: assert (st_d inside {ST_POLLING_CONFIG, ST_DETECT_QUIET});
        ST_POLLING_CONFIG: assert (st_d inside {ST_CFG_LW_START, ST_DETECT_QUIET});
        ST_CFG_LW_START:   assert (st_d inside {ST_CFG_LW_ACCEPT, ST_DETECT_QUIET});
        ST_CFG_LW_ACCEPT:  assert (st_d inside {ST_CFG_LN_WAIT, ST_DETECT_QUIET});
        ST_CFG_LN_WAIT:    assert (st_d inside {ST_CFG_LN_ACCEPT, ST_DETECT_QUIET});
        ST_CFG_LN_ACCEPT:  assert (st_d inside {ST_CFG_COMPLETE, ST_CFG_LN_WAIT, ST_DETECT_QUIET});
        ST_CFG_COMPLETE:   assert (st_d inside {ST_CFG_IDLE, ST_DETECT_QUIET});
        ST_CFG_IDLE:       assert (st_d inside {ST_L0, ST_DETECT_QUIET});
        default:           assert (1'b0);  // L0 is left only through Recovery (M8)
      endcase
    end
    // every timed wait ends: when the state's timer runs out, the state changes
    if (rst_n && tmo) assert (change);
    if (rst_n) begin
      // Physical LinkUp only in Configuration.Idle and L0 (§4.2.7.3.6)
      if (link_up_q) assert (st_q == ST_CFG_IDLE || st_q == ST_L0);
      // Detect: Electrical Idle and PowerDown P1 (§4.2.7.1; PIPE §8.7)
      if (st_q == ST_DETECT_QUIET || st_q == ST_DETECT_ACTIVE) assert (tx_mode_o == TX_EI && !want_p0_o);
      // a configured Link exists from Lanenum.Wait on, with logical lanes in range
      if (st_q inside {ST_CFG_LN_WAIT, ST_CFG_LN_ACCEPT, ST_CFG_COMPLETE, ST_CFG_IDLE, ST_L0})
        assert (cfg_q != '0 && (cfg_q & ~active_q) == '0);
      // transmitted TS / flits only when PowerDown is P0
      if (tx_mode_o != TX_EI) assert (pwr_ok_i && want_p0_o);
      // a detection request is only made in Detect.Active
      if (det_req_o) assert (st_q == ST_DETECT_ACTIVE);
    end
  end
`endif

endmodule
