// Link Training and Status State Machine at 2.5 GT/s (§4.2.6, §4.2.7.1-4.2.7.5, §4.2.7.11).
// States: Detect.Quiet/Active, Polling.Active/Configuration, Configuration.Linkwidth.Start/Accept,
// Lanenum.Wait/Accept, Complete, Idle, L0, Recovery.RcvrLock/RcvrCfg/Idle, Hot Reset.
// Downstream (IS_DSP = 1) or Upstream Port lanes. A path into a state that is not built yet
// (Polling.Compliance, Disabled, Loopback, Recovery.Speed) goes to Detect.
//
// Received TS1/TS2 are counted per lane: cnt = number of consecutive, identical TS that match the
// condition of the current state (and lane); it restarts on every state change. Conditions that
// need "two/eight consecutive" TS compare cnt with 2 or 8.
//
// Recovery is entered from L0 when a TS1/TS2 arrives on a configured lane (§4.2.7.5), when directed
// (retrain_i: REPLAY_NUM rollover or Sequence Number Handshake timeout from the flit layer, Retrain
// Link; hot_reset_req_i on a Downstream Port), or when Electrical Idle is detected on all
// configured lanes for 128 µs (§4.2.7.5). No speed change is requested yet (directed_speed_change
// stays 0 until the 64 GT/s path is built).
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
    // directed by higher layers
    input  logic                  retrain_i,        // go to Recovery (level or pulse, taken in L0)
    input  logic                  hot_reset_req_i,  // Downstream Port: start / hold a Hot Reset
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
    output logic [7:0]            ctrl_o,           // TS symbol 5 (Training Control)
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
    output logic                  hot_reset_o,    // in Hot Reset (LinkUp = 0)
    output logic                  idle_hs_o,      // pulse: entering Configuration.Idle or Recovery.Idle
    output logic                  to_detect_o     // pulse: a timeout or failure sent the LTSSM to Detect
);

  // ---- timeouts in PCLKs (62.5 MHz at 2.5 GT/s: 1 ms = 62500)
  localparam int unsigned T_QUIET  = FAST_SIM ? 125 : 750_000;     // 12 ms
  localparam int unsigned T_RETRY  = FAST_SIM ? 125 : 750_000;     // 12 ms
  localparam int unsigned T_PA     = FAST_SIM ? 12_500 : 1_500_000;  // 24 ms
  localparam int unsigned T_PC     = FAST_SIM ? 25_000 : 3_000_000;  // 48 ms
  localparam int unsigned T_LWS    = FAST_SIM ? 12_500 : 1_500_000;  // 24 ms
  localparam int unsigned T_2MS    = FAST_SIM ? 2_500 : 125_000;     // 2 ms
  localparam int unsigned T_RLOCK  = FAST_SIM ? 12_500 : 1_500_000;  // 24 ms, Recovery.RcvrLock
  localparam int unsigned T_RCFG   = FAST_SIM ? 25_000 : 3_000_000;  // 48 ms, Recovery.RcvrCfg
  localparam int unsigned T_EI     = FAST_SIM ? 1_000 : 8_000;       // 128 µs of Electrical Idle in L0
  localparam int unsigned TS1_POLL = 1024;

  ltssm_t st_q, st_d;
  logic [21:0] timer_q;
  logic [7:0] settle_q;

  // per lane
  logic [NL-1:0][3:0] cnt_q;
  logic [NL-1:0][1:0] pad_cnt_q;
  ts_t [NL-1:0] last_q;
  logic [NL-1:0] flit_ok_q, rx_flit_ok_q;
  logic pc8_q;                   // Polling.Configuration: eight consecutive TS2 were received on a lane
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

  // Recovery and Hot Reset
  logic [7:0] i2r_q;             // idle_to_rlock_transitioned (§4.2.7.3.6, §4.2.7.4.5)
  logic rx_own_q;                // Recovery.RcvrLock: a configured lane got a TS with our Link / Lane
  logic rx_sc_q;                 // ... and the speed_change bit of the last such TS
  logic hr_dir_q;                // Upstream Port, Flit Mode: Hot Reset bit in the 8 TS2 of Recovery.RcvrCfg
  logic [13:0] ei_q;             // L0: PCLKs with Electrical Idle on all configured lanes

  // ---- counting received TS (per lane)
  // "identical" TS: same type, Link and Lane numbers, data rate identifier and Hot Reset bit (the
  // other bits of symbol 5 are not compared)
  /* verilator lint_off UNUSEDSIGNAL */
  function automatic logic same_ts(input ts_t a, input ts_t b);
    same_ts = a.ts2 == b.ts2 && a.link_pad == b.link_pad && a.link == b.link && a.lane_pad == b.lane_pad &&
              a.lane == b.lane && a.rate_id == b.rate_id && a.ctrl[0] == b.ctrl[0];
  endfunction
  /* verilator lint_on UNUSEDSIGNAL */

  logic [NL-1:0] match, own_v;
  /* verilator lint_off UNUSEDSIGNAL */  // only some rate ID / control bits enter the conditions
  always_comb begin
    for (int l = 0; l < int'(NL); l++) begin
      ts_t t;
      logic pad2, own;
      t = ts_i[l];
      pad2 = t.link_pad && t.lane_pad;
      // the Link and Lane numbers set in Configuration, as this lane transmits them
      own = !t.link_pad && t.link == link_q && !t.lane_pad && t.lane == 8'(logical_q[l]);
      own_v[l] = own;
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
        // §4.2.7.4.1: TS1 or TS2, our numbers, speed_change = directed_speed_change (0)
        ST_RCV_LOCK: match[l] = own && !t.rate_id[7];
        // §4.2.7.4.4: TS2, our numbers, speed_change = 0 (identical rate IDs: same_ts)
        ST_RCV_CFG: match[l] = t.ts2 && own && !t.rate_id[7];
        // §4.2.7.4.5: TS1 with the Hot Reset bit (Non-Flit Mode) or with Lane number PAD
        ST_RCV_IDLE: match[l] = !t.ts2 && ((own && t.ctrl[0]) || t.lane_pad);
        // §4.2.7.11: TS1 with the Hot Reset bit and the configured Link and Lane numbers
        ST_HOT_RESET: match[l] = !t.ts2 && own && t.ctrl[0];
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
      ST_CFG_LW_ACCEPT, ST_CFG_LN_WAIT, ST_CFG_LN_ACCEPT, ST_CFG_COMPLETE, ST_CFG_IDLE, ST_RCV_IDLE, ST_HOT_RESET:
      tmo = 32'(timer_q) >= T_2MS;
      ST_RCV_LOCK:       tmo = 32'(timer_q) >= T_RLOCK;
      ST_RCV_CFG:        tmo = 32'(timer_q) >= T_RCFG;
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

  // Recovery and Hot Reset conditions
  logic [NL-1:0] cfg_c2, cfg_c8, lpad_last;
  logic hr_arrive, rx_ts_cfg, ei_all, idle_done, hr_go;
  always_comb begin
    cfg_c2 = c2 & cfg_q;
    cfg_c8 = c8 & cfg_q;
    for (int l = 0; l < int'(NL); l++) lpad_last[l] = last_q[l].lane_pad;
    // a TS1 with the Hot Reset bit that makes two in a row on a configured lane (Hot Reset timer)
    hr_arrive = 1'b0;
    for (int l = 0; l < int'(NL); l++) if (ts_valid_i[l] && match[l] && cfg_q[l] && cnt_q[l] != 0) hr_arrive = 1'b1;
    rx_ts_cfg = |(ts_valid_i & cfg_q);
    ei_all = (rx_idle_i & cfg_q) == cfg_q;
    // L0 condition of Configuration.Idle and Recovery.Idle (§4.2.7.3.6, §4.2.7.4.5, 8b/10b)
    idle_done = flit_en_q ? (idle_rx_q >= 4'd2 && idle_tx_q >= 5'd4) : (idle_rx_q >= 4'd1 && idle_tx_q >= 5'd2);
    // Recovery.Idle → Hot Reset (§4.2.7.4.5): directed (Downstream Port), or the Hot Reset bit in
    // the eight TS2 of Recovery.RcvrCfg (Upstream Port, Flit Mode), or two consecutive TS1 with the
    // Hot Reset bit (Upstream Port, Non-Flit Mode)
    hr_go = 1'b0;
    if (IS_DSP) hr_go = hot_reset_req_i;
    else if (flit_en_q) hr_go = hr_dir_q;
    else for (int l = 0; l < int'(NL); l++) if (cfg_c2[l] && last_q[l].ctrl[0] && !last_q[l].lane_pad) hr_go = 1'b1;
  end

  logic go_detect, go_rlock;
  always_comb begin
    st_d = st_q;
    go_detect = 1'b0;
    go_rlock = 1'b0;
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
        // §4.2.7.2.3: eight consecutive TS2 "are received" (at any time in this state; the partner may
        // already send the TS1 of Configuration) and 16 TS2 were sent after receiving one
        if ((pc8_q || |act_c8) && ts_tx_rx2_q >= 11'd16) st_d = ST_CFG_LW_START;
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
        if (idle_done) st_d = ST_L0;
        // §4.2.7.3.6: after 2 ms, Recovery.RcvrLock unless idle_to_rlock_transitioned is FFh
        else if (tmo) begin
          if (i2r_q != 8'hFF) go_rlock = 1'b1;
          else go_detect = 1'b1;
        end
      end
      // §4.2.7.5: a TS1/TS2 on a configured lane, directed (retrain, Hot Reset of a Downstream Port),
      // or Electrical Idle detected on all configured lanes for 128 µs (§4.2.7.5 permits Recovery then)
      ST_L0: if (rx_ts_cfg || retrain_i || (IS_DSP && hot_reset_req_i) || 32'(ei_q) >= T_EI) go_rlock = 1'b1;
      ST_RCV_LOCK: begin
        // §4.2.7.4.1: eight consecutive TS1/TS2 on all configured lanes with our Link / Lane numbers
        if (cfg_c8 == cfg_q) st_d = ST_RCV_CFG;
        else if (tmo) begin
          // 24 ms: no speed change at 2.5 GT/s, so Configuration if a configured lane received a TS
          // with our numbers and speed_change = 0, else Detect
          if (rx_own_q && !rx_sc_q) st_d = ST_CFG_LW_START;
          else go_detect = 1'b1;
        end
      end
      ST_RCV_CFG: begin
        // §4.2.7.4.4: eight consecutive TS2 on all configured lanes, 16 TS2 sent after one received,
        // lane-to-lane deskew done (8b/10b)
        if (cfg_c8 == cfg_q && ts_tx_rx2_q >= 11'd16 && deskew_ok_i) st_d = ST_RCV_IDLE;
        else if (tmo) go_detect = 1'b1;  // 48 ms at 2.5 GT/s
      end
      ST_RCV_IDLE: begin
        if (hr_go) st_d = ST_HOT_RESET;
        else if (|(cfg_c2 & lpad_last)) st_d = ST_CFG_LW_START;  // two TS1 with Lane PAD
        else if (idle_done) st_d = ST_L0;
        else if (tmo) begin
          if (i2r_q != 8'hFF) go_rlock = 1'b1;
          else go_detect = 1'b1;
        end
      end
      ST_HOT_RESET: begin
        // §4.2.7.11. Directed (Downstream Port): two TS1 with the Hot Reset bit end it unless the
        // higher layer holds it. Not directed: those TS1 keep it going (the 2 ms timer restarts).
        if (tmo) go_detect = 1'b1;
        else if (IS_DSP && |cfg_c2 && !hot_reset_req_i) go_detect = 1'b1;
      end
      default: ;
    endcase
    if (go_rlock) st_d = ST_RCV_LOCK;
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
      pc8_q         <= 1'b0;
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
      i2r_q         <= '0;
      rx_own_q      <= 1'b0;
      rx_sc_q       <= 1'b0;
      hr_dir_q      <= 1'b0;
      ei_q          <= '0;
      to_detect_o   <= 1'b0;
    end else begin
      to_detect_o <= go_detect;
      // --- timers. Hot Reset: two TS1 with the Hot Reset bit restart the 2 ms timer (§4.2.7.11)
      timer_q  <= (change || (st_q == ST_HOT_RESET && hr_arrive)) ? '0
                                                                   : (timer_q == '1 ? timer_q : timer_q + 22'd1);
      settle_q <= (change || !settled_cond_any) ? '0 : (settle_q == '1 ? settle_q : settle_q + 8'd1);
      ei_q     <= (change || st_q != ST_L0 || !ei_all) ? '0 : (ei_q == '1 ? ei_q : ei_q + 14'd1);
      // --- Recovery.RcvrLock: a TS with our numbers on a configured lane (for the 24 ms timeout)
      if (st_q == ST_RCV_LOCK) begin
        for (int l = 0; l < int'(NL); l++) begin
          if (ts_valid_i[l] && cfg_q[l] && own_v[l]) begin
            rx_own_q <= 1'b1;
            rx_sc_q  <= ts_i[l].rate_id[7];
          end
        end
      end
      if (st_q == ST_POLLING_CONFIG && |act_c8) pc8_q <= 1'b1;
      // --- received TS
      for (int l = 0; l < int'(NL); l++) begin
        if (!rx_idle_i[l]) ei_exit_q[l] <= 1'b1;
        if (ts_valid_i[l]) begin
          last_q[l] <= ts_i[l];
          if (match[l]) begin
            cnt_q[l] <= (cnt_q[l] != 0 && same_ts(ts_i[l], last_q[l])) ? (cnt_q[l] == 4'hF ? cnt_q[l] : cnt_q[l] + 4'd1)
                                                                       : 4'd1;
          end else cnt_q[l] <= '0;
          // Polling.Configuration: Flit Mode Supported bit of the last TS2 (PAD / PAD) on this lane; a
          // TS1 sent by a partner that moved on does not clear it
          if (st_q == ST_POLLING_CONFIG && match[l]) flit_ok_q[l] <= ts_i[l].rate_id[0];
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
      if (st_q == ST_CFG_IDLE || st_q == ST_RCV_IDLE || st_q == ST_L0) begin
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
        pc8_q         <= 1'b0;
        rx_own_q      <= 1'b0;
        rx_sc_q       <= 1'b0;
        hr_dir_q      <= 1'b0;
        case (st_d)
          ST_DETECT_QUIET: begin
            active_q    <= '0;
            cfg_q       <= '0;
            link_up_q   <= 1'b0;
            flit_en_q   <= 1'b0;
            det_tried_q <= 1'b0;
            det_retry_q <= 1'b0;
            i2r_q       <= '0;
          end
          ST_POLLING_ACTIVE: begin
            active_q  <= det_mask_i;
            flit_ok_q <= '0;
          end
          ST_POLLING_CONFIG: if (st_q == ST_POLLING_ACTIVE && !(32'(ts_tx_q) >= TS1_POLL && act_c8 == active_q))
            active_q <= act_c8;  // timeout path: keep the lanes that trained
          ST_CFG_LW_START: begin
            if (st_q == ST_POLLING_CONFIG) begin
              // Flit Mode bit of the TS2s each lane received (a late lane may have fewer than 8)
              for (int l = 0; l < int'(NL); l++) rx_flit_ok_q[l] <= flit_ok_q[l];
            end else begin
              // from Recovery: the lanes of the configured Link are the active lanes (§4.2.7.3.1)
              active_q <= cfg_q;
            end
          end
          ST_L0: i2r_q <= '0;  // §4.2.7.3.6, §4.2.7.4.5
          ST_RCV_LOCK: begin
            // §4.2.7.3.6 / §4.2.7.4.5: a 2 ms timeout in an Idle substate at 2.5 GT/s sets FFh
            if (st_q == ST_CFG_IDLE || st_q == ST_RCV_IDLE) i2r_q <= 8'hFF;
          end
          ST_RCV_IDLE: begin
            // §4.2.7.4.4: Upstream Port in Flit Mode, Hot Reset bit in the eight TS2 on any lane
            if (!IS_DSP && flit_en_q) begin
              for (int l = 0; l < int'(NL); l++) if (cfg_q[l] && last_q[l].ctrl[0]) hr_dir_q <= 1'b1;
            end
          end
          ST_HOT_RESET: link_up_q <= 1'b0;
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
              // Flit_Mode_Enabled (§4.2.7.3.2): both sides advertised Flit Mode in Polling.Configuration.
              // Only set while LinkUp = 0 (not on a pass through Configuration from Recovery).
              if (!link_up_q) flit_en_q <= FLIT_MODE && (((IS_DSP ? dsp_mask : usp_mask) & ~rx_flit_ok_q) == '0);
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
      ST_CFG_IDLE, ST_RCV_IDLE, ST_L0: begin
        tx_mode_o = flit_en_q ? TX_FLIT : TX_IDLE;
        tx_on_o = cfg_q;
      end
      // Recovery.RcvrLock: TS1, Recovery.RcvrCfg: TS2, Hot Reset: TS1; all with the Link and Lane
      // numbers set in Configuration (§4.2.7.4.1, §4.2.7.4.4, §4.2.7.11)
      ST_RCV_LOCK, ST_RCV_CFG, ST_HOT_RESET: begin
        tx_mode_o = st_q == ST_RCV_CFG ? TX_TS2 : TX_TS1;
        tx_on_o = cfg_q;
        tx_link_pad_o = '0;
        tx_link_o = link_q;
        for (int l = 0; l < int'(NL); l++) begin
          tx_lane_pad_o[l] = 1'b0;
          tx_lane_o[l] = 8'(logical_q[l]);
        end
      end
      default: ;
    endcase
    if (!pwr_ok_i || !want_p0_o) tx_mode_o = TX_EI;
  end

  // TS symbol 4: speed_change [7], autonomous change [6], Supported Link Speeds [5:1], Flit Mode [0]
  assign rate_id_o = {2'b00, LINK_SPEEDS, FLIT_MODE};
  // TS symbol 5, Training Control: Hot Reset [0] in Hot Reset (TS1), and in the TS2 of
  // Recovery.RcvrCfg of a Downstream Port directed to Hot Reset in Flit Mode (§4.2.7.4.4)
  assign ctrl_o = {7'd0, st_q == ST_HOT_RESET || (IS_DSP && flit_en_q && st_q == ST_RCV_CFG && hot_reset_req_i)};
  assign hot_reset_o = st_q == ST_HOT_RESET;
  // §4.2.3.4.2.1.1: the flit layer enters the IDLE Flit Handshake Phase with Configuration.Idle
  // and Recovery.Idle (combinational, so that the first flit sent there is already an IDLE Flit)
  assign idle_hs_o = change && (st_d == ST_CFG_IDLE || st_d == ST_RCV_IDLE);
  assign cfg_mask_o = cfg_q;
  assign logical_o = logical_q;
  assign flit_mode_o = flit_en_q;
  assign link_up_o = link_up_q;
  assign pol_en_o = !link_up_q;
  assign pol_clr_o = st_q == ST_DETECT_QUIET;
  // deskew again in Configuration.Complete and in Recovery (done before leaving Recovery.RcvrCfg)
  assign deskew_clear_o = change && (st_d == ST_CFG_COMPLETE || st_d == ST_RCV_LOCK);
  assign state_o = st_q;

  always_comb begin
    wlog2_o = '0;
    for (int w = 0; w < 5; w++) if (32'(cfg_q == '0 ? 5'd0 : width_cfg) == (1 << w)) wlog2_o = 3'(w);
  end

`ifdef FORMAL
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);
`endif

`ifdef FORMAL
`define P6_LTSSM_ASSERTS
`elsif P6_CHECKS
`define P6_LTSSM_ASSERTS
`endif
`ifdef P6_LTSSM_ASSERTS
  // --- Assertions, proven by dv/formal/p6_ltssm.sby and checked in the block tests (P6_CHECKS):
  // safety only (§4.2.6, §4.2.7) ---
  logic chk_i2r_q;  // an Idle substate already went to Recovery.RcvrLock since the last L0 / Detect
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) chk_i2r_q <= 1'b0;
    else if (change && (st_d == ST_L0 || st_d == ST_DETECT_QUIET)) chk_i2r_q <= 1'b0;
    else if (change && st_d == ST_RCV_LOCK && (st_q == ST_CFG_IDLE || st_q == ST_RCV_IDLE)) chk_i2r_q <= 1'b1;
  end
  // helper invariant for the proof: the check register follows idle_to_rlock_transitioned
  always_comb if (rst_n && chk_i2r_q) assert (i2r_q == 8'hFF);

  always_comb begin
    // legal states
    if (rst_n) assert (st_q <= ST_HOT_RESET);
    // only the transitions of the substate machines (Figures 4-49 to 4-52); any timeout or failure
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
        ST_CFG_IDLE:       assert (st_d inside {ST_L0, ST_RCV_LOCK, ST_DETECT_QUIET});
        ST_L0:             assert (st_d == ST_RCV_LOCK);
        ST_RCV_LOCK:       assert (st_d inside {ST_RCV_CFG, ST_CFG_LW_START, ST_DETECT_QUIET});
        ST_RCV_CFG:        assert (st_d inside {ST_RCV_IDLE, ST_DETECT_QUIET});
        ST_RCV_IDLE:       assert (st_d inside {ST_L0, ST_HOT_RESET, ST_CFG_LW_START, ST_RCV_LOCK, ST_DETECT_QUIET});
        ST_HOT_RESET:      assert (st_d == ST_DETECT_QUIET);
        default:           assert (1'b0);
      endcase
    end
    // every timed wait ends: when the state's timer runs out, the state changes
    if (rst_n && tmo) assert (change);
    // an Idle substate is left to Recovery.RcvrLock at most once before L0 (idle_to_rlock at 2.5 GT/s)
    if (rst_n && change && st_d == ST_RCV_LOCK && (st_q == ST_CFG_IDLE || st_q == ST_RCV_IDLE)) assert (i2r_q != 8'hFF);
    if (rst_n) begin
      // Physical LinkUp: set in Configuration.Idle, kept through Recovery (and Configuration entered
      // from Recovery), 0 in Detect, Polling and Hot Reset (§4.2.7.3.6, §4.2.7.11)
      if (link_up_q) assert (!(st_q inside {ST_DETECT_QUIET, ST_DETECT_ACTIVE, ST_POLLING_ACTIVE,
                                            ST_POLLING_CONFIG, ST_HOT_RESET}));
      if (st_q inside {ST_CFG_IDLE, ST_L0, ST_RCV_LOCK, ST_RCV_CFG, ST_RCV_IDLE}) assert (link_up_q);
      // Hot Reset sends TS1 with the Hot Reset bit (§4.2.7.11)
      if (st_q == ST_HOT_RESET && pwr_ok_i) assert (tx_mode_o == TX_TS1 && ctrl_o[0]);
      // Detect: Electrical Idle and PowerDown P1 (§4.2.7.1; PIPE §8.7)
      if (st_q == ST_DETECT_QUIET || st_q == ST_DETECT_ACTIVE) assert (tx_mode_o == TX_EI && !want_p0_o);
      // a configured Link exists from Lanenum.Wait on, with logical lanes in range
      if (st_q inside {ST_CFG_LN_WAIT, ST_CFG_LN_ACCEPT, ST_CFG_COMPLETE, ST_CFG_IDLE, ST_L0, ST_RCV_LOCK, ST_RCV_CFG,
                       ST_RCV_IDLE, ST_HOT_RESET})
        assert (cfg_q != '0 && (cfg_q & ~active_q) == '0);
      // transmitted TS / flits only when PowerDown is P0
      if (tx_mode_o != TX_EI) assert (pwr_ok_i && want_p0_o);
      // a detection request is only made in Detect.Active
      if (det_req_o) assert (st_q == ST_DETECT_ACTIVE);
    end
  end
`endif
`undef P6_LTSSM_ASSERTS

endmodule
