// Link Training and Status State Machine at 2.5, 32 and 64 GT/s (§4.2.6, §4.2.7.1-4.2.7.5, §4.2.7.11).
// States: Detect.Quiet/Active, Polling.Active/Configuration, Configuration.Linkwidth.Start/Accept,
// Lanenum.Wait/Accept, Complete, Idle, L0, Recovery.RcvrLock/RcvrCfg/Speed/Equalization/Idle, Hot Reset, L1, L2.
// Downstream (IS_DSP = 1) or Upstream Port lanes. A path into a state that is not built yet
// (Polling.Compliance, Disabled, Loopback) goes to Detect.
//
// Received TS1/TS2 are counted per lane: cnt = number of consecutive, identical TS that match the
// condition of the current state (and lane); it restarts on every state change. Conditions that
// need "two/eight consecutive" TS compare cnt with 2 or 8.
//
// Recovery is entered from L0 when a TS1/TS2 arrives on a configured lane (§4.2.7.5), when directed
// (retrain_i: REPLAY_NUM rollover or Sequence Number Handshake timeout from the flit layer, Retrain
// Link; hot_reset_req_i on a Downstream Port), or when Electrical Idle is detected on all
// configured lanes for 128 µs (§4.2.7.5).
//
// L1 and L2 (§4.2.7.5, §4.2.7.7, §4.2.7.8): low_i asks for one of them in L0. An Upstream Port sends its EIOS at once
// (a Downstream Port after it received one), and the state changes when an EIOS was received too and all
// transmitters are idle. PowerDown is P1 there. L1 ends in Recovery by wake_i or an exit from Electrical Idle on any
// configured Lane, L2 in Detect by such an exit. An EIOS in L0 that nobody asked for leads to Recovery (no L0s).
//
// Speed change (SPEED_CHANGE = 1; §4.2.7.4.1, §4.2.7.4.3, §4.2.7.4.4): speed_req_i in L0 or eight TS1
// with speed_change = 1 set directed_speed_change (dsc_q); both sides exchange TS2 with speed_change = 1
// in Recovery.RcvrCfg; in Recovery.Speed the transmitters go idle, and once the receive lanes are idle too
// want_rate_o changes. If the new rate does not work, Recovery.Speed is entered again and goes back.
// Equalization: the LTSSM decides when Recovery.Equalization is entered (start_equalization_w_preset, or what an
// Upstream Port receives in Recovery.RcvrLock) and which TS2 carry presets; p6_eq runs the phases. It needs
// Equalization Bypass to Highest NRZ Rate (Table 4-25), because 8 and 16 GT/s are not built: 2.5 -> 32 -> 64 GT/s.
// Timers count 16 ns units (one PCLK at 2.5 GT/s, 8 at 32 GT/s, 16 at 64 GT/s).
module p6_ltssm
  import p6_mac_pkg::*;
#(
    parameter int unsigned NL            = 4,
    parameter bit          IS_DSP        = 1'b0,
    parameter logic [7:0]  LINK_NUM      = 8'd0,    // Link number a Downstream Port sends
    parameter bit          LANE_REVERSAL = 1'b1,    // optional lane reversal supported
    parameter bit          FLIT_MODE     = 1'b1,    // advertise Flit Mode
    parameter logic [4:0]  LINK_SPEEDS   = 5'h17,   // advertised Supported Link Speeds (up to 64 GT/s)
    parameter bit          SPEED_CHANGE  = 1'b1,    // 0: stay at 2.5 GT/s
    parameter logic [1:0]  EQ_CTRL       = 2'b10,   // advertised Enhanced Link Behavior Control (Table 4-25):
                                                   // 01b Equalization Bypass, 10b No Equalization Needed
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
    output logic [3:0]            want_rate_o,      // PIPE Rate code
    input  logic                  rate_ok_i,        // want_rate_o is in effect
    input  logic                  tx_idle_i,        // all transmitters are in Electrical Idle
    // receive lanes
    input  logic [NL-1:0]         rx_idle_i,
    input  logic [NL-1:0]         rx_eios_i,        // pulse: EIOS received
    input  logic [NL-1:0]         ei_raw_i,         // RxElecIdle (valid in P1 too, where rx_idle_i is always 1)
    input  logic [NL-1:0]         ts_valid_i,
    input  ts_t  [NL-1:0]         ts_i,
    input  logic                  deskew_ok_i,
    input  logic                  idle_flit_i,
    input  logic                  bad_flit_i,
    input  logic                  idle_word_i,
    input  logic                  frame_err_i,      // pulse: Framing Error on a configured lane (32, 64 GT/s)
    // directed by higher layers
    input  logic                  retrain_i,        // go to Recovery (level or pulse, taken in L0)
    input  logic                  speed_req_i,      // go to the highest common rate (level, taken in L0)
    input  logic                  hot_reset_req_i,  // Downstream Port: start / hold a Hot Reset
    input  logic [1:0]            low_i,            // {L2, L1}: both ends agreed to enter it (level)
    // L0p: Lanes that carry the received Data Stream; an EIOS on the others, or one that was agreed, is not for L1
    input  logic [NL-1:0]         rx_act_i,
    input  logic [NL-1:0]         eios_ign_i,
    output logic                  l0p_cap_o,        // both ends have the L0p Capability (§4.2.7.3.5)
    input  logic                  wake_i,           // L1: go back to L0 (level)
    // 32.0 GT/s Control Register: Equalization Bypass / No Equalization Needed Disable (§7.7.6.3)
    input  logic                  ext_synch_i,      // Extended Synch: at least 1024 TS1 in Recovery.RcvrLock
    input  logic                  byp_dis_i,
    input  logic                  noeq_dis_i,
    output logic [1:0]            retimer_o,        // {Two Retimers, Retimer} Presence Detected (§4.2.7.3.5)
    output logic [1:0]            enh_o,            // Enhanced Link Behavior Control last received (Table 4-25)
    // equalization (p6_eq)
    input  logic                  eq_done_i,        // Recovery.Equalization is over
    input  logic                  eq_fail_i,        // ... by a timeout
    input  logic                  eq_mismatch_i,    // the partner's setting is not the one agreed
    output logic                  tb_o,             // 16 ns time base
    output logic                  eq_next_o,        // equalization follows the speed change
    output logic                  eq_take_o,        // pulse: speed change with equalization agreed ...
    output logic                  eq_take64_o,      // ... to 64 GT/s
    output logic [NL-1:0]         eq_take_v_o,      // Lanes that received eight EQ TS2
    output logic [NL-1:0][3:0]    eq_take_pre_o,    // ... with this Transmitter Preset
    output logic [NL-1:0]         eq_take_prec_o,   // ... and this Transmitter Precode Request
    output logic                  eq_ts2_o,         // the TS2 sent are EQ TS2
    output logic                  eq_req_o,         // the TS2 sent have Request Equalization = 1
    output logic                  eq_block_o,       // Downstream Port: equalization to do, no DLLP (§4.2.4)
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
    output logic                  ts_nums_o,        // Configuration, Hot Reset: 1b/1b TS carry the numbers
    output logic                  eieos_req_o,      // pulse: an EIEOSQ goes before the next TS (§4.2.5.3)
    output logic                  eieos4_o,         // 64 GT/s: an EIEOSQ is four EIEOS (§4.2.5.3)
    output logic                  ts_cnt_clr_o,     // pulse: restart the count of 32 TS (§4.2.5.3)
    output logic                  recover_o,        // pulse: Recovery.RcvrLock is entered
    output logic                  shift_ok_o,       // Recovery.RcvrLock, .Equalization: Block alignment may move
    // configured Link
    output logic [NL-1:0]         cfg_mask_o,
    output logic [NL-1:0][3:0]    logical_o,
    output logic [2:0]            wlog2_o,
    output logic                  flit_mode_o,
    output logic                  link_up_o,
    output logic [7:0]            link_num_o,
    output logic                  noeq_o,           // No Equalization Needed was negotiated (§4.2.7.3.6)
    output logic                  byp_o,            // Equalization Bypass to Highest NRZ Rate was negotiated
    // lanes and status
    output logic                  pol_en_o,
    output logic                  pol_clr_o,
    output logic                  deskew_clear_o,
    output ltssm_t                state_o,
    output logic                  hot_reset_o,    // in Hot Reset (LinkUp = 0)
    output logic                  idle_hs_o,      // pulse: entering Configuration.Idle or Recovery.Idle
    output logic                  to_detect_o     // pulse: a timeout or failure sent the LTSSM to Detect
);

  // ---- timeouts in 16 ns units (1 ms = 62500)
  localparam int unsigned T_QUIET  = FAST_SIM ? 125 : 750_000;     // 12 ms
  localparam int unsigned T_RETRY  = FAST_SIM ? 125 : 750_000;     // 12 ms
  localparam int unsigned T_PA     = FAST_SIM ? 12_500 : 1_500_000;  // 24 ms
  localparam int unsigned T_PC     = FAST_SIM ? 25_000 : 3_000_000;  // 48 ms
  localparam int unsigned T_LWS    = FAST_SIM ? 12_500 : 1_500_000;  // 24 ms
  localparam int unsigned T_2MS    = FAST_SIM ? 2_500 : 125_000;     // 2 ms
  localparam int unsigned T_RLOCK  = FAST_SIM ? 12_500 : 1_500_000;  // 24 ms, Recovery.RcvrLock
  localparam int unsigned T_RCFG   = FAST_SIM ? 25_000 : 3_000_000;  // 48 ms, Recovery.RcvrCfg
  localparam int unsigned T_EI     = FAST_SIM ? 1_000 : 8_000;       // 128 µs of Electrical Idle in L0
  localparam int unsigned T_4MS    = FAST_SIM ? 5_000 : 250_000;     // 4 ms, idle inferred in RcvrCfg
  localparam int unsigned T_SPEED  = FAST_SIM ? 25_000 : 3_000_000;  // 48 ms, Recovery.Speed
  localparam int unsigned T_EQ8    = FAST_SIM ? 1_250 : 62_500;      // 1 ms after eight EQ TS2 on one lane
  localparam int unsigned T_SP_OK  = 52;    // >= 800 ns idle after a successful negotiation (§4.2.7.4.3)
  localparam int unsigned T_SP_BAD = 380;   // >= 6 µs idle after an unsuccessful one
  localparam int unsigned T_L1_MIN = 4;     // 64 ns: TTX-IDLE-MIN (20 ns) and 40 ns in L1.Idle (§4.2.7.7)
  localparam int unsigned T_L1_ARM = 64;    // 1 µs: a Lane that is still not idle counts as an exit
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
  // Speed change (variables of §4.2.7.4)
  logic [3:0] rate_q;            // the rate asked for (want_rate_o)
  logic [3:0] entry_rate_q;      // the rate at which Recovery was entered
  logic [4:0] adv_q;             // Supported Link Speeds advertised in this pass through Recovery
  logic [4:0] partner_q;         // ... and the partner's last recorded ones
  logic dsc_q;                   // directed_speed_change
  logic csr_q;                   // changed_speed_recovery
  logic noeq_q;                  // No Equalization Needed negotiated: equalization_done_* are 1b
  // what we advertise: 10b No Equalization Needed includes 01b Equalization Bypass (Table 4-25)
  logic [1:0] eq_ctrl, enh_q;
  assign eq_ctrl = byp_dis_i ? 2'b00 : (EQ_CTRL == 2'b10 && noeq_dis_i) ? 2'b01 : EQ_CTRL;
  logic byp_q;                   // Equalization Bypass negotiated: 8 and 16 GT/s count as done
  logic eq32_q, eq64_q;          // equalization_done_32GT_data_rate, equalization_done_64GT_data_rate
  logic start_eq_q;              // start_equalization_w_preset
  logic from_sp_q, after_eq_q;   // Recovery.RcvrLock was entered from Recovery.Speed / .Equalization
  logic req_eq_q;                // Request Equalization in our TS2
  logic [1:0] psup_q;            // the partner advertised {64, 32} GT/s since Detect
  logic [NL-1:0] rx_idle_q;
  logic [16:0] eq8_t_q;          // Recovery.RcvrCfg: time since eight EQ TS2 on a Lane
  logic eieos4_q;
  logic succ_q;                  // successful_speed_negotiation
  logic rx_5g_q;                 // Recovery.RcvrLock: the last TS with our numbers advertised 5 GT/s or more
  logic sp_wait_q;               // Recovery.Speed: the receive lanes are idle, the rate may change
  logic [8:0] sp_t_q;            // Recovery.Speed: idle time at the new rate
  logic eios_q;                  // an EIOS was received on a configured lane in this state
  logic arm_q;                   // L1, L2: all configured Lanes were idle, an exit can be seen
  logic txi_q;                   // the transmitters were idle at the last clock
  logic low_exit, low_done;
  logic rc_tmo_q;                // Recovery.Idle was entered by the timeout of Recovery.RcvrCfg
  logic [17:0] noev_q;           // time without the event of Table 4-39
  logic [NL-1:0] sc_seen_q;      // Recovery.RcvrCfg: a TS2 with speed_change = 1 was received
  logic [NL-1:0][7:0] sc_tx_q;   // ... and TS2 with speed_change = 1 sent since
  logic [3:0] pre_q;
  logic tb;                      // 16 ns time base
  assign tb = rate_q == RATE_2G5 || (rate_q == RATE_32G ? &pre_q[2:0] : &pre_q);
  logic [13:0] ei_q;             // L0: 16 ns units with Electrical Idle on all configured lanes

  // ---- counting received TS (per lane)
  // "identical" TS: same type, Link and Lane numbers, data rate identifier, Hot Reset bit and Enhanced Link
  // Behavior Control (the other bits of symbol 5 are not compared). TS1: the EC field; TS2: the EQ information
  /* verilator lint_off UNUSEDSIGNAL */
  function automatic logic same_ts(input ts_t a, input ts_t b);
    same_ts = a.ts2 == b.ts2 && a.link_pad == b.link_pad && a.link == b.link && a.lane_pad == b.lane_pad &&
              a.lane == b.lane && a.rate_id == b.rate_id && a.ctrl[0] == b.ctrl[0] &&
              a.ctrl[7:6] == b.ctrl[7:6] && a.ts0 == b.ts0 && a.eq.ec == b.eq.ec &&
              (!a.ts2 || (a.eq_ts == b.eq_ts && a.req == b.req && a.eq.preset == b.eq.preset &&
                          a.eq.precode == b.eq.precode));
  endfunction
  /* verilator lint_on UNUSEDSIGNAL */

  // Configuration.Complete at 2.5 GT/s: the eight TS2 must also have identical Retimer Present bits (symbol 5 bits 5:4)
  logic [NL-1:0] same_rt;
  logic [1:0] rt_seen;
  always_comb begin
    rt_seen = '0;
    for (int l = 0; l < int'(NL); l++) begin
      same_rt[l] = st_q != ST_CFG_COMPLETE || rate_q != RATE_2G5 || ts_i[l].ctrl[5:4] == last_q[l].ctrl[5:4];
      if (cfg_q[l]) rt_seen |= last_q[l].ctrl[5:4];
    end
  end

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
        // another Lane number than at the entry; or, on a Downstream Port, the numbers that it transmits (§4.2.7.3.4.1)
        match[l] = (!IS_DSP && t.ts2) || (!t.ts2 && !t.link_pad && {t.lane_pad, t.lane} != entry_lane_q[l]) ||
                   (IS_DSP && !t.ts2 && !t.link_pad && t.link == link_q && !t.lane_pad && t.lane == 8'(txl_q[l]));
        ST_CFG_LN_ACCEPT:
        match[l] = IS_DSP ? (!t.ts2 && !t.link_pad && t.link == link_q && !t.lane_pad)
                          : (t.ts2 && !t.link_pad && t.link == link_q && !t.lane_pad && t.lane == 8'(txl_q[l]));
        ST_CFG_COMPLETE:
        match[l] = t.ts2 && !t.link_pad && t.link == link_q && !t.lane_pad && t.lane == 8'(logical_q[l]);
        // §4.2.7.4.1: TS1 or TS2, our numbers (speed_change is compared after the eight, see rl_ok)
        ST_RCV_LOCK: match[l] = own;
        // §4.2.7.4.4: TS2, our numbers (identical rate IDs with speed_change: same_ts)
        ST_RCV_CFG: match[l] = t.ts2 && own;
        // §4.2.7.4.5: TS1 with the Hot Reset bit (Non-Flit Mode) or with Lane number PAD
        ST_RCV_IDLE: match[l] = !t.ts2 && !t.ts0 && ((own && t.ctrl[0]) || t.lane_pad);
        // §4.2.7.11: TS1 with the Hot Reset bit and the configured Link and Lane numbers
        ST_HOT_RESET: match[l] = !t.ts2 && !t.ts0 && own && t.ctrl[0];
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
      ST_RCV_SPEED:      tmo = 32'(timer_q) >= T_SPEED;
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
        // our own numbers count only when they come on all Lanes
        for (int l = 0; l < int'(NL); l++)
          if (c2[l] && cfg_q[l] && (!IS_DSP || {last_q[l].lane_pad, last_q[l].lane} != entry_lane_q[l]))
            settled_cond_any = 1'b1;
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
  logic hr_arrive, rx_ts_cfg, ei_all, idle_done, hr_go, rx_two_ts1, rx_noeq, rx_byp;
  always_comb begin
    rx_two_ts1 = 1'b0;
    rx_noeq = 1'b1;
    rx_byp = 1'b1;
    for (int l = 0; l < int'(NL); l++) begin
      if (cfg_q[l] && c2[l] && !last_q[l].ts2) rx_two_ts1 = 1'b1;
      if (cfg_q[l] && last_q[l].ctrl[7:6] != 2'b10) rx_noeq = 1'b0;
      if (cfg_q[l] && !(last_q[l].ctrl[7:6] inside {2'b01, 2'b10})) rx_byp = 1'b0;
    end
    cfg_c2 = c2 & cfg_q;
    cfg_c8 = c8 & cfg_q;
    for (int l = 0; l < int'(NL); l++) lpad_last[l] = last_q[l].lane_pad;
    // a TS1 with the Hot Reset bit that makes two in a row on a configured lane (Hot Reset timer)
    hr_arrive = 1'b0;
    for (int l = 0; l < int'(NL); l++) if (ts_valid_i[l] && match[l] && cfg_q[l] && cnt_q[l] != 0) hr_arrive = 1'b1;
    rx_ts_cfg = |(ts_valid_i & cfg_q & (st_q == ST_L0 ? rx_act_i : '1));
    ei_all = (rx_idle_i & cfg_q) == cfg_q;
    // L0 condition of Configuration.Idle and Recovery.Idle (§4.2.7.3.6, §4.2.7.4.5, 8b/10b)
    // At least 4 IDLE Flits sent, 8 with 1b/1b. Not after a timeout of Recovery.RcvrCfg.
    idle_done = !rc_tmo_q &&
                (flit_en_q ? (idle_rx_q >= 4'd2 && idle_tx_q >= (rate_q == RATE_64G ? 5'd8 : 5'd4))
                           : (idle_rx_q >= 4'd1 && idle_tx_q >= 5'd2));
    // Recovery.Idle → Hot Reset (§4.2.7.4.5): directed (Downstream Port), or the Hot Reset bit in
    // the eight TS2 of Recovery.RcvrCfg (Upstream Port, Flit Mode), or two consecutive TS1 with the
    // Hot Reset bit (Upstream Port, Non-Flit Mode)
    hr_go = 1'b0;
    if (IS_DSP) hr_go = hot_reset_req_i;
    else if (flit_en_q) hr_go = hr_dir_q;
    else for (int l = 0; l < int'(NL); l++) if (cfg_c2[l] && last_q[l].ctrl[0] && !last_q[l].lane_pad) hr_go = 1'b1;
  end

  // Speed change conditions
  // Recovery.RcvrCfg: eight TS2 "are received" (§4.2.7.4.4): once seen in the state it stays true, with the Hot
  // Reset bit of these TS2. A Downstream Port on its way to Hot Reset sends TS1 right after them
  logic rc_ok_q, rc_hr_q, rc_ok, rc_hr;
  logic [NL-1:0] l_sc, l_5g;     // last TS: speed_change; 5 GT/s or more advertised
  logic rl_ok, rl_sc8, rl_sc_tmo, rc_idle_ok, rc_speed, ei_seen, can_speed;
  logic [4:0] adv_next, p_speeds, l0_speeds;
  logic [3:0] common, l0_common, new_rate, p_common;
  logic eq32_d, eq64_d;          // equalization at this rate is done or not needed
  logic rl_eq, rc_eq8, rc_eq8_all, start_eq_d;
  logic [17:0] noev_lim;
  always_comb begin
    for (int l = 0; l < int'(NL); l++) begin
      l_sc[l] = last_q[l].rate_id[7];
      l_5g[l] = last_q[l].rate_id[2];
    end
    // Recovery.RcvrLock (§4.2.7.4.1)
    eq32_d    = eq32_q || noeq_q;
    eq64_d    = eq64_q || noeq_q;
    rl_ok     = (cfg_c8 & ~(l_sc ^ {NL{dsc_q}})) == cfg_q;
    // an Upstream Port follows its partner into Recovery.Equalization: eight TS0 after a speed change, or
    // eight TS1 with EC other than 00b and speed_change = 0
    rl_eq     = SPEED_CHANGE && !IS_DSP && rate_q != RATE_2G5 && cfg_c8 == cfg_q;
    for (int l = 0; l < int'(NL); l++) begin
      if (cfg_q[l] && (last_q[l].ts0 || last_q[l].eq.ec != 2'b00)) rl_ok = 1'b0;
      if (cfg_q[l] && !(last_q[l].ts0 ? from_sp_q : (!last_q[l].ts2 && last_q[l].eq.ec != 2'b00 && !l_sc[l])))
        rl_eq = 1'b0;
    end
    rl_sc8    = 1'b0;            // eight TS1 with speed_change = 1 on any configured lane
    for (int l = 0; l < int'(NL); l++)
      if (cfg_c8[l] && l_sc[l] && !last_q[l].ts2 && !last_q[l].ts0) rl_sc8 = SPEED_CHANGE;
    rl_sc_tmo = SPEED_CHANGE && |(cfg_c8 & l_sc & (l_5g | {NL{rate_q != RATE_2G5}}));
    // Recovery.RcvrCfg (§4.2.7.4.4)
    rc_idle_ok = (cfg_c8 & (~l_sc | (~l_5g & {NL{rate_q == RATE_2G5}}))) == cfg_q;
    rc_ok = rc_idle_ok || rc_ok_q;
    rc_hr = rc_hr_q;
    if (rc_idle_ok) for (int l = 0; l < int'(NL); l++) if (cfg_q[l] && last_q[l].ctrl[0]) rc_hr = 1'b1;
    // eight standard TS2 on any configured lane, or eight EQ TS2 on all of them, or on one for 1 ms; and
    // 32 (128) TS2 sent since the first TS2 on that lane
    rc_speed = 1'b0;
    rc_eq8 = 1'b0;
    rc_eq8_all = 1'b1;
    for (int l = 0; l < int'(NL); l++) begin
      if (cfg_c8[l] && l_sc[l] && last_q[l].eq_ts) rc_eq8 = 1'b1;
      else if (cfg_q[l]) rc_eq8_all = 1'b0;
    end
    for (int l = 0; l < int'(NL); l++)
      if (cfg_c8[l] && l_sc[l] && (l_5g[l] || rate_q != RATE_2G5) && dsc_q &&
          sc_tx_q[l] >= (rate_q == RATE_2G5 ? 8'd32 : 8'd128) &&
          (!last_q[l].eq_ts || rc_eq8_all || 32'(eq8_t_q) >= T_EQ8)) rc_speed = SPEED_CHANGE;
    // Electrical Idle: EIOS, detected, or inferred (Table 4-39; 1 UI = 400 ps, or 31.25 ps at 32 / 64 GT/s)
    if (st_q == ST_RCV_SPEED) begin
      if (succ_q) noev_lim = rate_q == RATE_2G5 ? 18'd32 : 18'd10;    // 1280 / 4680 UI without a TS
      else noev_lim = rate_q == RATE_2G5 ? 18'd50 : 18'd32;           // 2000 / 16000 UI without an idle exit
    end else noev_lim = rate_q == RATE_2G5 ? 18'd32 : 18'(T_4MS);
    ei_seen = |(rx_idle_i & cfg_q) || eios_q || noev_q >= noev_lim;
    // Rates advertised in Recovery. A Downstream Port does not advertise more than the rate that needs
    // equalization, and 64 GT/s equalization starts from 32 GT/s (§4.2.4, Table 4-22).
    adv_next = LINK_SPEEDS;
    if (SPEED_CHANGE && IS_DSP && LINK_SPEEDS == 5'h17 &&
        !(eq64_d || (eq32_d && rate_q != RATE_2G5)))
      adv_next = 5'h1F;
    // the partner's rates in the eight TS that end the state (on any configured lane)
    p_speeds = partner_q;
    for (int l = NL - 1; l >= 0; l--)
      if (cfg_c8[l] && (!rc_speed || l_sc[l])) p_speeds = last_q[l].rate_id[5:1];
    common = top_rate(adv_q, flit_en_q) < top_rate(partner_q, flit_en_q) ? top_rate(adv_q, flit_en_q)
                                                                         : top_rate(partner_q, flit_en_q);
    // the rate agreed in this Recovery.RcvrCfg, and if equalization is done there (§4.2.7.4.4)
    p_common = top_rate(adv_q, flit_en_q) < top_rate(p_speeds, flit_en_q) ? top_rate(adv_q, flit_en_q)
                                                                          : top_rate(p_speeds, flit_en_q);
    start_eq_d = 1'b0;
    if (byp_q && ((rate_q == RATE_2G5 && p_common == RATE_32G) || (rate_q == RATE_32G && p_common == RATE_64G)))
      start_eq_d = IS_DSP ? !(p_common == RATE_64G ? eq64_d : eq32_d) : rc_eq8;
    // §4.2.7.4.3: the highest common rate, or the rate at which Recovery was entered, or 2.5 GT/s
    // (32 GT/s from 1b/1b, §4.2.7.4.1)
    if (succ_q) new_rate = common;
    else if (csr_q) new_rate = entry_rate_q;
    else new_rate = rate_q == RATE_64G ? RATE_32G : RATE_2G5;
    // L0: a speed change is started only in Flit Mode and if it leads to another rate
    // (a partner that has to equalize advertises 64 GT/s again once 32 GT/s is reached)
    l0_speeds = (rate_q == RATE_32G && psup_q[1] && !eq64_d) ? 5'h17 : partner_q;
    l0_common = top_rate(adv_next, 1'b1) < top_rate(l0_speeds, 1'b1) ? top_rate(adv_next, 1'b1)
                                                                    : top_rate(l0_speeds, 1'b1);
    can_speed = SPEED_CHANGE && speed_req_i && flit_en_q && l0_common != RATE_2G5 && l0_common != rate_q;
  end

  // L1, L2
  assign low_done = low_i != '0 && eios_q && txi_q;
  assign low_exit = 32'(timer_q) >= T_L1_MIN && |(~ei_raw_i & cfg_q) && (arm_q || 32'(timer_q) >= T_L1_ARM);

  // deskew comes before the end of Configuration.Complete and Recovery.RcvrCfg with 8b/10b only (§4.2.7.4.4)
  logic deskew_done;
  assign deskew_done = deskew_ok_i || rate_q != RATE_2G5;

  logic go_detect, go_rlock;
  always_comb begin
    st_d = st_q;
    go_detect = 1'b0;
    go_rlock = 1'b0;
    case (st_q)
      ST_DETECT_QUIET:
      if (phy_ready_i && pwr_ok_i && rate_ok_i && (32'(timer_q) >= T_QUIET || any_rx)) st_d = ST_DETECT_ACTIVE;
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
        if ((c8 & cfg_q) == cfg_q && ts_tx_rx2_q >= 11'd16 && deskew_done) st_d = ST_CFG_IDLE;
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
      ST_L0:
      // or a Framing Error (§4.2.2.3.4, §4.2.3.2)
      if (rx_ts_cfg || retrain_i || can_speed || frame_err_i || (IS_DSP && hot_reset_req_i) ||
          32'(ei_q) >= T_EI || (eios_q && low_i == '0))
        go_rlock = 1'b1;
      else if (low_done) st_d = low_i[1] ? ST_L2 : ST_L1;
      ST_L1: if (pwr_ok_i && (low_exit || (wake_i && 32'(timer_q) >= T_L1_MIN))) go_rlock = 1'b1;
      ST_L2: if (pwr_ok_i && low_exit) go_detect = 1'b1;
      ST_RCV_LOCK: begin
        // §4.2.7.4.1: eight consecutive TS1/TS2 on all configured lanes with our Link / Lane numbers
        if (start_eq_q || rl_eq) st_d = ST_RCV_EQ;
        else if (rl_ok && (!ext_synch_i || 32'(ts_tx_q) >= TS1_POLL)) st_d = ST_RCV_CFG;
        else if (tmo) begin
          // 24 ms: go on with a speed change seen on some lanes; or give this rate up; or Configuration
          // if a configured lane received a TS with our numbers and no speed change is wanted (or
          // possible); else Detect
          if (rl_sc_tmo) st_d = ST_RCV_CFG;
          else if (rate_q != RATE_2G5 || csr_q) st_d = ST_RCV_SPEED;
          else if (rx_own_q && ((!dsc_q && !rx_sc_q) || !rx_5g_q)) st_d = ST_CFG_LW_START;
          else go_detect = 1'b1;
        end
      end
      ST_RCV_CFG: begin
        // §4.2.7.4.4: eight consecutive TS2 on all configured lanes, 16 TS2 sent after one received,
        // lane-to-lane deskew done (8b/10b)
        if (rc_speed) st_d = ST_RCV_SPEED;
        else if (rc_ok && ts_tx_rx2_q >= 11'd16 && deskew_done) st_d = ST_RCV_IDLE;
        // the partner gave this rate up: Electrical Idle and no TS2 received here
        else if ((rate_q != RATE_2G5 || csr_q) && ei_seen && !rx_ts2_q) st_d = ST_RCV_SPEED;
        else if (tmo) begin  // 48 ms
          if (rate_q != RATE_2G5 && i2r_q != 8'hFF) st_d = ST_RCV_IDLE;
          else go_detect = 1'b1;
        end
      end
      // §4.2.7.4.2: the phases run in p6_eq; each one ends or times out there
      ST_RCV_EQ:
      if (eq_done_i) go_rlock = 1'b1;
      else if (eq_fail_i) st_d = ST_RCV_SPEED;
      ST_RCV_SPEED: begin
        // §4.2.7.4.3: idle for 800 ns / 6 µs after the receive lanes went idle (and the rate changed)
        if (sp_wait_q && rate_ok_i && 32'(sp_t_q) >= (succ_q ? T_SP_OK : T_SP_BAD)) st_d = ST_RCV_LOCK;
        else if (tmo) go_detect = 1'b1;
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
      rate_q        <= RATE_2G5;
      entry_rate_q  <= RATE_2G5;
      adv_q         <= LINK_SPEEDS;
      partner_q     <= '0;
      dsc_q         <= 1'b0;
      csr_q         <= 1'b0;
      noeq_q        <= 1'b0;
      byp_q         <= 1'b0;
      eq32_q        <= 1'b0;
      eq64_q        <= 1'b0;
      start_eq_q    <= 1'b0;
      from_sp_q     <= 1'b0;
      after_eq_q    <= 1'b0;
      req_eq_q      <= 1'b0;
      psup_q        <= '0;
      eq8_t_q       <= '0;
      rx_idle_q     <= '1;
      eieos4_q      <= 1'b0;
      succ_q        <= 1'b0;
      rx_5g_q       <= 1'b0;
      sp_wait_q     <= 1'b0;
      sp_t_q        <= '0;
      eios_q        <= 1'b0;
      arm_q         <= 1'b0;
      txi_q         <= 1'b0;
      rc_tmo_q      <= 1'b0;
      noev_q        <= '0;
      sc_seen_q     <= '0;
      sc_tx_q       <= '0;
      pre_q         <= '0;
      rc_ok_q       <= 1'b0;
      rc_hr_q       <= 1'b0;
      to_detect_o   <= 1'b0;
    end else begin
      to_detect_o <= go_detect;
      // --- timers. Hot Reset: two TS1 with the Hot Reset bit restart the 2 ms timer (§4.2.7.11)
      if (change || (st_q == ST_HOT_RESET && hr_arrive)) timer_q <= '0;
      else if (tb && timer_q != '1) timer_q <= timer_q + 22'd1;
      settle_q <= (change || !settled_cond_any) ? '0 : (settle_q == '1 ? settle_q : settle_q + 8'd1);
      ei_q     <= (change || st_q != ST_L0 || !ei_all) ? '0 : ((ei_q == '1 || !tb) ? ei_q : ei_q + 14'd1);
      pre_q    <= pre_q + 4'd1;
      if (change || st_q != ST_RCV_CFG) begin
        rc_ok_q <= 1'b0;
        rc_hr_q <= 1'b0;
      end else if (rc_idle_ok) begin
        rc_ok_q <= 1'b1;
        rc_hr_q <= rc_hr;
      end
      // --- speed change
      rx_idle_q <= rx_idle_i;
      txi_q     <= tx_idle_i;
      if (change || !rc_eq8) eq8_t_q <= '0;
      else if (tb && eq8_t_q != '1) eq8_t_q <= eq8_t_q + 17'd1;
      // at 2.5 GT/s only for L0: Recovery.Speed waits for Electrical Idle itself there
      if (|(rx_eios_i & cfg_q & ~(st_q == ST_L0 ? eios_ign_i : '0)) && (rate_q != RATE_2G5 || st_q == ST_L0))
        eios_q <= 1'b1;
      if (st_q inside {ST_L1, ST_L2} && (ei_raw_i & cfg_q) == cfg_q) arm_q <= 1'b1;
      // §4.2.7.4.3, Table 4-39: no TS, or after a failed negotiation no exit from Electrical Idle. The
      // level of rx_idle_i does not count: above 2.5 GT/s a PHY need not detect idle. A TS does: the partner is
      // still sending (its phase timeouts are longer)
      if (rx_ts_cfg || (st_q == ST_RCV_SPEED && !succ_q && |(rx_idle_q & ~rx_idle_i & cfg_q))) noev_q <= '0;
      else if (tb && noev_q != '1) noev_q <= noev_q + 18'd1;
      if (st_q == ST_RCV_LOCK && rl_sc8) dsc_q <= 1'b1;
      // §4.2.5.3: until all Lanes left Electrical Idle, or two consecutive TS1 on any Lane
      if ((rx_idle_i & cfg_q) == '0 || rx_two_ts1) eieos4_q <= 1'b0;
      if (st_q == ST_RCV_CFG) begin
        for (int l = 0; l < int'(NL); l++) begin
          if (ts_valid_i[l] && match[l] && ts_i[l].rate_id[7]) sc_seen_q[l] <= 1'b1;
          if (ts_sent_i && dsc_q && sc_seen_q[l] && !sc_tx_q[l][7]) sc_tx_q[l] <= sc_tx_q[l] + 8'd1;
        end
      end
      if (st_q == ST_RCV_SPEED) begin
        if (!sp_wait_q && tx_idle_i && ei_seen) begin
          sp_wait_q <= 1'b1;
          rate_q    <= new_rate;
          csr_q     <= succ_q;   // set by a negotiated change, cleared by the way back
        end
        if (sp_wait_q && rate_ok_i && tb && sp_t_q != '1) sp_t_q <= sp_t_q + 9'd1;
      end
      // --- Recovery.RcvrLock: a TS with our numbers on a configured lane (for the 24 ms timeout)
      if (st_q == ST_RCV_LOCK) begin
        for (int l = 0; l < int'(NL); l++) begin
          if (ts_valid_i[l] && cfg_q[l] && own_v[l]) begin
            rx_own_q <= 1'b1;
            rx_sc_q  <= ts_i[l].rate_id[7];
            rx_5g_q  <= ts_i[l].rate_id[2];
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
            if (cnt_q[l] == 0 || !same_ts(ts_i[l], last_q[l]) || !same_rt[l]) cnt_q[l] <= 4'd1;
            else if (cnt_q[l] != 4'hF) cnt_q[l] <= cnt_q[l] + 4'd1;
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
        rx_5g_q       <= 1'b0;
        sp_wait_q     <= 1'b0;
        sp_t_q        <= '0;
        eios_q        <= 1'b0;
        arm_q         <= 1'b0;
        rc_tmo_q      <= 1'b0;
        noev_q        <= '0;
        sc_seen_q     <= '0;
        sc_tx_q       <= '0;
        // the partner's rates (§4.2.7.3.5, §4.2.7.4.4)
        if ((st_q == ST_CFG_COMPLETE && st_d == ST_CFG_IDLE) || (st_q == ST_RCV_CFG && (rc_speed || rc_idle_ok)))
        begin
          partner_q <= p_speeds;
          psup_q    <= psup_q | {top_rate(p_speeds, 1'b1) == RATE_64G, top_rate(p_speeds, 1'b1) != RATE_2G5};
        end
        if (st_d != ST_RCV_EQ) eieos4_q <= st_q inside {ST_RCV_SPEED, ST_L1} && st_d == ST_RCV_LOCK &&
                                              rate_q == RATE_64G;
        // §4.2.7.3.6, LinkUp = 0b: both sides advertised No Equalization Needed and 32 GT/s or more
        // both: equalization_done_* = 1b. Else both at least Equalization Bypass: 8 and 16 GT/s are done
        if (st_q == ST_CFG_COMPLETE && st_d == ST_CFG_IDLE && !link_up_q && p_speeds inside {5'h17, 5'h1F}) begin
          noeq_q <= SPEED_CHANGE && eq_ctrl == 2'b10 && rx_noeq;
          byp_q  <= SPEED_CHANGE && eq_ctrl inside {2'b01, 2'b10} && rx_byp && !(eq_ctrl == 2'b10 && rx_noeq);
        end
        case (st_d)
          ST_DETECT_QUIET: begin
            active_q    <= '0;
            cfg_q       <= '0;
            link_up_q   <= 1'b0;
            flit_en_q   <= 1'b0;
            det_tried_q <= 1'b0;
            det_retry_q <= 1'b0;
            i2r_q       <= '0;
            rate_q      <= RATE_2G5;
            adv_q       <= LINK_SPEEDS;
            partner_q   <= '0;
            dsc_q       <= 1'b0;
            csr_q       <= 1'b0;
            noeq_q      <= 1'b0;
            byp_q       <= 1'b0;
            eq32_q      <= 1'b0;
            eq64_q      <= 1'b0;
            start_eq_q  <= 1'b0;
            after_eq_q  <= 1'b0;
            psup_q      <= '0;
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
              dsc_q    <= 1'b0;
              csr_q    <= 1'b0;
            end
          end
          ST_L0: i2r_q <= '0;  // §4.2.7.3.6, §4.2.7.4.5
          ST_RCV_LOCK: begin
            // §4.2.7.3.6 / §4.2.7.4.5: a 2 ms timeout in an Idle substate sets FFh at 2.5 GT/s, adds 1 above
            if (st_q == ST_CFG_IDLE || st_q == ST_RCV_IDLE) i2r_q <= rate_q == RATE_2G5 ? 8'hFF : i2r_q + 8'd1;
            succ_q <= 1'b0;
            from_sp_q  <= st_q == ST_RCV_SPEED;
            after_eq_q <= st_q == ST_RCV_EQ;
            if (st_q != ST_RCV_SPEED && st_q != ST_RCV_EQ) begin  // a new pass through Recovery
              entry_rate_q <= rate_q;
              adv_q        <= adv_next;
            end
            if (st_q == ST_L0) dsc_q <= can_speed;
          end
          ST_RCV_SPEED: begin
            succ_q     <= st_q == ST_RCV_CFG && rc_speed;
            dsc_q      <= 1'b0;
            start_eq_q <= st_q == ST_RCV_CFG && rc_speed && start_eq_d;
          end
          ST_RCV_CFG: begin
            start_eq_q <= 1'b0;
            // §4.2.4: an Upstream Port that finds another setting than the one agreed asks for equalization
            req_eq_q   <= !IS_DSP && after_eq_q && eq_mismatch_i;
          end
          ST_RCV_EQ: begin
            start_eq_q <= 1'b0;
            dsc_q      <= 1'b0;
            if (rate_q == RATE_64G) eq64_q <= 1'b1;
            else eq32_q <= 1'b1;
          end
          ST_RCV_IDLE: begin
            dsc_q    <= 1'b0;
            csr_q    <= 1'b0;
            rc_tmo_q <= !(rc_ok && ts_tx_rx2_q >= 11'd16 && deskew_done);
            // §4.2.7.4.4: Upstream Port in Flit Mode, Hot Reset bit in the eight TS2 on any lane
            if (!IS_DSP && flit_en_q && rc_hr) hr_dir_q <= 1'b1;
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
  assign want_p0_o = !(st_q inside {ST_DETECT_QUIET, ST_DETECT_ACTIVE, ST_L1, ST_L2});

  // On the way through Recovery.Idle to Hot Reset no Data Stream is started (§4.2.7.4.4, implementation note)
  ltssm_t st_tx;
  assign st_tx = (st_q == ST_RCV_IDLE && hr_go) ? ST_HOT_RESET : st_q;

  always_comb begin
    tx_mode_o = TX_EI;
    tx_on_o = active_q;
    tx_link_pad_o = '1;
    tx_link_o = '0;
    tx_lane_pad_o = '1;
    tx_lane_o = '0;
    case (st_tx)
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
        // to L1 or L2: EIOS at the end of the Data Stream, then Electrical Idle
        if (st_q == ST_L0 && low_i != '0 && (!IS_DSP || eios_q)) tx_mode_o = TX_EI;
        tx_on_o = cfg_q;
        // for the TS of L0p
        tx_link_pad_o = '0;
        tx_link_o = link_q;
        for (int l = 0; l < int'(NL); l++) begin
          tx_lane_pad_o[l] = 1'b0;
          tx_lane_o[l] = 8'(logical_q[l]);
        end
      end
      // Recovery.RcvrLock: TS1, Recovery.RcvrCfg: TS2, Hot Reset: TS1; all with the Link and Lane
      // numbers set in Configuration (§4.2.7.4.1, §4.2.7.4.4, §4.2.7.11)
      ST_RCV_LOCK, ST_RCV_CFG, ST_RCV_EQ, ST_HOT_RESET: begin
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

  // TS symbol 4: speed_change [7], L0p Capability [6] (Configuration.Complete with LinkUp = 0), Supported Link Speeds [5:1], Flit Mode [0]
  assign rate_id_o = {dsc_q && (st_q == ST_RCV_LOCK || st_q == ST_RCV_CFG),
                      FLIT_MODE && st_q == ST_CFG_COMPLETE && !link_up_q, adv_q, FLIT_MODE};
  assign want_rate_o = rate_q;
  // TS symbol 5, Training Control: Hot Reset [0] in Hot Reset (TS1), and in the TS2 of
  // Recovery.RcvrCfg of a Downstream Port directed to Hot Reset in Flit Mode (§4.2.7.4.4)
  // Enhanced Link Behavior Control [7:6] in Polling and Configuration with LinkUp = 0 (Table 4-25)
  assign ctrl_o = {(SPEED_CHANGE && !link_up_q && !hot_reset_o) ? eq_ctrl : 2'b00, 5'd0,
                   st_tx == ST_HOT_RESET || (IS_DSP && flit_en_q && st_q == ST_RCV_CFG && hot_reset_req_i)};
  assign hot_reset_o = st_q == ST_HOT_RESET;
  // §4.2.3.4.2.1.1: the flit layer enters the IDLE Flit Handshake Phase with Configuration.Idle
  // and Recovery.Idle (combinational, so that the first flit sent there is already an IDLE Flit)
  assign idle_hs_o = change && (st_d == ST_CFG_IDLE || st_d == ST_RCV_IDLE);
  assign cfg_mask_o = cfg_q;
  assign logical_o = logical_q;
  logic rx_ts2_now;
  always_comb begin
    rx_ts2_now = 1'b0;
    for (int l = 0; l < int'(NL); l++) if (ts_valid_i[l] && ts_i[l].ts2 && active_q[l]) rx_ts2_now = 1'b1;
  end
  assign flit_mode_o = flit_en_q;
  assign link_num_o = link_q;
  assign noeq_o = noeq_q;
  assign byp_o = byp_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) retimer_o <= '0;
    else if (st_q == ST_CFG_COMPLETE && change && st_d == ST_CFG_IDLE && rate_q == RATE_2G5) retimer_o <= rt_seen;
  end
  assign enh_o = enh_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) enh_q <= '0;
    else if (st_q == ST_DETECT_QUIET) enh_q <= '0;
    else if (!link_up_q && st_q inside {ST_POLLING_ACTIVE, ST_POLLING_CONFIG, ST_CFG_LW_START, ST_CFG_LW_ACCEPT,
                                        ST_CFG_LN_WAIT, ST_CFG_LN_ACCEPT, ST_CFG_COMPLETE})
      for (int l = 0; l < int'(NL); l++) if (ts_valid_i[l]) enh_q <= ts_i[l].ctrl[7:6];
  end
  logic l0p_cap_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) l0p_cap_q <= 1'b0;
    else if (st_q == ST_DETECT_QUIET) l0p_cap_q <= 1'b0;
    else if (st_q == ST_CFG_COMPLETE && change && st_d == ST_CFG_IDLE && !link_up_q) begin
      l0p_cap_q <= flit_en_q;
      for (int l = 0; l < int'(NL); l++) if (cfg_q[l] && !last_q[l].rate_id[6]) l0p_cap_q <= 1'b0;
    end
  end
  assign l0p_cap_o = l0p_cap_q;
  // equalization
  assign tb_o = tb;
  assign eq_next_o = start_eq_q;
  assign eq_take_o = change && st_q == ST_RCV_CFG && st_d == ST_RCV_SPEED && rc_speed && start_eq_d;
  assign eq_take64_o = rate_q == RATE_32G;
  // §4.2.7.4.4: TS2 with the preset for the partner (and our Precode Request) before the change to a rate that
  // is not equalized yet. An Upstream Port does the same (it gives the partner's starting preset)
  assign eq_ts2_o = st_q == ST_RCV_CFG && dsc_q && byp_q &&
                    ((rate_q == RATE_2G5 && !eq32_d && psup_q[0] && adv_q inside {5'h17, 5'h1F}) ||
                     (rate_q == RATE_32G && !eq64_d && psup_q[1] && adv_q == 5'h17));
  assign eq_req_o = req_eq_q && st_q == ST_RCV_CFG;
  // autonomous equalization: rates left to equalize, as long as speed_req_i asks for the change
  assign eq_block_o = IS_DSP && byp_q && speed_req_i &&
                      ((psup_q[0] && !eq32_d) || (psup_q[1] && LINK_SPEEDS == 5'h17 && !eq64_d));
  always_comb begin
    for (int l = 0; l < int'(NL); l++) begin
      eq_take_v_o[l]    = cfg_c8[l] && last_q[l].eq_ts;
      eq_take_pre_o[l]  = last_q[l].eq.preset;
      eq_take_prec_o[l] = last_q[l].eq.precode;
    end
  end
  // 32 and 64 GT/s (the 2.5 GT/s path does not use these)
  assign ts_nums_o = st_q inside {ST_CFG_LW_START, ST_CFG_LW_ACCEPT, ST_CFG_LN_WAIT, ST_CFG_LN_ACCEPT,
                                  ST_CFG_COMPLETE} || st_tx == ST_HOT_RESET;
  assign eieos_req_o = change && (st_d == ST_RCV_LOCK || st_d == ST_CFG_LW_START || st_d == ST_RCV_EQ);
  assign eieos4_o = eieos4_q;
  assign ts_cnt_clr_o = (st_q == ST_RCV_CFG || st_q == ST_CFG_COMPLETE) && !rx_ts2_q && rx_ts2_now;
  assign recover_o = change && st_d == ST_RCV_LOCK;
  assign shift_ok_o = st_q == ST_RCV_LOCK || st_q == ST_RCV_EQ;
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
    else if (change && st_d == ST_RCV_LOCK && (st_q == ST_CFG_IDLE || st_q == ST_RCV_IDLE) && rate_q == RATE_2G5)
      chk_i2r_q <= 1'b1;
  end
  // helper invariant for the proof: the check register follows idle_to_rlock_transitioned
  always_comb if (rst_n && chk_i2r_q) assert (i2r_q == 8'hFF);

  always_comb begin
    // legal states
    if (rst_n) assert (st_q <= ST_L2);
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
        ST_L0:             assert (st_d == ST_RCV_LOCK || (st_d == ST_L1 && low_i[0]) || (st_d == ST_L2 && low_i[1]));
        ST_L1:             assert (st_d == ST_RCV_LOCK && 32'(timer_q) >= T_L1_MIN);
        ST_L2:             assert (st_d == ST_DETECT_QUIET);
        ST_RCV_LOCK:       assert (st_d inside {ST_RCV_CFG, ST_RCV_EQ, ST_RCV_SPEED, ST_CFG_LW_START, ST_DETECT_QUIET});
        ST_RCV_CFG:        assert (st_d inside {ST_RCV_IDLE, ST_RCV_SPEED, ST_DETECT_QUIET});
        ST_RCV_SPEED:      assert (st_d inside {ST_RCV_LOCK, ST_DETECT_QUIET});
        ST_RCV_EQ:         assert (st_d inside {ST_RCV_LOCK, ST_RCV_SPEED});
        ST_RCV_IDLE:       assert (st_d inside {ST_L0, ST_HOT_RESET, ST_CFG_LW_START, ST_RCV_LOCK, ST_DETECT_QUIET});
        ST_HOT_RESET:      assert (st_d == ST_DETECT_QUIET);
        default:           assert (1'b0);
      endcase
    end
    // every timed wait ends: when the state's timer runs out, the state changes
    if (rst_n && tmo) assert (change);
    // speed change: legal rates; Recovery.Speed is silent; directed_speed_change only in Recovery; the
    // first pass at 2.5 GT/s never gives up the rate; nothing of it with SPEED_CHANGE = 0
    if (rst_n) begin
      assert (rate_q inside {RATE_2G5, RATE_32G, RATE_64G} && entry_rate_q inside {RATE_2G5, RATE_32G, RATE_64G});
      if (st_q == ST_RCV_SPEED) assert (tx_mode_o == TX_EI && want_p0_o && !dsc_q);
      if (dsc_q) assert (st_q == ST_RCV_LOCK || st_q == ST_RCV_CFG);
      if (csr_q) assert (st_q inside {ST_RCV_LOCK, ST_RCV_CFG, ST_RCV_SPEED, ST_RCV_EQ});
      // equalization only above 2.5 GT/s, and never pending outside the speed change that leads to it
      if (st_q == ST_RCV_EQ) assert (rate_q != RATE_2G5 && !start_eq_q && (rate_q == RATE_64G ? eq64_q : eq32_q));
      if (start_eq_q) assert (byp_q && st_q inside {ST_RCV_SPEED, ST_RCV_LOCK});
      if (start_eq_q && st_q == ST_RCV_SPEED) assert (succ_q && common != RATE_2G5);
      if (start_eq_q && (st_q == ST_RCV_LOCK || sp_wait_q)) assert (rate_q != RATE_2G5);
      if (st_q == ST_RCV_SPEED && !succ_q) assert (rate_q != RATE_2G5 || csr_q || sp_wait_q);
      if (rate_id_o[7]) assert (dsc_q);
      if (eq_ts2_o) assert (st_q == ST_RCV_CFG && tx_mode_o inside {TX_TS2, TX_EI});
      if (!SPEED_CHANGE) assert (rate_q == RATE_2G5 && entry_rate_q == RATE_2G5 && !dsc_q && !csr_q &&
                                 st_q != ST_RCV_SPEED);
      if (st_q inside {ST_DETECT_QUIET, ST_DETECT_ACTIVE, ST_POLLING_ACTIVE, ST_POLLING_CONFIG})
        assert (rate_q == RATE_2G5);
    end
    // an Idle substate is left to Recovery.RcvrLock at most once before L0 (idle_to_rlock at 2.5 GT/s)
    if (rst_n && change && st_d == ST_RCV_LOCK && (st_q == ST_CFG_IDLE || st_q == ST_RCV_IDLE)) assert (i2r_q != 8'hFF);
    if (rst_n) begin
      // Physical LinkUp: set in Configuration.Idle, kept through Recovery (and Configuration entered
      // from Recovery), 0 in Detect, Polling and Hot Reset (§4.2.7.3.6, §4.2.7.11)
      if (link_up_q) assert (!(st_q inside {ST_DETECT_QUIET, ST_DETECT_ACTIVE, ST_POLLING_ACTIVE,
                                            ST_POLLING_CONFIG, ST_HOT_RESET}));
      if (st_q inside {ST_CFG_IDLE, ST_L0, ST_RCV_LOCK, ST_RCV_CFG, ST_RCV_IDLE, ST_RCV_SPEED, ST_RCV_EQ, ST_L1, ST_L2})
        assert (link_up_q);
      // L1 and L2: silent, PowerDown P1; entered only with an EIOS received and the transmitters idle
      if (st_q inside {ST_L1, ST_L2}) assert (tx_mode_o == TX_EI && !want_p0_o);
      if (change && st_d inside {ST_L1, ST_L2}) assert (eios_q && txi_q);
      // Hot Reset sends TS1 with the Hot Reset bit (§4.2.7.11)
      if (st_q == ST_HOT_RESET && pwr_ok_i) assert (tx_mode_o == TX_TS1 && ctrl_o[0]);
      // no flit on the way to Hot Reset
      if (st_q == ST_RCV_IDLE && st_d == ST_HOT_RESET) assert (tx_mode_o != TX_FLIT);
      // Detect: Electrical Idle and PowerDown P1 (§4.2.7.1; PIPE §8.7)
      if (st_q == ST_DETECT_QUIET || st_q == ST_DETECT_ACTIVE) assert (tx_mode_o == TX_EI && !want_p0_o);
      // a configured Link exists from Lanenum.Wait on, with logical lanes in range
      if (st_q inside {ST_CFG_LN_WAIT, ST_CFG_LN_ACCEPT, ST_CFG_COMPLETE, ST_CFG_IDLE, ST_L0, ST_RCV_LOCK, ST_RCV_CFG,
                       ST_RCV_IDLE, ST_HOT_RESET, ST_RCV_SPEED, ST_RCV_EQ, ST_L1, ST_L2})
        assert (cfg_q != '0 && (cfg_q & ~active_q) == '0);
      // transmitted TS / flits only when PowerDown is P0
      if (tx_mode_o != TX_EI) assert (pwr_ok_i && want_p0_o);
      // a detection request is only made in Detect.Active
      if (det_req_o) assert (st_q == ST_DETECT_ACTIVE);
    end
  end
  // the rate changes only in Recovery.Speed with every transmitter and a receive lane idle (§4.2.7.4.3),
  // or on the way to Detect
  logic [3:0] chk_rate_q;
  logic chk_may_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      chk_rate_q <= RATE_2G5;
      chk_may_q  <= 1'b0;
    end else begin
      chk_rate_q <= rate_q;
      chk_may_q  <= (st_q == ST_RCV_SPEED && tx_idle_i && ei_seen) || (change && st_d == ST_DETECT_QUIET);
    end
  end
  always_comb if (rst_n && rate_q != chk_rate_q) assert (chk_may_q);
`endif
`ifdef FORMAL
  // ---- what each state needs before it is left, counted again; what it sends; the pulses to the other blocks
  logic [10:0] f_tx, f_tx2;                    // TS sent in this state; and after a TS2 was received in it (up to 2047)
  logic f_rx2, f_rx2_now, f_rst;
  ltssm_t f_st;
  logic f_hs, f_rec;
  logic f_c8now;
  always_comb begin
    f_rx2_now = 1'b0;
    for (int l = 0; l < int'(NL); l++) if (ts_valid_i[l] && ts_i[l].ts2 && active_q[l]) f_rx2_now = 1'b1;
  end
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_tx  <= '0;
      f_tx2 <= '0;
      f_rx2 <= 1'b0;
      f_rst <= 1'b0;
      f_hs  <= 1'b0;
      f_rec <= 1'b0;
      f_st  <= ST_DETECT_QUIET;
    end else begin
      f_rst <= 1'b1;
      f_st  <= st_q;
      f_hs  <= idle_hs_o;
      f_rec <= recover_o;
      if (change) begin
        f_tx  <= '0;
        f_tx2 <= '0;
        f_rx2 <= 1'b0;
      end else begin
        if (ts_sent_i && f_tx != '1) f_tx <= f_tx + 11'd1;
        if (ts_sent_i && f_rx2 && f_tx2 != '1) f_tx2 <= f_tx2 + 11'd1;
        if (f_rx2_now) f_rx2 <= 1'b1;
      end
    end
  end
  always_comb begin
    if (rst_n && f_past) begin
      assert (ts_tx_q == f_tx && ts_tx_rx2_q == f_tx2 && rx_ts2_q == f_rx2 && ts_tx_rx_q <= f_tx);
      if (f_tx2 != '0) assert (f_rx2);
      // §4.2.7.2.1: at least 1024 TS1 in Polling.Active. §4.2.7.2.3, §4.2.7.3.5, §4.2.7.4.4: 16 TS2 after one was
      // received
      if (change && st_q == ST_POLLING_ACTIVE && st_d == ST_POLLING_CONFIG) assert (f_tx >= 11'd1024);
      if (change && ((st_q == ST_POLLING_CONFIG && st_d == ST_CFG_LW_START) || (st_q == ST_CFG_COMPLETE
          && st_d == ST_CFG_IDLE)))
        assert (f_rx2 && f_tx2 >= 11'd16);
      if (change && st_q == ST_RCV_CFG && st_d == ST_RCV_IDLE && !tmo) assert (f_rx2 && f_tx2 >= 11'd16);
      // the pulses come with the change of state, for the right states
      if (f_rst) assert (f_hs == (st_q != f_st && st_q inside {ST_CFG_IDLE, ST_RCV_IDLE}));
      if (f_rst) assert (f_rec == (st_q != f_st && st_q == ST_RCV_LOCK));
      if (deskew_clear_o) assert (change && st_d inside {ST_CFG_COMPLETE, ST_RCV_LOCK});
      if (change && st_d inside {ST_CFG_COMPLETE, ST_RCV_LOCK}) assert (deskew_clear_o);
      // what is sent (Figures 4-49 to 4-52), once the transmitters are on
      if (pwr_ok_i) begin
        case (st_q)
          ST_POLLING_ACTIVE, ST_CFG_LW_START, ST_CFG_LW_ACCEPT, ST_CFG_LN_WAIT, ST_CFG_LN_ACCEPT, ST_RCV_LOCK,
              ST_RCV_EQ,
          ST_HOT_RESET: assert (tx_mode_o == TX_TS1);
          ST_POLLING_CONFIG, ST_CFG_COMPLETE, ST_RCV_CFG: assert (tx_mode_o == TX_TS2);
          ST_CFG_IDLE: assert (tx_mode_o == (flit_en_q ? TX_FLIT : TX_IDLE));
          default: ;
        endcase
      end
      // Link and Lane numbers of a configured Lane from Lanenum.Wait on; PAD on the Lanes that are not in the Link
      for (int l = 0; l < int'(NL); l++) begin
        if (st_q inside {ST_CFG_LN_WAIT, ST_CFG_LN_ACCEPT}) begin
          assert (tx_link_pad_o[l] == !cfg_q[l] && tx_lane_pad_o[l] == !cfg_q[l]);
          if (cfg_q[l]) assert (tx_link_o == link_q && tx_lane_o[l] == 8'(txl_q[l]));
        end
        if (st_q inside {ST_CFG_COMPLETE, ST_L0, ST_RCV_LOCK, ST_RCV_CFG, ST_RCV_EQ, ST_HOT_RESET}) begin
          assert (!tx_link_pad_o[l] && !tx_lane_pad_o[l] && tx_on_o == cfg_q);
          assert (tx_link_o == link_q && tx_lane_o[l] == 8'(logical_o[l]));
        end
        if (st_q inside {ST_POLLING_ACTIVE, ST_POLLING_CONFIG}) assert (tx_link_pad_o[l] && tx_lane_pad_o[l]);
      end
      assert (cfg_mask_o == cfg_q && link_up_o == link_up_q && state_o == st_q);
      // a loss of data in L0 (Framing Error, Symbol lock, alignment: DE-3) clears the deskew and goes to Recovery at
      // once
      if (st_q == ST_L0 && frame_err_i) assert (change && st_d == ST_RCV_LOCK && deskew_clear_o);
    end
  end
`endif
`undef P6_LTSSM_ASSERTS

endmodule
