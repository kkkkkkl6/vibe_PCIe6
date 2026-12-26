// Flit layer: flit build / check and the Flit Mode retry mechanism (§4.2.3.4.2.1), Standard and Selective Nak.
//
// Transmit: tx_flit_o always holds the next flit. When the MAC takes it (tx_take_i), the next one
// is decided (Flit Replay Command Rules, replay, Payload or NOP) and built one clock later:
// DLP bytes, CRC (p6_flit_crc) and ECC (p6_fec_enc). Before L0 the flits are IDLE Flits.
// Receive: a flit from the MAC is FEC-corrected and CRC-checked (p6_fec_dec, p6_flit_crc), then the
// IMPLICIT_RX_FLIT_SEQ_NUM and Ack/Nak/Discard rules run, received Acks/Naks purge the TX Retry
// Buffer and schedule replays, the DLLP goes to the DLL and accepted TLP bytes go up through the
// RX Retry Buffer (p6_flit_rx_buf).
//
// The variable names are the spec's (flags and counters of §4.2.3.4.2.1). The TX Retry Buffer is a
// circular buffer of the unacknowledged Payload Flits (TLP bytes only); their Flit Sequence Numbers
// are consecutive, so only the oldest one is stored (head_seq_q). MAX_UNACKNOWLEDGED_FLITS = DEPTH.
// The IDLE Flit Handshake Phase is entered again when the LTSSM enters Configuration.Idle or
// Recovery.Idle (idle_hs_i); the retry state is kept. Recovery is requested (rollover_o, seq_tmo_o) on
// a REPLAY_NUM rollover (§4.2.3.4.2.1.7) and after 256 flits (1b/1b: 512) in the Sequence Number Handshake
// Phase (§4.2.3.4.2.1.2). Not built yet: Flit_Marker.
//
// Choices the spec leaves open (docs/design/link_arch.md §3): a Selective Nak is sent when exactly one Payload
// Flit is missing and half of the RX Retry Buffer is free; if the buffer fills up while it is outstanding, it
// becomes a Standard Nak. A Payload Flit that finds the buffer full with no Nak outstanding is treated as an
// invalid flit. The Nak Ignore Window is 300 ns, and at least NAK_IGNORE flits.
module p6_flit_link
  import p6_fields_pkg::*;
  import p6_flit_pkg::*;
#(
    parameter int unsigned DEPTH          = 16,    // TX Retry Buffer, in flits (power of two)
    parameter int unsigned REPLAY_TIMEOUT = 1500,  // flits (Replay Schedule Rule 0)
    parameter int unsigned NAK_IGNORE     = 4,     // Nak Ignore Window: least length, in flits sent
    parameter int unsigned RX_DEPTH       = 16,    // RX Retry Buffer, in flits (power of two)
    parameter bit          SEL_NAK        = 1'b1   // send Selective Naks
) (
    input  logic              clk,
    input  logic              rst_n,
    // from the MAC / LTSSM
    input  logic [3:0]        rate_i,          // PIPE Rate code
    input  logic              link_up_i,
    input  logic              in_l0_i,
    input  logic              idle_hs_i,       // LTSSM enters Configuration.Idle / Recovery.Idle
    input  logic [8*14-1:0]   idle_tail_i,     // CRC + ECC of an IDLE Flit (p6_idle_flit)
    input  logic              tx_take_i,
    output logic [8*256-1:0]  tx_flit_o,
    input  logic              rx_flit_valid_i,
    input  logic [8*256-1:0]  rx_flit_i,
    // TLP bytes of Payload Flits (byte k = bits [8k+7:8k])
    input  logic              tx_tlp_valid_i,
    input  logic [8*236-1:0]  tx_tlp_i,
    output logic              tx_tlp_ready_o,  // pulse: tx_tlp_i was taken into a Payload Flit
    output logic              rx_tlp_valid_o,
    input  logic              rx_tlp_ready_i,
    output logic [8*236-1:0]  rx_tlp_o,
    // Data Link Layer
    input  logic [31:0]       dllp_i,          // DLLP for the next flit
    output logic              dllp_take_o,
    input  logic              dl_active_i,     // TLPs may be sent
    output logic              rx_dllp_valid_o,
    output logic [31:0]       rx_dllp_o,
    output logic              rx_ofc_valid_o,  // rx_dllp_o holds an Optimized_Update_FC
    output logic              rx_fi2_o,        // Optimized_Update_FC or Payload Flit received
    output logic              retry_empty_o,   // TX Retry Buffer empty: every Payload Flit is acknowledged
    // status
    output logic [1:0]        phase_o,         // 0 IDLE Flit, 1 Sequence Number, 2 Normal Flit Exchange
    output logic              ev_replay_o,     // pulses
    output logic              ev_timeout_o,
    output logic              ev_nak_tx_o,     // Nak sent, either type
    output logic              ev_sel_nak_o,    // Selective Nak scheduled
    output logic              ev_sel_replay_o, // the replay that starts is a Selective Replay
    output logic              ev_rx_invalid_o,
    output p6_link_regs_pkg::flit_chk_t chk_o,      // FEC and CRC result of every flit (Flit Logging, §7.7.8)
    output logic              ev_protocol_err_o,
    output logic              rollover_o,      // REPLAY_NUM rollover: the Port must enter Recovery
    output logic              seq_tmo_o        // 256 / 512 flits in the Sequence Number Handshake: Recovery
);

  localparam int unsigned AW = $clog2(DEPTH);
  localparam int unsigned RAW = $clog2(RX_DEPTH);
  logic r64;
  logic [8:0] t_window;                 // 300 ns in PCLKs
  assign r64 = rate_i == 4'd5;
  assign t_window = r64 ? 9'd300 : (rate_i == 4'd4) ? 9'd150 : 9'd19;
  localparam logic [1:0] PH_IDLE = 2'd0, PH_SEQ = 2'd1, PH_NORMAL = 2'd2;
  localparam logic [1:0] CMD_EXPL = 2'd0, CMD_ACK = 2'd1, CMD_NAK = 2'd2, CMD_SNAK = 2'd3;

  // ---- Flit Sequence Number arithmetic: 1..1023, 1023 + 1 = 1
  function automatic logic [9:0] sadd(input logic [9:0] a, input logic [9:0] n);
    logic [10:0] s;
    s = {1'b0, a} + {1'b0, n};
    sadd = (s > 11'd1023) ? 10'(s - 11'd1023) : s[9:0];
  endfunction
  function automatic logic [9:0] sdec(input logic [9:0] a);
    sdec = (a <= 10'd1) ? 10'd1023 : a - 10'd1;
  endfunction
  function automatic logic [9:0] ssub(input logic [9:0] a, input logic [9:0] b);  // (a - b) mod 1023
    logic signed [11:0] d;
    d = $signed({2'b0, a}) - $signed({2'b0, b});
    if (d < 0) d = d + 12'sd1023;
    if (d >= 12'sd1023) d = d - 12'sd1023;
    ssub = 10'(d);
  endfunction

  // DLP bytes 236..241 <-> dlp_t (byte 0 of the struct is DLP0, the most significant byte)
  function automatic logic [47:0] dlp_bytes(input dlp_t d);
    logic [47:0] v;
    for (int i = 0; i < 6; i++) v[8*i+:8] = d[47-8*i-:8];
    dlp_bytes = v;
  endfunction

  // Implementation choice (not a spec rule): an Ack can purge flits that were waiting to be
  // replayed, so the next Payload Flit's number may not follow the last one sent. Such a flit must
  // carry an explicit number; with an implicit one the receiver's IMPLICIT_RX_FLIT_SEQ_NUM would lag
  // and it would drop the new flits as duplicates and later accept one under the wrong number.
  function automatic logic gap(input logic rip, input logic [AW:0] rp, input logic [AW:0] cnt,
                               input logic [9:0] head_seq, input logic [9:0] next_tx, input logic [9:0] last_wire);
    logic [9:0] nxt;
    nxt = (rip && rp < cnt) ? sadd(head_seq, 10'(rp)) : next_tx;
    gap = nxt != sadd(last_wire, 10'd1);
  endfunction

  // =================================================================== registers
  logic [1:0] tx_phase_q;
  logic [9:0] NEXT_TX_q, TX_ACKNAK_q, ACKD_q, TX_REPLAY_q, NAK_IGNORE_q;
  logic [2:0] CE_q, CN_q, REPLAY_NUM_q;  // CONSECUTIVE_TX_EXPLICIT / _NAK, FLIT_REPLAY_NUM
  logic RS_q, RIP_q;                    // REPLAY_SCHEDULED, REPLAY_IN_PROGRESS
  logic rs_sel_q, rip_sel_q;            // Selective Replay: the one scheduled, the one in progress / last sent
  logic [10:0] RTO_q;                   // REPLAY_TIMEOUT_FLIT_COUNT
  logic nig_on_q;
  logic [3:0] nig_cnt_q;                // Nak Ignore Window: flits, PCLKs
  logic [8:0] nig_t_q;
  logic prior_q;
  logic [9:0] last_wire_q;              // number the receiver gives the last Payload Flit sent
  logic [3:0] expl_nz_q;                // Explicit flits sent with a non-zero number (to 9)
  logic [1:0] acks_nz_q;                // Ack flits sent with a non-zero number, after one was received
  logic rx_expl_nz_q;
  logic [9:0] seq_cnt_q;                // flits sent in the Sequence Number Handshake Phase
  // the flit decided at the last take and now waiting in tx_flit_o (see idle_hs_i)
  logic bld_q, bld_idle_q, bld_payload_q, bld_prior_q, bld_new_q;
  logic [9:0] lw_prev_q;                // last_wire_q before that flit was decided
  // TX Retry Buffer
  logic [8*236-1:0] mem[DEPTH];
  logic [AW-1:0] head_q;
  logic [AW:0] cnt_q, rp_q;             // entries; replay position (offset from head)
  logic [9:0] head_seq_q;
  // receiver
  logic rx_phase_q;                     // 0: IDLE Flit Handshake (discard), 1: after it
  logic [1:0] rx_idle_run_q;
  logic [9:0] NEXT_EXP_q, IMPLICIT_q;
  logic NAK_SCHED_q, NWA_q, NIE_q;      // NAK_SCHEDULED, NAK_WITHDRAWAL_ALLOWED, NON_IDLE_EXPLICIT..._RCVD
  logic NAK_SEL_q;                      // NAK_SCHEDULED_TYPE = SELECTIVE_NAK
  logic [1:0] rx_run_q;                 // flits in a row that were, or (invalid) may have been, Explicit; up to 2
  logic third_q;                        // the invalid flit may have been the third Explicit flit of a group
  logic [9:0] STORE_q;                  // NEXT_RX_FLIT_SEQ_NUM_TO_STORE; the last flit stored is STORE_q - 1

  // =================================================================== receive: check (1 clock)
  logic [8*250-1:0] corr;
  logic [2:0] unc;
  logic [63:0] crc_rx;
  logic [2:0] fec_single;
  logic [2:0][6:0] fec_idx;
  logic [2:0][7:0] fec_sc, fec_sp;
  /* verilator lint_off PINCONNECTEMPTY */
  p6_fec_dec u_fec_dec (
      .flit_i       (rx_flit_i),
      .data_o       (corr),
      .no_err_o     (),
      .single_err_o (fec_single),
      .unc_err_o    (unc),
      .err_idx_o    (fec_idx),
      .synd_check_o (fec_sc),
      .synd_parity_o(fec_sp)
  );
  /* verilator lint_on PINCONNECTEMPTY */
  p6_flit_crc u_crc_rx (
      .data_i(corr[0+:8*242]),
      .crc_o (crc_rx)
  );

  logic r_v_q, r_ok_q;
  logic [8*236-1:0] r_tlp_q;
  dlp_t r_dlp_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      r_v_q   <= 1'b0;
      r_ok_q  <= 1'b0;
      r_tlp_q <= '0;
      r_dlp_q <= '0;
    end else begin
      r_v_q <= rx_flit_valid_i;
      if (rx_flit_valid_i) begin
        r_ok_q  <= unc == '0 && crc_rx == corr[8*242+:64];
        r_tlp_q <= corr[0+:8*236];
        for (int i = 0; i < 6; i++) r_dlp_q[47-8*i-:8] <= corr[8*(236+i)+:8];
      end
    end
  end

  p6_link_regs_pkg::flit_chk_t chk_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) chk_q <= '0;
    else if (rx_flit_valid_i) begin
      chk_q.single <= fec_single;
      chk_q.idx    <= fec_idx;
      chk_q.synd_c <= fec_sc;
      chk_q.synd_p <= fec_sp;
    end
  end
  always_comb begin
    chk_o = chk_q;
    chk_o.valid = r_v_q;
    chk_o.good = r_ok_q;
    chk_o.reserved = r_ok_q && !(r_dlp_q.flit_usage inside {FLIT_USAGE_IDLE_OR_NOP, FLIT_USAGE_PAYLOAD});
  end

  // =================================================================== next state
  // One comb block applies the receive side (if a checked flit is ready) and then the transmit
  // side (if the MAC took a flit), in that order, as the spec's rules would in sequence.
  logic [1:0] tx_phase_d;
  logic [9:0] NEXT_TX_d, TX_ACKNAK_d, ACKD_d, TX_REPLAY_d, NAK_IGNORE_d;
  logic [2:0] CE_d, CN_d, REPLAY_NUM_d;
  logic RS_d, RIP_d, rs_sel_d, rip_sel_d;
  logic [10:0] RTO_d;
  logic nig_on_d, nig_start;
  logic [3:0] nig_cnt_d;
  logic prior_d;
  logic [9:0] last_wire_d;
  logic [3:0] expl_nz_d;
  logic [1:0] acks_nz_d;
  logic rx_expl_nz_d;
  logic [AW-1:0] head_d;
  logic [AW:0] cnt_d, rp_d;
  logic [9:0] head_seq_d;
  logic rx_phase_d;
  logic [1:0] rx_idle_run_d;
  logic [9:0] NEXT_EXP_d, IMPLICIT_d;
  logic NAK_SCHED_d, NWA_d, NIE_d, NAK_SEL_d, third_d;
  logic [1:0] rx_run_d;
  logic [9:0] STORE_d;
  // outputs of this clock
  buf_op_e bop;
  logic bop_wr, buf_full;
  logic [RAW:0] buf_free;
  logic ev_snak, ev_srep;
  logic dllp_v, ofc_v, fi2, push, build, b_payload, ev_replay, ev_timeout, ev_perr, ev_roll;
  logic [1:0] b_cmd;
  logic [9:0] b_seq, b_own;
  logic [AW-1:0] b_idx;
  logic b_new;

  always_comb begin
    logic valid, idle, expl, payload, prior;
    logic [1:0] cmd;
    logic [9:0] n, last;
    logic dup, bad, bad_nop, win_open;
    logic want, hold, start_ok, inbuf, one, sel_out, std_nak;
    logic [AW:0] k;
    logic [9:0] off;

    tx_phase_d = tx_phase_q;
    NEXT_TX_d = NEXT_TX_q;
    TX_ACKNAK_d = TX_ACKNAK_q;
    ACKD_d = ACKD_q;
    TX_REPLAY_d = TX_REPLAY_q;
    NAK_IGNORE_d = NAK_IGNORE_q;
    CE_d = CE_q;
    CN_d = CN_q;
    REPLAY_NUM_d = REPLAY_NUM_q;
    RS_d = RS_q;
    RIP_d = RIP_q;
    rs_sel_d = rs_sel_q;
    rip_sel_d = rip_sel_q;
    nig_start = 1'b0;
    RTO_d = RTO_q;
    nig_on_d = nig_on_q;
    nig_cnt_d = nig_cnt_q;
    prior_d = prior_q;
    last_wire_d = last_wire_q;
    expl_nz_d = expl_nz_q;
    acks_nz_d = acks_nz_q;
    rx_expl_nz_d = rx_expl_nz_q;
    head_d = head_q;
    cnt_d = cnt_q;
    rp_d = rp_q;
    head_seq_d = head_seq_q;
    rx_phase_d = rx_phase_q;
    rx_idle_run_d = rx_idle_run_q;
    NEXT_EXP_d = NEXT_EXP_q;
    IMPLICIT_d = IMPLICIT_q;
    NAK_SCHED_d = NAK_SCHED_q;
    NAK_SEL_d = NAK_SEL_q;
    rx_run_d = rx_run_q;
    third_d = third_q;
    STORE_d = STORE_q;
    NWA_d = NWA_q;
    NIE_d = NIE_q;
    bop = BUF_NONE;
    bop_wr = 1'b0;
    ev_snak = 1'b0;
    ev_srep = 1'b0;
    start_ok = 1'b0;
    inbuf = 1'b0;
    one = 1'b0;
    std_nak = 1'b0;
    off = '0;
    dllp_v = 1'b0;
    ofc_v = 1'b0;
    fi2 = 1'b0;
    push = 1'b0;
    build = 1'b0;
    b_payload = 1'b0;
    b_cmd = CMD_EXPL;
    b_seq = '0;
    b_own = '0;
    b_idx = '0;
    b_new = 1'b0;
    ev_replay = 1'b0;
    ev_timeout = 1'b0;
    ev_perr = 1'b0;
    ev_roll = 1'b0;
    k = '0;
    hold = 1'b0;
    last = '0;
    win_open = 1'b0;
    dup = 1'b0;
    bad = 1'b0;
    bad_nop = 1'b0;
    want = 1'b0;

    // ------------------------------------------------------------- receive
    sel_out = NAK_SCHED_q && NAK_SEL_q;      // a Selective Nak is outstanding
    valid = r_ok_q && r_dlp_q.flit_usage inside {FLIT_USAGE_IDLE_OR_NOP, FLIT_USAGE_PAYLOAD} &&
            !(buf_full && !sel_out && r_dlp_q.flit_usage == FLIT_USAGE_PAYLOAD);
    idle = valid && r_tlp_q == '0 && r_dlp_q == '0;
    cmd = r_dlp_q.replay_cmd;
    expl = cmd == CMD_EXPL;
    payload = r_dlp_q.flit_usage == FLIT_USAGE_PAYLOAD;
    prior = r_dlp_q.prior_flit_payload;
    n = r_dlp_q.seq_num;
    if (r_v_q && !rx_phase_q) begin
      // IDLE Flit Handshake Phase: discard everything; two IDLE Flits in a row move on (§4.2.3.4.2.1.1)
      rx_idle_run_d = idle ? (rx_idle_run_q == 2'd2 ? 2'd2 : rx_idle_run_q + 2'd1) : 2'd0;
      if (idle && rx_idle_run_q != 2'd0) rx_phase_d = 1'b1;
    end else if (r_v_q) begin
      if (valid && expl && n != 0 && !idle) rx_expl_nz_d = 1'b1;
      // A replay may start on the third Explicit flit of a group (§4.2.3.4.2.1.7). If that flit is lost, the next
      // ones carry no number and look like new flits: no Selective Nak then, it would store them as such
      if (!valid) third_d = rx_run_q == 2'd2;
      if (valid && (idle || !expl)) rx_run_d = '0;
      else if (rx_run_q != 2'd2) rx_run_d = rx_run_q + 2'd1;
      // --- IMPLICIT_RX_FLIT_SEQ_NUM Rules
      if (!valid) begin
        if (NIE_q) IMPLICIT_d = sadd(IMPLICIT_q, 10'd1);
      end else if (idle || (expl && n == 0)) begin
        // no change
      end else if (expl) begin
        IMPLICIT_d = n;
        NIE_d = 1'b1;
      end else if (NIE_q) begin
        if (payload && (!NWA_q || prior)) IMPLICIT_d = sadd(IMPLICIT_q, 10'd1);
        else if (!payload && NWA_q && !prior) IMPLICIT_d = sdec(IMPLICIT_q);
      end
      // --- Received Ack and Nak Processing (§4.2.3.4.2.1.4) and Replay Schedule Rules 1 and 2
      if (valid && !idle && cmd != CMD_EXPL && n != 0) begin
        last = sdec(NEXT_TX_q);
        if (ssub(last, n) > 10'(DEPTH) || ssub(n, ACKD_q) > 10'(DEPTH)) begin
          ev_perr = 1'b1;  // invalid sequence number: ignored, Data Link Protocol Error
        end else begin
          if (cnt_q != 0 && 32'(ssub(n, head_seq_q)) < 32'(cnt_q)) begin  // purge up to and including N
            k = (AW + 1)'(ssub(n, head_seq_q)) + 1'b1;
            head_d = head_q + AW'(k);
            cnt_d = cnt_q - k;
            head_seq_d = sadd(n, 10'd1);
            rp_d = (rp_q > k) ? rp_q - k : '0;
            if (RIP_q && (rp_d >= cnt_d || (rip_sel_q && rp_q < k))) RIP_d = 1'b0;
            RTO_d = '0;
          end
          if (ssub(n, ACKD_q) != 0) REPLAY_NUM_d = '0;
          ACKD_d = n;
          if (cmd == CMD_ACK) begin
            NAK_IGNORE_d = '0;
            nig_on_d = 1'b0;
            if (32'(ssub(n, TX_REPLAY_q)) < DEPTH) TX_REPLAY_d = '0;
          end else begin
            if (n == last) NAK_IGNORE_d = n;
            else if (n != NAK_IGNORE_q) begin
              NAK_IGNORE_d = '0;
              nig_on_d = 1'b0;
            end
            // Rule 2: Standard Nak for the flit whose Selective Replay has not started yet
            if (cmd == CMD_NAK && RS_q && !RIP_d && sadd(n, 10'd1) == TX_REPLAY_q) rs_sel_d = 1'b0;
            win_open = nig_on_d && (32'(nig_cnt_q) < NAK_IGNORE || nig_t_q < t_window);
            if (cnt_d != 0 && sadd(n, 10'd1) == head_seq_d && !RS_q && !RIP_d &&
                (NAK_IGNORE_d != n || !win_open)) begin
              RS_d = 1'b1;
              rs_sel_d = cmd == CMD_SNAK;
              TX_REPLAY_d = sadd(n, 10'd1);
              NAK_IGNORE_d = n;
              nig_on_d = 1'b0;
            end
          end
        end
      end
      // --- DLLP and FI2
      if (valid && !idle) begin
        if (!r_dlp_q.dllp_payload_type) dllp_v = 1'b1;
        else if (!r_dlp_q.dllp_payload[31]) begin  // Optimized_Update_FC
          fi2 = 1'b1;
          ofc_v = 1'b1;
        end
        if (payload) fi2 = 1'b1;
      end
      // --- Ack, Nak, and Discard Rules (§4.2.3.4.2.1.5)
      dup = ssub(TX_ACKNAK_q, IMPLICIT_d) < 10'd511;
      bad = ssub(NEXT_EXP_q, IMPLICIT_d) > 10'd511;
      bad_nop = bad || IMPLICIT_d == NEXT_EXP_q;
      // exactly one Payload Flit is missing: this one follows it (a NOP Flit has the number of the missing one)
      one = IMPLICIT_d == (payload ? sadd(NEXT_EXP_q, 10'd1) : NEXT_EXP_q);
      if (!valid) begin
        if (sel_out) std_nak = 1'b1;                             // Nak Schedule 6
        else if (NAK_SCHED_q) NWA_d = 1'b0;                      // Flit Discard 1
        else if (NWA_q) std_nak = 1'b1;                          // Nak Schedule 1
        else NWA_d = 1'b1;                                       // Nak Schedule 0
      end else if (tx_phase_q == PH_NORMAL && expl && n == 0) begin
        NWA_d = 1'b0;                                            // Flit Discard 2
        if (!idle) ev_perr = 1'b1;
      end else if (NWA_q && idle) begin
        // after a Recovery: an IDLE Flit has no number and is no NOP Flit (§4.2.3.4). It tells nothing about the flit
        // before it; the next flit with a number decides
      end else if (NWA_q) begin                                  // (no Nak is outstanding here)
        NWA_d = 1'b0;
        if (prior) begin
          if (payload && !dup && expl && IMPLICIT_d == NEXT_EXP_q) begin  // Ack Schedule 1
            TX_ACKNAK_d = IMPLICIT_d;
            NEXT_EXP_d = sadd(IMPLICIT_d, 10'd1);
            bop = BUF_PUSH;
          end else if (SEL_NAK && one && !third_q && 32'(buf_free) >= RX_DEPTH / 2) begin
            NAK_SCHED_d = 1'b1;                                  // Selective Nak; the flit: Nak Schedule 3
            NAK_SEL_d = 1'b1;
            TX_ACKNAK_d = sdec(NEXT_EXP_q);
            STORE_d = sadd(IMPLICIT_d, 10'd1);
            bop = BUF_HOLE;
            bop_wr = payload;
            ev_snak = 1'b1;
          end else std_nak = 1'b1;
        end else if (bad || (!payload && bad_nop)) std_nak = 1'b1;  // Nak Schedule 2
        else if (dup || !payload) TX_ACKNAK_d = sdec(NEXT_EXP_q);   // withdraw the Nak
        else if (NEXT_EXP_q == IMPLICIT_d) begin                 // Ack Schedule 3
          TX_ACKNAK_d = NEXT_EXP_q;
          NEXT_EXP_d = sadd(NEXT_EXP_q, 10'd1);
          bop = BUF_PUSH;
        end
      end else if (!payload) begin
        // a NOP Flit in sequence with the stored flits does not end a Selective Nak (example in §4.2.3.4.2.1,
        // step 8); by the pseudo-code every NOP Flit would
        if (!idle && bad_nop && !(sel_out && sadd(IMPLICIT_d, 10'd1) == STORE_q)) std_nak = 1'b1;  // Nak Schedule 2
      end else if (sel_out) begin                                // selective_nak_procedure()
        if (dup) begin
          // Flit Discard 0
        end else if (expl && IMPLICIT_d == NEXT_EXP_q) begin     // Ack Schedule 2
          NAK_SCHED_d = 1'b0;
          TX_ACKNAK_d = sdec(STORE_q);
          NEXT_EXP_d = STORE_q;
          bop = BUF_FILL;
        end else if (IMPLICIT_d == STORE_q && !buf_full) begin   // Nak Schedule 3
          STORE_d = sadd(STORE_q, 10'd1);
          bop = BUF_STORE;
        end else std_nak = 1'b1;                                 // Nak Schedule 2; 4 with a change to Standard Nak
      end else if (NAK_SCHED_q) begin                            // standard_nak_procedure()
        if (!dup && expl && IMPLICIT_d == NEXT_EXP_q) begin      // Ack Schedule 1
          NAK_SCHED_d = 1'b0;
          TX_ACKNAK_d = IMPLICIT_d;
          NEXT_EXP_d = sadd(IMPLICIT_d, 10'd1);
          bop = BUF_PUSH;
        end
      end else if (dup) begin
        // Flit Discard 0
      end else if (bad) std_nak = 1'b1;                          // Nak Schedule 2
      else begin                                                 // Ack Schedule 0
        TX_ACKNAK_d = NEXT_EXP_q;
        NEXT_EXP_d = sadd(NEXT_EXP_q, 10'd1);
        bop = BUF_PUSH;
      end
      if (std_nak) begin
        NAK_SCHED_d = 1'b1;
        NAK_SEL_d = 1'b0;
        TX_ACKNAK_d = sdec(NEXT_EXP_q);
        NWA_d = 1'b0;
        if (sel_out) bop = BUF_PURGE;
      end
    end

    // ------------------------------------------------------------- transmit (next flit)
    if (tx_take_i) begin
      build = 1'b1;
      if (tx_phase_d == PH_IDLE && in_l0_i) tx_phase_d = PH_SEQ;  // §4.2.3.4.2.1.1
      if (tx_phase_d != PH_IDLE) begin
        // Flit Replay Command Rules (§4.2.3.4.2.1.2 / .3)
        if (tx_phase_d == PH_SEQ) want = CE_d < 3'd3;
        else want = (RS_d || RIP_d || CE_d != 0 || gap(RIP_d, rp_d, cnt_d, head_seq_d, NEXT_TX_d, last_wire_q) ||
                     NAK_IGNORE_d != 0) && CE_d < 3'd3 && (CN_d == 0 || CN_d > 3'd2);
        b_cmd = want ? CMD_EXPL : !NAK_SCHED_d ? CMD_ACK : NAK_SEL_d ? CMD_SNAK : CMD_NAK;
        // Flit Replay Transmit Rules 0 / 1 / 2: a scheduled replay starts on an Explicit flit when
        // CONSECUTIVE_TX_NAK_FLITS is 0 or > 2; in the Sequence Number Handshake on the first Explicit flit of a
        // group (§4.2.3.4.2.1.2), where the Nak run is always 1 if a Nak is scheduled. Never on the third one: if it
        // is lost, the receiver cannot see that the numbers jumped back
        start_ok = (tx_phase_d == PH_SEQ) ? CE_d == 0 : ((CN_d == 0 || CN_d > 3'd2) && CE_d != 3'd2);
        if (want && RS_d && !RIP_d && start_ok) begin
          off = ssub(TX_REPLAY_d, head_seq_d);
          inbuf = TX_REPLAY_d != 0 && 32'(off) < 32'(cnt_d);
          if (rs_sel_d && !inbuf) begin
            RS_d = 1'b0;               // the flit was acknowledged in the meantime: nothing to replay
          end else if (REPLAY_NUM_d < (r64 ? 3'd7 : 3'd6)) begin
            REPLAY_NUM_d = REPLAY_NUM_d + ((r64 || rs_sel_d) ? 3'd1 : 3'd2);
            RS_d = 1'b0;
            RIP_d = 1'b1;
            rip_sel_d = rs_sel_d;
            rp_d = inbuf ? (AW + 1)'(off) : '0;
            ev_replay = 1'b1;
            ev_srep = rs_sel_d;
          end else begin
            REPLAY_NUM_d = REPLAY_NUM_d + (r64 ? 3'd1 : 3'd2);
            ev_roll = 1'b1;            // Rule 2 leaves REPLAY_SCHEDULED as it is: the replay starts later
          end
        end
        // contents: replay, new Payload Flit, or NOP Flit. No Payload Flit with an implicit number
        // after a jump in the numbers (see gap()): a NOP Flit is sent until an explicit one may go.
        hold = b_cmd != CMD_EXPL && gap(RIP_d, rp_d, cnt_d, head_seq_d, NEXT_TX_d, last_wire_q);
        if (hold) begin
          b_seq = sdec(NEXT_TX_d);
        end else if (RIP_d && rp_d < cnt_d) begin
          b_payload = 1'b1;
          b_idx = head_d + AW'(rp_d);
          b_seq = sadd(head_seq_d, 10'(rp_d));
          rp_d = rp_d + 1'b1;
          if (rp_d >= cnt_d || rip_sel_d) RIP_d = 1'b0;
        end else if (tx_tlp_valid_i && dl_active_i && 32'(cnt_d) < DEPTH) begin
          RIP_d = 1'b0;
          b_payload = 1'b1;
          b_new = 1'b1;
          push = 1'b1;
          b_idx = head_d + AW'(cnt_d);
          b_seq = NEXT_TX_d;
          if (cnt_d == 0) head_seq_d = NEXT_TX_d;
          cnt_d = cnt_d + 1'b1;
          NEXT_TX_d = sadd(NEXT_TX_d, 10'd1);
        end else begin
          RIP_d = 1'b0;
          b_seq = sdec(NEXT_TX_d);  // NOP Flit: NEXT_TX_FLIT_SEQ_NUM - 1 (1023 before any Payload Flit)
        end
        // Nak Ignore Window starts when Payload flit NAK_IGNORE + 1 goes out with an explicit number
        if (nig_on_d && nig_cnt_d != 4'hF) nig_cnt_d = nig_cnt_d + 4'd1;
        if (b_cmd == CMD_EXPL && b_payload && NAK_IGNORE_d != 0 && b_seq == sadd(NAK_IGNORE_d, 10'd1)) begin
          nig_on_d = 1'b1;
          nig_cnt_d = '0;
          nig_start = 1'b1;
        end
        // counters
        if (b_cmd == CMD_EXPL) begin
          CE_d = (CE_d == 3'd7) ? CE_d : CE_d + 3'd1;
          if (b_seq != 0 && expl_nz_d != 4'hF) expl_nz_d = expl_nz_d + 4'd1;
        end else CE_d = '0;
        if (b_cmd == CMD_NAK || b_cmd == CMD_SNAK) CN_d = (CN_d == 3'd7) ? CN_d : CN_d + 3'd1;
        else CN_d = '0;
        if (b_cmd == CMD_ACK && rx_expl_nz_d && acks_nz_d != 2'd3) acks_nz_d = acks_nz_d + 2'd1;
        b_own = b_seq;  // the flit's own number (before Ack / Nak flits put TX_ACKNAK there)
        if (b_payload || b_cmd == CMD_EXPL) last_wire_d = b_own;  // what the receiver now counts from
        if (b_cmd != CMD_EXPL) b_seq = TX_ACKNAK_d;
        prior_d = b_payload;
        if (cnt_d != 0 && RTO_d != '1) RTO_d = RTO_d + 11'd1;
        // Replay Schedule Rule 0: replay timeout
        if (32'(RTO_d) >= REPLAY_TIMEOUT && !RS_d && !RIP_d) begin
          RS_d = 1'b1;
          rs_sel_d = 1'b0;
          TX_REPLAY_d = sadd(ACKD_d, 10'd1);
          CE_d = '0;
          CN_d = '0;
          RTO_d = '0;
          ev_timeout = 1'b1;
        end
        if (tx_phase_d == PH_SEQ && acks_nz_d == 2'd3 && expl_nz_d >= 4'd9) tx_phase_d = PH_NORMAL;
      end
    end

    // ------------------------------------------------------------- LTSSM enters Configuration.Idle or
    // Recovery.Idle: IDLE Flit Handshake Phase again, both directions (§4.2.3.4.2.1.1). The handshake
    // counters start over; sequence numbers and the TX Retry Buffer are kept.
    if (idle_hs_i) begin
      tx_phase_d = PH_IDLE;
      // The flit decided at the last take in L0 was never sent (the LTSSM left L0 first). If it is a
      // Payload Flit, it goes out first after the handshake, from the TX Retry Buffer (not a replay:
      // FLIT_REPLAY_NUM does not change), so the receiver sees the numbers in order.
      if (bld_payload_q && !bld_idle_q) begin
        if (bld_new_q) begin
          if (cnt_d != 0) begin
            rp_d = cnt_d - 1'b1;
            RIP_d = 1'b1;
            rip_sel_d = 1'b0;
          end
        end else if (rp_d != 0) begin
          rp_d = rp_d - 1'b1;
          RIP_d = 1'b1;
        end
        last_wire_d = lw_prev_q;
      end
      // IDLE Flits go out now: they are not Payload, Explicit or Nak flits (Table 4-17)
      prior_d = 1'b0;
      CE_d = '0;
      CN_d = '0;
      rx_phase_d = 1'b0;
      rx_idle_run_d = '0;
      expl_nz_d = '0;
      acks_nz_d = '0;
      rx_expl_nz_d = 1'b0;
    end

    // ------------------------------------------------------------- Physical LinkUp = 0: DL_Inactive
    if (!link_up_i) begin
      tx_phase_d = PH_IDLE;
      NEXT_TX_d = 10'd1;
      TX_ACKNAK_d = 10'd1023;
      ACKD_d = 10'd1023;
      TX_REPLAY_d = '0;
      NAK_IGNORE_d = '0;
      CE_d = '0;
      CN_d = '0;
      REPLAY_NUM_d = '0;
      RS_d = 1'b0;
      RIP_d = 1'b0;
      rs_sel_d = 1'b0;
      rip_sel_d = 1'b0;
      RTO_d = '0;
      nig_on_d = 1'b0;
      nig_cnt_d = '0;
      prior_d = 1'b0;
      last_wire_d = 10'd1023;
      expl_nz_d = '0;
      acks_nz_d = '0;
      rx_expl_nz_d = 1'b0;
      head_d = '0;
      cnt_d = '0;
      rp_d = '0;
      head_seq_d = 10'd1;
      rx_phase_d = 1'b0;
      rx_idle_run_d = '0;
      NEXT_EXP_d = 10'd1;
      IMPLICIT_d = '0;
      NAK_SCHED_d = 1'b0;
      NWA_d = 1'b0;
      NIE_d = 1'b0;
      NAK_SEL_d = 1'b0;
      rx_run_d = '0;
      third_d = 1'b0;
      STORE_d = 10'd1;
      bop = BUF_NONE;
      dllp_v = 1'b0;
      ofc_v = 1'b0;
      fi2 = 1'b0;
      push = 1'b0;
      build = 1'b0;
    end
  end

  // =================================================================== RX Retry Buffer, to the Transaction Layer
  p6_flit_rx_buf #(
      .DEPTH(RX_DEPTH)
  ) u_rx_buf (
      .clk    (clk),
      .rst_n  (rst_n),
      .clr_i  (!link_up_i),
      .op_i   (bop),
      .wr_i   (bop_wr),
      .data_i (r_tlp_q),
      .full_o (buf_full),
      .free_o (buf_free),
      .valid_o(rx_tlp_valid_o),
      .ready_i(rx_tlp_ready_i),
      .data_o (rx_tlp_o)
  );

  // =================================================================== build the next flit
  logic [1:0] bld_cmd_q;
  logic [9:0] bld_seq_q;
  logic [31:0] bld_dllp_q;
  logic [8*236-1:0] bld_tlp_q;
  logic [8*242-1:0] body;
  logic [63:0] crc_tx;
  logic [47:0] ecc_tx;
  dlp_t bld_dlp;

  always_comb begin
    bld_dlp = '0;
    bld_dlp.flit_usage = bld_payload_q ? FLIT_USAGE_PAYLOAD : FLIT_USAGE_IDLE_OR_NOP;
    bld_dlp.prior_flit_payload = bld_prior_q;
    bld_dlp.dllp_payload_type = 1'b0;
    bld_dlp.replay_cmd = bld_cmd_q;
    bld_dlp.seq_num = bld_seq_q;
    bld_dlp.dllp_payload = bld_dllp_q;
    body = {dlp_bytes(bld_dlp), bld_tlp_q};
  end

  p6_flit_crc u_crc_tx (
      .data_i(body),
      .crc_o (crc_tx)
  );
  p6_fec_enc u_fec_tx (
      .data_i({crc_tx, body}),
      .ecc_o (ecc_tx)
  );

  // =================================================================== registers
  always_ff @(posedge clk) begin
    if (push) mem[b_idx] <= tx_tlp_i;
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      // DL_Inactive values (§4.2.3.4.2.1 Flags and Counters)
      tx_phase_q    <= PH_IDLE;
      NEXT_TX_q     <= 10'd1;
      TX_ACKNAK_q   <= 10'd1023;
      ACKD_q        <= 10'd1023;
      TX_REPLAY_q   <= '0;
      NAK_IGNORE_q  <= '0;
      CE_q          <= '0;
      CN_q          <= '0;
      REPLAY_NUM_q  <= '0;
      RS_q          <= 1'b0;
      RIP_q         <= 1'b0;
      rs_sel_q      <= 1'b0;
      rip_sel_q     <= 1'b0;
      RTO_q         <= '0;
      nig_on_q      <= 1'b0;
      nig_cnt_q     <= '0;
      nig_t_q       <= '0;
      prior_q       <= 1'b0;
      last_wire_q   <= 10'd1023;
      expl_nz_q     <= '0;
      acks_nz_q     <= '0;
      rx_expl_nz_q  <= 1'b0;
      seq_cnt_q     <= '0;
      head_q        <= '0;
      cnt_q         <= '0;
      rp_q          <= '0;
      head_seq_q    <= 10'd1;
      rx_phase_q    <= 1'b0;
      rx_idle_run_q <= '0;
      NEXT_EXP_q    <= 10'd1;
      IMPLICIT_q    <= '0;
      NAK_SCHED_q   <= 1'b0;
      NWA_q         <= 1'b0;
      NIE_q         <= 1'b0;
      NAK_SEL_q     <= 1'b0;
      rx_run_q      <= '0;
      third_q       <= 1'b0;
      STORE_q       <= 10'd1;
      bld_q         <= 1'b0;
      bld_idle_q    <= 1'b1;
      bld_payload_q <= 1'b0;
      bld_new_q     <= 1'b0;
      lw_prev_q     <= 10'd1023;
      bld_prior_q   <= 1'b0;
      bld_cmd_q     <= '0;
      bld_seq_q     <= '0;
      bld_dllp_q    <= '0;
      bld_tlp_q     <= '0;
      tx_flit_o     <= '0;  // an IDLE Flit is loaded while Physical LinkUp = 0
      rx_dllp_valid_o <= 1'b0;
      rx_ofc_valid_o  <= 1'b0;
      rx_dllp_o       <= '0;
      rx_fi2_o        <= 1'b0;
    end else begin
      tx_phase_q    <= tx_phase_d;
      NEXT_TX_q     <= NEXT_TX_d;
      TX_ACKNAK_q   <= TX_ACKNAK_d;
      ACKD_q        <= ACKD_d;
      TX_REPLAY_q   <= TX_REPLAY_d;
      NAK_IGNORE_q  <= NAK_IGNORE_d;
      CE_q          <= CE_d;
      CN_q          <= CN_d;
      REPLAY_NUM_q  <= REPLAY_NUM_d;
      RS_q          <= RS_d;
      RIP_q         <= RIP_d;
      rs_sel_q      <= rs_sel_d;
      rip_sel_q     <= rip_sel_d;
      RTO_q         <= RTO_d;
      nig_on_q      <= nig_on_d;
      nig_cnt_q     <= nig_cnt_d;
      nig_t_q       <= nig_start ? '0 : (nig_t_q == '1) ? nig_t_q : nig_t_q + 9'd1;
      prior_q       <= prior_d;
      last_wire_q   <= last_wire_d;
      expl_nz_q     <= expl_nz_d;
      acks_nz_q     <= acks_nz_d;
      rx_expl_nz_q  <= rx_expl_nz_d;
      // flits sent in the Sequence Number Handshake Phase (§4.2.3.4.2.1.2: Recovery after 256 / 512)
      if (tx_phase_d != PH_SEQ) seq_cnt_q <= '0;
      else if (build && seq_cnt_q != '1) seq_cnt_q <= seq_cnt_q + 10'd1;
      head_q        <= head_d;
      cnt_q         <= cnt_d;
      rp_q          <= rp_d;
      head_seq_q    <= head_seq_d;
      rx_phase_q    <= rx_phase_d;
      rx_idle_run_q <= rx_idle_run_d;
      NEXT_EXP_q    <= NEXT_EXP_d;
      IMPLICIT_q    <= IMPLICIT_d;
      NAK_SCHED_q   <= NAK_SCHED_d;
      NWA_q         <= NWA_d;
      NIE_q         <= NIE_d;
      NAK_SEL_q     <= NAK_SEL_d;
      rx_run_q      <= rx_run_d;
      third_q       <= third_d;
      STORE_q       <= STORE_d;
      // the flit decided this clock is built next clock
      bld_q <= build;
      if (build) begin
        bld_idle_q    <= tx_phase_d == PH_IDLE;
        bld_payload_q <= b_payload;
        bld_new_q     <= b_new;
        lw_prev_q     <= last_wire_q;
        bld_prior_q   <= prior_q;
        bld_cmd_q     <= b_cmd;
        bld_seq_q     <= b_seq;
        bld_dllp_q    <= dllp_i;
        bld_tlp_q     <= b_new ? tx_tlp_i : (b_payload ? mem[b_idx] : '0);
      end else if (idle_hs_i) begin
        bld_payload_q <= 1'b0;  // the waiting flit is replaced by an IDLE Flit (and resent, see above)
        bld_new_q     <= 1'b0;
      end
      // an IDLE Flit is loaded while LinkUp = 0 and when the IDLE Flit Handshake Phase starts again
      // (a Payload Flit decided before Recovery is sent again from the TX Retry Buffer, see above)
      if (!link_up_i || idle_hs_i) tx_flit_o <= {idle_tail_i, 1936'b0};
      else if (bld_q) tx_flit_o <= bld_idle_q ? {idle_tail_i, 1936'b0} : {ecc_tx, crc_tx, body};
      rx_dllp_valid_o <= dllp_v;
      rx_ofc_valid_o  <= ofc_v;
      rx_fi2_o        <= fi2;
      if (dllp_v || ofc_v) rx_dllp_o <= r_dlp_q.dllp_payload;
    end
  end

  assign tx_tlp_ready_o = push;
  assign dllp_take_o = build && tx_phase_d != PH_IDLE;
  assign retry_empty_o = cnt_q == '0;
  assign phase_o = tx_phase_q;
  assign ev_replay_o = ev_replay;
  assign ev_timeout_o = ev_timeout;
  assign ev_nak_tx_o = build && (b_cmd == CMD_NAK || b_cmd == CMD_SNAK) && tx_phase_d != PH_IDLE;
  assign ev_sel_nak_o = ev_snak;
  assign ev_sel_replay_o = ev_srep;
  assign ev_rx_invalid_o = r_v_q && rx_phase_q && !(r_ok_q && r_dlp_q.flit_usage inside {2'd0, 2'd1});
  assign ev_protocol_err_o = ev_perr;
  assign rollover_o = ev_roll;
  // §4.2.3.4.2.1.2: still in this phase after sending 256 flits (1b/1b: 512): seq_cnt_q counts decided
  // flits, so the 257th (513th) decision means 256 (512) were taken by the MAC
  assign seq_tmo_o = build && tx_phase_d == PH_SEQ && seq_cnt_q == (r64 ? 10'd512 : 10'd256);

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_flit_link.sby). CRC / FEC are black boxes there, so the
  // properties hold for any flit check result. ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);

  function automatic logic seq_ok(input logic [9:0] s);  // a Flit Sequence Number: 1..1023
    seq_ok = s != 10'd0;
  endfunction

  // ---- buffer and sequence-number invariants (§4.2.3.4.2.1 Flags and Counters)
  always_comb begin
    if (rst_n) begin
      assert (cnt_q <= (AW + 1)'(DEPTH));
      assert (rp_q <= cnt_q);
      if (RIP_q) assert (rp_q < cnt_q);
      assert (seq_ok(NEXT_TX_q) && seq_ok(ACKD_q) && seq_ok(head_seq_q) && seq_ok(NEXT_EXP_q));
      assert (seq_ok(TX_ACKNAK_q) && seq_ok(last_wire_q) && seq_ok(lw_prev_q));
      assert (tx_phase_q != 2'd3);
      // the TX Retry Buffer holds exactly the flits after ACKD_FLIT_SEQ_NUM, up to NEXT_TX - 1
      assert (head_seq_q == sadd(ACKD_q, 10'd1));
      assert (sadd(head_seq_q, 10'(cnt_q)) == NEXT_TX_q || (cnt_q == 0 && head_seq_q == NEXT_TX_q));
      // a new TLP is taken only in DL_Active with room in the buffer
      if (push) assert (tx_tlp_valid_i && dl_active_i && 32'(cnt_q) < DEPTH + 1);
    end
  end

  // a flit is not taken in the clock in which the LTSSM enters Configuration.Idle or Recovery.Idle: TS are sent then
  always_comb assume (!(idle_hs_i && tx_take_i));

  // ---- numbers on transmitted flits
  always_comb begin
    if (rst_n && link_up_i && build && tx_phase_d != PH_IDLE) begin
      if (b_new) assert (b_own == NEXT_TX_q);                       // new Payload Flit: NEXT_TX
      if (!b_payload && b_cmd == CMD_EXPL) assert (b_own == sdec(NEXT_TX_d));  // NOP: NEXT_TX - 1
      if (b_cmd != CMD_EXPL) assert (b_seq == TX_ACKNAK_d);         // Ack / Nak flits carry TX_ACKNAK
      // implementation rule: a Payload Flit with an implicit number follows the last one sent
      if (b_payload && b_cmd != CMD_EXPL) assert (b_own == sadd(last_wire_q, 10'd1));
      if (tx_phase_d == PH_SEQ && CE_q < 3'd3 && tx_phase_q == PH_SEQ) assert (b_cmd == CMD_EXPL);
    end
  end

  // ---- IDLE Flit Handshake entered again with Configuration.Idle / Recovery.Idle (§4.2.3.4.2.1.1):
  // both directions back in that phase, the next flit loaded is an IDLE Flit, and no Payload Flit
  // is noted as the prior flit; Recovery is requested from the Sequence Number Handshake only
  logic f_hs_q;
  logic [8*14-1:0] f_tail_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_hs_q   <= 1'b0;
      f_tail_q <= '0;
    end else begin
      f_hs_q   <= idle_hs_i;
      f_tail_q <= idle_tail_i;
    end
  end
  always_comb begin
    if (rst_n && f_hs_q) begin
      assert (tx_phase_q == PH_IDLE && !rx_phase_q && !prior_q && CE_q == 0 && CN_q == 0);
`ifndef P6_F_NO_DATA
      assert (tx_flit_o == {f_tail_q, 1936'b0});
`endif
    end
    if (rst_n && seq_cnt_q != 0) assert (tx_phase_q == PH_SEQ);
    if (rst_n && seq_tmo_o) assert (link_up_i && tx_phase_q == PH_SEQ && !idle_hs_i);
  end

  // ---- receive: accepted flits are consecutive and valid Payload Flits
  always_comb begin
    if (rst_n && link_up_i) begin
      if (bop == BUF_PUSH) assert (NEXT_EXP_d == sadd(NEXT_EXP_q, 10'd1));
      else if (bop == BUF_FILL) assert (NEXT_EXP_d == STORE_q && !NAK_SCHED_d);
      else assert (NEXT_EXP_d == NEXT_EXP_q);
      if (bop inside {BUF_PUSH, BUF_FILL, BUF_STORE} || bop_wr)
        assert (r_v_q && r_ok_q && r_dlp_q.flit_usage == FLIT_USAGE_PAYLOAD);
      // each flit written has the number of its slot
      if (bop inside {BUF_PUSH, BUF_FILL}) assert (IMPLICIT_d == NEXT_EXP_q);
      if (bop == BUF_STORE) assert (IMPLICIT_d == STORE_q);
      if (bop == BUF_HOLE && bop_wr) assert (IMPLICIT_d == sadd(NEXT_EXP_q, 10'd1));
      // operations the buffer allows (assumed in p6_flit_rx_buf.sby)
      if (bop == BUF_PUSH) assert (!u_rx_buf.hole_q && !buf_full);
      if (bop == BUF_HOLE) assert (!u_rx_buf.hole_q && buf_free >= (RAW + 1)'(2));
      if (bop == BUF_STORE) assert (u_rx_buf.hole_q && !buf_full);
      if (bop == BUF_FILL) assert (u_rx_buf.hole_q);
    end
    // Nak Schedule 6: an invalid flit while a Selective Nak is outstanding changes it to a Standard Nak at once
    if (rst_n && link_up_i && !idle_hs_i && r_v_q && rx_phase_q && NAK_SCHED_q && NAK_SEL_q && !r_ok_q)
      assert (NAK_SCHED_d && !NAK_SEL_d && bop == BUF_PURGE && NEXT_EXP_d == NEXT_EXP_q);
    if (rst_n) begin
      assert (seq_ok(STORE_q));
      // the hole is there exactly while a Selective Nak is outstanding, and the stored flits are those numbered
      // NEXT_EXP + 1 .. STORE - 1
      assert (u_rx_buf.hole_q == (NAK_SCHED_q && NAK_SEL_q));
      assert (u_rx_buf.used <= (RAW + 1)'(RX_DEPTH));
      assert ((RAW + 1)'(u_rx_buf.wp_q - u_rx_buf.rd_q) <= u_rx_buf.used);
      assert (u_rx_buf.hole_q == (u_rx_buf.sp_q != u_rx_buf.wp_q));
      if (u_rx_buf.hole_q) assert (ssub(STORE_q, NEXT_EXP_q) == 10'((RAW + 1)'(u_rx_buf.sp_q - u_rx_buf.wp_q)));
      // number 0 (no Explicit flit seen yet) exists only while the first flit is still expected
      if (IMPLICIT_q == 0) assert (!NIE_q && NEXT_EXP_q == 10'd1);
      assert (TX_ACKNAK_q == sdec(NEXT_EXP_q));  // so "not duplicate and not bad" means the next flit in order
      if (NAK_SCHED_q) assert (!NWA_q);
      if (RIP_q && rip_sel_q) assert (rp_q < cnt_q);
      if (b_cmd == CMD_SNAK && build) assert (NAK_SCHED_d && NAK_SEL_d);
    end
  end

  // ---- TX Retry Buffer data integrity: while the flit numbered f_s is unacknowledged, its slot
  // holds the TLP bytes it was sent with, and a replay of it sends those bytes (DW f_w of the 59, chosen freely).
  logic [9:0] f_s;
  logic [5:0] f_w;
  always_ff @(posedge clk) begin
    f_s <= f_s;  // arbitrary constants (no reset)
    f_w <= f_w;
  end
  always_comb assume (f_w < 6'd59);
`ifndef P6_F_NO_DATA                       // the TLP bytes: task prove only, the other tasks leave the wide data out
  logic f_has, f_chk, f_in_d;
  logic [31:0] f_data;
  assign f_in_d = 32'(ssub(f_s, head_seq_d)) < 32'(cnt_d);
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_has  <= 1'b0;
      f_chk  <= 1'b0;
      f_data <= '0;
    end else begin
      f_chk <= build && b_payload && !b_new && b_own == f_s && f_has && link_up_i;
      if (push && b_own == f_s) begin
        f_has  <= 1'b1;
        f_data <= tx_tlp_i[32*f_w+:32];
      end else if (!f_in_d || !link_up_i) f_has <= 1'b0;
    end
  end
  always_comb begin
    if (rst_n) begin
      if (f_has) begin
        assert (32'(ssub(f_s, head_seq_q)) < 32'(cnt_q));
        assert (mem[head_q+AW'(ssub(f_s, head_seq_q))][32*f_w+:32] == f_data);
      end
      if (f_chk) assert (bld_tlp_q[32*f_w+:32] == f_data);
    end
  end
`endif

`ifndef P6_F_NO_DATA
  // ---- the flit on the wire has what was decided for it: every DLP field, the TLP bytes (DW f_w), CRC
  // and ECC.
  // Byte 236 first (Figure 4-37): usage, prior flit, DLLP kind, command, number; then the DLLP, DLLP byte 0 first
  logic f_b1, f_b2, f_bprior;
  logic [47:0] f_dlp1, f_dlp2;
  logic [31:0] f_tl1, f_tl2;
  logic [111:0] f_chk2;
  logic [47:0] f_wdlp;
  always_comb for (int i = 0; i < 6; i++) f_wdlp[47-8*i-:8] = tx_flit_o[8*(236+i)+:8];
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_b1     <= 1'b0;
      f_b2     <= 1'b0;
      f_bprior <= 1'b0;
    end else begin
      f_b1 <= build && tx_phase_d != PH_IDLE && !idle_hs_i && link_up_i;
      f_b2 <= f_b1 && !idle_hs_i && link_up_i;
      if (!link_up_i || idle_hs_i) f_bprior <= 1'b0;
      else if (build && tx_phase_d != PH_IDLE) f_bprior <= b_payload;
    end
  end
  always_ff @(posedge clk) begin
    f_dlp1 <= {1'b0, b_payload, f_bprior, 1'b0, b_cmd, b_seq, dllp_i};
    f_tl1  <= !b_payload ? '0 : b_new ? tx_tlp_i[32*f_w+:32] : mem[b_idx][32*f_w+:32];
    f_dlp2 <= f_dlp1;
    f_tl2  <= f_tl1;
    f_chk2 <= {ecc_tx, crc_tx};
  end
  always_comb begin
    if (rst_n && f_b1) assert (bld_q && !bld_idle_q);
    if (rst_n && f_b2) begin
      assert (f_wdlp == f_dlp2);
      assert (tx_flit_o[32*f_w+:32] == f_tl2);
      assert (tx_flit_o[8*242+:112] == f_chk2);
    end
    if (rst_n && f_past) assert (prior_q == f_bprior);
  end
`endif

  // ---- the command: Ack, or the Nak that is due (§4.2.3.4.2.1.3); a NOP Flit only if there is nothing else to send
  logic f_none;
  assign f_none = !(RIP_q && rp_q < cnt_q) && !(tx_tlp_valid_i && dl_active_i && 32'(cnt_q) < DEPTH);
  always_comb begin
    if (rst_n && link_up_i && !idle_hs_i && build && tx_phase_d != PH_IDLE) begin
      if (b_cmd != CMD_EXPL) assert (b_cmd == (!NAK_SCHED_d ? 2'd1 : NAK_SEL_d ? 2'd3 : 2'd2));
      if (!r_v_q && !b_payload && b_cmd == CMD_EXPL) assert (f_none || ev_replay);
      if (!r_v_q && !b_payload && b_cmd != CMD_EXPL && !RIP_q && last_wire_q == sdec(NEXT_TX_q)) assert (f_none);
    end
  end

  // ---- a flit that is not acknowledged is sent again: by a Nak for it, or by the replay timer (§4.2.3.4.2.1.7)
  logic f_nak;                              // a good flit with a Nak for the flit before the oldest one kept
  assign f_nak = r_v_q && rx_phase_q && r_ok_q && r_dlp_q.flit_usage == FLIT_USAGE_IDLE_OR_NOP
      && r_dlp_q.replay_cmd[1] &&
                 r_dlp_q.seq_num == ACKD_q;
  always_comb begin
    if (rst_n && link_up_i) begin
      if (f_nak && cnt_q != '0 && !idle_hs_i && !tx_take_i && !nig_on_q) assert (RS_d || RIP_d);
      if (f_nak && cnt_q != '0 && !idle_hs_i && !tx_take_i && !RS_q && !RIP_q && RS_d)
        assert (TX_REPLAY_d == head_seq_q && rs_sel_d == (r_dlp_q.replay_cmd == 2'd3));
    end
    if (rst_n && !RS_q && !RIP_q) assert (32'(RTO_q) < REPLAY_TIMEOUT);
    if (rst_n && cnt_q == '0) assert (retry_empty_o);
  end

`ifndef P6_F_NO_DATA
  // ---- a received flit is good only with the right CRC and no uncorrectable FEC group; its DLLP goes up unchanged
  logic f_rv, f_good, f_dv;
  logic [47:0] f_rdlp;
  logic [31:0] f_rtl, f_dllp;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_rv <= 1'b0;
      f_dv <= 1'b0;
    end else begin
      f_rv <= rx_flit_valid_i;
      f_dv <= f_rv && f_good && rx_phase_q && link_up_i && f_rdlp[47:46] < 2'd2 && !f_rdlp[44] && (f_rdlp != '0
          || r_tlp_q != '0) &&
              !(buf_full && !(NAK_SCHED_q && NAK_SEL_q) && f_rdlp[46]);
    end
  end
  always_ff @(posedge clk) begin
    if (rx_flit_valid_i) begin
      f_good <= unc == '0 && crc_rx == corr[8*242+:64];
      f_rtl  <= corr[32*f_w+:32];
      for (int i = 0; i < 6; i++) f_rdlp[47-8*i-:8] <= corr[8*(236+i)+:8];
    end
    f_dllp <= f_rdlp[31:0];
  end
  always_comb begin
    if (rst_n && f_past) begin
      assert (r_v_q == f_rv && ev_rx_invalid_o == (f_rv && rx_phase_q && !(f_good && !f_rdlp[47])));
      if (f_rv) assert (r_ok_q == f_good && 48'(r_dlp_q) == f_rdlp && r_tlp_q[32*f_w+:32] == f_rtl);
      if (f_rv && !f_good && rx_phase_q && link_up_i) assert (!dllp_v && !ofc_v && !fi2);
      if (f_dv) assert (rx_dllp_valid_o && rx_dllp_o == f_dllp);
      if (rx_dllp_valid_o) assert (f_dv);
    end
  end
`endif

`ifdef P6_F_CTRL                           // task ctrl
  // ---- sequence numbers, with a second definition of the arithmetic: 1 .. 1023, then 1 again (General Rules)
  function automatic logic [9:0] f_inc(input logic [9:0] a);
    f_inc = a == 10'd1023 ? 10'd1 : a + 10'd1;
  endfunction
  logic [9:0] f_a, f_b, f_diff, f_sum;       // any two numbers
  always_ff @(posedge clk) begin
    f_a <= f_a;
    f_b <= f_b;
  end
  assign f_diff = ssub(f_a, f_b);
  assign f_sum = sadd(f_a, f_b);
  always_comb begin
    if (f_a != '0 && f_b != '0) begin
      assert (f_diff < 10'd1023 && (12'(f_b) + 12'(f_diff) == 12'(f_a)
          || 12'(f_b) + 12'(f_diff) == 12'(f_a) + 12'd1023));
      assert (f_inc(sdec(f_a)) == f_a);
      if (f_b < 10'd1023)
        assert (f_sum != '0 && (12'(f_sum) == 12'(f_a) + 12'(f_b) || 12'(f_sum) + 12'd1023 == 12'(f_a) + 12'(f_b)));
    end
    if (rst_n && link_up_i) begin
      assert (NEXT_TX_d == (push ? f_inc(NEXT_TX_q) : NEXT_TX_q));
      if (bop == BUF_PUSH) assert (NEXT_EXP_d == f_inc(NEXT_EXP_q));
    end
    if (rst_n) assert (f_inc(TX_ACKNAK_q) == NEXT_EXP_q && f_inc(ACKD_q) == head_seq_q);
  end

  // ---- 256 flits (1b/1b: 512) sent in the Sequence Number Handshake Phase ask for Recovery, once, with the last one
  // taken
  // (§4.2.3.4.2.1.2). f_seqw: the flit waiting in tx_flit_o was decided in that phase; f_sent: those the MAC has taken
  logic f_seqw;
  logic [10:0] f_sent;
  logic [3:0] f_rate;
  always_ff @(posedge clk) f_rate <= rate_i;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_seqw <= 1'b0;
      f_sent <= '0;
    end else if (!link_up_i || idle_hs_i || tx_phase_d != PH_SEQ) begin
      f_seqw <= 1'b0;
      f_sent <= '0;
    end else if (tx_take_i) begin
      f_seqw <= 1'b1;
      if (f_seqw && f_sent != '1) f_sent <= f_sent + 11'd1;
    end
  end
  always_comb begin
    // the rate changes only in Recovery, outside this phase
    if (f_past && tx_phase_q == PH_SEQ) assume (rate_i == f_rate);
    if (rst_n && f_past) begin
      if (seq_cnt_q != '0) assert (f_seqw);
      if (f_seqw)
        assert (tx_phase_q == PH_SEQ && (32'(f_sent) + 1 == 32'(seq_cnt_q) || (seq_cnt_q == '1 && f_sent >= 11'd1022)));
      else assert (f_sent == '0);
      assert (seq_tmo_o == (link_up_i && !idle_hs_i && tx_take_i && tx_phase_d == PH_SEQ && f_seqw
                            && 32'(f_sent) + 1 == (rate_i == 4'd5 ? 512 : 256)));
    end
  end

  // ---- the phase ends after 9 Explicit flits and 3 Acks after an Explicit flit received, all with a number that is
  // not 0
  logic [3:0] f_nex;
  logic [1:0] f_nak3;
  logic f_rexp;
  logic f_rexp_d;
  assign f_rexp_d = f_rexp || (r_v_q && rx_phase_q && r_ok_q && r_dlp_q.flit_usage < 2'd2 && r_dlp_q.replay_cmd == 2'd0
                               && r_dlp_q.seq_num != '0
                               && !(buf_full && !(NAK_SCHED_q && NAK_SEL_q)
                                   && r_dlp_q.flit_usage == FLIT_USAGE_PAYLOAD));
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_nex  <= '0;
      f_nak3 <= '0;
      f_rexp <= 1'b0;
    end else if (!link_up_i || idle_hs_i) begin
      f_nex  <= '0;
      f_nak3 <= '0;
      f_rexp <= 1'b0;
    end else begin
      f_rexp <= f_rexp_d;
      if (build && tx_phase_d != PH_IDLE) begin
        if (b_cmd == 2'd0 && b_seq != '0 && f_nex != '1) f_nex <= f_nex + 4'd1;
        if (b_cmd == 2'd1 && f_rexp_d && f_nak3 != '1) f_nak3 <= f_nak3 + 2'd1;
      end
    end
  end
  always_comb begin
    if (rst_n && f_past) begin
      assert (expl_nz_q == f_nex && acks_nz_q == f_nak3 && rx_expl_nz_q == f_rexp);
      if (tx_phase_q == PH_NORMAL) assert (f_nex >= 4'd9 && f_nak3 == 2'd3);
      if (tx_phase_q == PH_SEQ) assert (!(f_nex >= 4'd9 && f_nak3 == 2'd3));
    end
  end

  // ---- REPLAY_NUM: replays since the last progress, +1 each at 64 GT/s and for a Selective Replay, else +2; at 7 (6
  // or more
  // up to 32 GT/s) the next one is not made: Recovery (§4.2.3.4.2.1.7). f_starts: replays made since the last progress
  logic [3:0] f_num, f_num_d, f_lim;         // f_num_d: with the Ack or Nak of this clock
  logic [2:0] f_starts, f_starts_d;
  assign f_num_d = ACKD_d != ACKD_q ? '0 : f_num;
  assign f_starts_d = ACKD_d != ACKD_q ? '0 : f_starts;
  assign f_lim = rate_i == 4'd5 ? 4'd7 : 4'd6;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_num    <= '0;
      f_starts <= '0;
    end else if (!link_up_i) begin
      f_num    <= '0;
      f_starts <= '0;
    end else if (rollover_o) begin
      f_num    <= {1'b0, 3'(f_num_d + (rate_i == 4'd5 ? 4'd1 : 4'd2))};
      f_starts <= '0;
    end else begin
      f_num    <= f_num_d + (!ev_replay_o ? 4'd0 : rate_i == 4'd5 || ev_sel_replay_o ? 4'd1 : 4'd2);
      f_starts <= f_starts_d + 3'(ev_replay_o);
    end
  end
  always_comb begin
    if (rst_n && f_past) begin
      assert (4'(REPLAY_NUM_q) == f_num && 4'(f_starts) <= f_num);
      if (link_up_i) begin
        if (ev_replay_o) assert (f_num_d < f_lim && !rollover_o);
        if (rollover_o) assert (f_num_d >= f_lim);
        // Rule 2 (rollover) does not end the replay that is scheduled: it stays, with its type and its first flit, and starts
        // later like any other (f_late below). Only its start ends it, or that its flit is not in the buffer any more
        if (rollover_o) assert (RS_d && !ev_replay_o);
        if (rollover_o && !ev_timeout_o && RS_q && !r_v_q) assert (rs_sel_d == rs_sel_q && TX_REPLAY_d == TX_REPLAY_q);
        if (RS_q && !RS_d) assert (ev_replay_o || (rs_sel_d && (TX_REPLAY_d == '0 ||
                                                   32'(ssub(TX_REPLAY_d, f_inc(ACKD_d))) + 32'(push) >= 32'(cnt_d))));
        // a replay that is scheduled starts, or asks for Recovery, on the first flit that may be Explicit
        if (tx_take_i && !idle_hs_i && RS_q && !RIP_q && !r_v_q && tx_phase_q == PH_NORMAL && CE_q == '0 && CN_q == '0)
          assert (ev_replay_o || rollover_o || (rs_sel_q && (!RS_d || ev_timeout_o)));
      end
    end
  end


  // ---- an IDLE Flit (all bytes 0) has no number: it causes no Nak, ends none, and nothing is expected or stored
  // because of
  // it, also right after a damaged flit (NAK_WITHDRAWAL_ALLOWED = 1)
  logic f_idle;
  assign f_idle = r_v_q && rx_phase_q && r_ok_q && r_tlp_q == '0 && r_dlp_q == '0;
  always_comb begin
    if (rst_n && link_up_i && f_idle) begin
      assert (NAK_SCHED_d == NAK_SCHED_q && NAK_SEL_d == NAK_SEL_q && TX_ACKNAK_d == TX_ACKNAK_q);
      assert (NEXT_EXP_d == NEXT_EXP_q && IMPLICIT_d == IMPLICIT_q && STORE_d == STORE_q && bop == BUF_NONE);
      if (tx_phase_q != PH_NORMAL) assert (NWA_d == NWA_q);       // else Flit Discard 2
    end
  end

  // ---- a scheduled replay starts with the 6th flit at the latest, also while Naks are sent, if none is in progress.
  // f_late: flits decided since it was scheduled; f_left: the most that can still come before it, from the runs of
  // Explicit and Nak flits
  logic [3:0] f_late, f_left;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_late <= '0;
    else if (!link_up_i || idle_hs_i || !RS_q || RIP_q || rollover_o || ev_timeout_o
        || tx_phase_q == PH_IDLE) f_late <= '0;
    else if (tx_take_i && f_late != '1) f_late <= f_late + 4'd1;
  end
  always_comb begin
    if (tx_phase_q == PH_SEQ) f_left = CE_q == 3'd0 ? 4'd0 : CE_q == 3'd1 ? 4'd5 : CE_q == 3'd2 ? 4'd4 : 4'd3;
    else if (CE_q >= 3'd3) f_left = 4'd3;
    else if (CE_q == 3'd2) f_left = 4'd4;
    else f_left = CN_q == 3'd1 ? 4'd2 : CN_q == 3'd2 ? 4'd1 : 4'd0;
    if (rst_n && f_past && RS_q && !RIP_q && tx_phase_q != PH_IDLE) assert (5'(f_late) + 5'(f_left) <= 5'd5);
    if (rst_n && f_past && tx_phase_q != PH_IDLE && CE_q != '0) assert (CN_q == '0);
  end
`endif

`ifdef P6_F_ORDER                          // task order
  // ---- no Payload Flit is left out. f_due: flit f_s has to go out before any new one, because a Standard Replay that
  // includes it has started, or because the LTSSM left L0 before it was sent
  logic f_due, f_wt, f_sent_s;
  logic [9:0] f_pos, f_pos_d, f_own1;
  assign f_pos = ssub(f_s, head_seq_q);
  assign f_pos_d = ssub(f_s, head_seq_d);
  logic f_wp, f_wn;                          // a Payload Flit waits in tx_flit_o or is being built; it is a new one
  assign f_wt = f_wp && f_own1 == f_s;
  assign f_sent_s = build && b_payload && b_own == f_s;
  always_ff @(posedge clk) if (build) f_own1 <= b_own;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) {f_wp, f_wn} <= '0;
    else if (!link_up_i || idle_hs_i) {f_wp, f_wn} <= '0;
    else if (build) {f_wp, f_wn} <= {b_payload, b_new};
  end
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_due <= 1'b0;
    else if (!link_up_i || 32'(f_pos_d) >= 32'(cnt_d) || f_s == '0) f_due <= 1'b0;
    else if (idle_hs_i && f_wt) f_due <= 1'b1;
    else if (f_sent_s) f_due <= 1'b0;
    else if (ev_replay_o && !ev_sel_replay_o) f_due <= 1'b1;
  end
  // The flit to replay is the oldest one kept, or it was acknowledged since: then its number is behind the buffer.
  // Assumed:
  // it is less than 512 flits behind (a scheduled replay starts within 6 flits, only a Recovery can delay it)
  logic [9:0] f_beh;
  assign f_beh = ssub(NEXT_TX_q, TX_REPLAY_q);
  always_comb begin
    if (rst_n && RS_q && TX_REPLAY_q != '0) begin
      assert (f_beh >= 10'(cnt_q));
      assume (f_beh < 10'd512);
    end
  end
  always_comb begin
    if (rst_n && f_past) begin
      if (f_due) assert (f_s != '0 && 32'(f_pos) < 32'(cnt_q) && RIP_q && f_pos >= 10'(rp_q));
      if (f_due && rip_sel_q) assert (f_pos == 10'(rp_q));      // a Selective Replay is one flit
      if (f_wp && !f_wn && rip_sel_q) assert (!RIP_q);
      if (f_due) assert (!push || !(32'(f_pos_d) < 32'(cnt_q)));
      if (f_wp) assert (bld_payload_q && !bld_idle_q && bld_new_q == f_wn);
      if (!f_wp && bld_payload_q && !bld_idle_q) assert (cnt_q == '0 && !RIP_q);    // left over from before LinkUp = 0
      if (f_wp && f_wn) assert (!RIP_q && f_own1 == sdec(NEXT_TX_q));
      if (f_wp && !f_wn && 32'(ssub(f_own1, head_seq_q)) < 32'(cnt_q))
        assert (rp_q != '0 && ssub(f_own1, head_seq_q) == 10'(rp_q) - 10'd1);
    end
  end
`endif
`endif

endmodule
