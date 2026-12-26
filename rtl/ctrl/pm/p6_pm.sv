// Power management of an Upstream Port (§5.2, §5.3, §5.4.1.3): when the Link goes to L1 or L2/L3 Ready and back, and
// the PME messages.
//
//   S_ACT  normal operation. A negotiation is started for one of three reasons:
//            L23   after PME_TO_Ack was sent and acknowledged (§5.3.3.2.1)
//            PM    the Function is in D3Hot (§5.3.2.1), except while a PM_PME waits to be served (§5.3.3.3)
//            ASPM  ASPM L1 is enabled and nothing was sent for T_ASPM µs (§5.4.1.3.1); after a
//                  PM_Active_State_Nak not before 10 µs in L0
//   S_BLK  no new TLP goes to the flit layer; wait for the last Ack and for the credits of the largest TLP
//   S_REQ  the request DLLP in every flit, but each fourth flit has an UpdateFC, until PM_Request_Ack (or, for ASPM,
//          PM_Active_State_Nak) arrives
//   S_ENT  the LTSSM sends its EIOS and waits for the partner's
//   S_LOW  L1 or L2. A TLP to send wakes L1 up
// A TLP that shows up after the first request waits until the Link was in L1 (§5.4.1.3.1). If Recovery interrupts a
// negotiation, it starts again with the request DLLPs (§5.2: must_q).
//
// PM_PME (§5.3.3.5): sent when PME_Status and PME_En are 1, again every 100 ms until software clears PME_Status.
// PME_Turn_Off: no PM_PME any more, PME_TO_Ack goes out, then L2/L3 Ready.
module p6_pm
  import p6_fields_pkg::*;
#(
    parameter int unsigned T_ASPM   = 4,       // µs without a TLP before ASPM L1
    parameter bit          FAST_SIM = 1'b0     // PME service timeout 100 µs instead of 100 ms
) (
    input  logic        clk,
    input  logic        rst_n,           // with the Transaction Layer (Physical LinkUp = 0)
    input  logic [3:0]  rate_i,          // PIPE Rate code
    // Link
    input  logic        in_l0_i,
    input  logic        in_low_i,        // LTSSM in L1 or L2
    input  logic        normal_i,        // Normal Flit Exchange and DL_Active
    input  logic        tl_pend_i,       // a TLP waits anywhere in front of the flit layer
    input  logic        retry_empty_i,   // every Payload Flit is acknowledged
    input  logic        busy_i,          // a width change (L0p) is in progress
    input  logic        credits_ok_i,    // credits for the largest TLP of every type
    input  logic        rx_dllp_valid_i,
    input  logic [7:0]  rx_dllp_i,       // DLLP type
    input  logic        dllp_take_i,     // the DLLP offered now goes into a flit
    output logic        block_o,         // no new Payload Flit
    output logic        dllp_ov_o,       // dllp_o instead of the DLLP of the Data Link Layer
    output logic [31:0] dllp_o,
    output logic [1:0]  low_o,           // to the LTSSM: {L2, L1}
    output logic        wake_o,
    // configuration space
    input  logic        aspm_l1_i,
    input  logic        d3_i,
    input  logic        pme_en_i,
    input  logic        pme_sts_i,
    // messages received (pulses)
    input  logic        nak_i,           // PM_Active_State_Nak
    input  logic        turn_off_i,      // PME_Turn_Off
    // messages to send: PM_PME, PME_TO_Ack
    output logic        msg_valid_o,
    input  logic        msg_ready_i,
    output logic        msg_ack_o        // 1: PME_TO_Ack, 0: PM_PME
);

  typedef enum logic [2:0] {
    S_ACT = 3'd0,
    S_BLK = 3'd1,
    S_REQ = 3'd2,
    S_ENT = 3'd3,
    S_LOW = 3'd4
  } st_t;
  typedef enum logic [1:0] {
    K_ASPM = 2'd0,
    K_PM   = 2'd1,
    K_L23  = 2'd2
  } kind_t;

  // ---- 1 µs time base
  logic [9:0] pre_q, per;
  logic us;
  assign per = rate_i == 4'd5 ? 10'd999 : rate_i == 4'd4 ? 10'd499 : 10'd62;
  assign us = pre_q >= per;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) pre_q <= '0;
    else pre_q <= us ? '0 : pre_q + 10'd1;
  end

  st_t st_q;
  kind_t kind_q;
  logic must_q;                 // a request was sent and the negotiation was interrupted
  logic [1:0] mix_q;            // every fourth flit: UpdateFC
  logic quiet;                  // nothing to send, everything acknowledged
  logic [5:0] settle_q;         // clocks of quiet
  logic [7:0] idle_q;           // µs of quiet
  logic [3:0] nak_q;            // µs in L0 until ASPM L1 may be asked for again
  logic off_q, ack_q, sent_q;   // PME_Turn_Off received; PME_TO_Ack handed over; PM_PME sent and not served yet
  logic [16:0] pme_t_q;         // µs since PM_PME was sent
  logic hold_pme;

  assign quiet = in_l0_i && normal_i && !tl_pend_i && retry_empty_i && !msg_valid_o && !busy_i;
  assign hold_pme = pme_en_i && pme_sts_i && !off_q;

  logic is_ack, refused;
  assign refused = kind_q == K_ASPM && nak_i;
  assign is_ack = rx_dllp_valid_i && rx_dllp_i == DLLP_TYPE_PM_REQUEST_ACK;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      st_q     <= S_ACT;
      kind_q   <= K_ASPM;
      must_q   <= 1'b0;
      mix_q    <= '0;
      settle_q <= '0;
      idle_q   <= '0;
      nak_q    <= '0;
    end else begin
      if (!quiet || st_q != S_ACT) begin
        settle_q <= '0;
        idle_q   <= '0;
      end else begin
        if (settle_q != '1) settle_q <= settle_q + 6'd1;
        if (us && idle_q != '1) idle_q <= idle_q + 8'd1;
      end
      if (nak_q != '0 && us && in_l0_i) nak_q <= nak_q - 4'd1;
      if (dllp_take_i) mix_q <= mix_q + 2'd1;
      case (st_q)
        S_ACT: begin
          must_q <= 1'b0;
          if (quiet && settle_q == '1) begin
            if (off_q && ack_q) begin
              kind_q <= K_L23;
              st_q   <= S_BLK;
            end else if (d3_i && !hold_pme && !off_q) begin
              kind_q <= K_PM;
              st_q   <= S_BLK;
            end else if (aspm_l1_i && !hold_pme && !off_q && 32'(idle_q) >= T_ASPM && nak_q == '0) begin
              kind_q <= K_ASPM;
              st_q   <= S_BLK;
            end
          end
        end
        S_BLK: begin
          mix_q <= '0;
          if (must_q && refused) begin       // the answer was still on its way when Recovery started
            nak_q <= 4'd11;
            st_q  <= S_ACT;
          end else if (!must_q && (tl_pend_i || !in_l0_i || busy_i)) st_q <= S_ACT;      // nothing was asked for yet
          else if (in_l0_i && normal_i && retry_empty_i && credits_ok_i) st_q <= S_REQ;
        end
        S_REQ: begin
          if (refused) begin
            nak_q <= 4'd11;                                            // at least 10 µs
            st_q  <= S_ACT;
          end else if (!in_l0_i) begin
            must_q <= 1'b1;
            st_q   <= S_BLK;
          end else if (is_ack) st_q <= S_ENT;
        end
        S_ENT: begin
          if (in_low_i) st_q <= S_LOW;
          else if (!in_l0_i) begin
            must_q <= 1'b1;
            st_q   <= S_BLK;
          end
        end
        default: if (!in_low_i) st_q <= S_ACT;  // S_LOW
      endcase
    end
  end

  assign block_o = st_q != S_ACT;
  assign low_o = {2{st_q == S_ENT}} & (kind_q == K_L23 ? 2'b10 : 2'b01);
  // in L1: a TLP or message to send. L2 is left by the partner only
  assign wake_o = st_q == S_LOW && kind_q != K_L23 && (tl_pend_i || msg_valid_o);
  always_comb begin
    dllp_o = '0;                                // NOP2 while the LTSSM waits for the end of the Data Stream
    dllp_ov_o = st_q == S_ENT;
    if (st_q == S_REQ && mix_q != 2'd3) begin
      dllp_ov_o = 1'b1;
      dllp_o[31:24] = kind_q == K_L23 ? DLLP_TYPE_PM_ENTER_L23 :
                      kind_q == K_PM ? DLLP_TYPE_PM_ENTER_L1 : DLLP_TYPE_PM_AS_REQUEST_L1;
    end
  end

  // ---- PM_PME and PME_TO_Ack
  localparam int unsigned T_PME = FAST_SIM ? 100 : 100_000;   // 100 ms (-5 %, +50 %)
  assign msg_ack_o = off_q;
  assign msg_valid_o = off_q ? !ack_q : (hold_pme && !sent_q);
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      off_q   <= 1'b0;
      ack_q   <= 1'b0;
      sent_q  <= 1'b0;
      pme_t_q <= '0;
    end else begin
      if (turn_off_i) off_q <= 1'b1;
      if (off_q && msg_valid_o && msg_ready_i) ack_q <= 1'b1;
      if (!hold_pme) sent_q <= 1'b0;
      else if (!off_q && msg_valid_o && msg_ready_i) begin
        sent_q  <= 1'b1;
        pme_t_q <= '0;
      end else if (sent_q && us) begin
        pme_t_q <= pme_t_q + 17'd1;
        if (32'(pme_t_q) >= T_PME) sent_q <= 1'b0;             // PME Service Timeout: send it again
      end
    end
  end

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_pm.sby) ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);
  // the LTSSM: L1 / L2 only from L0 and when asked for, L0 and L1 / L2 exclude each other
  logic f_low, f_ask;
  always_ff @(posedge clk) begin
    f_low <= rst_n && in_low_i;
    f_ask <= rst_n && low_o != '0 && in_l0_i;
  end
  always_comb begin
    assume (!(in_l0_i && in_low_i));
    if (in_low_i) assume (f_low || f_ask);
  end
  logic f_rst;
  st_t f_st;
  kind_t f_kind;
  logic f_pend, f_must, f_nak, f_l0;
  always_ff @(posedge clk) begin
    f_rst  <= rst_n;
    f_st   <= st_q;
    f_kind <= kind_q;
    f_pend <= retry_empty_i && credits_ok_i && in_l0_i && normal_i;
    f_must <= must_q;
    f_nak  <= refused;
    f_l0   <= in_l0_i;
  end
  always_comb begin
    if (rst_n) begin
      assert (st_q <= S_LOW && kind_q != 2'd3);
      // a request or an entry only with new TLPs blocked, and never both levels at once
      if (low_o != '0 || dllp_ov_o) assert (block_o);
      assert (low_o != 2'b11);
      // L2/L3 Ready only after PME_TO_Ack went out
      if (kind_q == K_L23 && st_q != S_ACT) assert (off_q && ack_q);
      if (in_low_i) assert (st_q inside {S_ENT, S_LOW});
      if (wake_o) assert (st_q == S_LOW);
    end
    if (rst_n && f_past && f_rst) begin
      if (st_q == S_REQ && f_st != S_REQ) assert (f_st == S_BLK && f_pend);
      if (st_q == S_ENT && f_st != S_ENT) assert (f_st == S_REQ);
      if (f_st == S_BLK && f_must && !f_nak) assert (st_q != S_ACT);   // §5.2: goes on with the request
      if (f_st != S_ACT) assert (kind_q == f_kind);
    end
  end

  // ---- the machine does what it is there for, not only nothing wrong
  logic f_ackd, f_nakd, f_msg, f_low1, f_pmack;
  logic [3:0] f_wait;                      // µs in L0 since PM_Active_State_Nak, up to 15
  logic [7:0] f_idle;                      // µs since there is nothing to send, up to 255
  logic f_go_pm, f_go_l23, f_go_as, f_req_go;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_ackd  <= 1'b0;
      f_nakd  <= 1'b0;
      f_msg   <= 1'b0;
      f_low1  <= 1'b0;
      f_pmack <= 1'b0;
      f_wait  <= 4'd15;
      f_idle  <= '0;
      {f_go_pm, f_go_l23, f_go_as, f_req_go} <= '0;
    end else begin
      f_ackd <= rx_dllp_valid_i && rx_dllp_i == 8'h24;                       // PM_Request_Ack (Table 3-1)
      f_nakd <= nak_i;
      f_low1 <= in_low_i;
      f_pmack <= f_pmack || (msg_valid_o && msg_ready_i && msg_ack_o);       // PME_TO_Ack handed over
      if (nak_i && kind_q == K_ASPM && (st_q == S_REQ || (st_q == S_BLK && must_q))) f_wait <= '0;
      else if (us && in_l0_i && f_wait != '1) f_wait <= f_wait + 4'd1;
      if (!quiet || st_q != S_ACT) f_idle <= '0;
      else if (us && f_idle != '1) f_idle <= f_idle + 8'd1;
      // what may be asked for in this clock, by the rules of pm_arch.md
      f_go_l23 <= st_q == S_ACT && quiet && settle_q == '1 && f_pmack && off_q;
      f_go_pm  <= st_q == S_ACT && quiet && settle_q == '1 && !off_q && d3_i && !(pme_en_i && pme_sts_i);
      f_go_as  <= st_q == S_ACT && quiet && settle_q == '1 && !off_q && !d3_i && aspm_l1_i && !(pme_en_i
          && pme_sts_i) &&
                  32'(f_idle) >= T_ASPM && f_wait >= 4'd11;
      f_req_go <= st_q == S_BLK && in_l0_i && normal_i && retry_empty_i && credits_ok_i && !tl_pend_i && !busy_i &&
                  !(nak_i && must_q && kind_q == K_ASPM);
    end
  end
  logic [1:0] f_ov;                        // flits in a row without an UpdateFC during a request
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_ov <= '0;
    else if (st_q != S_REQ) f_ov <= '0;
    else if (dllp_take_i) f_ov <= dllp_ov_o ? f_ov + 2'd1 : 2'd0;
  end
  always_comb begin
    if (rst_n && f_past && f_rst) begin
      // a negotiation starts when, and only when, one is due, and for the right level
      if (f_st == S_ACT) begin
        assert ((st_q == S_BLK) == (f_go_l23 || f_go_pm || f_go_as));
        if (st_q == S_BLK) assert (kind_q == (f_go_l23 ? K_L23 : f_go_pm ? K_PM : K_ASPM));
      end
      if (f_st == S_BLK && f_req_go) assert (st_q == S_REQ);
      // L1 / L2 only after PM_Request_Ack, and then at once; a Nak ends an ASPM request (§5.4.1.3.1)
      if (f_st == S_REQ && st_q == S_ENT) assert (f_ackd && f_l0);
      if (f_st == S_REQ && f_ackd && f_l0 && !(f_nakd && f_kind == K_ASPM)) assert (st_q == S_ENT);
      if (f_st == S_REQ && f_nakd && f_kind == K_ASPM) assert (st_q == S_ACT);
      if (f_st == S_LOW) assert (st_q == (f_low1 ? S_LOW : S_ACT));
    end
    if (rst_n && f_past) begin
      assert (ack_q == f_pmack);
      // §5.4.1.3.1: ASPM L1 is not asked for again before 10 µs in L0 after a Nak (11 turns of the µs counter)
      if (kind_q == K_ASPM && st_q inside {S_BLK, S_REQ, S_ENT}) assert (f_wait >= 4'd11);
      assert (f_idle == idle_q && (f_wait >= 4'd11 || 4'(nak_q + f_wait) == 4'd11));
      if (f_wait >= 4'd11) assert (nak_q == '0);
      // the DLLP is the one for the level; an UpdateFC goes out between them
      if (st_q == S_REQ && dllp_ov_o)
        assert (dllp_o == {kind_q == K_L23 ? 8'h21 : kind_q == K_PM ? 8'h20 : 8'h23, 24'd0});             // Table 3-1
      if (st_q == S_ENT) assert (dllp_ov_o && dllp_o == '0);
      assert (f_ov == mix_q || st_q != S_REQ);
      if (st_q == S_REQ && f_ov == 2'd3) assert (!dllp_ov_o);
      if (!(st_q inside {S_REQ, S_ENT})) assert (!dllp_ov_o);
      if (st_q == S_ENT) assert (low_o == (kind_q == K_L23 ? 2'b10 : 2'b01));
      // it wakes the Link in L1 for a TLP or a message, never in L2
      assert (wake_o == (st_q == S_LOW && kind_q != K_L23 && (tl_pend_i || msg_valid_o)));
      // PME_TO_Ack once after PME_Turn_Off; PM_PME while a PME waits, not twice within the service time
      if (off_q) assert (msg_ack_o && msg_valid_o == !f_pmack);
      else assert (!msg_ack_o && msg_valid_o == (pme_en_i && pme_sts_i && !sent_q));
    end
  end
`endif

endmodule
