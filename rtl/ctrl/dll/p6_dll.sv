// Data Link Control and Management State Machine with Data Link Feature Exchange and Flow Control
// initialization for VC0, Flit Mode (§3.2, §3.3, §3.4):
//   DL_Inactive -> DL_Feature -> DL_Init (FC_INIT1 -> FC_INIT2) -> DL_Active
// One DLLP goes into the DLP bytes of every flit: dllp_o is the DLLP for the next flit and advances
// when the flit layer takes it (dllp_take_i).
//   DL_Feature: Data Link Feature DLLP (Feature Ack = Remote Feature Supported Valid)
//   FC_INIT1 / FC_INIT2: InitFC1 / InitFC2 for P, NP, Cpl dedicated, then P, NP, Cpl shared
//   DL_Active: UpdateFC (shared) in every flit, rotating P, NP, Cpl, with the CREDITS_ALLOCATED values
//   from the Transaction Layer (sending more often than §2.6.1.2 requires is allowed)
//   otherwise NOP2
// Credits advertised follow Table 3-2 rows 3/4 (Flit Mode, Scaled Flow Control, one VC, not merged):
// Zero dedicated credits (scale 01b, value 0) and the SHARED_* credits with scale 01b.
// Received UpdateFC DLLPs are passed to the Transaction Layer (rx_upd_*).
module p6_dll
  import p6_fields_pkg::*;
#(
    parameter logic [22:0] FEATURE_SUPPORT = 23'h000001,  // Table 3-1: bit 0 Scaled Flow Control
    parameter logic [7:0]  SHARED_P_HDR    = 8'd32,
    parameter logic [11:0] SHARED_P_DATA   = 12'd256,
    parameter logic [7:0]  SHARED_NP_HDR   = 8'd32,
    parameter logic [11:0] SHARED_NP_DATA  = 12'd4,
    parameter logic [7:0]  SHARED_CPL_HDR  = 8'd32,
    parameter logic [11:0] SHARED_CPL_DATA = 12'd256
) (
    input  logic          clk,
    input  logic          rst_n,
    input  logic          link_up_i,       // Physical LinkUp
    // transmit
    output logic [31:0]   dllp_o,
    input  logic          dllp_take_i,
    // receive (DLLPs from valid flits)
    input  logic          rx_dllp_valid_i,
    input  logic [31:0]   rx_dllp_i,
    input  logic          rx_fi2_i,        // Optimized_Update_FC or a TLP received: sets FI2
    // Transaction Layer credits (CREDITS_ALLOCATED: P, NP, Cpl) and received UpdateFC
    input  logic [2:0][7:0]  fc_alloc_h_i,
    input  logic [2:0][11:0] fc_alloc_d_i,
    output logic          rx_upd_valid_o,
    output dllp_fc_t      rx_upd_o,
    // status
    output logic [2:0]    dl_state_o,      // 0 Inactive, 1 Feature, 2 FC_INIT1, 3 FC_INIT2, 4 Active
    output logic          dl_up_o,         // DL_Up (FC_INIT2 and DL_Active)
    output logic          dl_active_o,
    output logic          remote_feature_valid_o,
    output logic [22:0]   remote_feature_o,
    output dllp_fc_t [5:0] remote_fc_o     // received InitFC values: P, NP, Cpl dedicated, P, NP, Cpl shared
);

  typedef enum logic [2:0] {
    S_INACTIVE = 3'd0,
    S_FEATURE  = 3'd1,
    S_INIT1    = 3'd2,
    S_INIT2    = 3'd3,
    S_ACTIVE   = 3'd4
  } st_t;

  st_t st_q;
  logic [2:0] idx_q;  // InitFC rotation 0..5
  logic [5:0] got_q;  // which InitFC values were recorded (FI1 = all six)
  logic rf_valid_q;
  logic [22:0] rf_q;
  dllp_fc_t [5:0] rfc_q;

  // ---- DLLP to send
  function automatic dllp_fc_t init_fc(input logic [2:0] i, input logic two);
    dllp_fc_t d;
    logic [1:0] t;
    t = 2'(i % 3);  // 0 P, 1 NP, 2 Cpl
    d = '0;
    d.fc_kind = (two ? 4'hC : 4'h4) + 4'(t);  // InitFC1-P = 4h, InitFC2-P = Ch (Table 3-4)
    d.shared = i >= 3;
    d.vc = 3'd0;
    d.hdr_scale = FC_SCALE_X1;
    d.data_scale = FC_SCALE_X1;
    if (i >= 3) begin
      d.hdr_fc  = (t == 0) ? SHARED_P_HDR : (t == 1) ? SHARED_NP_HDR : SHARED_CPL_HDR;
      d.data_fc = (t == 0) ? SHARED_P_DATA : (t == 1) ? SHARED_NP_DATA : SHARED_CPL_DATA;
    end
    init_fc = d;
  endfunction

  function automatic dllp_fc_t update_fc(input logic [1:0] t);  // 0 P, 1 NP, 2 Cpl
    dllp_fc_t d;
    d = '0;
    d.fc_kind = 4'h8 + 4'(t);  // UpdateFC-P = 8h (Table 3-4)
    d.shared = 1'b1;
    d.hdr_scale = FC_SCALE_X1;
    d.data_scale = FC_SCALE_X1;
    d.hdr_fc = fc_alloc_h_i[t];
    d.data_fc = fc_alloc_d_i[t];
    update_fc = d;
  endfunction

  always_comb begin
    dllp_feature_t f;
    f = '0;
    f.dllp_type = DLLP_TYPE_DL_FEATURE;
    f.feature_ack = rf_valid_q;
    f.feature_support = FEATURE_SUPPORT;
    case (st_q)
      S_FEATURE: dllp_o = f;
      S_INIT1:   dllp_o = init_fc(idx_q, 1'b0);
      S_INIT2:   dllp_o = init_fc(idx_q, 1'b1);
      S_ACTIVE:  dllp_o = update_fc(2'(idx_q % 3));
      default:   dllp_o = '0;  // NOP2
    endcase
  end

  // ---- received DLLPs
  dllp_fc_t rfc;
  dllp_feature_t rfe;
  logic is_feature, is_init1, is_init2, is_update;
  logic [2:0] rx_idx;
  assign rfc = rx_dllp_i;
  assign rfe = rx_dllp_i;
  assign is_feature = rx_dllp_valid_i && rfe.dllp_type == DLLP_TYPE_DL_FEATURE;
  assign is_init1 = rx_dllp_valid_i && rfc.fc_kind inside {4'h4, 4'h5, 4'h6};
  assign is_init2 = rx_dllp_valid_i && rfc.fc_kind inside {4'hC, 4'hD, 4'hE};
  assign is_update = rx_dllp_valid_i && rfc.fc_kind inside {4'h8, 4'h9, 4'hA};
  assign rx_idx = 3'(rfc.fc_kind[1:0]) + (rfc.shared ? 3'd3 : 3'd0);  // kind[1:0]: 0 P, 1 NP, 2 Cpl

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      st_q       <= S_INACTIVE;
      idx_q      <= '0;
      got_q      <= '0;
      rf_valid_q <= 1'b0;
      rf_q       <= '0;
      rfc_q      <= '0;
    end else if (!link_up_i) begin
      st_q       <= S_INACTIVE;  // DL_Inactive: all Data Link Layer state to defaults
      idx_q      <= '0;
      got_q      <= '0;
      rf_valid_q <= 1'b0;
      rf_q       <= '0;
    end else begin
      if (dllp_take_i) idx_q <= (idx_q == 3'd5) ? 3'd0 : idx_q + 3'd1;
      case (st_q)
        S_INACTIVE: st_q <= S_FEATURE;  // Physical LinkUp; this Port supports Feature Exchange
        S_FEATURE: begin
          if (is_feature && !rf_valid_q) begin
            rf_q       <= rfe.feature_support;
            rf_valid_q <= 1'b1;
          end
          if ((is_feature && rfe.feature_ack) || is_init1) begin
            st_q  <= S_INIT1;
            idx_q <= '0;
          end
        end
        S_INIT1: begin
          if (is_init1 || is_init2) begin
            rfc_q[rx_idx] <= rfc;
            got_q[rx_idx] <= 1'b1;
          end
          if (&(got_q | ((is_init1 || is_init2) ? 6'(1) << rx_idx : 6'd0))) begin  // FI1
            st_q  <= S_INIT2;
            idx_q <= '0;
          end
        end
        S_INIT2: if (is_init2 || is_update || rx_fi2_i) st_q <= S_ACTIVE;  // FI2
        default: ;
      endcase
    end
  end

  assign rx_upd_valid_o = is_update && st_q == S_ACTIVE;
  assign rx_upd_o = rfc;
  assign dl_state_o = st_q;
  assign dl_up_o = st_q == S_INIT2 || st_q == S_ACTIVE;
  assign dl_active_o = st_q == S_ACTIVE;
  assign remote_feature_valid_o = rf_valid_q;
  assign remote_feature_o = rf_q;
  assign remote_fc_o = rfc_q;

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_dll.sby): state machine safety (§3.2.1, §3.3, §3.4.1) ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);

  st_t f_st;
  logic f_link, f_fi1, f_fi2, f_feat_exit, f_rst;
  always_ff @(posedge clk) begin
    f_st <= st_q;
    f_link <= link_up_i;
    f_rst <= rst_n;
    f_feat_exit <= (is_feature && rfe.feature_ack) || is_init1;
    f_fi1 <= &(got_q | ((is_init1 || is_init2) ? 6'(1) << rx_idx : 6'd0));
    f_fi2 <= is_init2 || is_update || rx_fi2_i;
  end

  always_comb begin
    if (rst_n) begin
      assert (st_q inside {S_INACTIVE, S_FEATURE, S_INIT1, S_INIT2, S_ACTIVE});
      assert (idx_q <= 3'd5);
      if (st_q == S_INACTIVE || st_q == S_FEATURE) assert (got_q == '0);
      if (st_q == S_INIT2 || st_q == S_ACTIVE) assert (&got_q);  // FI1 was reached
    end
    if (rst_n && f_past && f_rst) begin
      // Physical LinkUp = 0 always means DL_Inactive next (§3.2.1)
      if (!f_link) assert (st_q == S_INACTIVE);
      // Only the transitions of Figure 3-2 / §3.4, each with its condition
      if (f_link && st_q != f_st) begin
        case (f_st)
          S_INACTIVE: assert (st_q == S_FEATURE);
          S_FEATURE:  assert (st_q == S_INIT1 && f_feat_exit);
          S_INIT1:    assert (st_q == S_INIT2 && f_fi1);
          S_INIT2:    assert (st_q == S_ACTIVE && f_fi2);
          default:    assert (1'b0);  // DL_Active is only left by LinkUp = 0
        endcase
      end
    end
    // The DLLP sent matches the state: Feature DLLP, InitFC1 / InitFC2 in order, UpdateFC
    if (rst_n) begin
      case (st_q)
        S_FEATURE: assert (dllp_o[31:24] == DLLP_TYPE_DL_FEATURE && dllp_o[23] == rf_valid_q);
        S_INIT1: assert (dllp_o[31:28] == 4'h4 + 4'(idx_q % 3) && dllp_o[27] == (idx_q >= 3));
        S_INIT2: assert (dllp_o[31:28] == 4'hC + 4'(idx_q % 3) && dllp_o[27] == (idx_q >= 3));
        S_ACTIVE: assert (dllp_o[31:28] == 4'h8 + 4'(idx_q % 3));
        default: assert (dllp_o == '0);
      endcase
    end
  end

  // ---- every step is taken when its condition holds (a machine that stands still does not pass), and what is received
  // and sent has the right contents
  logic [2:0] f_idx, f_k;                 // f_k: one of the six InitFC values, chosen freely
  logic f_take, f_got, f_feat;
  logic [31:0] f_fc;                      // the last InitFC for it in FC_INIT1
  logic [22:0] f_feature;                 // the first Feature DLLP
  always_ff @(posedge clk) begin
    f_k    <= f_k;
    f_idx  <= idx_q;
    f_take <= dllp_take_i;
  end
  always_comb assume (f_k < 3'd6);
  logic f_init, f_mine;                   // an InitFC1 / InitFC2 is received; it is the one for f_k
  assign f_init = rx_dllp_valid_i && rx_dllp_i[31:28] inside {4'h4, 4'h5, 4'h6, 4'hC, 4'hD, 4'hE};      // Table 3-4
  assign f_mine = f_init && {1'b0, rx_dllp_i[29:28]} == (f_k >= 3'd3 ? f_k - 3'd3 : f_k)
      && rx_dllp_i[27] == (f_k >= 3'd3);
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_fc      <= '0;
      f_got     <= 1'b0;
      f_feat    <= 1'b0;
      f_feature <= '0;
    end else begin
      if (link_up_i && st_q == S_INIT1 && f_mine) f_fc <= rx_dllp_i;
      f_got <= link_up_i && (f_got || (st_q == S_INIT1 && f_mine));
      if (!link_up_i) {f_feat, f_feature} <= '0;
      else if (st_q == S_FEATURE && rx_dllp_valid_i && rx_dllp_i[31:24] == DLLP_TYPE_DL_FEATURE && !f_feat)
        {f_feat, f_feature} <= {1'b1, rx_dllp_i[22:0]};
    end
  end
  dllp_fc_t f_tx;
  assign f_tx = dllp_o;
  always_comb begin
    if (rst_n && f_past && f_rst && f_link) begin
      case (f_st)
        S_INACTIVE: assert (st_q == S_FEATURE);
        S_FEATURE:  assert ((st_q == S_INIT1) == f_feat_exit);
        S_INIT1:    assert ((st_q == S_INIT2) == f_fi1);
        S_INIT2:    assert ((st_q == S_ACTIVE) == f_fi2);
        default:    assert (st_q == S_ACTIVE);
      endcase
      // the DLLPs of a state are sent in turn (§3.4.1)
      if (st_q == f_st) assert (idx_q == (!f_take ? f_idx : f_idx == 3'd5 ? 3'd0 : f_idx + 3'd1));
    end
    if (rst_n && f_past) begin
      // received values: the InitFC values of FC_INIT1, the features of the first Feature DLLP, UpdateFC only in
      // DL_Active
      assert (remote_fc_o[f_k] == f_fc && got_q[f_k] == f_got);
      if (dl_up_o) assert (f_got);
      assert (remote_feature_valid_o == f_feat && remote_feature_o == f_feature);
      assert (rx_upd_valid_o == (rx_dllp_valid_i && dl_active_o && rx_dllp_i[31:28] inside {4'h8, 4'h9, 4'hA}));
      assert (rx_upd_o == rx_dllp_i);
      assert (dl_state_o == st_q && dl_active_o == (st_q == S_ACTIVE) && dl_up_o == (st_q inside {S_INIT2, S_ACTIVE}));
      // sent values: dedicated credits 0, shared ones as configured; UpdateFC with CREDITS_ALLOCATED
      if (st_q inside {S_INIT1, S_INIT2, S_ACTIVE}) assert (f_tx.vc == '0 && f_tx.hdr_scale == 2'd1
          && f_tx.data_scale == 2'd1);
      if (st_q inside {S_INIT1, S_INIT2}) begin
        case (idx_q)
          3'd3:    assert (f_tx.hdr_fc == SHARED_P_HDR && f_tx.data_fc == SHARED_P_DATA);
          3'd4:    assert (f_tx.hdr_fc == SHARED_NP_HDR && f_tx.data_fc == SHARED_NP_DATA);
          3'd5:    assert (f_tx.hdr_fc == SHARED_CPL_HDR && f_tx.data_fc == SHARED_CPL_DATA);
          default: assert (f_tx.hdr_fc == '0 && f_tx.data_fc == '0);
        endcase
      end
      if (st_q == S_ACTIVE) begin
        assert (f_tx.shared && f_tx.hdr_fc == fc_alloc_h_i[idx_q%3] && f_tx.data_fc == fc_alloc_d_i[idx_q%3]);
      end
      if (st_q == S_FEATURE) assert (dllp_o[22:0] == 23'(FEATURE_SUPPORT));
    end
  end
`endif

endmodule
