// PHY registers used by equalization, one Lane (phy_arch.md §6): turns jobs into groups of message bus writes
// and decodes what the PHY writes back.
//   job    writes (all take effect together at the last one)          when
//   CFG    402h 403h 404h TxDeemph, 409h C-2, 4h Rx Control1          after a rate change, RxStandby still set
//   TX     402h 403h 404h TxDeemph, 409h C-2                          a new transmitter setting
//   FS     406h 407h partner FS / LF, 4h Rx Control1                  the Port starts to make requests
//   RX     6h Rx Control3                                             RxEqEval, RxEqInProgress, InvalidRequest
//   GET    405h preset index with GetLocalPresetCoefficients          reading the preset table
// go_i is a pulse per job; the data is taken when the job starts. pend_o stays 1 until the PHY acknowledged it.
module p6_eq_bus
  import p6_mac_pkg::*;
(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        hold_i,     // rate change in progress: start nothing
    output logic        busy_o,     // the bus is in use
    output logic        err_o,
    output logic [7:0]  m2p_o,
    input  logic [7:0]  p2m_i,
    // jobs
    input  logic [4:0]  go_i,       // {GET, RX, FS, TX, CFG}
    output logic [4:0]  pend_o,
    input  logic        lo_i,       // 2.5 GT/s: TxDeemph is a code, 1 = -3.5 dB (PIPE Table 7-14)
    input  coef_t       coef_i,
    input  logic        pam4r_i,    // PAM4RestrictedLevels
    input  logic [5:0]  fs_i,
    input  logic [5:0]  lf_i,
    input  logic [2:0]  rx3_i,      // {InvalidRequest, RxEqInProgress, RxEqEval}
    input  logic [5:0]  idx_i,
    // from the PHY
    output logic        fom_v_o,    // pulse: figure of merit
    output logic [7:0]  fom_o,
    output logic [3:0]  ans_v_o,    // pulses: {C-2, C+1, C0, C-1} of the preset asked for
    output coef_t       ans_o,
    output logic [3:0]  lim_v_o,    // pulses: {LF 64G, FS 64G, LF 32G, FS 32G}
    output logic [3:0][5:0] lim_o
);

  localparam int unsigned J_CFG = 0;
  localparam int unsigned J_TX = 1;
  localparam int unsigned J_FS = 2;
  localparam int unsigned J_RX = 3;
  localparam int unsigned J_GET = 4;

  logic [4:0] pend_q;
  logic act_q;
  logic [2:0] job_q, step_q, last_q;
  logic [4:0][7:0] data_q;

  logic wr_valid, wr_ready, wr_commit;
  logic [11:0] wr_addr;

  assign wr_valid = act_q && step_q <= last_q;
  assign wr_commit = step_q == last_q;
  always_comb begin
    case (32'(job_q))
      J_CFG, J_TX:
      case (step_q)
        3'd0: wr_addr = 12'h402;
        3'd1: wr_addr = 12'h403;
        3'd2: wr_addr = 12'h404;
        3'd3: wr_addr = 12'h409;
        default: wr_addr = 12'h004;
      endcase
      J_FS: wr_addr = step_q == 3'd0 ? 12'h406 : (step_q == 3'd1 ? 12'h407 : 12'h004);
      J_RX: wr_addr = 12'h006;
      default: wr_addr = 12'h405;
    endcase
  end

  always_comb for (int j = 0; j < 5; j++) pend_o[j] = pend_q[j] || (act_q && 32'(job_q) == j);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      pend_q <= '0;
      act_q  <= 1'b0;
      job_q  <= '0;
      step_q <= '0;
      last_q <= '0;
      data_q <= '0;
    end else begin
      pend_q <= pend_q | go_i;
      if (act_q) begin
        if (wr_valid) begin
          if (wr_ready) step_q <= step_q + 3'd1;
        end else if (!busy_o) act_q <= 1'b0;   // acknowledged
      end else if (pend_q != '0 && !hold_i) begin
        act_q  <= 1'b1;
        step_q <= '0;
        if (pend_q[J_CFG] || pend_q[J_TX]) begin
          job_q  <= pend_q[J_CFG] ? 3'(J_CFG) : 3'(J_TX);
          last_q <= pend_q[J_CFG] ? 3'd4 : 3'd3;
          data_q <= {5'd0, pam4r_i, 2'b00, 5'd0, coef_i.cm2, 2'b00, coef_i.cp1, 2'b00, coef_i.c0, 2'b00, coef_i.cm1};
          if (lo_i) data_q <= 40'h1;
          pend_q[J_TX] <= go_i[J_TX];
          if (pend_q[J_CFG]) pend_q[J_CFG] <= go_i[J_CFG];
        end else if (pend_q[J_FS]) begin
          job_q  <= 3'(J_FS);
          last_q <= 3'd2;
          data_q <= {16'h0, 5'd0, pam4r_i, 2'b00, 2'b00, lf_i, 2'b00, fs_i};
          pend_q[J_FS] <= go_i[J_FS];
        end else if (pend_q[J_RX]) begin
          job_q  <= 3'(J_RX);
          last_q <= 3'd0;
          data_q <= {32'h0, 5'd0, rx3_i};
          pend_q[J_RX] <= go_i[J_RX];
        end else begin
          job_q  <= 3'(J_GET);
          last_q <= 3'd0;
          data_q <= {32'h0, 2'b10, idx_i};
          pend_q[J_GET] <= go_i[J_GET];
        end
      end
    end
  end

  logic [5:0] upd_valid;
  logic [5:0][11:0] upd_addr;
  logic [5:0][7:0] upd_data;
  /* verilator lint_off PINCONNECTEMPTY */
  p6_msgbus #(
      .DEPTH(5)
  ) u_bus (
      .clk        (clk),
      .rst_n      (rst_n),
      .hold_i     (hold_i),
      .busy_o     (busy_o),
      .m2p_o      (m2p_o),
      .p2m_i      (p2m_i),
      .wr_valid_i (wr_valid),
      .wr_ready_o (wr_ready),
      .wr_commit_i(wr_commit),
      .wr_addr_i  (wr_addr),
      .wr_data_i  (step_q <= 3'd4 ? data_q[step_q] : 8'h00),
      .upd_valid_o(upd_valid),
      .upd_addr_o (upd_addr),
      .upd_data_o (upd_data),
      .rd_addr_o  (),
      .rd_data_i  (8'h00),   // no MAC register of v1 has a value for the PHY to read
      .err_o      (err_o)
  );
  /* verilator lint_on PINCONNECTEMPTY */

  always_comb begin
    fom_v_o = 1'b0;
    fom_o   = '0;
    ans_v_o = '0;
    ans_o   = '0;
    lim_v_o = '0;
    lim_o   = '0;
    for (int i = 0; i < 6; i++) begin
      if (upd_valid[i]) begin
        case (upd_addr[i])
          12'h00A: begin
            fom_v_o = 1'b1;
            fom_o   = upd_data[i];
          end
          12'h400: {ans_v_o[0], ans_o.cm1} = {1'b1, upd_data[i][5:0]};
          12'h401: {ans_v_o[1], ans_o.c0} = {1'b1, upd_data[i][5:0]};
          12'h402: {ans_v_o[2], ans_o.cp1} = {1'b1, upd_data[i][5:0]};
          12'h407: {ans_v_o[3], ans_o.cm2} = {1'b1, upd_data[i][2:0]};
          12'h00C: {lim_v_o[0], lim_o[0]} = {1'b1, upd_data[i][5:0]};
          12'h00D: {lim_v_o[1], lim_o[1]} = {1'b1, upd_data[i][5:0]};
          12'h408: {lim_v_o[2], lim_o[2]} = {1'b1, upd_data[i][5:0]};
          12'h409: {lim_v_o[3], lim_o[3]} = {1'b1, upd_data[i][5:0]};
          default: ;
        endcase
      end
    end
  end

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_eq.sby, task bus): jobs and the PHY are unconstrained ---
  logic f_past = 1'b0;
  logic f_hold_q, f_act_q;
  logic [4:0] f_pend_q, f_go_q;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) {f_hold_q, f_act_q, f_pend_q, f_go_q} <= '0;
    else {f_hold_q, f_act_q, f_pend_q, f_go_q} <= {hold_i, act_q, pend_o, go_i};
  end
  always_comb begin
    if (rst_n) begin
      assert (32'(job_q) <= J_GET);
      if (act_q) begin
        assert (step_q <= last_q + 3'd1);
        case (32'(job_q))   // the number of writes of each job
          J_CFG: assert (last_q == 3'd4);
          J_TX: assert (last_q == 3'd3);
          J_FS: assert (last_q == 3'd2);
          default: assert (last_q == 3'd0);
        endcase
      end
      if (act_q && !f_act_q) assert (!f_hold_q);           // nothing starts in a rate change
      assert ((f_go_q & ~pend_o) == '0);                   // no job is lost
      // only a job that was running can have ended (TX also as part of CFG)
      if (!f_act_q) assert ((f_pend_q & ~pend_o & ~(act_q && job_q == 3'(J_CFG) ? 5'b00010 : 5'b0)) == '0);
    end
  end
`endif

endmodule
