// PHY end of the PIPE message bus of one Lane, with the registers of phy_arch.md §6.1 (PIPE 7.1 §6.1.4, §7.1).
//   MAC writes   4h   RxEqTraining (acts once), PAM4RestrictedLevels
//                6h   RxEqEval, RxEqInProgress, InvalidRequest
//                402h, 403h, 404h, 409h  TxDeemph: C-1, C0, C+1, C-2. At 2.5 GT/s 402h is a code (Table 7-14)
//                405h preset index with GetLocalPresetCoefficients (acts once)
//                406h, 407h  FS and LF of the partner
//   PHY writes   Ah   figure of merit                          answer to RxEqEval
//                7h   RxEqTrainDone                            answer to RxEqTraining
//                400h, 401h, 402h, 407h  C-1, C0, C+1, C-2     answer to GetLocalPresetCoefficients
//                Ch, Dh or 408h, 409h    our FS and LF         limits_go_i, after a change to 32 or 64 GT/s
// Evaluation: eval_o is 1 from RxEqEval until the figure of merit is given (fom_valid_i). If the MAC clears RxEqEval
// before that, the evaluation is over: eval_o drops, 0 is sent at once (PIPE §8.21), and a late result is ignored.
// The coefficients come out 2 clocks after the last byte of their write (128 ns limit, PIPE §9.9).
module p6_phy_pipe_regs #(
    parameter logic [5:0] FS = 6'd24,
    parameter logic [5:0] LF = 6'd8
) (
    input  logic       clk,                 // PCLK
    input  logic       rst_n,
    input  logic [3:0] rate_i,              // the rate in effect: 0, 4 or 5
    input  logic       new_rate_i,          // pulse: a rate change is in progress (clears PAM4RestrictedLevels)
    input  logic       limits_go_i,         // pulse: send FS and LF of rate_i
    output logic       busy_o,              // a write of ours is not finished
    output logic       err_o,               // pulse: the MAC broke a bus rule or used an unknown register or preset
    input  logic [7:0] m2p_i,
    output logic [7:0] p2m_o,

    output logic [5:0] cm2_o,               // transmitter coefficients, magnitudes in 1/24
    output logic [5:0] cm1_o,
    output logic [5:0] c0_o,
    output logic [5:0] cp1_o,
    output logic       restricted_o,        // the partner sends levels 0 and 3 only
    output logic [5:0] far_fs_o,
    output logic [5:0] far_lf_o,

    output logic       eval_o,
    output logic       eval_start_o,        // pulse with the rise of eval_o
    output logic       invalid_o,           // InvalidRequest
    output logic       in_progress_o,       // RxEqInProgress: equalization phase 2 or 3
    input  logic       fom_valid_i,
    input  logic [7:0] fom_i,
    output logic       train_start_o,       // pulse
    input  logic       train_done_i
);

  localparam int unsigned DEPTH = 5;

  // ---------------- bus ----------------
  logic [DEPTH:0] upd_valid;
  logic [DEPTH:0][11:0] upd_addr;
  logic [DEPTH:0][7:0] upd_data;
  logic wr_valid, wr_ready, wr_commit, bus_busy, bus_err;
  logic [11:0] wr_addr;
  logic [7:0] wr_data;
  /* verilator lint_off UNUSEDSIGNAL */
  logic [11:0] rd_addr;                      // the MAC reads no PHY register in v1: a read gives 0
  /* verilator lint_on UNUSEDSIGNAL */

  p6_msgbus #(
      .DEPTH(DEPTH)
  ) u_bus (
      .clk        (clk),
      .rst_n      (rst_n),
      .hold_i     (1'b0),
      .busy_o     (bus_busy),
      .m2p_o      (p2m_o),                   // the block is the same at both ends: its output is our P2M
      .p2m_i      (m2p_i),
      .wr_valid_i (wr_valid),
      .wr_ready_o (wr_ready),
      .wr_commit_i(wr_commit),
      .wr_addr_i  (wr_addr),
      .wr_data_i  (wr_data),
      .upd_valid_o(upd_valid),
      .upd_addr_o (upd_addr),
      .upd_data_o (upd_data),
      .rd_addr_o  (rd_addr),
      .rd_data_i  (8'h00),
      .err_o      (bus_err)
  );

  // ---------------- registers written by the MAC ----------------
  typedef struct packed {
    logic       restricted;
    logic       eq_eval;
    logic       invalid;
    logic       in_progress;
    logic [5:0] cm2;
    logic [5:0] cm1;
    logic [5:0] c0;
    logic [5:0] cp1;
    logic [5:0] far_fs;
    logic [5:0] far_lf;
    logic [5:0] index;
  } regs_t;
  regs_t regs_q, regs_d;
  logic get, train, bad, known;

  always_comb begin
    regs_d = regs_q;
    get = 1'b0;
    train = 1'b0;
    bad = 1'b0;
    for (int i = 0; i <= int'(DEPTH); i++) begin
      if (upd_valid[i]) begin                // in the order received
        case (upd_addr[i])
          12'h004: begin
            regs_d.restricted = upd_data[i][2];
            train = train | upd_data[i][0];
          end
          12'h006: {regs_d.invalid, regs_d.in_progress, regs_d.eq_eval} = upd_data[i][2:0];
          12'h402: regs_d.cm1 = upd_data[i][5:0];
          12'h403: regs_d.c0 = upd_data[i][5:0];
          12'h404: regs_d.cp1 = upd_data[i][5:0];
          12'h409: regs_d.cm2 = upd_data[i][5:0];
          12'h405: begin
            regs_d.index = upd_data[i][5:0];
            get = get | upd_data[i][7];
          end
          12'h406: regs_d.far_fs = upd_data[i][5:0];
          12'h407: regs_d.far_lf = upd_data[i][5:0];
          default: bad = 1'b1;
        endcase
      end
    end
    known = (regs_d.index >= 6'd22 && regs_d.index <= 6'd44) && regs_d.index != 6'd34;      // PIPE Table 7-17
    if (new_rate_i) regs_d.restricted = 1'b0;                     // PIPE Table 7-6
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      regs_q     <= '0;
      regs_q.cm1 <= 6'd1;                    // code for -3.5 dB (PIPE Table 7-14)
    end else begin
      regs_q <= regs_d;
    end
  end

  assign restricted_o = regs_q.restricted;
  assign invalid_o    = regs_q.invalid;
  assign in_progress_o = regs_q.in_progress;
  assign far_fs_o     = regs_q.far_fs;
  assign far_lf_o     = regs_q.far_lf;

  always_comb begin
    {cm2_o, cm1_o, c0_o, cp1_o} = {regs_q.cm2, regs_q.cm1, regs_q.c0, regs_q.cp1};
    if (rate_i == 4'd0) begin                // 2.5 GT/s: 0 = -6 dB, 1 = -3.5 dB, 2 = none
      {cm2_o, cm1_o} = '0;
      c0_o  = regs_q.cm1 == 6'd0 ? 6'd18 : regs_q.cm1 == 6'd2 ? 6'd24 : 6'd20;
      cp1_o = 6'd24 - c0_o;
    end else if (rate_i == 4'd4) begin
      cm2_o = '0;                            // C-2 exists only at 64 GT/s (PCIe 6.0 §4.2.4.1)
    end
  end

  // ---------------- evaluation ----------------
  logic fom_go, abort;
  logic [7:0] fom_q;
  assign eval_start_o = regs_d.eq_eval && !regs_q.eq_eval;
  assign abort  = eval_o && !regs_d.eq_eval;
  assign fom_go = eval_o && (fom_valid_i || abort);
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      eval_o        <= 1'b0;
      fom_q         <= '0;
      train_start_o <= 1'b0;
      err_o         <= 1'b0;
    end else begin
      if (eval_start_o) eval_o <= 1'b1;
      else if (fom_go) eval_o <= 1'b0;
      if (fom_go) fom_q <= fom_valid_i ? fom_i : 8'd0;
      train_start_o <= train;
      err_o <= bus_err || bad || (get && !known);
    end
  end

  // ---------------- writes to the MAC: jobs, one group of writes each ----------------
  localparam int unsigned J_ANS = 0;         // first: it has a time limit
  localparam int unsigned J_FOM = 1;
  localparam int unsigned J_TRN = 2;         // 3: our FS and LF
  logic [3:0] pend_q, take;
  logic act_q;
  logic [1:0] job_q, step_q, last;
  logic [5:0] rom_cm2, rom_cm1, rom_c0, rom_cp1;

  p6_phy_preset_rom u_rom (
      .index_i(regs_q.index),
      .cm2_o  (rom_cm2),
      .cm1_o  (rom_cm1),
      .c0_o   (rom_c0),
      .cp1_o  (rom_cp1)
  );

  always_comb begin
    take = '0;
    for (int j = 3; j >= 0; j--) if (pend_q[j]) take = 4'd1 << j;       // the lowest number wins
    if (act_q) take = '0;
    case (32'(job_q))
      J_ANS: begin
        last = 2'd3;
        case (step_q)
          2'd0: {wr_addr, wr_data} = {12'h400, 2'b00, rom_cm1};
          2'd1: {wr_addr, wr_data} = {12'h401, 2'b00, rom_c0};
          2'd2: {wr_addr, wr_data} = {12'h402, 2'b00, rom_cp1};
          default: {wr_addr, wr_data} = {12'h407, 2'b00, rom_cm2};
        endcase
      end
      J_FOM: begin
        last = 2'd0;
        {wr_addr, wr_data} = {12'h00A, fom_q};
      end
      J_TRN: begin
        last = 2'd0;
        {wr_addr, wr_data} = {12'h007, 8'h01};
      end
      default: begin
        last = 2'd1;
        wr_addr = rate_i == 4'd5 ? (step_q == 2'd0 ? 12'h408 : 12'h409) : (step_q == 2'd0 ? 12'h00C : 12'h00D);
        wr_data = {2'b00, step_q == 2'd0 ? FS : LF};
      end
    endcase
  end
  assign wr_valid  = act_q;
  assign wr_commit = step_q == last;
  assign busy_o    = act_q || pend_q != '0 || bus_busy;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      pend_q <= '0;
      act_q  <= 1'b0;
      job_q  <= '0;
      step_q <= '0;
    end else begin
      pend_q <= (pend_q & ~take) | {limits_go_i && rate_i != 4'd0, train_done_i, fom_go, get && known};
      if (take != '0) begin
        act_q  <= 1'b1;
        step_q <= '0;
        for (int j = 0; j < 4; j++) if (take[j]) job_q <= 2'(j);
      end else if (act_q && wr_ready) begin
        step_q <= step_q + 2'd1;
        act_q  <= !wr_commit;
      end
    end
  end

endmodule
