// Transmitter side of Flit Mode shared Flow Control for VC0 (§2.6.1.1), not merged:
//   SHARED_CREDIT_LIMIT from the InitFC values (init_i) and later UpdateFC / Optimized_Update_FC,
//   SHARED_CREDITS_CONSUMED, and the unused part of the current block of 4 credits per type.
//   ok_o[c]: a TLP of class c (P, NP, Cpl) needing 1 header credit and need_d_i[c] data credits
//   passes the Shared Transmitter Gate (Equation 2-8). consume_i takes those credits.
// A shared credit type advertised as HdrScale/DataScale 00b with value 0 is infinite (Table 3-2
// row 3). Scale factors 01b/10b/11b are supported (Table 2-47 field sizes; FC values are in units
// of 1, 4 or 16 credits). Value 0 with a non-zero scale is not a legal shared advertisement
// (fc_err_o); 10b/0 on Cpl means merged (rows 5-6), which is not supported (fc_err_o).
module p6_tl_fc_tx
  import p6_fields_pkg::*;
(
    input  logic                 clk,
    input  logic                 rst_n,
    input  logic                 clear_i,       // DL not up: back to the initial state
    input  logic                 init_i,        // pulse: take the received InitFC values
    input  dllp_fc_t [2:0]       init_fc_i,     // shared InitFC: P, NP, Cpl
    input  logic                 upd_valid_i,   // UpdateFC DLLP received
    input  dllp_fc_t             upd_i,
    input  logic                 opt_valid_i,   // Optimized_Update_FC received
    input  opt_update_fc_t       opt_i,
    input  logic [2:0][8:0]      need_d_i,      // data credits of the head TLP of each class
    output logic [2:0]           ok_o,
    input  logic                 consume_i,
    input  logic [1:0]           consume_class_i,
    input  logic [8:0]           max_d_i,       // data credits of a TLP of Max_Payload_Size
    output logic                 max_ok_o,      // the largest TLP of every type could go (§5.4.1.3.1, entry to L1)
    output logic                 inited_o,
    output logic                 fc_err_o       // pulse: a merged or scaled-mismatch FC value
);

  // index: 2*class + part (part 0 = header, 1 = data)
  logic [5:0][15:0] limit_q, cons_q;
  logic [5:0][1:0]  rem_q;
  logic [5:0]       inf_q;
  logic [5:0][1:0]  scale_q;
  logic             inited_q;

  function automatic logic [4:0] fsize(input logic part, input logic [1:0] scale);
    case (scale)
      2'd2: fsize = part ? 5'd14 : 5'd10;
      2'd3: fsize = part ? 5'd16 : 5'd12;
      default: fsize = part ? 5'd12 : 5'd8;
    endcase
  endfunction

  function automatic logic [15:0] fmask(input logic part, input logic [1:0] scale);
    fmask = 16'((32'd1 << fsize(part, scale)) - 32'd1);
  endfunction

  function automatic logic [3:0] fshift(input logic [1:0] scale);
    fshift = (scale == 2'd2) ? 4'd2 : (scale == 2'd3) ? 4'd4 : 4'd0;
  endfunction

  // credits charged to the pool: 0 if the rest of the block covers it, else whole blocks of 4
  function automatic logic [9:0] charge(input logic [1:0] rem, input logic [8:0] need);
    logic [9:0] s;
    if (10'(need) <= 10'(rem)) charge = '0;
    else begin
      s = 10'(need) - 10'(rem);
      charge = (s + 10'd3) & ~10'd3;
    end
  endfunction

  function automatic logic gate(input logic [15:0] limit, input logic [15:0] cons, input logic [9:0] chg,
                                input logic part, input logic [1:0] scale, input logic infinite);
    logic [15:0] m, req, diff, half;
    m = fmask(part, scale);
    half = (m >> 1) + 16'd1;
    req = (cons + 16'(chg)) & m;                    // Equation 2-7
    diff = (limit - req) & m;
    gate = infinite || chg == 0 || diff <= half;    // Equation 2-8
  endfunction

  logic [5:0][8:0] need;
  always_comb begin
    for (int c = 0; c < 3; c++) begin
      need[2*c]   = 9'd1;
      need[2*c+1] = need_d_i[c];
    end
  end

  always_comb begin
    for (int c = 0; c < 3; c++) begin
      ok_o[c] = inited_q;
      for (int p = 0; p < 2; p++) begin
        if (!gate(limit_q[2*c+p], cons_q[2*c+p], charge(rem_q[2*c+p], need[2*c+p]), p[0],
                  scale_q[2*c+p], inf_q[2*c+p]))
          ok_o[c] = 1'b0;
      end
    end
  end

  // NP TLPs of the application have no data (memory reads)
  always_comb begin
    max_ok_o = inited_q;
    for (int i = 0; i < 6; i++)
      if (!gate(limit_q[i], cons_q[i], charge(rem_q[i], !i[0] ? 9'd1 : i == 3 ? 9'd0 : max_d_i), i[0],
                scale_q[i], inf_q[i]))
        max_ok_o = 1'b0;
  end

  // received UpdateFC: kind 8h P, 9h NP, Ah Cpl; only the shared ones count (dedicated is Zero)
  logic upd_ok;
  logic [1:0] upd_c;
  assign upd_c = upd_i.fc_kind[1:0];
  // the scale must be the one of InitFC (§2.6.1): otherwise a Flow Control Protocol Error, and the values are not used
  logic upd_sh, scale_bad;
  assign upd_sh = upd_valid_i && upd_i.shared && upd_i.fc_kind inside {4'h8, 4'h9, 4'hA} && inited_q;
  assign scale_bad = upd_i.hdr_scale != scale_q[2*upd_c] || upd_i.data_scale != scale_q[2*upd_c+1];
  assign upd_ok = upd_sh && !scale_bad;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      limit_q  <= '0;
      cons_q   <= '0;
      rem_q    <= '0;
      inf_q    <= '0;
      scale_q  <= '0;
      inited_q <= 1'b0;
      fc_err_o <= 1'b0;
    end else begin
      fc_err_o <= 1'b0;
      if (clear_i) begin
        inited_q <= 1'b0;
        cons_q   <= '0;
        rem_q    <= '0;
      end else if (init_i && !inited_q) begin
        inited_q <= 1'b1;
        for (int c = 0; c < 3; c++) begin
          scale_q[2*c]   <= init_fc_i[c].hdr_scale;
          scale_q[2*c+1] <= init_fc_i[c].data_scale;
          inf_q[2*c]     <= init_fc_i[c].hdr_scale == 2'd0 && init_fc_i[c].hdr_fc == 0;
          inf_q[2*c+1]   <= init_fc_i[c].data_scale == 2'd0 && init_fc_i[c].data_fc == 0;
          limit_q[2*c]   <= 16'(init_fc_i[c].hdr_fc) << fshift(init_fc_i[c].hdr_scale);
          limit_q[2*c+1] <= 16'(init_fc_i[c].data_fc) << fshift(init_fc_i[c].data_scale);
          // value 0 is only legal with scale 00b (infinite); 10b/0 on Cpl is "merged"
          if ((init_fc_i[c].hdr_scale != 2'd0 && init_fc_i[c].hdr_fc == 0) ||
              (init_fc_i[c].data_scale != 2'd0 && init_fc_i[c].data_fc == 0))
            fc_err_o <= 1'b1;
        end
        cons_q <= '0;
        rem_q  <= '0;
      end else if (inited_q) begin
        if (upd_ok) begin
          if (!inf_q[2*upd_c])
            limit_q[2*upd_c] <= 16'(upd_i.hdr_fc) << fshift(scale_q[2*upd_c]);
          if (!inf_q[2*upd_c+1])
            limit_q[2*upd_c+1] <= 16'(upd_i.data_fc) << fshift(scale_q[2*upd_c+1]);
        end
        if (upd_sh && scale_bad) fc_err_o <= 1'b1;
        if (opt_valid_i) begin  // Optimized_Update_FC: shared NP header, P header, P data
          if (!inf_q[2]) limit_q[2] <= 16'(opt_i.shared_np_hdr_fc) << fshift(scale_q[2]);
          if (!inf_q[0]) limit_q[0] <= 16'(opt_i.shared_p_hdr_fc) << fshift(scale_q[0]);
          if (!inf_q[1]) limit_q[1] <= 16'(opt_i.shared_p_data_fc) << fshift(scale_q[1]);
        end
        if (consume_i) begin
          for (int p = 0; p < 2; p++) begin
            automatic int i = 2 * consume_class_i + p;
            automatic logic [9:0] chg = charge(rem_q[i], need[i]);
            if (!inf_q[i]) begin
              cons_q[i] <= (cons_q[i] + 16'(chg)) & fmask(p[0], scale_q[i]);
              rem_q[i]  <= 2'(10'(rem_q[i]) + chg - 10'(need[i]));
            end
          end
        end
      end
    end
  end

  assign inited_o = inited_q;

  // VC0 only: the VC fields and the Optimized_Update_FC indicator are not needed
  logic unused;
  assign unused = ^{upd_i.vc, opt_i.indicator, opt_i.vc};

`ifdef P6_CHECKS  // defined by the formal jobs and by the TL / core simulations
  // --- Formal properties (dv/formal/p6_tl_fc_tx.sby): never spend credits that were not given ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);

  // Environment (what a correct receiver and the TL guarantee):
  // the TL takes credits only for a class the gate allows
  always_comb if (consume_i) assume (consume_class_i != 2'd3 && ok_o[consume_class_i]);
  // an update never moves the limit back: CREDITS_ALLOCATED only grows (Equation 2-12) and DLLPs
  // arrive in order (a lost one is just skipped), and it stays within half the counter range of
  // what was consumed: at most 2^([Field Size]-1) - 1 unused credits outstanding (§3.4.2, Table 3-3)
  logic [5:0][15:0] f_new;
  always_comb begin
    f_new = limit_q;
    if (upd_ok) begin
      f_new[2*upd_c]   = 16'(upd_i.hdr_fc) << fshift(scale_q[2*upd_c]);
      f_new[2*upd_c+1] = 16'(upd_i.data_fc) << fshift(scale_q[2*upd_c+1]);
    end
    if (opt_valid_i) begin
      f_new[2] = 16'(opt_i.shared_np_hdr_fc) << fshift(scale_q[2]);
      f_new[0] = 16'(opt_i.shared_p_hdr_fc) << fshift(scale_q[0]);
      f_new[1] = 16'(opt_i.shared_p_data_fc) << fshift(scale_q[1]);
    end
    if (inited_q && !clear_i)
      for (int i = 0; i < 6; i++)
        if (!inf_q[i]) begin
          assume (((f_new[i] - limit_q[i]) & fmask(i[0], scale_q[i])) <= (fmask(i[0], scale_q[i]) >> 1));
          assume (((f_new[i] - cons_q[i]) & fmask(i[0], scale_q[i])) <= (fmask(i[0], scale_q[i]) >> 1));
        end
  end
  // Optimized_Update_FC only with scale 01b
  always_comb if (opt_valid_i && inited_q) assume (scale_q[0] == 2'd1 && scale_q[1] == 2'd1 && scale_q[2] == 2'd1);
  // initial values are legal advertisements: infinite (00b/0) or a scale with a value, at most
  // 2^([Field Size]-1) - 1 credits (Table 3-3)
  always_comb begin
    for (int c = 0; c < 3; c++) begin
      assume ((init_fc_i[c].hdr_scale == 2'd0) == (init_fc_i[c].hdr_fc == 0));
      assume ((init_fc_i[c].data_scale == 2'd0) == (init_fc_i[c].data_fc == 0));
      assume ((16'(init_fc_i[c].hdr_fc) << fshift(init_fc_i[c].hdr_scale)) <=
              (fmask(1'b0, init_fc_i[c].hdr_scale) >> 1));
      assume ((16'(init_fc_i[c].data_fc) << fshift(init_fc_i[c].data_scale)) <=
              (fmask(1'b1, init_fc_i[c].data_scale) >> 1));
    end
  end

  // shadow: credits charged per type, wide (no wrap during the proof)
  logic [5:0][23:0] f_chg;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_chg <= '0;
    else if (clear_i || (init_i && !inited_q)) f_chg <= '0;
    else if (inited_q && consume_i)
      for (int p = 0; p < 2; p++) begin
        automatic int i = 2 * consume_class_i + p;
        if (!inf_q[i]) f_chg[i] <= f_chg[i] + 24'(charge(rem_q[i], need[i]));
      end
  end
  always_comb for (int i = 0; i < 6; i++) assume (f_chg[i] < 24'hF0_0000);

  always_comb begin
    if (rst_n && inited_q) begin
      for (int i = 0; i < 6; i++) begin
        if (!inf_q[i]) begin
          // never past the limit: CREDIT_LIMIT is at or ahead of SHARED_CREDITS_CONSUMED (Eq. 2-8)
          assert (((limit_q[i] - cons_q[i]) & fmask(i[0], scale_q[i])) <= (fmask(i[0], scale_q[i]) >> 1) + 16'd1);
          // consumed = everything charged, modulo 2^[Field Size]; charges are whole blocks of 4
          assert (cons_q[i] == (16'(f_chg[i]) & fmask(i[0], scale_q[i])));
          assert (cons_q[i][1:0] == 2'd0);
          assert ((cons_q[i] & ~fmask(i[0], scale_q[i])) == '0);
        end else begin
          assert (cons_q[i] == '0 && rem_q[i] == '0);
        end
        assert (scale_q[i] != 2'd0 || inf_q[i]);
      end
      // the gate answers for every class (ok_o only after initialization)
    end
    if (rst_n && !inited_q) assert (ok_o == '0);
  end

`ifdef FORMAL
  // ---- the gate is exact: it opens whenever the credits are there, for the TLP at the head and for the largest one.
  // f_use: credits of the last block of 4 not used yet (§2.6.1.2: a TLP first uses them); f_avail: credits given and
  // not
  // charged
  logic [5:0][15:0] f_used, f_avail;               // f_used: credits needed by all TLPs sent
  logic [5:0] f_ok, f_okm;
  logic f_err;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_used <= '0;
    else if (clear_i || (init_i && !inited_q)) f_used <= '0;
    else if (inited_q && consume_i) begin
      for (int p = 0; p < 2; p++) begin
        automatic int i = 2 * consume_class_i + p;
        if (!inf_q[i]) f_used[i] <= f_used[i] + (p == 0 ? 16'd1 : 16'(need_d_i[consume_class_i]));
      end
    end
  end
  logic [5:0][15:0] f_nd, f_nm;                    // needed by the head TLP; by the largest one
  always_comb begin
    for (int i = 0; i < 6; i++) begin
      f_nd[i] = i[0] ? 16'(need_d_i[i/2]) : 16'd1;
      f_nm[i] = !i[0] ? 16'd1 : i == 3 ? 16'd0 : 16'(max_d_i);
      f_avail[i] = (limit_q[i] - cons_q[i]) & fmask(i[0], scale_q[i]);
      // whole blocks of 4 are charged for what the open block does not cover
      f_ok[i]  = inf_q[i] || f_nd[i] <= 16'(rem_q[i]) || ((f_nd[i] - 16'(rem_q[i]) + 16'd3) & ~16'd3) <= f_avail[i];
      f_okm[i] = inf_q[i] || f_nm[i] <= 16'(rem_q[i]) || ((f_nm[i] - 16'(rem_q[i]) + 16'd3) & ~16'd3) <= f_avail[i];
    end
    if (rst_n && inited_q) begin
      for (int i = 0; i < 6; i++) if (!inf_q[i]) assert (16'(f_chg[i]) - f_used[i] == 16'(rem_q[i]));
      for (int c = 0; c < 3; c++) assert (ok_o[c] == (f_ok[2*c] && f_ok[2*c+1]));
      assert (max_ok_o == &f_okm);
    end
    if (rst_n) assert (inited_o == inited_q && (inited_q || !max_ok_o));
  end
  // the limit is the value last received for this type (§2.6.1.2); a wrong scale is an error and changes nothing
  logic [2:0] f_t;                                 // one of the six types, chosen freely
  logic [15:0] f_lim;
  logic f_shared, f_scale;
  logic [1:0] init_s_h, init_s_d;                  // scales of the type of the update
  always_ff @(posedge clk) f_t <= f_t;
  always_comb begin
    assume (f_t < 3'd6);
    f_shared = upd_valid_i && upd_i.shared && upd_i.fc_kind inside {4'h8, 4'h9, 4'hA};
    f_scale = upd_i.hdr_scale == init_s_h && upd_i.data_scale == init_s_d;
  end
  assign init_s_h = scale_q[2*upd_i.fc_kind[1:0]];
  assign init_s_d = scale_q[2*upd_i.fc_kind[1:0]+1];
  // Table 3-3: 1, 4 or 16 credits
  function automatic logic [15:0] f_val(input logic [11:0] v, input logic [1:0] sc);
    f_val = sc == 2'd3 ? {v, 4'd0} : sc == 2'd2 ? {2'd0, v, 2'd0} : {4'd0, v};
  endfunction
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_lim <= '0;
      f_err <= 1'b0;
    end else begin
      f_err <= inited_q && !clear_i && f_shared && !f_scale;
      if (!clear_i && init_i && !inited_q)
        f_lim <= f_t[0] ? f_val(init_fc_i[f_t/2].data_fc, init_fc_i[f_t/2].data_scale)
                        : f_val(12'(init_fc_i[f_t/2].hdr_fc), init_fc_i[f_t/2].hdr_scale);
      else if (inited_q && !clear_i && !inf_q[f_t]) begin
        if (opt_valid_i && f_t < 3'd3)
          f_lim <= f_val(f_t == 3'd0 ? 12'(opt_i.shared_p_hdr_fc) : f_t == 3'd1 ? 12'(opt_i.shared_p_data_fc)
                                                                               : 12'(opt_i.shared_np_hdr_fc),
                                                                                   scale_q[f_t]);
        else if (f_shared && f_scale && 3'(upd_i.fc_kind[1:0]) == f_t / 2)
          f_lim <= f_val(f_t[0] ? upd_i.data_fc : 12'(upd_i.hdr_fc), scale_q[f_t]);
      end
    end
  end
  always_comb begin
    if (rst_n && inited_q && !inf_q[f_t]) assert (limit_q[f_t] == f_lim);
    if (rst_n && f_err) assert (fc_err_o);
  end
`endif
`endif

endmodule
