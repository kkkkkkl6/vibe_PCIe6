// Transmitter side of Flit Mode shared Flow Control for VC0 (§2.6.1.1), not merged:
//   SHARED_CREDIT_LIMIT from the InitFC values (init_i) and later UpdateFC / Optimized_Update_FC,
//   SHARED_CREDITS_CONSUMED, and the unused part of the current block of 4 credits per type.
//   ok_o[c]: a TLP of class c (P, NP, Cpl) needing 1 header credit and need_d_i[c] data credits
//   passes the Shared Transmitter Gate (Equation 2-8). consume_i takes those credits.
// Credits advertised as 0 at initialization are infinite. Scale factors 01b/10b/11b are supported
// (Table 2-47 field sizes; FC values are in units of 1, 4 or 16 credits).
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

  // received UpdateFC: kind 8h P, 9h NP, Ah Cpl; only the shared ones count (dedicated is Zero)
  logic upd_ok;
  logic [1:0] upd_c;
  assign upd_c = upd_i.fc_kind[1:0];
  assign upd_ok = upd_valid_i && upd_i.shared && upd_i.fc_kind inside {4'h8, 4'h9, 4'hA} && inited_q;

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
          inf_q[2*c]     <= init_fc_i[c].hdr_fc == 0;
          inf_q[2*c+1]   <= init_fc_i[c].data_fc == 0;
          limit_q[2*c]   <= 16'(init_fc_i[c].hdr_fc) << fshift(init_fc_i[c].hdr_scale);
          limit_q[2*c+1] <= 16'(init_fc_i[c].data_fc) << fshift(init_fc_i[c].data_scale);
          if (init_fc_i[c].hdr_scale == 2'd2 && init_fc_i[c].hdr_fc == 0) fc_err_o <= 1'b1;  // merged
        end
        cons_q <= '0;
        rem_q  <= '0;
      end else if (inited_q) begin
        if (upd_ok) begin
          if (!inf_q[2*upd_c])
            limit_q[2*upd_c] <= 16'(upd_i.hdr_fc) << fshift(scale_q[2*upd_c]);
          if (!inf_q[2*upd_c+1])
            limit_q[2*upd_c+1] <= 16'(upd_i.data_fc) << fshift(scale_q[2*upd_c+1]);
          if (upd_i.hdr_scale != scale_q[2*upd_c] || upd_i.data_scale != scale_q[2*upd_c+1])
            fc_err_o <= 1'b1;
        end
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

endmodule
