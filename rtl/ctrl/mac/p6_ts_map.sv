// TS0 / TS1 / TS2 between the LTSSM (ts_t, the 2.5 GT/s layout) and the symbols of 32 GT/s (128b/130b, Tables
// 4-25 and 4-26, symbols 1-9) and 64 GT/s (1b/1b, Tables 4-28 and 4-29, symbols 1-6). Combinational.
//
// 1b/1b carries the Link and Lane numbers only in Configuration and Hot Reset (nums_i). In Recovery symbols
// 1-4 hold the equalization bytes, and the numbers of a received TS count as equal to our own (§4.2.6); in
// Recovery.Idle symbols 1 and 2 are only checked for PAD (Table 4-28, pad_only_i).
// Recovery.RcvrCfg: Table 4-28 lists symbol 1 both as Link number and, for a TS2 in Recovery, as Equalization
// Byte 0. A TS2 is sent with the equalization byte and received without a check of symbol 1.
// req_eq_i sets Request Equalization with the present rate as Equalization Request Data Rate (TS2).
module p6_ts_map
  import p6_mac_pkg::*;
#(
    parameter int unsigned NL = 4
) (
    input  logic                 rate64_i,
    input  logic                 nums_i,       // state with explicit Link and Lane numbers in 1b/1b
    input  logic                 pad_only_i,   // Recovery.Idle
    // transmit
    input  logic                 ts2_i,
    input  logic                 ts0_i,        // TS0 (64 GT/s)
    input  logic                 eq_ts_i,      // TS2 at 32 GT/s: 128b/130b EQ TS2
    input  logic                 req_eq_i,     // TS2: Request Equalization
    input  eq_ts_t [NL-1:0]      eq_i,
    input  logic [NL-1:0]        link_pad_i,
    input  logic [7:0]           link_i,
    input  logic [NL-1:0]        lane_pad_i,
    input  logic [NL-1:0][7:0]   lane_i,
    input  logic [7:0]           rate_id_i,
    input  logic [7:0]           ctrl_i,
    output logic [NL-1:0][7:0]   eq_sym_o,     // symbol 6 of an EQ TS2 at 2.5 GT/s, symbol 7 at 32 GT/s
    output logic [NL-1:0][71:0]  tx32_o,
    output logic [NL-1:0][47:0]  tx64_o,
    // receive
    input  logic [7:0]           own_link_i,
    input  logic [NL-1:0][3:0]   own_lane_i,
    input  logic [NL-1:0]        rx_valid_i,
    input  ts32_t [NL-1:0]       rx32_i,
    input  ts64_t [NL-1:0]       rx64_i,
    output logic [NL-1:0]        ts_valid_o,
    output ts_t [NL-1:0]         ts_o
);

  // Training Control of 1b/1b (Table 4-28 symbol 6 bits 3:0)
  localparam logic [3:0] TC_HOT_RESET = 4'b0001;
  localparam logic [3:0] TC_DISABLE = 4'b0010;

  logic [3:0] tc;
  assign tc = ctrl_i[0] ? TC_HOT_RESET : (ctrl_i[1] ? TC_DISABLE : 4'b0000);

  // the odd bits {7,5,3,1} of a TS0 symbol carry its 4 bits (Table 4-29)
  function automatic logic [7:0] odd(input logic [3:0] n);
    odd = {n[3], 1'b0, n[2], 1'b0, n[1], 1'b0, n[0], 1'b0};
  endfunction
  /* verilator lint_off UNUSEDSIGNAL */
  function automatic logic [3:0] nib(input logic [7:0] b);
    nib = {b[7], b[5], b[3], b[1]};
  endfunction
  /* verilator lint_on UNUSEDSIGNAL */

  /* verilator lint_off UNUSEDSIGNAL */  // not every field is in a TS0
  // Table 4-29, symbols 1-6
  function automatic logic [47:0] ts0_sym(input eq_ts_t e);
    logic ph01, co;
    ph01 = !e.ec[1];                                  // Phases 0 and 1: FS, LF and the preset
    co = e.ec == 2'b10 && !e.use_pre;                 // Phase 2, Use Coefficients
    ts0_sym = '0;
    ts0_sym[7:0] = odd({e.ec == 2'b10 && e.use_pre, e.rst_cnt, e.ec});
    if (ph01 || co) ts0_sym[15:8] = odd(e.c.cm1[3:0]);
    if (ph01) ts0_sym[23:16] = odd({e.c.c0[1:0], e.c.cm1[5:4]});
    else if (co) ts0_sym[23:16] = odd(e.c.cp1[3:0]);
    if (ph01) ts0_sym[31:24] = odd(e.c.c0[5:2]);
    else if (co) ts0_sym[31:24] = odd({e.c.cm2, e.c.cp1[4]});
    if (ph01 || (e.ec == 2'b10 && e.use_pre)) ts0_sym[39:32] = odd(e.preset);
    else if (co) ts0_sym[39:32] = odd(e.c.c0[3:0]);
    ts0_sym[47:40] = odd({1'b0, e.ext, co ? e.c.c0[5:4] : 2'b00});
  endfunction

  function automatic eq_ts_t ts0_eq(input logic [47:0] s);
    logic [3:0] b0, b1, b2, b3, b4, b5;
    {b5, b4, b3, b2, b1, b0} = {nib(s[47:40]), nib(s[39:32]), nib(s[31:24]), nib(s[23:16]), nib(s[15:8]), nib(s[7:0])};
    ts0_eq = '0;
    ts0_eq.ec = b0[1:0];
    ts0_eq.rst_cnt = b0[2];
    ts0_eq.ext = b5[2];
    if (!b0[1]) begin
      ts0_eq.c.cm1 = {b2[1:0], b1};
      ts0_eq.c.c0 = {b3, b2[3:2]};
      ts0_eq.preset = b4;
    end else if (!b0[0]) begin
      ts0_eq.use_pre = b0[3];
      if (b0[3]) ts0_eq.preset = b4;
      else ts0_eq.c = '{cm2: b3[3:1], cm1: {2'b00, b1}, c0: {b5[1:0], b4}, cp1: {1'b0, b3[0], b2}};
    end
  endfunction
  /* verilator lint_on UNUSEDSIGNAL */

  always_comb begin
    for (int l = 0; l < int'(NL); l++) begin
      logic [7:0] lk, ln, s6;
      eq_ts_t e;
      e = eq_i[l];
      lk = link_pad_i[l] ? K_PAD : link_i;
      ln = lane_pad_i[l] ? K_PAD : lane_i[l];
      s6 = {e.use_pre, e.preset, e.rst_cnt, e.ec};
      eq_sym_o[l] = {1'b1, e.preset, 2'b00, e.precode};
      // symbol 3 (N_FTS) is Reserved in Flit Mode. TS2: symbol 6 = no equalization request, symbol 7 = EQ
      // information or an identifier, symbols 8 and 9 identifiers. TS1: symbols 6-9; the parity bit is added
      // by the transmitter
      tx32_o[l][39:0] = {ctrl_i, rate_id_i, 8'h00, ln, lk};
      if (ts2_i) tx32_o[l][71:40] = {{2{TS2_ID}}, eq_ts_i ? eq_sym_o[l] : TS2_ID,
                                      req_eq_i ? 8'h90 : 8'h00};  // 01b: 32 GT/s
      else tx32_o[l][71:40] = {1'b0, e.reject, e.c.cp1, 2'b00, e.c.c0, e.ext, e.precode, e.c.cm1, s6};
      // 1b/1b
      tx64_o[l] = {4'h0, tc, rate_id_i[7:1], 1'b0, 32'h0};
      if (ts0_i) tx64_o[l] = ts0_sym(e);
      else if (nums_i) tx64_o[l][15:0] = {ln, lk};
      else if (ts2_i) tx64_o[l][7:0] = req_eq_i ? 8'h98 : 8'h00;    // 011b: 64 GT/s
      else
        tx64_o[l][31:0] = {3'b000, e.c.cp1[4:0], e.reject, e.c.cm2, e.c.cm1[3:0], e.ext, e.precode, e.c.c0, s6};
    end
  end

  function automatic logic [7:0] ctrl_1b(input logic [3:0] t);
    ctrl_1b = {3'b000, t == 4'b1000 || t == 4'b1100, 1'b0, t inside {4'b0100, 4'b0101, 4'b0110, 4'b1100},
               t == TC_DISABLE, t == TC_HOT_RESET};
  endfunction

  /* verilator lint_off UNUSEDSIGNAL */  // reserved bits
  always_comb begin
    for (int l = 0; l < int'(NL); l++) begin
      ts32_t a;
      ts64_t b;
      logic pad1, pad2;
      a = rx32_i[l];
      b = rx64_i[l];
      pad1 = b.sym[7:0] == K_PAD && (nums_i || pad_only_i);
      pad2 = b.sym[15:8] == K_PAD && (nums_i || pad_only_i);
      ts_valid_o[l] = rx_valid_i[l];
      ts_o[l] = '0;
      if (rate64_i) begin
        ts_valid_o[l] = rx_valid_i[l] && b.kind != 2'd0;
        ts_o[l].ts0 = b.kind == 2'd3;
        ts_o[l].ts2 = b.kind == 2'd2;
        ts_o[l].link_pad = pad1;
        ts_o[l].link = nums_i ? b.sym[7:0] : own_link_i;
        ts_o[l].lane_pad = pad2;
        ts_o[l].lane = nums_i ? b.sym[15:8] : 8'(own_lane_i[l]);
        if (b.kind == 2'd3) ts_o[l].eq = ts0_eq(b.sym);
        else begin
          ts_o[l].rate_id = {b.sym[39:33], 1'b1};
          ts_o[l].ctrl = ctrl_1b(b.sym[43:40]);
          if (!nums_i && b.kind == 2'd2) ts_o[l].req = {b.sym[7:6], b.sym[4:3]};
          if (!nums_i && b.kind == 2'd1)
            ts_o[l].eq = '{ec: b.sym[1:0], rst_cnt: b.sym[2], preset: b.sym[6:3], use_pre: b.sym[7],
                           c: '{c0: b.sym[13:8], cm1: {2'b00, b.sym[19:16]}, cm2: b.sym[22:20],
                                cp1: {1'b0, b.sym[28:24]}},
                           precode: b.sym[14], ext: b.sym[15], reject: b.sym[23]};
        end
      end else begin
        ts_o[l].ts2 = a.ts2;
        ts_o[l].link_pad = a.sym[7:0] == K_PAD;
        ts_o[l].link = a.sym[7:0];
        ts_o[l].lane_pad = a.sym[15:8] == K_PAD;
        ts_o[l].lane = a.sym[15:8];
        ts_o[l].rate_id = a.sym[31:24];
        ts_o[l].ctrl = a.sym[39:32];
        if (a.ts2) begin
          ts_o[l].req = a.sym[47:44];
          ts_o[l].eq_ts = a.sym[55];
          if (a.sym[55]) begin
            ts_o[l].eq.preset = a.sym[54:51];
            ts_o[l].eq.precode = a.sym[48];
          end
        end else
          ts_o[l].eq = '{ec: a.sym[41:40], rst_cnt: a.sym[42], preset: a.sym[46:43], use_pre: a.sym[47],
                         c: '{cm2: 3'd0, cm1: a.sym[53:48], c0: a.sym[61:56], cp1: a.sym[69:64]},
                         precode: a.sym[54], ext: a.sym[55], reject: a.sym[70]};
      end
    end
  end
  /* verilator lint_on UNUSEDSIGNAL */

endmodule
