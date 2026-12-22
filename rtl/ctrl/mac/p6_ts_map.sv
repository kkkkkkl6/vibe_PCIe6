// TS1 / TS2 between the LTSSM (ts_t, the 2.5 GT/s layout) and the symbols of 32 GT/s (128b/130b, Tables
// 4-25 and 4-26, symbols 1-9) and 64 GT/s (1b/1b, Table 4-28, symbols 1-6). Combinational.
//
// 1b/1b carries the Link and Lane numbers only in Configuration and Hot Reset (nums_i). In Recovery symbols
// 1-4 hold the equalization bytes, and the numbers of a received TS count as equal to our own (§4.2.6); in
// Recovery.Idle symbols 1 and 2 are only checked for PAD (Table 4-28, pad_only_i).
// Recovery.RcvrCfg: Table 4-28 lists symbol 1 both as Link number and, for a TS2 in Recovery, as Equalization
// Byte 0. A TS2 is sent with the equalization byte and received without a check of symbol 1.
// Not built yet (M8): equalization fields (sent as 0, not looked at). A received TS0 is dropped.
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
    input  logic [NL-1:0]        link_pad_i,
    input  logic [7:0]           link_i,
    input  logic [NL-1:0]        lane_pad_i,
    input  logic [NL-1:0][7:0]   lane_i,
    input  logic [7:0]           rate_id_i,
    input  logic [7:0]           ctrl_i,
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

  always_comb begin
    for (int l = 0; l < int'(NL); l++) begin
      logic [7:0] lk, ln;
      lk = link_pad_i[l] ? K_PAD : link_i;
      ln = lane_pad_i[l] ? K_PAD : lane_i[l];
      // symbol 3 (N_FTS) is Reserved in Flit Mode; symbols 7-9 of a TS2 are identifiers
      tx32_o[l] = {ts2_i ? {3{TS2_ID}} : 24'h0, 8'h00, ctrl_i, rate_id_i, 8'h00, ln, lk};
      tx64_o[l] = {4'h0, tc, rate_id_i[7:1], 1'b0, 16'h0000, nums_i ? {ln, lk} : 16'h0000};
    end
  end

  /* verilator lint_off UNUSEDSIGNAL */  // the equalization symbols are not looked at yet
  function automatic logic [7:0] ctrl_1b(input logic [7:0] s6);
    logic [3:0] t;
    t = s6[3:0];
    ctrl_1b = {3'b000, t == 4'b1000 || t == 4'b1100, 1'b0, t inside {4'b0100, 4'b0101, 4'b0110, 4'b1100},
               t == TC_DISABLE, t == TC_HOT_RESET};
  endfunction

  always_comb begin
    for (int l = 0; l < int'(NL); l++) begin
      ts32_t a;
      ts64_t b;
      logic pad1, pad2;
      a = rx32_i[l];
      b = rx64_i[l];
      pad1 = b.sym[7:0] == K_PAD && (nums_i || pad_only_i);
      pad2 = b.sym[15:8] == K_PAD && (nums_i || pad_only_i);
      if (rate64_i) begin
        ts_valid_o[l] = rx_valid_i[l] && b.kind inside {2'd1, 2'd2};
        ts_o[l] = '{ts2: b.kind == 2'd2, link_pad: pad1, link: nums_i ? b.sym[7:0] : own_link_i, lane_pad: pad2,
                    lane: nums_i ? b.sym[15:8] : 8'(own_lane_i[l]), rate_id: {b.sym[39:33], 1'b1},
                    ctrl: ctrl_1b(b.sym[47:40])};
      end else begin
        ts_valid_o[l] = rx_valid_i[l];
        ts_o[l] = '{ts2: a.ts2, link_pad: a.sym[7:0] == K_PAD, link: a.sym[7:0], lane_pad: a.sym[15:8] == K_PAD,
                    lane: a.sym[15:8], rate_id: a.sym[31:24], ctrl: a.sym[39:32]};
      end
    end
  end
  /* verilator lint_on UNUSEDSIGNAL */

endmodule
