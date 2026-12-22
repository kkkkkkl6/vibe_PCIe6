// Receive path of the Link at 32 and 64 GT/s, after the elastic buffers (one 64-bit word per Lane and
// PCLK: 64 serial bits at 32 GT/s, 32 PAM4 levels at 64 GT/s):
//   p6_rx32_lane / p6_rx64_lane (x NL) -> p6_rx_deskew -> p6_rx_data -> flits
// The Lane receivers give Ordered Set events and TS per Lane, and decoded words without the SKP Ordered
// Sets. Deskew uses the first word after an EIEOS (§4.2.5.12: allowed with 128b/130b and 1b/1b). Lane-to-Lane skew is at most
// 5 ns (LRX-SKEW, Table 8-11): 20 symbol times at 32 GT/s, 40 at 64 GT/s. EIEOS markers are at least 512
// symbol times apart (32 TS, §4.2.5.3), so heads at most 48 apart belong to the same EIEOS.
// rate64_i, mask_i, logical_i and wlog2_i change only while the Lanes are idle.
module p6_rx_hs
  import p6_mac_pkg::*;
#(
    parameter int unsigned NL = 4
) (
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic                    rate64_i,     // 1: 64 GT/s, 0: 32 GT/s
    input  logic [NL-1:0]           valid_i,
    input  logic [NL-1:0][63:0]     word_i,
    input  logic [NL-1:0]           idle_i,
    input  logic [NL-1:0]           precode_i,
    // configured Link
    input  logic [NL-1:0]           mask_i,
    input  logic [NL-1:0][3:0]      logical_i,
    input  logic [2:0]              wlog2_i,
    // from the LTSSM
    input  logic                    shift_ok_i,   // Recovery.RcvrLock
    input  logic                    recover_i,    // pulse: Recovery was entered
    input  logic                    clear_i,      // pulse: deskew again
    input  logic [8*14-1:0]         idle_tail_i,
    // per Lane
    output logic [NL-1:0]           aligned_o,
    output logic [NL-1:0]           stream_o,
    output logic [NL-1:0]           ts_valid_o,
    output ts32_t [NL-1:0]          ts32_o,
    output ts64_t [NL-1:0]          ts64_o,
    output logic [NL-1:0]           eieos_o,
    output logic [NL-1:0]           eios_o,
    output logic [NL-1:0]           framing_err_o,
    // Link
    output logic                    deskew_ok_o,
    output logic                    misalign_o,
    output logic [8*256-1:0]        flit_o,
    output logic                    flit_valid_o,
    output logic                    idle_flit_o,
    output logic                    bad_flit_o,
    output logic                    cut_o
);

  logic [NL-1:0] w_valid, w_marker;
  sym_t [NL-1:0][7:0] w_word;
  logic [NL-1:0][10:0] w_stamp;

  for (genvar l = 0; l < int'(NL); l++) begin : g_lane
    logic [22:0] seed;
    logic [1:0] al, st, tv, ee, ei, fe, ov, om;
    sym_t [1:0][7:0] ow;
    logic [1:0][10:0] os;
    assign seed = LANE_SEEDS[logical_i[l][2:0]];

    /* verilator lint_off PINCONNECTEMPTY */
    p6_rx32_lane u_rx32 (
        .clk          (clk),
        .rst_n        (rst_n),
        .valid_i      (valid_i[l] && !rate64_i),
        .word_i       (word_i[l]),
        .idle_i       (idle_i[l] || rate64_i),
        .precode_i    (precode_i[l]),
        .seed_i       (seed),
        .os_flits_i   (os_flits32(wlog2_i)),
        .flit_blks_i  (5'd16 >> wlog2_i),
        .recover_i    (recover_i),
        .aligned_o    (al[0]),
        .stream_o     (st[0]),
        .ts_valid_o   (tv[0]),
        .ts_o         (ts32_o[l]),
        .eieos_o      (ee[0]),
        .eios_o       (ei[0]),
        .sds_o        (),
        .skp_o        (),
        .framing_err_o(fe[0]),
        .out_valid_o  (ov[0]),
        .out_o        (ow[0]),
        .out_marker_o (om[0]),
        .out_stamp_o  (os[0])
    );

    p6_rx64_lane u_rx64 (
        .clk          (clk),
        .rst_n        (rst_n),
        .valid_i      (valid_i[l] && rate64_i),
        .word_i       (word_i[l]),
        .idle_i       (idle_i[l] || !rate64_i),
        .precode_i    (precode_i[l]),
        .seed_i       (seed),
        .os_flits_i   (os_flits64(wlog2_i)),
        .flit_words_i (6'd32 >> wlog2_i),
        .shift_ok_i   (shift_ok_i),
        .recover_i    (recover_i),
        .aligned_o    (al[1]),
        .stream_o     (st[1]),
        .ts_valid_o   (tv[1]),
        .ts_o         (ts64_o[l]),
        .eieos_o      (ee[1]),
        .eios_o       (ei[1]),
        .sds_o        (),
        .skp_o        (),
        .framing_err_o(fe[1]),
        .out_valid_o  (ov[1]),
        .out_o        (ow[1]),
        .out_marker_o (om[1]),
        .out_stamp_o  (os[1])
    );
    /* verilator lint_on PINCONNECTEMPTY */

    assign aligned_o[l]     = al[rate64_i];
    assign stream_o[l]      = st[rate64_i];
    assign ts_valid_o[l]    = tv[rate64_i];
    assign eieos_o[l]       = ee[rate64_i];
    assign eios_o[l]        = ei[rate64_i];
    assign framing_err_o[l] = fe[rate64_i];
    assign w_valid[l]       = ov[rate64_i];
    assign w_word[l]        = ow[rate64_i];
    assign w_marker[l]      = om[rate64_i];
    assign w_stamp[l]       = os[rate64_i];
  end

  logic dk_valid;
  sym_t [NL-1:0][7:0] dk_word;

  /* verilator lint_off PINCONNECTEMPTY */
  p6_rx_deskew #(
      .NL   (NL),
      .D    (16),
      .SW   (11),
      .LIMIT(48)
  ) u_deskew (
      .clk       (clk),
      .rst_n     (rst_n),
      .clear_i   (clear_i),
      .mask_i    (mask_i),
      .valid_i   (w_valid),
      .word_i    (w_word),
      .stamp_i   (w_stamp),
      .skp_i     ('0),
      .marker_i  (w_marker),
      .valid_o   (dk_valid),
      .word_o    (dk_word),
      .skp_o     (),
      .marker_o  (),
      .aligned_o (deskew_ok_o),
      .misalign_o(misalign_o)
  );

  p6_rx_data #(
      .NL(NL)
  ) u_rxd (
      .clk         (clk),
      .rst_n       (rst_n),
      .valid_i     (dk_valid),
      .word_i      (dk_word),
      .skp_i       (1'b0),
      .plain_i     (1'b1),
      .mask_i      (mask_i),
      .logical_i   (logical_i),
      .wlog2_i     (wlog2_i),
      .flit_mode_i (1'b1),
      .idle_tail_i (idle_tail_i),
      .flit_o      (flit_o),
      .flit_valid_o(flit_valid_o),
      .idle_flit_o (idle_flit_o),
      .bad_flit_o  (bad_flit_o),
      .cut_o       (cut_o),
      .idle_word_o (),
      .data_err_o  ()
  );
  /* verilator lint_on PINCONNECTEMPTY */

endmodule
