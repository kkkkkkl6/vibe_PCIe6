// NL Lanes from the PIPE receive words to flits at 32 and 64 GT/s, with L0p: p6_rx_lane (SKP drop, elastic buffer) and
// p6_rx_hs (Lane receivers, deskew, width changes), connected as in p6_mac.
module tb_rx_l0p
  import p6_mac_pkg::*;
#(
    parameter int unsigned NL = 4
) (
    input  logic                clk,
    input  logic                rst_n,
    input  logic                rx_clk,
    input  logic [NL-1:0][79:0] rx_data,
    input  logic [NL-1:0]       rx_idle,
    input  logic                r64_i,
    input  logic [NL-1:0][3:0]  logical_i,
    input  logic [2:0]          wlog2_i,
    input  logic                dn_ok_i,
    input  logic [2:0]          dn_wl_i,
    input  logic                up_ok_i,
    input  logic [2:0]          up_wl_i,
    output logic [2:0]          wl_o,
    output logic                l0p_err_o,
    output logic [NL-1:0]       eios_o,
    output logic [NL-1:0]       framing_err_o,
    output logic                misalign_o,
    output logic [8*256-1:0]    flit_o,
    output logic                flit_valid_o,
    output logic                cut_o
);
  logic [NL-1:0] raw_valid, raw_mark, idle;
  logic [NL-1:0][63:0] raw_word;

  /* verilator lint_off PINCONNECTEMPTY */
  for (genvar l = 0; l < int'(NL); l++) begin : g_lane
    p6_rx_lane u_lane (
        .clk         (clk),
        .rst_n       (rst_n),
        .arst_n      (rst_n),
        .rx_clk      (rx_clk),
        .rx_data     (rx_data[l]),
        .rx_idle     (rx_idle[l]),
        .pol_en_i    (1'b0),
        .pol_clr_i   (1'b0),
        .hs_i        (1'b1),
        .r64_i       (r64_i),
        .flush_i     (1'b0),
        .stream_i    (1'b0),
        .idle_o      (idle[l]),
        .locked_o    (),
        .inverted_o  (),
        .eios_o      (),
        .code_err_o  (),
        .raw_valid_o (raw_valid[l]),
        .raw_word_o  (raw_word[l]),
        .raw_mark_o  (raw_mark[l]),
        .ts_valid_o  (),
        .ts_o        (),
        .word_valid_o(),
        .word_o      (),
        .stamp_o     (),
        .moved_o     (),
        .skp_o       (),
        .marker_o    ()
    );
  end
  p6_rx_hs #(
      .NL(NL)
  ) u_hs (
      .clk          (clk),
      .rst_n        (rst_n),
      .rate64_i     (r64_i),
      .valid_i      (raw_valid),
      .word_i       (raw_word),
      .mark_i       (raw_mark),
      .idle_i       (idle),
      .precode_i    ('0),
      .mask_i       ('1),
      .logical_i    (logical_i),
      .wlog2_i      (wlog2_i),
      .shift_ok_i   (1'b0),
      .recover_i    (1'b0),
      .clear_i      (1'b0),
      .idle_tail_i  ('0),
      .dn_ok_i      (dn_ok_i),
      .dn_wl_i      (dn_wl_i),
      .up_ok_i      (up_ok_i),
      .up_wl_i      (up_wl_i),
      .act_o        (),
      .wl_o         (wl_o),
      .l0p_err_o    (l0p_err_o),
      .stream_end_o (),
      .aligned_o    (),
      .stream_o     (),
      .ts_valid_o   (),
      .ts32_o       (),
      .ts64_o       (),
      .eieos_o      (),
      .eios_o       (eios_o),
      .framing_err_o(framing_err_o),
      .deskew_ok_o  (),
      .misalign_o   (misalign_o),
      .flit_o       (flit_o),
      .flit_valid_o (flit_valid_o),
      .idle_flit_o  (),
      .bad_flit_o   (),
      .cut_o        (cut_o)
  );
  /* verilator lint_on PINCONNECTEMPTY */
endmodule
