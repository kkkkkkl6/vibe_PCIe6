// One Lane from the PIPE receive words to the Ordered Set events at 32 and 64 GT/s: p6_rx_lane (SKP drop, elastic
// buffer) and p6_rx_hs, connected as in p6_mac.
module tb_rx_eios
  import p6_mac_pkg::*;
(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        rx_clk,
    input  logic [79:0] rx_data,
    input  logic        rx_idle,
    input  logic        r64_i,
    input  logic        flush_i,
    output logic        idle_o,
    output logic        aligned_o,
    output logic        eieos_o,
    output logic        eios_o,
    output logic        framing_err_o
);
  logic raw_valid, raw_mark;
  logic [63:0] raw_word;

  /* verilator lint_off PINCONNECTEMPTY */
  p6_rx_lane u_lane (
      .clk         (clk),
      .rst_n       (rst_n),
      .arst_n      (rst_n),
      .rx_clk      (rx_clk),
      .rx_data     (rx_data),
      .rx_idle     (rx_idle),
      .pol_en_i    (1'b0),
      .pol_clr_i   (1'b0),
      .hs_i        (1'b1),
      .r64_i       (r64_i),
      .flush_i     (flush_i),
      .stream_i    (1'b0),
      .idle_o      (idle_o),
      .locked_o    (),
      .inverted_o  (),
      .eios_o      (),
      .code_err_o  (),
      .raw_valid_o (raw_valid),
      .raw_word_o  (raw_word),
      .raw_mark_o  (raw_mark),
      .ts_valid_o  (),
      .ts_o        (),
      .word_valid_o(),
      .word_o      (),
      .stamp_o     (),
      .moved_o     (),
      .skp_o       (),
      .marker_o    ()
  );
  p6_rx_hs #(
      .NL(1)
  ) u_hs (
      .clk          (clk),
      .rst_n        (rst_n),
      .rate64_i     (r64_i),
      .valid_i      (raw_valid),
      .word_i       (raw_word),
      .mark_i       (raw_mark),
      .idle_i       (idle_o),
      .precode_i    (1'b0),
      .mask_i       (1'b1),
      .logical_i    (4'd0),
      .wlog2_i      (3'd0),
      .shift_ok_i   (1'b0),
      .recover_i    (1'b0),
      .clear_i      (1'b0),
      .idle_tail_i  ('0),
      .dn_ok_i      (1'b0),
      .dn_wl_i      ('0),
      .up_ok_i      (1'b0),
      .up_wl_i      ('0),
      .act_o        (),
      .wl_o         (),
      .l0p_err_o    (),
      .stream_end_o (),
      .aligned_o    (aligned_o),
      .stream_o     (),
      .ts_valid_o   (),
      .ts32_o       (),
      .ts64_o       (),
      .eieos_o      (eieos_o),
      .eios_o       (eios_o),
      .framing_err_o(framing_err_o),
      .deskew_ok_o  (),
      .misalign_o   (),
      .flit_o       (),
      .flit_valid_o (),
      .idle_flit_o  (),
      .bad_flit_o   (),
      .cut_o        ()
  );
  /* verilator lint_on PINCONNECTEMPTY */
endmodule
