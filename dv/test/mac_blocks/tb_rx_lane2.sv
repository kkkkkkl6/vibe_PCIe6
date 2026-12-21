// Two receive lanes on the same clocks and reset, for checking arrival stamps across lanes.
module tb_rx_lane2
  import p6_mac_pkg::*;
(
    input  logic        clk,
    input  logic        rx_clk,
    input  logic        rst_n,
    input  logic [79:0] rx_data0,
    input  logic [79:0] rx_data1,
    output logic [ 1:0] marker_o,
    output logic [ 1:0] valid_o,
    output logic [13:0] stamp_o
);
  logic [79:0] d[2];
  assign d[0] = rx_data0;
  assign d[1] = rx_data1;
  for (genvar l = 0; l < 2; l++) begin : g_lane
    /* verilator lint_off PINCONNECTEMPTY */
    p6_rx_lane u_lane (
        .clk         (clk),
        .rst_n       (rst_n),
        .arst_n      (rst_n),
        .rx_clk      (rx_clk),
        .rx_data     (d[l]),
        .rx_idle     (1'b0),
        .pol_en_i    (1'b0),
        .pol_clr_i   (1'b0),
        .idle_o      (),
        .locked_o    (),
        .inverted_o  (),
        .code_err_o  (),
        .ts_valid_o  (),
        .ts_o        (),
        .word_valid_o(valid_o[l]),
        .word_o      (),
        .stamp_o     (stamp_o[7*l+:7]),
        .skp_o       (),
        .marker_o    (marker_o[l])
    );
    /* verilator lint_on PINCONNECTEMPTY */
  end
endmodule
