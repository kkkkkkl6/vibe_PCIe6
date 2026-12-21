// Black box for formal checks of the 64 GT/s transmit sequencing (dv/formal/p6_tx64.sby). Outputs are
// left undriven and made free inputs (setundef -anyseq). The real block is tested in
// dv/test/mac_blocks/test_tx64.py against refmodel/pam4.py.
module p6_pam4_enc
  import p6_mac_pkg::*;
(
    input  logic              clk,
    input  logic              rst_n,
    input  logic              valid_i,
    input  logic              precode_i,
    input  logic [63:0]       sym_i,
    input  pam_kind_t [7:0]   kind_i,
    output logic [63:0]       level_o,
    output logic signed [7:0] dc_o
);
endmodule
