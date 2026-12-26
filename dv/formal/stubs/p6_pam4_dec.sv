// Black box for the formal check that word_i has no effect without valid_i (dv/formal/p6_rx64_twin.sv). Outputs are left
// undriven; the top asserts that both copies get the same inputs and then takes their outputs as the same. The real block
// is tested in dv/test/mac_blocks/test_rx64.py.
module p6_pam4_dec
  import p6_mac_pkg::*;
(
    input  logic            clk,
    input  logic            rst_n,
    input  logic            valid_i,
    input  logic            precode_i,
    input  logic [63:0]     level_i,
    input  pam_kind_t [7:0] kind_i,
    output logic [63:0]     sym_o
);
endmodule
