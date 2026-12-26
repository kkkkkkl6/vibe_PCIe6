// Black box for the formal check of the loop filter (dv/formal/p6_phy_cdr.sby). Outputs are left undriven and made free
// inputs (setundef -anyseq), so the properties proven hold for any detector result. The real block is compared bit by bit
// with the Python model in dv/test/phy/test_phy_rx_blocks.py.
module p6_phy_cdr_pd4 (
    input  logic        [4:0][ 1:0] level_i,
    input  logic signed [4:0][ 6:0] x_i,
    input  logic signed [4:0][10:0] e_i,
    output logic signed [11:0]      mm_o,
    output logic signed [11:0]      xs_o,
    output logic signed [ 4:0]      ss_o
);
endmodule
