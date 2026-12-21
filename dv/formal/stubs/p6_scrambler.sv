// Black box for formal checks of the 64 GT/s transmit sequencing (dv/formal/p6_tx64.sby). Outputs are
// left undriven and made free inputs (setundef -anyseq). The real block is tested in dv/test/scrambler
// and dv/test/mac_blocks/test_tx64.py.
module p6_scrambler #(
    parameter int unsigned NBYTES = 4,
    parameter bit          GEN3   = 1'b1
) (
    input  logic                clk,
    input  logic                rst_n,
    input  logic [        22:0] seed_i,
    input  logic                load_i,
    input  logic                valid_i,
    input  logic [8*NBYTES-1:0] data_i,
    input  logic [  NBYTES-1:0] scramble_i,
    input  logic [  NBYTES-1:0] advance_i,
    input  logic [  NBYTES-1:0] init_i,
    output logic [8*NBYTES-1:0] data_o,
    output logic [         22:0] lfsr_o
);
endmodule
