// Black box for formal checks of control logic around the flit FEC (dv/formal/p6_flit_link.sby).
// Outputs are left undriven and made free inputs (setundef -anyseq), so the properties proven hold
// for any FEC result. The real block is checked separately (dv/test/flit, make formal-ref).
module p6_fec_enc (
    input  logic [8*250-1:0] data_i,
    output logic [  8*6-1:0] ecc_o
);
endmodule
