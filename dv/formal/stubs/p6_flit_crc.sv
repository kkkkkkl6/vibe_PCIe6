// Black box for formal checks of control logic around the flit CRC (dv/formal/p6_flit_link.sby).
// Outputs are left undriven and made free inputs (setundef -anyseq), so the properties proven hold
// for any CRC result. The real block is checked separately (dv/test/flit, make formal-ref).
module p6_flit_crc (
    input  logic [8*242-1:0] data_i,
    output logic [  8*8-1:0] crc_o
);
endmodule
