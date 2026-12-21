// Black box for formal checks of control logic around the flit FEC (dv/formal/p6_flit_link.sby).
// Outputs are left undriven and made free inputs (setundef -anyseq), so the properties proven hold
// for any FEC result. The real block is checked separately (dv/test/flit, make formal-ref).
module p6_fec_dec (
    input  logic [  8*256-1:0] flit_i,
    output logic [  8*250-1:0] data_o,
    output logic [        2:0] no_err_o,
    output logic [        2:0] single_err_o,
    output logic [        2:0] unc_err_o,
    output logic [    3*7-1:0] err_idx_o,
    output logic [    3*8-1:0] synd_check_o,
    output logic [    3*8-1:0] synd_parity_o
);
endmodule
