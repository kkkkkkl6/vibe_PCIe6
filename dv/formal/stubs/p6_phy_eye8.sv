// Black box for the formal check of the counters of the eye monitor (dv/formal/p6_phy_eye_mon.sby, task prove). The
// outputs are free inputs inside the ranges that task eye8 proves for the real block.
module p6_phy_eye8 (
    input  logic                    pam4_i,
    input  logic        [ 6:0]      off_i,
    input  logic        [7:0][ 1:0] level_i,
    input  logic signed [7:0][10:0] z_i,
    input  logic signed [7:0][10:0] e_i,
    output logic        [2:0][ 9:0] up_o,
    output logic        [2:0][ 9:0] down_o,
    output logic        [16:0]      sq_o,
    output logic signed [10:0]      sum_o,
    output logic        [ 3:0]      near_o
);
  always_comb begin
    assume (sq_o <= 17'd129032);
    assume ($signed(sum_o) <= 11'sd1016 && $signed(sum_o) >= -11'sd1016);
    assume (near_o <= 4'd8);
  end
endmodule
