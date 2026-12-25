// LocalPresetIndex (PIPE 7.1 Table 7-17) to transmitter coefficients in units of 1/24 (phy_arch.md §11, PCIe 6.0
// Tables 8-1 and 8-2). Index 22 + k: preset Pk at 32 GT/s. 33: Q0, 34 + k: Qk (k = 1..10) at 64 GT/s; 34 is not used,
// as in the PIPE table (phy_arch.md §6.2, note). Magnitudes: C-1 and C+1 are negative.
module p6_phy_preset_rom (
    input  logic [5:0] index_i,
    output logic [5:0] cm2_o,
    output logic [5:0] cm1_o,
    output logic [5:0] c0_o,
    output logic [5:0] cp1_o
);

  always_comb begin
    case (index_i)
      6'd22: {cm2_o, cm1_o, c0_o, cp1_o} = {6'd0, 6'd0, 6'd18, 6'd6};    // P0
      6'd23: {cm2_o, cm1_o, c0_o, cp1_o} = {6'd0, 6'd0, 6'd20, 6'd4};    // P1
      6'd24: {cm2_o, cm1_o, c0_o, cp1_o} = {6'd0, 6'd0, 6'd19, 6'd5};    // P2
      6'd25: {cm2_o, cm1_o, c0_o, cp1_o} = {6'd0, 6'd0, 6'd21, 6'd3};    // P3
      6'd26: {cm2_o, cm1_o, c0_o, cp1_o} = {6'd0, 6'd0, 6'd24, 6'd0};    // P4
      6'd27: {cm2_o, cm1_o, c0_o, cp1_o} = {6'd0, 6'd2, 6'd22, 6'd0};    // P5
      6'd28: {cm2_o, cm1_o, c0_o, cp1_o} = {6'd0, 6'd3, 6'd21, 6'd0};    // P6
      6'd29: {cm2_o, cm1_o, c0_o, cp1_o} = {6'd0, 6'd2, 6'd17, 6'd5};    // P7
      6'd30: {cm2_o, cm1_o, c0_o, cp1_o} = {6'd0, 6'd3, 6'd18, 6'd3};    // P8
      6'd31: {cm2_o, cm1_o, c0_o, cp1_o} = {6'd0, 6'd4, 6'd20, 6'd0};    // P9
      6'd32: {cm2_o, cm1_o, c0_o, cp1_o} = {6'd0, 6'd0, 6'd16, 6'd8};    // P10
      6'd33: {cm2_o, cm1_o, c0_o, cp1_o} = {6'd0, 6'd0, 6'd24, 6'd0};    // Q0
      6'd35: {cm2_o, cm1_o, c0_o, cp1_o} = {6'd0, 6'd2, 6'd22, 6'd0};    // Q1
      6'd36: {cm2_o, cm1_o, c0_o, cp1_o} = {6'd0, 6'd4, 6'd20, 6'd0};    // Q2
      6'd37: {cm2_o, cm1_o, c0_o, cp1_o} = {6'd0, 6'd0, 6'd22, 6'd2};    // Q3
      6'd38: {cm2_o, cm1_o, c0_o, cp1_o} = {6'd0, 6'd0, 6'd20, 6'd4};    // Q4
      6'd39: {cm2_o, cm1_o, c0_o, cp1_o} = {6'd1, 6'd5, 6'd18, 6'd0};    // Q5
      6'd40: {cm2_o, cm1_o, c0_o, cp1_o} = {6'd1, 6'd3, 6'd17, 6'd3};    // Q6
      6'd41: {cm2_o, cm1_o, c0_o, cp1_o} = {6'd2, 6'd5, 6'd17, 6'd0};    // Q7
      6'd42: {cm2_o, cm1_o, c0_o, cp1_o} = {6'd2, 6'd6, 6'd16, 6'd0};    // Q8
      6'd43: {cm2_o, cm1_o, c0_o, cp1_o} = {6'd2, 6'd6, 6'd15, 6'd1};    // Q9
      6'd44: {cm2_o, cm1_o, c0_o, cp1_o} = {6'd0, 6'd0, 6'd16, 6'd8};    // Q10
      default: {cm2_o, cm1_o, c0_o, cp1_o} = {6'd0, 6'd0, 6'd24, 6'd0};
    endcase
  end

endmodule
