// TX FFE: 4-tap FIR on symbol values -3, -1, +1, +3, 32 symbols per clock (PCIe 6.0 Figures 8-4 and 8-5).
//   code[n] = C-2 * s[n+2] + C-1 * s[n+1] + C0 * s[n] + C+1 * s[n-1]
// The coefficients are magnitudes in units of 1/24, as in PIPE TxDeemph_C*: C-2 and C0 count positive, C-1 and C+1
// negative (§8.3.3.2). With |C-2| + |C-1| + C0 + |C+1| = 24 the code is within +/-72, exact, no rounding.
// Electrical Idle: an idle symbol gives code 0 and counts as 0 for its neighbors.
// A block leaves when the next clock has come: its last symbols need the first two of the block after it.
// New coefficients apply to whole blocks. Latency 2 clocks.
module p6_phy_tx_ffe (
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic [ 5:0]             cm2_i,
    input  logic [ 5:0]             cm1_i,
    input  logic [ 5:0]             c0_i,
    input  logic [ 5:0]             cp1_i,
    input  logic [63:0]             level_i,
    input  logic [31:0]             idle_i,
    output logic signed [31:0][7:0] code_o
);

  logic [63:0] level_q;
  logic [31:0] idle_q;
  logic [ 1:0] prev_level_q;
  logic        prev_idle_q;

  // Symbols n-1 .. n+2 around the block: index 0 is the symbol before it
  logic [34:0][1:0] lv;
  logic [34:0] id;
  assign lv = {level_i[3:0], level_q, prev_level_q};
  assign id = {idle_i[1:0], idle_q, prev_idle_q};

  // c * s for s = 2 * level - 3
  function automatic logic signed [10:0] mul(input logic [5:0] c, input logic [1:0] l, input logic idle);
    logic signed [10:0] x1, x3;
    x1 = signed'({5'b0, c});
    x3 = x1 + (x1 <<< 1);
    unique case (l)
      2'd0: mul = -x3;
      2'd1: mul = -x1;
      2'd2: mul = x1;
      default: mul = x3;
    endcase
    if (idle) mul = '0;
  endfunction

  /* verilator lint_off UNUSEDSIGNAL */  // the upper bits repeat the sign for legal coefficients
  logic signed [31:0][10:0] sum;
  /* verilator lint_on UNUSEDSIGNAL */
  always_comb begin
    for (int n = 0; n < 32; n++) begin
      sum[n] = mul(cm2_i, lv[n+3], id[n+3]) - mul(cm1_i, lv[n+2], id[n+2])
             + mul(c0_i, lv[n+1], id[n+1]) - mul(cp1_i, lv[n], id[n]);
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      level_q      <= '0;
      idle_q       <= '1;
      prev_level_q <= '0;
      prev_idle_q  <= 1'b1;
      code_o       <= '0;
    end else begin
      level_q      <= level_i;
      idle_q       <= idle_i;
      prev_level_q <= level_q[63:62];
      prev_idle_q  <= idle_q[31];
      for (int n = 0; n < 32; n++) code_o[n] <= idle_q[n] ? '0 : sum[n][7:0];
    end
  end

endmodule
