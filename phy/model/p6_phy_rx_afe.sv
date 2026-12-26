// MODEL (simulation only): receiver front end of one Lane: phase interpolator, VGA, ADC (phy_arch.md §8).
//
// Interpolator: makes the RX DSP clock and the times of the samples. Sample n is taken at
//     t = start + n * (1 + ppm * 1e-6) + phase / 64      (UI of the transmitter)
// phase_code_i counts modulo 64 (1 UI); the interpolator turns by the shorter way, so whole UIs are kept here. The
// clock edges follow the sample times, rounded to 1 ps; the times themselves are exact.
// track_i = 0: the far end sends at another rate or not at all. The clock runs on at its own rate, and the sample times
// stay at start_i; they are kept there until both ends match again.
// sig_o: squelch detector, 1 = the largest sample of the block is above SQUELCH (volts, before the VGA).
// The clock runs while en_i is 1. start_i is taken when en_i rises: it sets how far the receiver is behind.
//
// VGA: 0.5 dB per code, 0 .. 31.5 dB. ADC: 6 bits, +/-300 mV, codes -32 .. 31, plus the sign of a sample half a UI
// before each data sample. off_i adds an ADC offset in volts, trim_i takes it
// away: 1/16 LSB (0.59 mV) per code.
module p6_phy_rx_afe #(
    parameter int unsigned SPB = 32,              // symbols per clock
    parameter real SQUELCH = 0.015
) (
    input  logic       en_i,
    input  logic       track_i,
    input  real        ui_ps_i,                    // UI of the transmitter in ps
    input  real        ppm_i,                      // receiver period against transmitter period
    input  real        start_i,                    // time of the first sample, UI
    input  logic [5:0] phase_code_i,
    input  logic [5:0] vga_i,
    input  real        off_i,
    input  logic signed [7:0] trim_i,

    output logic clk_o,
    output real  t_o   [2*SPB],                    // [0..31] data samples, [32..63] edge samples
    input  real  v_i   [2*SPB],                    // voltages at t_o, given by the channel on clk_o

    output logic signed [SPB-1:0][5:0] codes_o,
    output logic        [SPB-1:0]      edge_neg_o,
    output logic                       sig_o,
    output real                        phase_o     // whole phase in UI, for the testbench
);

  real base, half_ps, late_ps;
  int phase;                                       // steps, with whole UIs
  logic [5:0] code_q;

  function automatic int turn(input logic [5:0] now, input logic [5:0] last);
    logic signed [5:0] d;
    d = signed'(now - last);
    return int'(d);
  endfunction

  /* verilator lint_off BLKSEQ */  // a model: plain sequential code
  initial begin
    clk_o = 1'b0;
    phase = 0;
    code_q = '0;
    late_ps = 0.0;
    base = 0.0;
    forever begin
      if (!en_i) begin
        clk_o = 1'b0;
        phase = 0;
        code_q = '0;
        late_ps = 0.0;
        @(posedge en_i);
        base = start_i;
        #1;
      end
      // Low half: the new phase code is there, the next sample times are set
      clk_o = 1'b0;
      set_times();
      wait_ps(ui_ps_i * real'(SPB) * (1.0 + ppm_i * 1.0e-6) / 2.0);
      clk_o = 1'b1;
      base = track_i ? base + real'(SPB) * (1.0 + ppm_i * 1.0e-6) : start_i - real'(phase) / 64.0;
      half_ps = ui_ps_i * real'(SPB) * (1.0 + ppm_i * 1.0e-6) / 2.0;
      wait_ps(half_ps);
    end
  end

  task automatic set_times();
    int step;
    step = turn(phase_code_i, code_q);
    phase = phase + step;
    code_q = phase_code_i;
    late_ps = late_ps + real'(step) / 64.0 * ui_ps_i;        // the clock edges move with the samples
    for (int s = 0; s < int'(SPB); s++) begin
      t_o[s] = base + real'(phase) / 64.0 + real'(s) * (1.0 + ppm_i * 1.0e-6);
      t_o[int'(SPB)+s] = t_o[s] - 0.5;
    end
    phase_o = real'(phase) / 64.0;
  endtask

  // Wait for a real number of ps plus what is still owed; the rest below 1 ps is kept for the next time.
  task automatic wait_ps(input real ps);
    int n;
    late_ps = late_ps + ps;
    n = $rtoi(late_ps);
    if (n < 1) n = 1;
    late_ps = late_ps - real'(n);
    /* verilator lint_off ZERODLY */  // n is at least 1
    #(real'(n) / 1000.0);
    /* verilator lint_on ZERODLY */
  endtask
  /* verilator lint_on BLKSEQ */

  always_comb begin
    real u, off;
    off = off_i + real'(trim_i) * 0.3 / 512.0;
    sig_o = 1'b0;
    for (int s = 0; s < int'(SPB); s++) begin
      if (v_i[s] > SQUELCH || v_i[s] < -SQUELCH) sig_o = 1'b1;
      u = $floor((v_i[s] * $pow(10.0, real'(vga_i) / 40.0) + off) / 0.3 * 32.0);
      codes_o[s] = u > 31.0 ? 6'sd31 : u < -32.0 ? -6'sd32 : 6'($rtoi(u));
      edge_neg_o[s] = v_i[int'(SPB)+s] * $pow(10.0, real'(vga_i) / 40.0) + off < 0.0;
    end
  end

endmodule
