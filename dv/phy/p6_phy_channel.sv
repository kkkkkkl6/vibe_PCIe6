// MODEL (simulation only): the wires between two PHYs, one Lane, including the CTLE (it is linear, phy_arch.md §9).
//
// TX side: 32 volts per tx_clk, symbol n is launched at t = n (UI of the transmitter), plus jitter.
// RX side: on rx_clk, the voltages at the times rx_t_i. The sum runs over the edges of the last 64 UI:
//     v(t) = (level before them) * step(end) + sum of (a[k] - a[k-1]) * step(t - k - jitter[k])
// step() is a table made by refmodel/phy/channel.py (write_tables), 32 points per UI, linear in between; table_i
// selects rate, channel and CTLE setting and may change at any time.
// HIST must be a power of two. The receiver must stay at least 2 UI (plus the jitter) behind the transmitter, and less than HIST - 100 UI.
//
// seed_i starts the random numbers in reset. Knobs, may change at any time:
//   noise_i          V rms, Gaussian                    rj_i, dj_i   UI rms, UI peak to peak (dual Dirac), per edge
//   sj_amp_i, sj_freq_i   sinusoidal jitter, UI peak to peak, cycles per UI
//   invert_i         polarity                           loss_i       no signal (0 V), noise only
//   skew_i           delay in UI                        burst_i      this block of 32 symbols has its sign flipped
//   xt_i, xt_v_i     crosstalk: gain, and the clean voltage of another Lane at the same times (clean_v_o there)
module p6_phy_channel #(
    parameter int unsigned HIST = 1024,
    parameter int unsigned RX_SAMPLES = 32       // per rx_clk
) (
    input logic tx_clk,
    input logic rst_n,
    input real  tx_v_i[32],

    input  logic rx_clk,
    input  real  rx_t_i   [RX_SAMPLES],
    output real  rx_v_o   [RX_SAMPLES],
    output real  clean_v_o[RX_SAMPLES],

    input int unsigned        seed_i,
    input int unsigned        table_i,
    input real                noise_i,
    input real                rj_i,
    input real                dj_i,
    input real                sj_amp_i,
    input real                sj_freq_i,
    input real                skew_i,
    input logic               invert_i,
    input logic               loss_i,
    input logic               burst_i,
    input real                xt_i,
    input real                xt_v_i[RX_SAMPLES],
    output longint            tx_n_o       // symbols launched so far
);

  localparam int unsigned SPAN = 64;
  localparam int unsigned OSR = 32;
  localparam int unsigned N_TABLES = 195;
  localparam real PI2 = 6.283185307179586;

  logic signed [31:0] step_mem[N_TABLES*SPAN*OSR];
  initial begin
    string file;
    if (!$value$plusargs("phy_tables=%s", file)) $fatal(1, "p6_phy_channel: +phy_tables=<file> is missing");
    $readmemh(file, step_mem);
  end

  real a_mem[HIST];      // level of symbol n mod HIST
  real j_mem[HIST];      // jitter of the edge before it
  longint n_q;
  longint unsigned rnd_q;

  // 53-bit uniform numbers in (0, 1): splitmix64
  function automatic real uniform();
    longint unsigned z;
    rnd_q = rnd_q + 64'h9E3779B97F4A7C15;
    z = rnd_q;
    z = (z ^ (z >> 30)) * 64'hBF58476D1CE4E5B9;
    z = (z ^ (z >> 27)) * 64'h94D049BB133111EB;
    z = z ^ (z >> 31);
    return (real'(z >> 11) + 0.5) / 9007199254740992.0;
  endfunction

  function automatic real gauss();
    real r;
    r = $sqrt(-2.0 * $ln(uniform()));
    return r * $cos(PI2 * uniform());
  endfunction

  function automatic real slow_jitter(input real n);
    return sj_amp_i / 2.0 * $sin(PI2 * sj_freq_i * n);
  endfunction

  function automatic real step_at(input real age);
    real pos;
    int i;
    pos = age * real'(OSR);
    if (pos <= 0.0) return real'(step_mem[table_i*SPAN*OSR]) / 268435456.0;
    if (pos >= real'(SPAN * OSR - 1)) return real'(step_mem[table_i*SPAN*OSR+SPAN*OSR-1]) / 268435456.0;
    i = $rtoi(pos);
    pos = pos - real'(i);
    return (real'(step_mem[table_i*SPAN*OSR+32'(i)]) * (1.0 - pos)
          + real'(step_mem[table_i*SPAN*OSR+32'(i)+1]) * pos) / 268435456.0;
  endfunction

  function automatic real level(input longint k);
    return k < 0 ? 0.0 : a_mem[32'(k)%HIST];
  endfunction

  function automatic real clean(input real t_rx);
    real t, v;
    longint last;
    t = t_rx - skew_i;
    if (t < 0.0) return 0.0;
    last = longint'($floor(t - slow_jitter($floor(t)))) + 1;
    v = level(last - longint'(SPAN) - 2) * step_at(1.0e6);
    for (longint k = last - longint'(SPAN) - 1; k <= last; k++) begin
      if (k >= 0 && level(k) != level(k - 1)) begin
        v += (level(k) - level(k - 1)) * step_at(t - real'(k) - j_mem[32'(k)%HIST]);
      end
    end
    return invert_i ? -v : v;
  endfunction

  assign tx_n_o = n_q;

  /* verilator lint_off BLKSEQ */  // a model: plain sequential code
  always @(posedge tx_clk or negedge rst_n) begin
    if (!rst_n) begin
      n_q <= 0;
      rnd_q = 64'(seed_i);
    end else begin
      for (int s = 0; s < 32; s++) begin
        logic [$clog2(HIST)-1:0] w;
        w = $clog2(HIST)'(n_q + longint'(s));
        a_mem[w] = loss_i ? 0.0 : burst_i ? -tx_v_i[s] : tx_v_i[s];
        j_mem[w] = slow_jitter(real'(n_q) + real'(s));
        if (rj_i != 0.0) j_mem[w] += rj_i * gauss();
        if (dj_i != 0.0) j_mem[w] += uniform() < 0.5 ? -dj_i / 2.0 : dj_i / 2.0;
      end
      n_q <= n_q + 32;
    end
  end

  always @(posedge rx_clk or negedge rst_n) begin
    if (!rst_n) begin
      for (int s = 0; s < int'(RX_SAMPLES); s++) begin
        rx_v_o[s] = 0.0;
        clean_v_o[s] = 0.0;
      end
    end else begin
      for (int s = 0; s < int'(RX_SAMPLES); s++) begin
        clean_v_o[s] = clean(rx_t_i[s]);
        rx_v_o[s] = clean_v_o[s] + xt_i * xt_v_i[s];
        if (noise_i != 0.0) rx_v_o[s] += noise_i * gauss();
      end
    end
  end

  /* verilator lint_on BLKSEQ */

endmodule
