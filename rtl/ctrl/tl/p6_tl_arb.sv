// Round-robin arbiter for the TL classes (index 0 Posted, 1 Completion, 2 Non-Posted).
// req_i holds the classes that may go now: the ordering rules of §2.4.1 (an NP or Cpl TLP waits for
// older Posted TLPs) and the credit gate are applied by the caller, so a Posted TLP can always pass a
// blocked NP or Cpl. Among the requests, the one after the last grant wins, so a class that keeps
// requesting is granted within N grants.
module p6_tl_arb #(
    parameter int unsigned N = 3
) (
    input  logic         clk,
    input  logic         rst_n,
    input  logic [N-1:0] req_i,
    output logic [N-1:0] gnt_o,   // one-hot, a subset of req_i; combinational
    input  logic         take_i   // the grant is used this clock: move the pointer past it
);

  logic [N-1:0] last_q;  // one-hot: class granted last (start: as if N-1 was granted)

  always_comb begin
    gnt_o = '0;
    // first request after last_q, going round
    for (int k = 1; k <= int'(N); k++) begin
      for (int i = 0; i < int'(N); i++) begin
        if (last_q[i] && req_i[(i + k) % N] && gnt_o == '0) gnt_o[(i + k) % N] = 1'b1;
      end
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) last_q <= N'(1) << (N - 1);
    else if (take_i && gnt_o != '0) last_q <= gnt_o;
  end

`ifdef P6_CHECKS  // defined by the formal jobs and by the TL / core simulations
  // --- Formal properties (dv/formal/p6_tl_arb.sby) ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);

  // waits[c]: grants given to other classes while c kept requesting
  logic [N-1:0][3:0] f_wait;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_wait <= '0;
    else
      for (int c = 0; c < int'(N); c++) begin
        if (!req_i[c] || (take_i && gnt_o[c])) f_wait[c] <= '0;
        else if (take_i && gnt_o != '0) f_wait[c] <= f_wait[c] + 4'd1;
      end
  end

  // distance (1..N) from the last grant to class c, going round
  function automatic int f_dist(input logic [N-1:0] last, input int c);
    int d;
    d = int'(N);
    for (int i = 0; i < int'(N); i++) if (last[i]) d = (c - i + int'(N)) % int'(N);
    f_dist = (d == 0) ? int'(N) : d;
  endfunction

  always_comb begin
    if (rst_n) begin
      // induction helper: each grant to another class moves the pointer closer to a waiting one
      for (int c = 0; c < int'(N); c++) if (req_i[c] || f_wait[c] != 0)
        assert (int'(f_wait[c]) + f_dist(last_q, c) <= int'(N));
      assert ($onehot(last_q));
      assert ($onehot0(gnt_o));                  // at most one grant
      assert ((gnt_o & ~req_i) == '0);           // no grant without a request
      assert ((req_i != '0) == (gnt_o != '0));   // a request is always served by someone
      for (int c = 0; c < int'(N); c++) assert (f_wait[c] <= 4'(N - 1));  // bounded wait
    end
  end
`endif

endmodule
