# RTL conventions

| Topic | Rule |
|---|---|
| Language | SystemVerilog-2017, synthesizable subset. Must pass Verilator `--lint-only -Wall`, Verible lint, and Yosys (slang) synthesis with `check -assert` |
| Files | One module per file, file name = module name. Packages end in `_pkg` |
| Names | `p6_` prefix on modules and packages; `snake_case` signals; `_i` / `_o` on ports; `_q` for flops, `_d` for their next value; `_n` for active low; parameters and localparams `ALL_CAPS` |
| Reset | Active-low asynchronous `rst_n`, released synchronously (`p6_rst_sync`) in each clock domain |
| Clock crossing | Only through `p6_sync_2ff` (single bits or Gray code) or `p6_fifo_async` |
| Data bus byte order | Byte 0 = first in time = bits `[7:0]`; byte k = bits `[8*k+7 : 8*k]` |
| Field structs (`p6_fields_pkg`) | Byte 0 is the **most** significant byte, so a struct reads like the spec figure. Convert at the point where a header is taken from a data bus |
| 10-bit symbols | Bit 0 = `a` (first on the wire) ... bit 9 = `j`, as on a PIPE 10-bit slice |
| Lint waivers | Only as a scoped `lint_off` / `waive-start` with a comment that says why; never global |
| Formal properties | Inside the module under `` `ifdef FORMAL ``, written so Yosys' own parser reads them (no `return` in functions used there) |

## Verification of a block

| Check | Where |
|---|---|
| Compare with the Python reference model (random and, where possible, exhaustive inputs) | `dv/unit/<block>/test_*.py` (cocotb) |
| Formal proof (k-induction) of key properties | `dv/formal/<block>.sby`, `make formal` |
| Equivalence with PCI-SIG reference RTL attached to the spec (local only) | `make formal-ref` |
| Lint and synthesis | `make lint`, `make syn` (add the block to `UNITS` in the Makefile) |
