# Development and test flow

How a feature goes from the spec to checked RTL, where every kind of file lives, and how tests are run. Tool setup is in [ENV_SETUP.md](ENV_SETUP.md); the plan and milestones are in [PROJECT_PLAN.md](PROJECT_PLAN.md).

## 1. Where things live

| Folder | Contents | Language |
|---|---|---|
| `defs/fields/` | Bit-field tables from the spec (TLP headers, DLP, TS1/TS2): the single source for the generated code | YAML |
| `defs/regs/` | Configuration registers; `make gen` turns them into `rtl/ctrl/cfg/gen/` with PeakRDL-regblock | SystemRDL |
| `refmodel/` | Reference models: bit-exact behavior of 8b/10b, scramblers, flit CRC/FEC, flit packing, TLP codec, credits; `refmodel/phy/`: the PHY ([phy_model.md](design/phy_model.md)) | Python |
| `rtl/ctrl/` | Controller RTL by layer: `common`, `mac` (logical PHY), `flit`, `dll`, `tl`, `cfg`, `pm`, `err`, `top` | SystemVerilog (synthesizable) |
| `phy/` | The PHY: `phy/rtl/` (synthesizable), `phy/model/` (analog models, simulation only) | SV, SV real-number models |
| `fw/` | PHY firmware | C |
| `dv/test/` | **All tests**, one folder per block or area (§3) | Python (cocotb / pytest), small SV wrappers |
| `dv/vip/` | Verification IP used by the tests: link partner, link channel, PIPE agents | Python (cocotb, pyuvm) |
| `dv/phy/` | PHY testbench parts: channel model, PRBS generator and checker, lane benches | SV (simulation only) |
| `dv/formal/` | Formal proof setups (`.sby`) and wrappers | SymbiYosys config, SV |
| `dv/common/` | Test helpers: `runner.py` builds and runs a cocotb test from pytest; `spec.py` finds the local spec | Python |
| `dv/cov/` | Coverage: legal transitions of the state machines, list of protocol cases, exceptions with their reasons (§5) | Python, YAML |
| `dv/reqs/` | Requirement list from the spec: ID, priority and the decision for each one (tested, with the files; true by construction; not for this design; gap) | CSV, YAML |
| `scripts/` | Generators, spec extraction, tool setup, formal helpers | Python, Bash |
| `docs/` | Plan, flow, design documents (`docs/design/`), generated reference (`docs/gen/`) | Markdown |
| `build/` | Everything the tools write (not in git): `sim/<name>/`, `formal/`, `syn/` | — |

## 2. Development flow for a feature

| Step | What | Where | Checked by |
|---|---|---|---|
| 1. Read the spec | Find the sections, tables and figures; note requirement IDs | `pcie6_base_spec/` (local only), `dv/reqs/` | — |
| 2. Field tables | Write the bit fields once in YAML; `make gen` writes the SV package, the Python codec and `docs/gen/fields.md` | `defs/fields/` | `make gen-check` (CI fails if generated files are stale); SV-vs-Python cross-check test |
| 3. Reference model | Python model of the behavior, written from the spec | `refmodel/` | Tests against spec examples and tables (spec-vector tests), plus round-trip tests |
| 4. RTL | Synthesizable SV, following [rtl_conventions.md](design/rtl_conventions.md); a `.f` filelist; the top added to `UNITS` in the `Makefile` | `rtl/ctrl/<layer>/` | `make lint`, `make syn` |
| 5. Block test | cocotb test that drives the block and compares it with the reference model, random and corner-case inputs | `dv/test/<block>/` | `make test` |
| 6. Formal (where it pays off) | Properties proven for all inputs: FIFOs, CRC/FEC equivalence, later counters and state machines | `dv/formal/`, inside the RTL under `` `ifdef FORMAL `` | `make formal`, `make formal-ref` |
| 7. Integration test | The RTL in a larger test against the VIP (for example the MAC training with the VIP link partner over PIPE) | `dv/test/<area>/` | `make test` |
| 8. Design doc | Blocks, interfaces, spec mapping, what is not built yet, tests | `docs/design/` | Review |
| 9. Commit and push | All checks pass locally first | — | GitHub Actions CI (§7) |

The VIP is built one milestone ahead of the RTL, so each RTL block has a partner to test against (M4 VIP before M5 MAC).

## 3. Tests

All tests are in `dv/test/`, one folder per block or area. Every file named `test_*.py` there is picked up by pytest.

| Folder | What it tests | Device under test | Kind |
|---|---|---|---|
| `smoke/` | The toolchain itself: a counter through Verilator + cocotb and a formal proof | `smoke_counter` | Toolchain check |
| `refmodel/` | The Python reference models against spec tables and examples (App. B, C, J, K, Table 4-15; 64 GT/s coding: Tables 4-7, 4-8, 4-9) and the PCI-SIG reference RTL; the PHY models (`test_phy_*.py`) against Chapter 8 and error rate theory | `refmodel/*.py`, `refmodel/phy/` | Model tests (some local only, §6) |
| `fields/` | Generated SV package vs. generated Python codec, bit for bit; hand-checked vectors from spec figures | `p6_fields_pkg` | Cross-check |
| `enc8b10b/`, `scrambler/`, `flit/`, `fifo/`, `symalign/` | Each RTL block against the reference model | One RTL block | Block test |
| `vip/` | The VIP against itself: link training x1–x16 with impairments, over PIPE, the PIPE monitor checks, flit layer, Selective Nak, the Transaction Layer (Root Complex vs Endpoint model), Recovery and Hot Reset, speed change, equalization | VIP | VIP self-test |
| `mac_blocks/` | Each MAC block on its own: symbol lock, lane arrival stamps, TS parsing, deskew, receive data, transmitter (decoded by the VIP receiver), PIPE control, LTSSM (training, and Recovery / Hot Reset with every timeout), 64 GT/s transmitter (decoded by `refmodel.pam4`) and receive Lane (streams from `refmodel.pam4`) | One RTL block | Block test |
| `flit_dll/` | Flit retry + DLL without the MAC, against the VIP `FlitLink` and `FlitChecker`: sequence-number wrap, errors, replay timeout, link drop, Recovery (IDLE Flit Handshake again), Sequence Number Handshake timeout, Selective Nak and Replay | `p6_flit_link` + `p6_dll` | Block test |
| `mac/` | The RTL MAC trains with the VIP over PIPE (x1–x16, both roles, skew, polarity, lane reversal, failure cases); Recovery and Hot Reset started by either end; speed change to 32 and 64 GT/s, with and without equalization | `p6_mac` | Integration test |
| `link/` | The RTL link core (MAC + flit retry + DLL) with the VIP over PIPE: DL_Active, Feature and FC values, Payload Flits both ways with FEC-corrected bytes, CRC errors (Nak + replay), replay timeout, Recovery under traffic, REPLAY_NUM rollover → Recovery; traffic at 32 and 64 GT/s, bit errors at FBER 1e-4 | `p6_link` | Integration test |
| `tl/` | The Transaction Layer blocks against the Python model: credit gate (every clock vs `refmodel.fc`), TX (header bytes, packing rules, ordering, credits, reset mid-traffic) and RX (dense random TLP streams, routing, checks, ordering, credit return, reset mid-traffic) and completion tracking. Built with `P6_CHECKS` + `--assert` so the RTL assertions run | `p6_tl_fc_tx`, `p6_tl_tx`, `p6_tl_rx` | Block test |
| `cfg/` | The configuration space against golden values written from §7.5 (every DW of the 4 KB space, RW / RO / RW1C, BAR masks, Bus / Device Number capture) | `p6_cfg` | Block test |
| `err/` | Error collection with the AER registers against `refmodel/aer.py` (Figure 6-2): random errors, masks, severities and enables; the flit error log and its counters | `p6_err` + `p6_cfg`, `p6_flit_log` | Block test |
| `intr/` | Interrupts against a model: INTx, MSI, MSI-X with random levels, masks and enables; the MSI-X Table | `p6_intr` | Block test |
| `pm/` | Power management against the negotiation rules: L1 and L2 entry, Nak, interruptions, PME | `p6_pm` | Block test |
| `phy/` | The PHY transmit and receive paths against `refmodel/phy/`, every symbol; the lane benches of `dv/phy/` (PRBS, driver, channel and front end models): models against Python, error rate against theory, every channel knob, clock recovery and error rate on lossy channels; adaptation, registers, PIPE handshakes; two whole PHYs on a link with a PIPE MAC agent | `p6_phy_tx`, `p6_phy_rx` and its blocks, `p6_phy`, benches of `dv/phy/` | Block test, lane bench |
| `fw/` | The C firmware, built for the host, against its Python reference: register accesses and their times, several Lanes, a slow CPU | `fw/` with `gcc` | Host test |
| `full/` | The full link: our controller and our PHY at both ends, firmware in control ([full_link.md](design/full_link.md)) | `p6_link`, `p6_phy`, `fw/` | System test |
| `core/` | The Endpoint core with the VIP Root Complex over PIPE: enumeration, 1,000 random reads / writes with a scoreboard, error and back-pressure cases, Recovery during traffic, Hot Reset (registers reset, enumeration again), traffic at 32 and 64 GT/s with CRC errors and at FBER 1e-4, error matrix (`err_matrix.py`), capabilities (`caps_case.py`), interrupts (`intr_case.py`), DMA by the application in every case. `app_agent.py` plays the application (memory behind the BARs) | `p6_core` | Integration test |

**What a test is made of**

| Part | Language | Role | Synopsys / UVM equivalent |
|---|---|---|---|
| The design (RTL) | SystemVerilog | What is being tested | DUT |
| Wrapper top `tb_*.sv` (only where needed) | SystemVerilog | Puts several modules together or exposes signals; no checking logic | Testbench top module |
| `test_*.py`: `@cocotb.test()` functions or a `@pyuvm.test()` class | Python | Drives inputs, watches outputs, checks against the reference model or the VIP | UVM test + sequences + scoreboard |
| `dv/vip/` components | Python (pyuvm) | Agents, drivers, monitors, link partner | UVM agents / Synopsys PCIe VIP |
| The pytest function in the same file | Python | Builds the design with Verilator and runs the cocotb tests | `vcs` compile + `simv` run script |

So the tests and testbenches are in Python; only the design and thin wrappers are SystemVerilog. The same Python tests can run on VCS later by changing the simulator name in `dv/common/runner.py`.

**One test run, step by step**

1. `pytest` imports `dv/test/<area>/test_x.py` and calls its `test_*` function.
2. That function calls `run_cocotb(filelist, toplevel, test_module, parameters, ...)`.
3. Verilator compiles the RTL from the filelist into `build/sim/<name>/` (only when sources changed).
4. The simulator starts; cocotb runs the `@cocotb.test()` / `@pyuvm.test()` code from the same file.
5. Results go to `build/sim/<name>/results.xml`; a failed check fails the pytest test.

## 4. Running tests

| Command | Runs |
|---|---|
| `make test` | Everything in `dv/test/` |
| `make test TEST=dv/test/mac` | One folder |
| `make test TEST="dv/test/mac -k x16"` | Tests whose name contains `x16` |
| `SEED=7 make test ...` | Fixed random seed (otherwise picked and printed in the log) |
| `WAVES=1 make test ...` | Also writes `build/sim/<name>/dump.fst` for GTKWave / Surfer |
| `COV=1 make test ...` | Also counts coverage (§5) |
| `make test-netlist` | Block tests on the gate netlist (§4.1) |
| `make lint`, `make formal`, `make syn` | Lint, formal proofs, synthesis (see [ENV_SETUP.md](ENV_SETUP.md)) |
| `make phy-report` | Plots and tables of the PHY models, into `build/phy/` |
| `make formal-ref` | CRC/FEC equivalence with the PCI-SIG reference RTL (local only) |

### 4.1 Block tests on the netlist

Verilator and synthesis can read the same line differently, and then neither `make test` nor `make syn` shows it. Example: an index outside its vector gives X in the language, 0 in the netlist, and the wanted bits in Verilator, which masks the index. `make test-netlist` synthesizes each block with the parameters of its test and runs the test on the gates ([`dv/common/netlist.py`](../dv/common/netlist.py)).

| Command | |
|---|---|
| `make test-netlist` | The short list `NETLIST_TESTS` of the Makefile (20 runs, about 30 minutes with other jobs on the machine; the slowest are the TL blocks and the flit CRC / FEC, 3.5 to 4 minutes each) |
| `make test-netlist TEST="dv/test/mac_blocks/test_rx64.py"` | Any other block test |
| `make test-netlist NETLIST=x` | Random constants in place of every X that the source can produce (index outside a vector, value not assigned): a block that uses one fails |

| Limit | |
|---|---|
| Blocks | Up to about one Lane-wide data path at x4. Yosys needs more than 4 GB of memory for `p6_tl_rx` (`test_tl_rx`, `test_rx_overtake`) and more than 5 GB for `p6_rx_hs` at x16; `p6_core`, `p6_link` are far too large |
| Checks inside the RTL (`P6_CHECKS`) | Not in the netlist; the test itself must see the error |
| Signals inside the block | A test may read signals that its source names. Everything else is gone or renamed |
| Not in `make test`, not in CI | Run it after a change of data path or index logic |

## 5. Coverage

`make coverage` runs all tests with `COV=1` and compares the sum with the goals. The last full result is [gen/coverage.md](gen/coverage.md). (Synopsys: VCS coverage with URG.)

| Kind | What is counted | Where it is described | Goal |
|---|---|---|---|
| Line | Blocks and branches of `rtl/ctrl/` | Verilator | 95 % |
| Toggle | Each bit of each signal, 0 to 1 and 1 to 0 | Verilator | 90 % |
| State machines | Each state and each legal transition | `dv/cov/fsm.py`: written from the design documents. A bound checker also stops the simulation at any other transition | 100 % |
| Protocol cases (functional) | TLP types, sizes, errors and their reports, widths and rates, retry, power management, ... | `dv/cov/func.py`: the list of cases; the VIP reports them | 95 % |

| Rule | |
|---|---|
| Sum | A point counts when any instance in any test reached it |
| Exceptions | `dv/cov/exceptions.yaml`, each with a reason. An exception that matches nothing any more is an error |
| Not counted | Generated files (`gen/`, `p6_fields_pkg.sv`), test benches |
| One test | `COV=1 make test TEST=...`, then `python3 scripts/coverage.py --missing build/missing.txt` |

## 6. Local-only checks

The spec PDF and the files attached to it are copyrighted and stay out of git (`pcie6_base_spec/`, git-ignored). Tests that need them are marked `requires_spec` / `requires_attachments` (`dv/common/spec.py`) and are skipped where the folder is missing, such as in CI.

| Check | Needs |
|---|---|
| Spec-vector tests in `dv/test/refmodel/` (8b/10b tables, scrambler examples, CRC matrix, FEC reference) | `pcie6_base_spec/txt/`, `pcie6_base_spec/attachments/` |
| `make formal-ref` | `pcie6_base_spec/attachments/` |
| `make reqs` (requirement extraction) | `pcie6_base_spec/txt/` |

## 7. Continuous integration

Every push runs `.github/workflows/ci.yml` on GitHub Actions (Ubuntu 24.04), as parallel jobs (each installs the pinned toolchain from the cache, `scripts/setup_oss_tools.sh`):

| Job | Steps |
|---|---|
| `check` | `make gen-check` (generated files up to date; every P0 to P2 requirement has a decision), `make lint`, `make formal` |
| `tests` (fourteen parallel jobs) | `make test` (spec-vector tests skipped) in parts: `dv/test/mac`, `dv/test/vip`, `dv/test/link` (64 GT/s, bit errors, the others), `dv/test/core` (power management, the rest of 64 GT/s, the others), `dv/test/phy` (the two-PHY bench with the Python and with the C firmware in two parts, the others), `dv/test/full` (x1; x4 takes too long and runs only locally), and everything else |
| `synthesis` (three parallel jobs) | `make syn PART=blocks`, `PART=link`, `PART=core`: together every unit of `make syn` |

On failure, `build/` is uploaded as a CI artifact (logs, waveforms if enabled).

## 8. Adding a block: checklist

| # | Item |
|---|---|
| 1 | RTL in `rtl/ctrl/<layer>/`, filelist `.f`, top added to `UNITS` in the `Makefile` |
| 2 | Bit fields in `defs/fields/` (if any), then `make gen` |
| 3 | Reference model in `refmodel/` with tests in `dv/test/refmodel/` |
| 4 | Block test in `dv/test/<block>/test_<block>.py` using `run_cocotb` |
| 5 | Formal job in `dv/formal/` and `FORMAL_JOBS` (if it has properties) |
| 6 | `make lint test formal syn` all pass |
| 7 | Design doc in `docs/design/` updated |
