# vibe-PCIe6 implementation plan

Reference: PCI Express Base Specification Revision 6.0, Version 1.0 ("the spec"). Section numbers below refer to it. The PDF is kept locally in `pcie6_base_spec/` and is **not** in git (see §9).

New to the layers above the PHY? Read [explainers/pcie_layers.md](explainers/pcie_layers.md) first. It is a 5-minute overview.

---

## 1. Scope

We build the **digital controller** of a PCIe 6.0 device: the Transaction Layer (TL), Data Link Layer (DLL), and the logical half of the Physical Layer (the "MAC": link training, encoding, flits). The analog PHY (SerDes, PAM4, CDR, Ch.8) is **not** built. It sits behind a **PIPE** interface and is replaced by a PHY model in the testbench.

v1.0 is an **Endpoint** that runs in **Flit Mode** up to **64 GT/s**, x1 to x16.

### 1.1 What we build, in priority order

| Priority | Block | Spec sections | Notes |
|---|---|---|---|
| P0 | Link training (LTSSM) | 4.2.5, 4.2.6, 4.2.7.1–4.2.7.5, 4.2.7.11 | Detect, Polling, Configuration, Recovery, L0, Hot Reset. Flit Mode negotiated in TS1/TS2 |
| P0 | Ordered Sets + 8b/10b + scrambling | 4.2.1, 4.2.5.1, 4.2.5.3, 4.2.8, App. B, App. C.1 | Every link trains at 2.5 GT/s first, so 8b/10b is needed even for a Gen6 device |
| P0 | Lane handling | 4.2.5.5, 4.2.5.11, 4.2.5.12 | Lane striping, deskew, lane reversal, polarity inversion, link width x1/x2/x4/x8/x16 |
| P0 | Flit layer | 4.2.3, 4.2.3.4.1–4.2.3.4.5, App. J, App. K | 256 B flit = 236 B TLP + 6 B DLP + 8 B CRC + 6 B FEC. NOP rules, flit types |
| P0 | Flit retry (Ack/Nak, replay) | 4.2.3.4.2, 3.6.2.3 | Flit sequence numbers, replay buffer, Standard Nak. Selective Nak is P1 |
| P0 | DLL | 3.1–3.5 | DL state machine, Data Link Feature Exchange, Flow Control init, UpdateFC DLLPs |
| P0 | TL packets | 2.1, 2.2.1.2, 2.2.2, 2.2.4–2.2.7.2, 2.2.9.2, 2.2.11 | Flit Mode headers + OHC. MemRd/MemWr (32/64-bit address), CfgRd0/CfgWr0, Cpl/CplD |
| P0 | TL flow control + ordering | 2.4, 2.6 | Credits per type (P/NP/Cpl, header + data), shared credits, ordering table, VC0 only |
| P0 | TL receive checks | 2.3 | Malformed TLP, Unsupported Request (UR), Completer Abort (CA), unexpected completion |
| P0 | Config space (basic) | 7.2, 7.3, 7.5.1, 7.5.3 | Type 0 header, BARs, PCIe Capability, capability list walk |
| P1 | 64 GT/s | 4.2.3.1, 4.2.2.5, 4.2.4, 4.2.7.4.2–4.2.7.4.3 | Speed change in Recovery, equalization handshake, 1b/1b, precoding control |
| P1 | Selective Nak + error stress | 4.2.3.4.2 | Selective replay, Nak Ignore Window, high error rates |
| P1 | Completion tracking | 2.2.6.2, 2.8, 2.3.2 | Tags (incl. 10/14-bit), Completion Timeout, completion data split rules |
| P1 | Messages | 2.2.8.1–2.2.8.3, 2.2.8.6 | INTx, PM messages, ERR_COR/NONFATAL/FATAL, Vendor-Defined |
| P1 | Errors + AER | 6.2, 7.8.4 | Error classes, masking, severity, logging, error messages |
| P1 | Interrupts | 6.1, 7.7.1, 7.7.2 | MSI and MSI-X (sent as memory writes) |
| P1 | 6.0 config capabilities | 7.7.3–7.7.8, 7.8.13 | Secondary PCIe, Data Link Feature, Physical Layer 16/32/64 GT/s, Flit Logging, Flit Error Injection |
| P2 | Power management | 5.2–5.5, 4.2.6.7, 4.2.7.7, 7.5.2 | D0/D3hot, L1 (ASPM + PCI-PM), **L0p** (Flit Mode replaces L0s with L0p), PME |
| P2 | AtomicOps + poison | 6.15, 2.7.2 | Completer side |
| P3 (Tier 2) | 8 / 16 / 32 GT/s | 4.2.2, 4.2.4, App. C.2 | 128b/130b blocks, per-rate equalization phases |
| P3 (Tier 2) | Non-Flit Mode | 2.2.1.1, 2.2.3, 3.6.2.1–3.6.3, 4.2.2.3 | Older framing (STP/SDP/END), LCRC, per-TLP Ack/Nak, ECRC, L0s. Needed to talk to PCIe 5.0 and older |
| P3 (Tier 2) | Root Port mode | 7.5.1.3, 6.x | Type 1 header. Lets two copies of our IP talk to each other |
| Later (Tier 3) | One at a time, if wanted | 9, 10, 6.12, 6.18, 6.21, 6.30, 6.33, 2.5 | SR-IOV, ATS, ACS, LTR, PTM, DOE, IDE (link encryption), multiple VCs |
| — | Electrical (Ch.8), Retimers (4.3) | 8, 4.3 | Not built. The PHY model covers what the controller needs |

### 1.2 Fixed design parameters for v1.0

| Parameter | Value | Why |
|---|---|---|
| Device type | Endpoint, 1 Function | Most common IP. Root Port comes in Tier 2 |
| Lanes | x1, x2, x4, x8, x16 (parameter) | |
| Rates | 2.5 GT/s + 64 GT/s | 2.5 for training, 64 is the goal. 8–32 GT/s in Tier 2 |
| Virtual channels | VC0 only | Multi-VC is rarely used |
| Max Payload Size / Max Read Request | 512 B / 512 B | Common choice. Bigger only costs buffer space |
| Outstanding tags | 256 (parameter, 10-bit tags supported) | Enough for full bandwidth in simulation |
| Internal data width | `BEAT_BYTES` = 32 / 64 / 128 | 128 B per cycle at 1 GHz = x16 at 64 GT/s |

---

## 2. Languages

| Purpose | Choice | Reason |
|---|---|---|
| RTL | **SystemVerilog-2017, synthesizable subset** | Industry standard. Works with VCS/DC and with Verilator/Yosys. Packages and packed structs describe TLP headers and flit fields |
| Assertions | **SVA** (SystemVerilog Assertions), in separate `bind` files under `dv/sva/` | See §2.1. The same checks run in simulation and in formal |
| Field definitions | **YAML** as the single source of truth → code generator | The spec defines many bit-field tables (TLP headers, DLP bytes, TS1/TS2). We write each table once in YAML and generate the SV package, the Python codec and the docs. That way the three copies cannot drift apart |
| Config space registers | **SystemRDL** → PeakRDL generator | Standard register language. One source generates the register RTL, the HTML register docs and the Python register model for the testbench |
| Reference model | **Python 3.11+** | Bit-exact models of CRC, FEC, 8b/10b, scrambler, flit packing and TLP encode/decode. Used as the scoreboard in tests |
| Testbench + VIP | **cocotb 2.x + pyuvm + pytest** | Free. Tests are Python. pyuvm gives the same structure as UVM (agent, driver, monitor, sequence, scoreboard). The same tests run on Verilator now and VCS later |
| Formal properties | **SVA** + SymbiYosys `.sby` config files | Same assertion language as simulation |
| Build | **Makefile** + **`.f` filelists** | `make lint`, `make test`, `make formal`, `make syn`. One filelist works for open-source and Synopsys flows |
| Scripts | Python (generators, spec extraction, reports), Bash (environment setup) | |

**Considered but not chosen:**
- **SV-UVM**: needs a commercial simulator. Verilator's UVM support is still partial. pyuvm keeps the UVM structure, so porting to SV-UVM later is straightforward if VCS becomes available.
- **Chisel / SpinalHDL**: the generated Verilog is hard to read and review, and unfamiliar to Synopsys-flow teams.

### 2.1 Do we need assertions for PCIe? Yes.

An **assertion** is a rule written in code that the simulator checks every clock cycle, for example "the transmitter never sends a TLP without enough credits". If the rule is ever broken, the test fails at that exact cycle, even if the final data happens to look right.

PCIe has many rules like this: credits never go negative, sequence numbers stay in order, only one LTSSM state is active, NOP TLPs only fill to the next 4-DW boundary, and more. A scoreboard only checks the final data. Assertions catch the protocol bug where it happens. The same assertions are reused as **properties** in formal verification (§4).

---

## 3. Toolchain (all free)

### 3.1 Tool table with Synopsys equivalents

| Step | What this step does | Open-source tool (we use) | Synopsys equivalent (what you used) |
|---|---|---|---|
| Simulation | Runs the RTL with a testbench | **Verilator 5.x** (compiles RTL to C++, fast, multithreaded) | **VCS** |
| Testbench framework | Drives inputs, checks outputs, random tests | **cocotb + pyuvm + pytest** | VCS + **UVM** (SV) |
| Protocol VIP | A ready-made PCIe link partner and protocol checker | **Our own VIP** (built in this project) | **Synopsys PCIe VIP** |
| Waveform viewer | Looks at signals over time for debugging | **Surfer** (new, fast) or **GTKWave**. Reads FST/VCD files | **Verdi** (reads FSDB) |
| Code coverage | Which lines, toggles and FSM states the tests reached | **verilator_coverage** | VCS coverage + **URG** / Verdi Coverage |
| Functional coverage | Which protocol cases happened (e.g. every TLP type × size) | **cocotb-coverage** (covergroups in Python) | SV covergroups in VCS |
| Lint | Finds coding problems before simulating (width mismatch, latches, unused signals) | **Verible** lint + **Verilator `--lint-only -Wall`** | **SpyGlass Lint** / VC SpyGlass |
| Code formatting | Keeps the RTL style consistent | **Verible formatter** | (none, usually an editor setting) |
| CDC check | Finds unsafe clock-domain crossings | No good free tool. We keep few clock domains, use standard sync cells, and review by hand | **SpyGlass CDC** |
| Formal verification | Mathematically proves that properties hold for **all** inputs (§4) | **SymbiYosys** (with Yosys + Bitwuzla/Yices/Boolector solvers) | **VC Formal** |
| Logic synthesis | Turns RTL into gates, to check area and that it is synthesizable | **Yosys** (+ **yosys-slang** to read SystemVerilog) | **Design Compiler** / **Fusion Compiler** |
| Equivalence check | Proves the gate netlist does the same thing as the RTL | **EQY** (Yosys equivalence) | **Formality** |
| Static timing analysis | Checks whether the design meets the clock speed | **OpenSTA** | **PrimeTime** |
| Place & route | Physical layout of the chip | **OpenROAD** (with the free **ASAP7** 7 nm research PDK), estimates only | **IC Compiler II** / Fusion Compiler |
| Register generation | Generates register RTL, docs and test model from one file | **PeakRDL** (SystemRDL) | Synopsys **Spec-to-RTL** / in-house tools |
| Regression runner | Runs many tests/seeds and collects pass/fail | **Make + pytest** (+ GitHub Actions) | **VC Execution Manager** / in-house scripts |
| Tool install | Getting all of the above | **OSS CAD Suite** (one download with Verilator, Yosys, SymbiYosys, EQY, GTKWave, Icarus) + Python venv | Synopsys installer + license server |

**Runtime environment:** WSL2 Ubuntu 24.04 (already on your PC). One script, `scripts/setup_oss_tools.sh`, installs everything, so a Linux server gets the same setup. Steps are written in `docs/ENV_SETUP.md` (created in M0).

**Note on waves:** Verilator writes **FST** files (small, fast). Surfer and GTKWave open them. Verdi uses FSDB, which is a Synopsys format. If you get Verdi access later, VCS can produce FSDB from the same testbench.

### 3.2 Where each tool sits in the flow

```
 spec tables ──► YAML / SystemRDL ──► generator ──► SV package, register RTL, Python codecs, docs
                                                       │
 write RTL (SystemVerilog) ◄───────────────────────────┘
      │
      ├─► Lint ............. Verible, Verilator --lint-only       (≈ SpyGlass)
      ├─► Simulation ....... Verilator + cocotb/pyuvm tests       (≈ VCS + UVM)
      │       └─ debug ..... FST waves in Surfer / GTKWave        (≈ Verdi)
      │       └─ coverage .. verilator_coverage, cocotb-coverage  (≈ URG)
      ├─► Formal ........... SymbiYosys on small blocks           (≈ VC Formal)
      └─► Synthesis ........ Yosys → netlist                      (≈ Design Compiler)
              ├─ EQY ......... RTL vs netlist equivalence         (≈ Formality)
              ├─ OpenSTA ..... timing                             (≈ PrimeTime)
              └─ OpenROAD .... layout estimate                    (≈ ICC2)
```

---

## 4. Formal verification: what it does and does not prove

**What it is.** In simulation, you pick some inputs and check the outputs. In formal, a solver checks a property (an SVA assertion) against **every possible input sequence**. If there is any way to break the property, the tool gives you a short waveform (a "counterexample") showing exactly how.

**What "formal passed" means.** It does **not** mean the design is 100% correct. It means:
1. **Only the properties we wrote are proven.** If we forget to write a rule, formal says nothing about it.
2. **The input assumptions must be right.** Formal assumes inputs follow the `assume` rules we give it. If those assumptions are too strict, real bugs can be hidden.
3. **Bounded proofs only cover N cycles.** A "bounded" (BMC) pass means "no bug in the first N cycles". A full proof needs **k-induction**, which works for some properties and not others.
4. **It only works on small blocks.** A whole PCIe controller is far too big. The solver runs out of time or memory ("state explosion").

**So we use both.** Formal is the strongest check for small, tricky blocks. Simulation covers the full system.

| Use formal for | Example properties |
|---|---|
| CRC / FEC / 8b/10b / scrambler | RTL output equals a simple reference for all inputs (equivalence) |
| Credit counters | Never send without credits; credits returned = credits consumed |
| Replay buffer + sequence numbers | Never overflow; modulo math is correct; replay starts at the right flit |
| FIFOs, arbiters | No overflow/underflow, no lost data, fairness |
| LTSSM (safety only) | Exactly one state at a time; no illegal transitions; timeouts always lead out |

I will also use formal on my own blocks as I build them, to catch bugs early. Each `.sby` job runs in `make formal` and in CI.

---

## 5. Architecture (RTL hierarchy)

The milestone that builds each block is shown in brackets.

```
p6_core_top                    full controller, PIPE on one side, application on the other   (M7)
├─ p6_tl                       Transaction Layer
│  ├─ tl_tx_arb                choose next TLP (Posted / Non-Posted / Completion), ordering rules   (M7)
│  ├─ tl_tx_fc                 credit check before sending; shared credits                     (M7)
│  ├─ tl_hdr_enc / tl_hdr_dec  Flit Mode TLP header + OHC encode/decode (generated fields)    (M7)
│  ├─ tl_rx_check              malformed / UR / CA / poisoned checks                            (M7)
│  ├─ tl_rx_route              send RX TLPs to: application, config space, or completion tracker (M7)
│  ├─ tl_rx_fc                 receive buffer credits, trigger UpdateFC                          (M7)
│  ├─ tl_cpl_track             tags, outstanding reads, Completion Timeout                       (M9)
│  ├─ tl_cpl_gen               completions for config accesses and UR/CA                         (M7)
│  └─ tl_msg                   message TLPs: INTx, PM, ERR_*, Vendor-Defined                     (M9)
├─ p6_cfg                      config space: generated registers (SystemRDL) + capability list   (M7, M9)
├─ p6_dll                      Data Link Layer
│  ├─ dll_ctrl                 DL_Inactive → DL_Feature → DL_Init → DL_Active                    (M6)
│  ├─ dll_feature              Data Link Feature Exchange                                        (M6)
│  ├─ dll_fcinit               Flow Control init (FC_INIT1 / FC_INIT2)                           (M6)
│  └─ dll_dllp_tx / dll_dllp_rx UpdateFC, Optimized_Update_FC, PM and Link Management DLLPs      (M6, M10)
├─ p6_flit                     Flit layer (new in 6.0)
│  ├─ flit_tx                  pack TLP bytes, NOP fill rules, add DLP bytes                     (M6)
│  ├─ flit_rx                  unpack, find TLP boundaries from header length fields              (M6)
│  ├─ flit_crc                 8-byte CRC generate / check                                       (M3)
│  ├─ flit_fec_enc / _dec      3-way interleaved ECC, correct 1 symbol per group                 (M3)
│  ├─ flit_replay              TX replay buffer, sequence numbers, Standard / Selective replay    (M6, M8)
│  └─ flit_acknak              RX sequence check, Ack/Nak scheduling, Nak Ignore Window           (M6, M8)
├─ p6_phy                      logical Physical Layer (MAC)
│  ├─ ltssm                    link training state machine + all substates                        (M5, M8)
│  ├─ os_gen / os_det          TS1, TS2, EIOS, EIEOS, SKP, SDS                                    (M5)
│  ├─ enc_8b10b / dec_8b10b    2.5 / 5 GT/s encoding                                              (M3)
│  ├─ scrambler                Gen1/2 LFSR and Gen3+ per-lane LFSR                                (M3)
│  ├─ enc_1b1b                 64 GT/s data stream / Ordered Set framing                          (M8)
│  ├─ lane_stripe / unstripe   bytes ↔ lanes                                                      (M5)
│  ├─ lane_deskew / lane_map   deskew, lane reversal, polarity, width                             (M5)
│  ├─ eq_ctrl                  equalization phases, preset requests                               (M8)
│  └─ pipe_adapt               PIPE width / clock adaptation                                      (M5)
├─ p6_pm                       L1, L0p, D-states, PME                                             (M10)
└─ p6_err                      error collection, AER logging, error message trigger               (M9)
common/                        FIFOs, sync cells, RAM wrapper, LFSR, parallel CRC, arbiters       (M3)
```

**Why a separate flit layer?** In 6.0 the spec puts flit CRC/FEC in the Physical Layer chapter and flit retry in the DLP bytes, shared between Ch.3 and Ch.4. Putting all flit work in one block keeps the TL and DLL the same when Non-Flit Mode is added in Tier 2.

**PHY boundary (PIPE).** We follow the PIPE 6.x "SerDes architecture": our MAC does encoding, scrambling and the LTSSM; the PHY does serialization, CDR, PAM4 and analog EQ. A few details (whether Gray coding and precoding sit in the MAC or the PHY, the PIPE message bus for EQ presets) are settled in M1, and your PHY experience helps most here.

**Application interface.** AXI-Stream-style TX and RX TLP ports (valid/ready, start/end, byte enables) with decoded header fields on the side, plus a config/status port and an interrupt port.

---

## 6. Verification strategy

1. **Reference model first.** The Python models are checked against spec data before any RTL is written: 8b/10b tables (App. B), scrambler examples (App. C.1, C.2), the CRC generator matrix (App. K), the FEC tables (App. J), and the flit placement example (Table 4-15).
2. **Generated fields cross-check.** The SV package and the Python codec are both generated from YAML. A cocotb test packs random headers in RTL and decodes them in Python, and the reverse, bit for bit.
3. **Unit tests per block.** Each RTL block is compared with the reference model, cycle by cycle or flit by flit, with random inputs.
4. **Formal on small blocks** (§4): CRC/FEC equivalence, credit counters, replay/sequence math, FIFOs, LTSSM safety.
5. **SVA checkers in every simulation.** Bound to the RTL. Any rule break fails the test at that cycle.
6. **Full-system tests.** The DUT talks to the VIP over PIPE through a link channel model that adds lane skew, polarity flips, lane reversal and bit errors at a set error rate.
7. **Requirement tracking.** A script pulls every "must" sentence from the spec into `dv/reqs/requirements.csv`. Each in-scope requirement maps to a test, assertion or checker. The report shows how many are covered.
8. **Coverage goals for sign-off.** Functional coverage ≥ 95%, line ≥ 95%, toggle ≥ 90%, FSM states and transitions 100%. Exceptions are written down with a reason.
9. **Verification IP** (`dv/vip/`, pyuvm). It is separate from the RTL and does not share code with it, so one misreading of the spec does not end up in both. It includes:
   - a PIPE agent, active (acts as the link partner) or passive (monitor only)
   - an application agent
   - a config agent with a register model
   - a link channel with error injection
   - protocol checkers for each layer, each tagged with its spec section
   - scoreboards and coverage

   The partner stack can act as a Root Complex (to test our Endpoint) or as an Endpoint (to test our Root Port in Tier 2).

**Regressions:** every push runs lint, the Python model tests, the unit tests and one full-system smoke test (under 10 minutes, GitHub Actions). Nightly runs everything with many random seeds, plus formal.

---

## 7. Milestones

Each milestone ends with a pass/fail "done when" test. Status: ⬜ not started, 🚧 in progress, ✅ done.

| Milestone | Content | Done when | Status |
|---|---|---|---|
| M0 | Repo, folder layout, environment setup script, plan, CI skeleton | `make lint test` runs a hello-world cocotb test on Verilator, locally in WSL and in GitHub Actions | 🚧 (plan + repo done) |
| M1 | Spec extraction: TLP header, DLP, TS1/TS2 field tables in YAML + generator; PIPE boundary decision; requirement list (`requirements.csv`) | Generated SV package and Python codec agree bit for bit in a cocotb cross-check; P0 requirements tagged | ⬜ |
| M2 | Python reference models: 8b/10b, scramblers, flit CRC, FEC, flit pack/unpack, TLP encode/decode, credit math | All spec examples/tables (App. B, C, J, K, Table 4-15) pass as pytest tests; random pack → unpack round trips pass | ⬜ |
| M3 | RTL primitives: 8b/10b, scrambler, flit CRC, FEC enc/dec, FIFOs, sync cells | Each matches the model on random input; formal equivalence passes for CRC and FEC; FIFOs proven with k-induction | ⬜ |
| M4 | VIP base: PIPE agent, PHY partner model (LTSSM), link channel model | VIP trains against **itself** (VIP ↔ VIP) to L0 at 2.5 GT/s, x1 to x16, with skew/reversal/polarity | ⬜ |
| M5 | RTL LTSSM + Ordered Sets + lane handling at 2.5 GT/s | DUT trains with the VIP to L0 in Flit Mode, x1/x4/x16, with lane reversal, polarity and skew; FSM coverage of the P0 states 100% | ⬜ |
| M6 | Flit layer + DLL: pack/unpack, DLP, replay with Standard Nak, DL state machine, Feature Exchange, FC init | **DL_Up** reached; idle flits flow; injected CRC/FEC errors are recovered by replay; credit init values match | ⬜ |
| M7 | TL + basic config space: headers, credits, MemRd/MemWr/Cpl, Cfg Type 0, receive checks, ordering | **First light:** the VIP Root Complex enumerates the Endpoint (reads IDs, walks capabilities, sizes and assigns BARs) and runs 1,000 random reads/writes with a clean scoreboard | ⬜ |
| M8 | 64 GT/s: speed change, equalization handshake, 1b/1b, precoding control, Selective Nak | Link trains 2.5 → 64 GT/s; random traffic stays correct with errors at FBER up to 1e-4; Selective Nak paths covered | ⬜ |
| M9 | Errors, AER, messages, MSI/MSI-X/INTx, Completion Timeout, 6.0 capabilities | Error-injection matrix: every error type sets the right AER bits and sends the right message; interrupts reach the VIP | ⬜ |
| M10 | Power: L1, L0p, D3hot, PME | L1 and L0p entry/exit while traffic runs, with no lost or duplicated TLPs | ⬜ |
| M11 | **v1.0 sign-off** | Coverage goals met (§6.8); all P0–P2 requirements mapped; Yosys synthesis clean; OpenSTA timing estimate on ASAP7 reported; user guide + integration guide written | ⬜ |
| M12+ | Tier 2: 8/16/32 GT/s, Non-Flit Mode, Root Port, back-to-back RTL tests, FPGA demo | Defined when we get there | ⬜ |
| VIP | Grows with each milestone: PIPE agent (M4), flit/DLL checkers (M6), TL agent + scoreboard + register model (M7), error and PM sequences (M9, M10) | Each checker has a test that injects the violation and sees it caught | ⬜ |

**Order explained:** this is the same order used to bring up real hardware. First get the link trained (M5), then make it reliable (M6), then send packets (M7), then go fast (M8). Each step can be tested on its own before the next one starts. The VIP is built one step ahead of the RTL (M4 before M5), so each RTL block has something to talk to.

---

## 8. From code to real hardware

The RTL does not depend on any one process or FPGA. There are three levels, each harder and more expensive than the last.

| Stage | How | What it proves | Rough cost |
|---|---|---|---|
| A. Low-speed FPGA check | FPGA with 5 Gb/s-class transceivers (e.g. Lattice ECP5-5G, partly supported by the open-source Yosys + nextpnr flow). Two boards, our Endpoint and Root Port linked at 2.5/5 GT/s | Link training, flit layer, TL and config space on real hardware | Boards from a few hundred USD; tools free |
| B. Real PCIe slot | Mid-range FPGA board in a PC slot at Gen1–Gen3 (needs Tier 2 Non-Flit Mode, since most PCs today are not PCIe 6) | Works with a real CPU, OS and driver | ~1–3k USD; vendor tools (Vivado/Quartus free editions cover many parts) |
| C. 64 GT/s | High-end FPGA with 112G PAM4 transceivers, or an ASIC | Full Gen6 speed | Tens of thousands of USD (FPGA) up to millions (ASIC with licensed SerDes) |

A digital-only test tape-out on an open PDK (SkyWater 130, IHP SG13G2) is possible through low-cost shuttles, but those processes cannot do PCIe SerDes, so it proves only the digital logic.

---

## 9. Notes

- **Spec copyright.** The spec is © PCI-SIG, and no license is granted to copy it. It stays out of git (`.gitignore` excludes `pcie6_base_spec/`). Code and docs cite section and table numbers instead of copying long passages. Our own code is open source (Apache-2.0).
- **PCI-SIG membership.** Anyone can implement the spec, but compliance testing, use of the PCIe logo, and the members' patent license come with PCI-SIG membership. That only matters if this is ever sold or certified.
- **Scale.** Ch.2–7 contain about 3,900 "must" statements. Commercial PCIe 6 controllers take teams years. The tiers and milestones keep the work in finished, testable steps.

## 10. Decisions and open questions

| ID | Decision | Why |
|---|---|---|
| D-01 | Endpoint first | Most common IP; Root Port reuses most blocks later |
| D-02 | Flit Mode only in v1.0 | The 6.0-specific part, required at 64 GT/s. Non-Flit adds a second framing and retry path |
| D-03 | Make + `.f` filelists | Simple; the same filelists work with VCS later |
| D-04 | Separate flit layer block | TL and DLL stay the same in both modes |
| D-05 | `BEAT_BYTES` parameter | The same RTL scales from x1 to x16 at 64 GT/s |
| D-06 | Python VIP with UVM structure | Fully free; can be ported to SV-UVM if a commercial simulator becomes available |
| D-07 | Apache-2.0 license | Common for open hardware (e.g. OpenTitan); includes a patent grant |
| D-08 | Public GitHub repo, spec excluded | Your call; the spec is not ours to publish |

| ID | Open question | When |
|---|---|---|
| OPEN-01 | Exact PIPE boundary: Gray coding / precoding location, message bus, EQ preset flow | M1, with you |
| OPEN-02 | Replay buffer depth (depends on round-trip latency we assume for x16 Gen6) | M1 |
