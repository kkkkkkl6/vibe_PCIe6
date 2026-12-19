# vibe_PCIe6 implementation plan

Reference: PCI Express Base Specification Revision 6.0, Version 1.0 ("the spec"). Section numbers below refer to it. The PDF is kept locally in `pcie6_base_spec/` and is **not** in git (see §10).

New to the layers above the PHY? Read [explainers/pcie_layers.md](explainers/pcie_layers.md) first. It is a 5-minute overview.

---

## 1. Scope

The project has **two tracks** that meet at the **PIPE** interface:

| Track | What it is | Section |
|---|---|---|
| **Controller** | The digital PCIe controller: Transaction Layer (TL), Data Link Layer (DLL), and the logical half of the Physical Layer (the "MAC": link training, encoding, flits). Fully synthesizable RTL | §1.1, §5 |
| **PHY** | The SerDes: digital parts (PCS, TX/RX DSP, CDR, adaptation) in synthesizable RTL, analog parts (driver, channel, CTLE, ADC) as SystemVerilog **models**, plus a channel with noise you control | §6 |

The controller v1.0 is an **Endpoint** that runs in **Flit Mode** up to **64 GT/s**, x1 to x16. Until the PHY track is ready, the controller is tested against a fast, simple PHY model inside the VIP.

### 1.1 Controller: what we build, in priority order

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
| PHY track | Electrical sub-block | 4.2.3.1, 4.2.4, 8 | SerDes digital RTL + analog models + noisy channel. Separate plan in §6 |
| — | Retimers | 4.3 | Not built |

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
| PHY analog models | **SystemVerilog real-number models** (`real` values, simulation only) | Voltages become `real` numbers, so analog blocks simulate in the same Verilator run as the RTL. This is the open-source version of what companies call RNM (§6) |
| PHY DSP reference model | **Python + numpy** (fixed-point) | Bit-exact reference for the FFE/DFE/CDR RTL, plus eye and BER plots (matplotlib) |
| PHY firmware | **C** (C11, no OS) on an open-source RISC-V core (Ibex) | Calibration and adaptation sequencing (§6.5) |
| PHY CPU registers | **SystemRDL** (same flow as config space) | One source generates the PHY register RTL, the C header the firmware uses, and the Python model for tests |

**Considered but not chosen:**
- **SV-UVM**: needs a commercial simulator. Verilator's UVM support is still partial. pyuvm keeps the UVM structure, so porting to SV-UVM later is straightforward if VCS becomes available.
- **Chisel / SpinalHDL**: the generated Verilog is hard to read and review, and unfamiliar to Synopsys-flow teams.

### 2.1 Do we need assertions for PCIe? Yes.

An **assertion** is a rule written in code that the simulator checks every clock cycle, for example "the transmitter never sends a TLP without enough credits". If the rule is ever broken, the test fails at that exact cycle, even if the final data happens to look right.

PCIe has many rules like this: credits never go negative, sequence numbers stay in order, only one LTSSM state is active, NOP TLPs only fill to the next 4-DW boundary, and more. A scoreboard only checks the final data. Assertions catch the protocol bug where it happens. The same assertions are reused as **properties** in formal verification (§4).

### 2.2 Three kinds of code: RTL, models, reference models

People often call all SystemVerilog "RTL". In this project the words mean different things:

| Kind | Language | Synthesizable? | Runs where | Example |
|---|---|---|---|---|
| **RTL** | SystemVerilog | **Yes**: becomes gates in a chip | Simulator + synthesis | LTSSM, flit CRC, PHY FFE/DFE, CDR loop |
| **Behavioral model** (incl. real-number models) | SystemVerilog | **No**: simulation only | Simulator, in the same run as the RTL | TX driver, channel, CTLE, ADC |
| **Reference model** | Python | No | Testbench (scoreboard) or offline scripts | Expected CRC values, expected FFE output, BER curves |

So the whole PHY *can* be written in SystemVerilog, but only the digital half is RTL. The analog half is a model of a circuit, not the circuit itself.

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
| Mixed-signal simulation | Digital RTL and analog models in one run | **Verilator** with `real` models (sample-based, no SPICE) | **VCS AMS** / **PrimeSim** (co-simulation with SPICE) |
| Analog circuit design | Transistor-level circuits | **Not done in this project** (open PDKs are too slow for 64 GT/s) | **Custom Compiler** + **PrimeSim HSPICE** |
| Link / eye analysis | BER, eye diagrams, choosing equalizer settings | **Python + numpy + matplotlib** (optionally **PyBERT**) | Usually MATLAB SerDes Toolbox or Keysight ADS (not Synopsys) |
| PHY CPU + firmware build | Compile C for the PHY's small CPU and load it into its memory | **RISC-V GCC** (`riscv64-unknown-elf`) + the **Ibex** core (RV32IMC, from lowRISC/OpenTitan) | **ARC MetaWare** + **ARC** cores |
| Firmware unit tests | Test firmware logic on the PC without a simulator | **gcc + Unity** (small C test framework) | In-house / VectorCAST |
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

**PHY boundary (PIPE).** We follow the PIPE 6.x "SerDes architecture": our MAC does encoding, scrambling and the LTSSM; the PHY does Gray coding, precoding, PAM4 mapping, serialization, CDR and equalization. Since we build both sides (§6), we own this interface. The exact signal list is written down in M1 / PH0, and your PHY experience helps most here.

**Application interface.** AXI-Stream-style TX and RX TLP ports (valid/ready, start/end, byte enables) with decoded header fields on the side, plus a config/status port and an interrupt port.

---

## 6. PHY track

The PHY turns the MAC's parallel bytes into PAM4 symbols on the wire and back again. We build it with the same approach companies use for **digital/mixed-signal (DMS) verification**: real RTL for every digital block, and SystemVerilog models for the analog blocks. That gives a full link we can run in simulation:

```
 our MAC ─PIPE─► our PHY TX ─► channel (noise you control) ─► our PHY RX ─PIPE─► our MAC
```

### 6.1 What we build

| Priority | Block | Kind (§2.2) | Spec sections | Notes |
|---|---|---|---|---|
| PH-P0 | PIPE interface (PHY side) | RTL | — (PIPE 6.x) | Data, rate, power state, receiver detect, TX coefficients, RX eval / figure of merit |
| PH-P0 | TX PCS: Gray coding, precoding, PAM4 mapping, serializer | RTL | 4.2.3.1.1, 4.2.3.1.3, 4.2.3.1.4 | 2 bits per symbol at 64 GT/s; NRZ (1 bit per symbol) at lower rates |
| PH-P0 | TX FFE | RTL (digital FIR) | 4.2.4.1, 8.3.3.2, 8.3.3.3 | 4 taps: C-2, C-1, C0, C+1. Presets and FS/LF rules from the spec |
| PH-P0 | TX driver / DAC | Model (`real`) | 8.3.2, 8.3.3.12, 8.3.3.13 | Output levels, swing, rise time, level mismatch (RLM), TX noise (SNDR) |
| PH-P0 | Channel | Model (`real`) | 8.4.1.2, 8.5 | Loss as an FIR pulse response, plus noise/jitter knobs (§6.3) |
| PH-P0 | RX AFE: CTLE, VGA, ADC | Model (`real`) | 8.4.1.7, 8.4.1.9 | CTLE as a discrete-time filter (spec behavioral CTLE as the starting point); ADC quantizes to N bits |
| PH-P0 | RX DSP: FFE, DFE, PAM4 slicer | RTL | 8.4.1.10 | Fixed-point. Starting values: 6-bit ADC, 12-tap FFE, 1-tap DFE (tuned in PH1) |
| PH-P0 | CDR | RTL (phase detector + loop filter) + model (sampling-phase interpolator) | 8.4.1.5, 8.3.5.5 | Tracks phase and frequency offset (ppm) between the two ends |
| PH-P0 | RX PCS: slicer → Gray decode, precode decode, deserializer | RTL | 4.2.3.1.3, 4.2.3.1.4 | Mirror of TX PCS |
| PH-P1 | Adaptation | RTL (LMS loops) | 4.2.4 | Learns the FFE/DFE taps and picks a CTLE setting; reports a figure of merit to the MAC during EQ |
| PH-P1 | Eye / error monitor | RTL | 4.2.18 | Eye height/width estimate; later used for Lane Margining |
| PH-P1 | Receiver detect, electrical idle detect | Model + RTL | 8.4.3 | Needed for LTSSM Detect and idle exit |
| PH-P1 | PHY CPU + firmware | RTL (Ibex core, memories, PHY registers) + C | 4.2.4, 4.2.18 | Runs calibration and adaptation sequencing (§6.5) |
| — | PLL, analog bias, ESD, real transistor circuits | — | 8.3.9 | Not built (see §6.4) |

### 6.2 PHY hierarchy (one lane; the top repeats it per lane)

```
p6phy_top                        N lanes + shared control                                       (PH6)
├─ phy_pipe_if                   PIPE PHY side                                                   (PH2)
├─ phy_mcu                       PHY CPU subsystem, shared by all lanes (§6.5)                    (PH5)
│  ├─ ibex_core         RTL      RISC-V RV32IMC CPU (open-source, from lowRISC)
│  ├─ phy_imem/dmem     RTL      instruction RAM (firmware image) + data RAM
│  ├─ phy_csr           RTL      PHY registers (generated from SystemRDL): lane controls, status, PIPE events
│  └─ phy_timer_irq     RTL      timer + interrupts (EQ request, rate change, power state change)
├─ phy_ctrl                      fast sequencing the CPU is too slow for (resets, PIPE handshakes) (PH4)
└─ phy_lane[n]
   ├─ phy_pcs_tx        RTL      Gray coding, precoding, PAM4 map, serializer                    (PH2)
   ├─ phy_tx_ffe        RTL      4-tap FIR, coefficients from PIPE                               (PH2)
   ├─ phy_tx_drv        MODEL    DAC levels, swing, RLM, TX noise/jitter                         (PH2)
   ├─ phy_rx_afe        MODEL    CTLE + VGA + ADC (N bits), sampled at the CDR phase             (PH3)
   ├─ phy_rx_dsp        RTL      FFE, DFE, PAM4 slicer                                           (PH3)
   ├─ phy_cdr           RTL      Mueller-Müller phase detector + loop filter → phase code        (PH3)
   ├─ phy_adapt         RTL      LMS tap adaptation, CTLE choice, figure of merit                (PH4)
   ├─ phy_eye_mon       RTL      eye / error monitor                                             (PH4)
   └─ phy_pcs_rx        RTL      Gray decode, precode decode, deserializer                       (PH3)
dv/phy/channel           MODEL    the link between two PHYs (§6.3); part of the testbench, not the PHY (PH2)
fw/phy/                  C        PHY firmware (§6.5)                                             (PH5)
```

**How the models run in Verilator:** Verilator has no analog solver and no continuous time. Each simulation clock tick is one **sample**, with `OSR` samples per symbol (parameter, default 16). Analog blocks are `real`-valued filters that update once per sample. The ADC picks one sample per symbol at the phase the CDR asks for. This is fast enough for x1–x4 lanes and short tests; long traffic tests keep using the simple PHY model in the VIP.

### 6.3 The channel: noise you control

The channel is a testbench block. Every knob can be set or changed from a cocotb test while the simulation runs.

| Knob | What it does | Typical use |
|---|---|---|
| Insertion loss | Pulse response (FIR) from a loss curve, or from a file | Short/medium/long channels; the spec calibration channel (8.4.1.2) as a target |
| Random noise (AWGN) | Adds Gaussian noise with a set sigma | Sweep noise → measure BER, compare with PAM4 theory |
| Random jitter / sinusoidal jitter | Moves the sampling time | Stress the CDR |
| Frequency offset | Different clock ppm at TX and RX | CDR frequency tracking, SKP handling (SRIS) |
| Crosstalk | Adds a filtered copy of another lane's signal | Multi-lane stress |
| Burst errors | Forces a run of wrong symbols | Check FEC limits and flit replay in the MAC |
| Lane skew, polarity flip, lane reversal | Per-lane delay and wiring changes | Check MAC deskew and lane handling |
| Signal loss / electrical idle | Turns a lane off | Link-down, recovery, L1/L0p tests |

Because the noise comes from a physical model, errors arrive the way they would in real hardware: mostly single PAM4 level slips, sometimes bursts caused by the DFE. This is a much better test of the MAC's FEC and replay than random bit flips.

### 6.4 Our PHY models vs. a company's

| | Ours | Commercial SerDes team |
|---|---|---|
| Analog circuits | None. Only models | Real transistor designs in an advanced process, simulated in SPICE |
| Where model numbers come from | Spec reference values (Ch.8), textbook formulas, our own choices | **Correlated**: each model is checked against SPICE results, then against measured silicon |
| Non-ideal effects | Loss, noise, jitter, offset, quantization, level mismatch, frequency offset | All of ours, plus process/voltage/temperature corners, device mismatch, supply noise, layout parasitics, aging |
| Simulator | Verilator, sample-based `real` values | VCS/Xcelium with AMS co-simulation; SPICE for sign-off |
| Customer models | None | Also ship **IBIS-AMI** models so customers can simulate their own boards |
| Can it predict real BER, margin or power? | **No**, only trends ("more taps help", "this preset is better") | Yes, that is what sign-off means |

**What ours is good for:**
- Proving the digital PHY logic works: DSP, CDR loop, adaptation, PIPE control, and the firmware.
- Running the full link (controller + PHY + channel) with realistic errors.
- Learning how the pieces interact.

**What it is not:** a design you could tape out and expect to meet the Ch.8 numbers.

### 6.5 Where firmware fits

| Place | Firmware? | Why |
|---|---|---|
| Controller | No | Protocol timing (nanoseconds) is far too fast for software |
| PHY | **Yes** | Calibration, adaptation sequencing and margining run on micro- to millisecond time scales. Commercial SerDes use a small CPU for this too |
| Device / host | Modeled in the VIP | Device firmware and the host OS driver are replaced by VIP sequences (e.g. enumeration) |

**Hardware vs. firmware split.** The rule: anything that must react every symbol is hardware; anything that decides *what to do next* is firmware.

| Job | Done by | Why |
|---|---|---|
| CDR loop, LMS tap updates, eye/error counters | Hardware (RTL) | They run every symbol, millions of times per ms |
| PIPE handshakes with strict cycle timing | Hardware (`phy_ctrl`) | Too fast and too exact for software |
| Power-up calibration: ADC offset, VGA gain, starting CTLE setting | **Firmware** | Runs once per reset or rate change; a search over settings |
| Adaptation sequencing: start/freeze LMS, sweep CTLE settings, keep the best | **Firmware** | A decision process, easy to change in C |
| EQ preset evaluation: when the MAC asks "how good is this TX preset?", let adaptation settle, read the eye monitor, compute the figure of merit, answer over PIPE | **Firmware** | Must finish in **under 2 ms** per request (§4.2.7.4.2) |
| Rate change and power state sequences (re-calibrate, re-adapt) | **Firmware** | Order of steps matters more than speed |
| Lane Margining steps, health logging | **Firmware** | Slow, step-by-step procedures |

**CPU subsystem.** One Ibex core (RV32IMC) shared by all lanes, with 32 KB instruction RAM and 16 KB data RAM (starting values), the PHY registers, a timer, and interrupts for PIPE events. No operating system: a small event loop plus interrupt handlers.

**Firmware layout (`fw/phy/`):**

| Folder | Contents |
|---|---|
| `boot/` | Startup code (`crt0.S`), linker script |
| `hal/` | Register header generated from SystemRDL, read/write helpers |
| `drivers/` | One driver per PHY block (AFE, DSP, CDR, adaptation engine, eye monitor) |
| `seq/` | Sequences: `calibrate`, `adapt`, `eq_eval`, `rate_change`, `margin` |
| `main.c` | Event loop: waits for interrupts, runs the right sequence |
| `test/` | Host unit tests (Unity) with fake registers |

**Timing budget.** The spec gives hard time limits (under 2 ms per preset evaluation; 48 ms for EQ Phase 2/3 at 64 GT/s). The PHY testbench measures how long each firmware sequence takes in simulated time and fails the test if it goes over (§6.6).

### 6.6 PHY testbench

The PHY gets its own testbench in `dv/phy/`, built with the same tools as the controller (cocotb + pyuvm on Verilator). It is built step by step with the PHY milestones.

**Test levels**

| Level | What is tested | How it is checked |
|---|---|---|
| 1. Block benches | Each RTL block alone: PCS TX/RX, TX FFE, RX FFE/DFE, CDR, adaptation engine, eye monitor, registers | Bit-exact against the Python reference model, random inputs. Gray coding/precoding round trips also proven with formal |
| 2. Model checks | Each analog model alone: channel, CTLE, ADC, TX driver | Compared with the Python model (pulse response, frequency response, quantization), so we can trust the models before using them |
| 3. Lane bench | One lane: TX → channel → RX, with a PRBS pattern generator and checker | Bit error count, eye height/width, CDR lock time, swept over channel knobs |
| 4. PHY-top bench | Whole PHY with a **PIPE MAC agent** acting as the controller: receiver detect, rate change, power states, preset requests, evaluation requests | PIPE responses and their timing; two PHYs connected back to back through the channel |
| 5. Firmware | Firmware logic alone, then the real firmware binary running on Ibex inside the simulation | Host unit tests (Unity); in simulation the same tests as level 4 must pass, within the time budgets |
| 6. Full link | Our controller + our PHY on both ends | Reuses the controller VIP monitors and scoreboards (PH6) |

**Testbench components (`dv/phy/`)**

| Component | Job |
|---|---|
| `pipe_mac_agent` | Drives the PIPE interface like a controller would (active), or only watches it (passive). Shares the PIPE monitor with the controller VIP |
| `csr_agent` + register model | Reads/writes PHY registers. Lets tests run sequences *before* the firmware exists (PH4), then check what the firmware did (PH5) |
| `channel_ctrl` | Sets the channel knobs (§6.3) from a test, also in the middle of a run |
| `prbs_gen` / `prbs_chk` | Standard test patterns (PRBS7/15/31) and error counting |
| `ber_eye_scoreboard` | Collects errors and eye data; compares with the PH1 reference curves; saves plots |
| `fw_monitor` | Watches the CPU: which sequence is running, how long it takes, error codes |
| Coverage | Rates × presets × channel types × noise levels; adaptation results; every firmware sequence and error path |
| SVA | PIPE handshake rules, register access rules, CDR phase code limits, no X on outputs |

**Two practical limits, and how we handle them**
- **Low BER can't be simulated directly.** Seeing errors at 1e-12 would take ~1e12 bits, which is far too long. We raise the noise until errors are common (1e-3 to 1e-6), check that the BER curve matches the Python model and theory, and extrapolate from there.
- **Results with noise are statistical.** Pass/fail uses a range ("BER within the 95% confidence band of the model"), and every test uses a fixed, logged random seed, so any failure can be re-run exactly.

---

## 7. Verification strategy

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

10. **PHY testbench** (`dv/phy/`): see §6.6.

**Regressions:** every push runs lint, the Python model tests, the unit tests, the firmware host tests and one full-system smoke test (under 10 minutes, GitHub Actions). Nightly runs everything with many random seeds, plus formal and the PHY lane/BER sweeps.

---

## 8. Milestones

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
| M11 | **v1.0 sign-off** | Coverage goals met (§7.8); all P0–P2 requirements mapped; Yosys synthesis clean; OpenSTA timing estimate on ASAP7 reported; user guide + integration guide written | ⬜ |
| M12+ | Tier 2: 8/16/32 GT/s, Non-Flit Mode, Root Port, back-to-back RTL tests, FPGA demo | Defined when we get there | ⬜ |
| VIP | Grows with each milestone: PIPE agent (M4), flit/DLL checkers (M6), TL agent + scoreboard + register model (M7), error and PM sequences (M9, M10) | Each checker has a test that injects the violation and sees it caught | ⬜ |

**Order explained:** this is the same order used to bring up real hardware. First get the link trained (M5), then make it reliable (M6), then send packets (M7), then go fast (M8). Each step can be tested on its own before the next one starts. The VIP is built one step ahead of the RTL (M4 before M5), so each RTL block has something to talk to.

### 8.1 PHY track milestones

These run alongside the controller milestones. Only PH6 needs the controller (M8, 64 GT/s).

| Milestone | Content | Done when | Status |
|---|---|---|---|
| PH0 | PHY architecture doc: PIPE signal list (both sides), fixed-point formats, `OSR`, channel parameters | Doc reviewed by you; PIPE interface frozen for v1 (closes OPEN-01) | ⬜ |
| PH1 | Python reference models: Gray/precode/PAM4 map, channel FIR, CTLE, fixed-point FFE/DFE, LMS, CDR; eye and BER plots | With AWGN only, measured PAM4 symbol error rate matches the textbook formula; FFE+DFE open the eye on a lossy channel | ⬜ |
| PH2 | TX PCS + TX FFE (RTL), TX driver + channel (models), ideal RX slicer; channel knobs from cocotb | TX output matches the Python model sample by sample; zero errors on a clean channel; with AWGN, BER follows the PH1 curve | ⬜ |
| PH3 | RX AFE (model), RX DSP + CDR + RX PCS (RTL), fixed taps | On a lossy channel with hand-set taps, the CDR locks (incl. ppm offset) and BER meets target; DSP matches the Python model bit for bit | ⬜ |
| PH4 | Adaptation engines (LMS, CTLE choice), figure of merit, eye monitor, PHY registers, `phy_ctrl`; PIPE MAC agent + register agent in the testbench | With the **testbench** running the sequences through the registers, adaptation converges from reset on a set of channels and the figure of merit ranks presets the same way as the Python model | ⬜ |
| PH5 | CPU subsystem (Ibex, memories, timer, interrupts) + firmware: calibration, adaptation, EQ evaluation, rate change | Firmware host unit tests pass; in simulation the **firmware** runs the same PH4 tests and gets the same results; every sequence fits its time budget (e.g. preset evaluation under 2 ms) | ⬜ |
| PH6 | **Full link:** our MAC ↔ our PHY ↔ channel ↔ our PHY ↔ our MAC (x1, x4), firmware in control | Link trains 2.5 → 64 GT/s with real EQ phases; traffic stays correct; FEC corrections and replays track the channel noise setting | ⬜ |
| PHY TB | Grows with each milestone: block benches + PRBS lane bench (PH2), RX/CDR checks (PH3), PIPE MAC agent + register agent (PH4), firmware-in-the-loop (PH5), full-link bench reusing the controller VIP (PH6) | Each checker has a test that injects the violation and sees it caught | ⬜ |

---

## 9. From code to real hardware

The RTL does not depend on any one process or FPGA. There are three levels, each harder and more expensive than the last.

| Stage | How | What it proves | Rough cost |
|---|---|---|---|
| A. Low-speed FPGA check | FPGA with 5 Gb/s-class transceivers (e.g. Lattice ECP5-5G, partly supported by the open-source Yosys + nextpnr flow). Two boards, our Endpoint and Root Port linked at 2.5/5 GT/s | Link training, flit layer, TL and config space on real hardware | Boards from a few hundred USD; tools free |
| B. Real PCIe slot | Mid-range FPGA board in a PC slot at Gen1–Gen3 (needs Tier 2 Non-Flit Mode, since most PCs today are not PCIe 6) | Works with a real CPU, OS and driver | ~1–3k USD; vendor tools (Vivado/Quartus free editions cover many parts) |
| C. 64 GT/s | High-end FPGA with 112G PAM4 transceivers, or an ASIC | Full Gen6 speed | Tens of thousands of USD (FPGA) up to millions (ASIC with licensed SerDes) |

A digital-only test tape-out on an open PDK (SkyWater 130, IHP SG13G2) is possible through low-cost shuttles, but those processes cannot do PCIe SerDes, so it proves only the digital logic.

---

## 10. Notes

- **Spec copyright.** The spec is © PCI-SIG, and no license is granted to copy it. It stays out of git (`.gitignore` excludes `pcie6_base_spec/`). Code and docs cite section and table numbers instead of copying long passages. Our own code is open source (Apache-2.0).
- **PCI-SIG membership.** Anyone can implement the spec, but compliance testing, use of the PCIe logo, and the members' patent license come with PCI-SIG membership. That only matters if this is ever sold or certified.
- **Scale.** Ch.2–7 contain about 3,900 "must" statements. Commercial PCIe 6 controllers take teams years. The tiers and milestones keep the work in finished, testable steps.

## 11. Decisions and open questions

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
| D-09 | Add a PHY track (§6) | You asked for it; it also makes the PIPE boundary concrete and gives the MAC realistic errors |
| D-10 | PHY analog parts as SystemVerilog `real` models in Verilator; Python only as reference model | One simulator for the whole link; no paid AMS tools |
| D-11 | Gray coding, precoding and PAM4 mapping sit in the PHY | Per-lane, bit-level work that does not depend on protocol state. Final check in PH0 |
| D-12 | PHY firmware is required: one Ibex RISC-V core runs calibration and adaptation sequencing in C | Your call; it matches how commercial SerDes work and keeps the decision logic easy to change |
| D-13 | Separate PHY testbench (`dv/phy/`), same tools as the controller VIP | The PHY needs its own checks (BER, eye, CDR, firmware timing) before the full link is joined |

| ID | Open question | When |
|---|---|---|
| OPEN-01 | Exact PIPE signal list: message bus, EQ preset and figure-of-merit flow | M1 / PH0, with you |
| OPEN-02 | Replay buffer depth (depends on round-trip latency we assume for x16 Gen6) | M1 |
