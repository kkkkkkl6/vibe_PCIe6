# vibe_PCIe6

A personal, educational PCIe 6.0 controller design (Transaction Layer, Data Link Layer, logical Physical Layer up to the PIPE interface), a PHY (SerDes digital RTL + analog behavioral models + firmware), and the verification environment for both. Built only with free, open-source tools (Verilator, cocotb/pyuvm, SymbiYosys, Yosys, Verible).

> [!IMPORTANT]
> **Disclaimer: this is an independent, personal, open-source project for education and research. It is not a product.**
>
> - **No PCI-SIG connection.** This project is **not** affiliated with PCI-SIG, and PCI-SIG has not endorsed, sponsored or certified it. PCI, PCI Express, PCIe and PCI-SIG are trademarks or registered trademarks of PCI-SIG, used here only to name the technology.
> - **Not a compliant device.** "PCIe 6.0" is the specification this design is written against. It has not been through PCI-SIG compliance testing and is not on the Integrators List. All results in this repository come from the project's own simulation, formal and synthesis runs, not from silicon.
> - **No specification content.** The PCI Express and PIPE specifications are copyrighted by their owners. The documents and the reference files attached to them are not included here.
> - **For study and experiments only.** Everything is as-is, without any warranty. No patent or other third-party IP license comes with it. Do not use it commercially without the PCI-SIG membership, patent licenses and compliance testing that such use needs.

- Plan, scope, tools and milestones: [docs/PROJECT_PLAN.md](docs/PROJECT_PLAN.md)
- User guide (run, watch, debug, registers): [docs/USER_GUIDE.md](docs/USER_GUIDE.md)
- Integration guide (parameters, clocks, resets, application duties): [docs/INTEGRATION_GUIDE.md](docs/INTEGRATION_GUIDE.md)
- Development and test flow (where things live, how tests run): [docs/FLOW.md](docs/FLOW.md)
- Tool setup: [docs/ENV_SETUP.md](docs/ENV_SETUP.md)
- PHY architecture and PIPE interface: [docs/design/phy_arch.md](docs/design/phy_arch.md)
- RTL conventions: [docs/design/rtl_conventions.md](docs/design/rtl_conventions.md)
- Logical PHY (MAC) at 2.5 GT/s: LTSSM, lanes, PIPE: [docs/design/mac_arch.md](docs/design/mac_arch.md)
- Flit layer (retry) and Data Link Layer: [docs/design/link_arch.md](docs/design/link_arch.md)
- Transaction Layer and configuration space: [docs/design/tl_arch.md](docs/design/tl_arch.md)
- Errors, interrupts, capabilities: [docs/design/err_arch.md](docs/design/err_arch.md)
- Power management and L0p: [docs/design/pm_arch.md](docs/design/pm_arch.md)
- Full link, controller and PHY at both ends: [docs/design/full_link.md](docs/design/full_link.md)
- Verification IP (PIPE agent, link partner, link channel, Transaction Layer, Root Complex): [docs/design/vip_arch.md](docs/design/vip_arch.md)
- Field reference (generated from `defs/fields/`): [docs/gen/fields.md](docs/gen/fields.md)
- Requirement tracking: [dv/reqs/summary.md](dv/reqs/summary.md); coverage: [docs/gen/coverage.md](docs/gen/coverage.md)
- Short PCIe primer: [docs/explainers/pcie_layers.md](docs/explainers/pcie_layers.md)

## Quick start (Linux / WSL2)

```bash
make setup                 # install the toolchain (once)
make lint test formal syn  # run all checks
```

## Repository layout

| Folder | Contents |
|---|---|
| `rtl/ctrl/` | Controller RTL: `common`, `tl`, `cfg`, `dll`, `flit`, `mac` (logical PHY: LTSSM, encoding, lanes), `pm`, `err`, `top` |
| `phy/rtl/` | PHY RTL: `pcs`, `dsp`, `cdr`, `adapt`, `mcu` (RISC-V CPU subsystem), `ctrl`, `top` |
| `phy/model/` | PHY analog behavioral models (SystemVerilog `real`, simulation only) |
| `fw/` | PHY firmware (C) |
| `defs/` | Single-source definitions: `fields/` (YAML bit-field tables), `regs/` (SystemRDL registers) |
| `refmodel/` | Python reference models; `phy` holds the PHY models |
| `dv/` | Verification: `test` (**all tests**, one folder per block or area), `vip` (controller VIP), `common` (test runner), `formal` (proofs), `sva` (assertions), `phy` (PHY testbench), `reqs` (requirement tracking) |
| `syn/` | Synthesis and timing scripts |
| `scripts/` | Setup and generator scripts |
| `docs/` | Plan and design documents |

## Status

M0 (setup), PH0 (PHY architecture), M1 (field definitions + requirement list), M2 (Python reference models), M3 (RTL primitives: 8b/10b, scramblers, flit CRC, FEC, FIFOs), M4 (VIP base: PIPE PHY agent, link partner with LTSSM, link channel), M5 (RTL MAC at 2.5 GT/s: LTSSM to L0, lane deskew, polarity, lane reversal) M6 (flit retry with Standard Nak, Data Link Layer to DL_Active; Payload Flits survive injected errors), M7 (Transaction Layer and config space: the VIP Root Complex enumerates the Endpoint and runs 1,000 random reads and writes with a clean scoreboard), M8 (32 and 64 GT/s with equalization, Recovery, Hot Reset, Selective Nak), M9 (AER, error messages, INTx / MSI / MSI-X, Completion Timeout, 6.0 capabilities), M10 (L1, L2, D3Hot, PME, L0p) and M11 (v1.0 sign-off: coverage goals, requirement decisions, guides) done. PHY track: PH1 (Python reference models of the whole Lane: the receiver opens a closed PAM4 eye on a 32 dB channel), PH2 (transmit path in RTL, driver and channel models, lane bench: the PAM4 error rate follows theory), PH3 (receive path in RTL with clock recovery, fixed taps: no errors in 3.2 million symbols on the 32 dB channel), PH4 (adaptation, eye monitor, registers and PIPE handshakes: two PHYs train each other from reset, and the figure of merit ranks the presets as the Python model does), PH5 (firmware in C: calibration, adaptation, equalization, rate change; on the host until PH7) and PH6 (full link: controller and PHY at both ends train from 2.5 to 64 GT/s over a channel with loss, noise and jitter, x1 and x4) done. What is not built is listed in [dv/reqs/summary.md](dv/reqs/summary.md). See the milestone table in the plan.