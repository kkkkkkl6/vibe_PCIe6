# vibe_PCIe6

An open-source PCIe 6.0 controller IP (Transaction Layer, Data Link Layer, logical Physical Layer up to the PIPE interface), a PHY (SerDes digital RTL + analog behavioral models + firmware), and the verification environment for both. Built only with free, open-source tools (Verilator, cocotb/pyuvm, SymbiYosys, Yosys, Verible).

- Plan, scope, tools and milestones: [docs/PROJECT_PLAN.md](docs/PROJECT_PLAN.md)
- Tool setup: [docs/ENV_SETUP.md](docs/ENV_SETUP.md)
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
| `rtl/phy/` | PHY RTL: `pcs`, `dsp`, `cdr`, `adapt`, `mcu` (RISC-V CPU subsystem), `ctrl`, `top` |
| `simmodel/phy/` | PHY analog behavioral models (SystemVerilog `real`, simulation only) |
| `fw/phy/` | PHY firmware (C) |
| `defs/` | Single-source definitions: `fields/` (YAML bit-field tables), `regs/` (SystemRDL registers) |
| `refmodel/` | Python reference models |
| `dv/` | Verification: `common` (runner), `vip` (controller VIP), `phy` (PHY testbench), `unit` (block tests), `sva` (assertions), `formal`, `reqs` (requirement tracking), `smoke` (toolchain check) |
| `syn/` | Synthesis and timing scripts |
| `scripts/` | Setup and generator scripts |
| `docs/` | Plan and design documents |

## Status

M0 (setup) and PH0 (PHY architecture, PIPE interface frozen) done. Next: M1 (field definitions) and PH1 (PHY reference models). See the milestone table in the plan.

## Spec

This project follows the *PCI Express Base Specification Revision 6.0*, © PCI-SIG. The spec is not included in this repository. Get it from [pcisig.com](https://pcisig.com) and place it in `pcie6_base_spec/` (git-ignored).

PCI Express and PCIe are trademarks of PCI-SIG. This project is not affiliated with or certified by PCI-SIG.
