# vibe-PCIe6

An open-source PCIe 6.0 controller IP (Transaction Layer, Data Link Layer, logical Physical Layer up to the PIPE interface) and a Verification IP (VIP) to test it. Built only with free, open-source tools (Verilator, cocotb/pyuvm, SymbiYosys, Yosys).

- Plan, scope, tools and milestones: [docs/PROJECT_PLAN.md](docs/PROJECT_PLAN.md)
- Short PCIe primer: [docs/explainers/pcie_layers.md](docs/explainers/pcie_layers.md)

## Status

Milestone M0 (setup) in progress. See the milestone table in the plan.

## Spec

This project follows the *PCI Express Base Specification Revision 6.0*, © PCI-SIG. The spec is not included in this repository. Get it from [pcisig.com](https://pcisig.com) and place it in `pcie6_base_spec/` (git-ignored).

PCI Express and PCIe are trademarks of PCI-SIG. This project is not affiliated with or certified by PCI-SIG.
