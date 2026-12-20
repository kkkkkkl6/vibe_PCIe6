# Register definitions (SystemRDL)

| File | Generated into (`make gen`) | Used by |
|---|---|---|
| `p6_cfg.rdl` | `rtl/ctrl/cfg/gen/p6_cfg_regs.sv`, `p6_cfg_regs_pkg.sv`, `p6_cfg_regs_hwif.rpt` (PeakRDL-regblock, passthrough CPU interface) | `p6_cfg`: the Endpoint configuration space (Type 0 header, PM and PCI Express Capabilities) |

Generated files are committed. Never edit them by hand; `make gen-check` (CI) fails if they are out of date.

Behaviour the generator cannot describe sits in the wrapper (`rtl/ctrl/cfg/p6_cfg.sv`): BAR size masking, Bus / Device Number capture, and the values of read-only fields that come from parameters or link state (fields with `hw = w`).
