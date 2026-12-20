# vibe_PCIe6: instructions for every session

Open-source PCIe 6.0 controller IP (TL, DLL, flit layer, logical PHY up to PIPE), a PHY track (SerDes RTL + analog models + firmware), and a Python/cocotb VIP. Free tools only (Verilator, cocotb/pyuvm, SymbiYosys, Yosys, Verible).

## Read before working

1. [docs/DEFINITION_OF_DONE.md](docs/DEFINITION_OF_DONE.md): the required checks and working rules. **Mandatory.**
2. [docs/PROJECT_PLAN.md](docs/PROJECT_PLAN.md): scope and the milestone table (what is done, what is next).
3. [docs/FLOW.md](docs/FLOW.md): where files go, how tests run, CI.
4. The design docs in [docs/design/](docs/design/) for the area you touch; [docs/design/rtl_conventions.md](docs/design/rtl_conventions.md) for any RTL.

## Hard rules (details in DEFINITION_OF_DONE.md)

- The spec decides. Cite sections; never guess encodings or bit positions.
- RTL and its checker (reference model / VIP) are written independently; never edit one to match the other without a spec reason.
- Never weaken, skip or delete a check to make something pass. Every new check must be shown to fail once on a deliberate bug.
- A milestone is ✅ only when its "Done when" is met exactly. Report gaps.
- The spec PDF, its text and its attachments (`pcie6_base_spec/`) never go into git.
- Do not touch uncommitted changes you did not make (another session may be working). Stage your own files by name.
- Ask the project owner before changing frozen interfaces (PIPE in docs/design/phy_arch.md), scope or milestones.
- Repo gets technical content only, in plain English with tables. Explanations stay in chat.
- End every piece of work with a full summary in chat (what changed, checks and results, gaps, next step).

## Running things

Tools live in WSL (Ubuntu 24.04) under `~/.vibe_pcie6_tools`. From Windows, run make in WSL:

```
wsl.exe -d Ubuntu-24.04 --cd /mnt/c/<path-to-repo> -- make gen-check lint test formal syn
```

(From Git Bash, prefix with `MSYS_NO_PATHCONV=1` so paths are not rewritten.) `make formal-ref` and the spec-vector tests need the local `pcie6_base_spec/` folder and do not run in CI.
