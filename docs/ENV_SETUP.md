# Environment setup

All tools are free and open source. They run on Linux; on Windows use WSL2 (Ubuntu 24.04).

## 1. One-time system packages (needs sudo)

```bash
sudo apt update
sudo apt install -y build-essential curl git zlib1g-dev liblz4-dev
```

`build-essential` gives `make` and `g++` (Verilator compiles the design to C++). `zlib1g-dev` and `liblz4-dev` are only needed for FST waveforms (`WAVES=1`).

## 2. Toolchain (no sudo)

From the repo root:

```bash
make setup        # same as: bash scripts/setup_oss_tools.sh
```

This downloads into `~/.vibe_pcie6_tools` (override with `P6_TOOLS=<dir>`):

| Folder | Contents |
|---|---|
| `oss-cad-suite/` | Verilator, Yosys (+ slang SystemVerilog frontend), SymbiYosys, EQY, Bitwuzla/Yices/Boolector, Icarus, GTKWave, Python 3.11 with cocotb + pytest |
| `verible/` | Verible lint and formatter |

Python packages from `requirements.txt` (pyuvm, cocotb-coverage, numpy, matplotlib, PeakRDL, ...) are installed into the OSS CAD Suite Python. Versions are pinned in `scripts/tool_versions.env` and `requirements.txt`. Rerunning `make setup` only downloads what changed.

On WSL, keep the tools in the Linux home folder (the default), not under `/mnt/c`: it is much faster.

## 3. Daily commands

| Command | What it does |
|---|---|
| `make lint` | Verilator `--lint-only -Wall` on each unit + Verible lint on all `.sv` files |
| `make test` | All cocotb tests through pytest. `TEST=dv/test/smoke` runs one folder, `SEED=123` fixes the seed, `WAVES=1` writes `build/sim/<top>/dump.fst` |
| `make formal` | All SymbiYosys jobs; logs and counterexample traces in `build/formal/` |
| `make formal-ref` | Flit CRC / FEC equivalence with the PCI-SIG reference RTL attached to the spec (needs the local `pcie6_base_spec/attachments/`) |
| `make syn` | Yosys synthesis per unit; cell counts in `build/syn/<top>.stat` |
| `make format` | Format all SystemVerilog with Verible |
| `make clean` | Delete `build/` |

Open waveforms with `gtkwave build/sim/<top>/dump.fst` (needs WSLg on Windows 11) or with Surfer.

## 4. Adding a new RTL block

1. Write the RTL and a `.f` filelist (paths relative to the repo root).
2. Add `<top>:<filelist>` to `UNITS` in the `Makefile` (it then gets linted and synthesized).
3. Add `dv/test/<block>/test_<block>.py` that calls `dv.common.runner.run_cocotb(...)` (see [FLOW.md](FLOW.md)).
4. If it has formal properties, add its `.sby` file to `FORMAL_JOBS`.
