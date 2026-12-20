#!/usr/bin/env bash
# Installs the open-source toolchain for vibe_PCIe6. No sudo needed.
#
#   scripts/setup_oss_tools.sh
#
# Tools go to $P6_TOOLS (default: ~/.vibe_pcie6_tools):
#   oss-cad-suite/   Verilator, Yosys (+slang), SymbiYosys, EQY, solvers, Icarus, GTKWave,
#                    Python 3.11 with cocotb and pytest
#   verible/         Verible lint + formatter
# Python packages from requirements.txt are installed into the OSS CAD Suite Python.
#
# Needs on the host: bash, curl, tar, make, g++ (Verilator builds C++).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=tool_versions.env
source "$ROOT/scripts/tool_versions.env"
P6_TOOLS="${P6_TOOLS:-$HOME/.vibe_pcie6_tools}"
mkdir -p "$P6_TOOLS"

log() { printf '[setup] %s\n' "$*"; }

for t in curl tar make g++; do
  command -v "$t" >/dev/null || { echo "Missing '$t'. On Ubuntu: sudo apt install build-essential curl" >&2; exit 1; }
done

# --- OSS CAD Suite -----------------------------------------------------------
oss_dir="$P6_TOOLS/oss-cad-suite"
if [[ "$(cat "$oss_dir/.p6_version" 2>/dev/null)" != "$OSS_CAD_SUITE_DATE" ]]; then
  log "Downloading OSS CAD Suite $OSS_CAD_SUITE_DATE (~650 MB)"
  url="https://github.com/YosysHQ/oss-cad-suite-build/releases/download/${OSS_CAD_SUITE_DATE}/oss-cad-suite-linux-x64-${OSS_CAD_SUITE_DATE//-/}.tgz"
  curl -fL --retry 3 -o "$P6_TOOLS/oss.tgz" "$url"
  rm -rf "$oss_dir"
  tar -xzf "$P6_TOOLS/oss.tgz" -C "$P6_TOOLS"
  rm -f "$P6_TOOLS/oss.tgz"
  echo "$OSS_CAD_SUITE_DATE" > "$oss_dir/.p6_version"
else
  log "OSS CAD Suite $OSS_CAD_SUITE_DATE already installed"
fi

# --- Verible -----------------------------------------------------------------
ver_dir="$P6_TOOLS/verible"
if [[ "$(cat "$ver_dir/.p6_version" 2>/dev/null)" != "$VERIBLE_VERSION" ]]; then
  log "Downloading Verible $VERIBLE_VERSION"
  url="https://github.com/chipsalliance/verible/releases/download/${VERIBLE_VERSION}/verible-${VERIBLE_VERSION}-linux-static-x86_64.tar.gz"
  curl -fL --retry 3 -o "$P6_TOOLS/verible.tgz" "$url"
  rm -rf "$ver_dir" && mkdir -p "$ver_dir"
  tar -xzf "$P6_TOOLS/verible.tgz" -C "$ver_dir" --strip-components=1
  rm -f "$P6_TOOLS/verible.tgz"
  echo "$VERIBLE_VERSION" > "$ver_dir/.p6_version"
else
  log "Verible $VERIBLE_VERSION already installed"
fi

# --- Python packages ---------------------------------------------------------
py="$oss_dir/py3bin/python3"
req_hash="$(cat "$ROOT/requirements.txt" <(echo "pymupdf=$PYMUPDF_VERSION") | sha256sum | cut -c1-16)"
if [[ "$(cat "$P6_TOOLS/.p6_requirements" 2>/dev/null)" != "$req_hash" ]]; then
  log "Installing Python packages from requirements.txt"
  rc=0
  "$py" -m pip install --quiet --disable-pip-version-check -r "$ROOT/requirements.txt" \
    > "$P6_TOOLS/pip.log" 2>&1 || rc=$?
  # Hide known noise from packages bundled with OSS CAD Suite that we do not use.
  grep -v -E "^DEPRECATION: Loading egg|apycula|dependency resolver does not" "$P6_TOOLS/pip.log" || true
  [[ $rc -eq 0 ]] || { echo "pip install failed, see $P6_TOOLS/pip.log" >&2; exit 1; }
  "$py" -m pip install --quiet --disable-pip-version-check --no-deps "pymupdf==$PYMUPDF_VERSION" \
    > "$P6_TOOLS/pip_pymupdf.log" 2>&1 || { echo "pymupdf install failed, see $P6_TOOLS/pip_pymupdf.log" >&2; exit 1; }
  echo "$req_hash" > "$P6_TOOLS/.p6_requirements"
else
  log "Python packages already installed"
fi

# --- Report ------------------------------------------------------------------
export PATH="$ver_dir/bin:$oss_dir/bin:$PATH"
log "Installed:"
verilator --version
yosys -V
echo "SymbiYosys: $(command -v sby)"
verible-verilog-lint --version | head -1
"$py" -c "import cocotb, pyuvm, numpy; print('cocotb', cocotb.__version__, '| pyuvm ok | numpy', numpy.__version__)"
log "Done. Run 'make help' from the repo root."
