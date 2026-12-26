"""Block tests on the netlist of Yosys instead of the RTL (NETLIST=1, make test-netlist).

Verilator and synthesis may read the same source differently: a part select outside its range is X, Yosys makes 0 of it and
Verilator masks the index. The netlist is the synthesized block (generic gates) with the parameters of the test, as
one Verilog file. NETLIST=x puts random constants in place of every X that the source can produce (index outside a vector,
missing assignment) before synthesis: a block that uses such a value then fails. The test sees the ports, and the signals
inside that its source names (dut.x, dut.u_y.x). State machines are not recoded, so that a state keeps its value.
"""

from __future__ import annotations

import fcntl
import hashlib
import os
import re
import subprocess
from pathlib import Path
from typing import Mapping, Sequence

REPO_ROOT = Path(__file__).resolve().parents[2]
TOOLS = Path(os.environ.get("P6_TOOLS", Path.home() / ".vibe_pcie6_tools")) / "oss-cad-suite"


def build(sources: Sequence[Path], top: str, parameters: Mapping[str, object], defines: Mapping[str, object],
          random_x: bool = False, test_module: str = "") -> list[Path]:
    """The netlist and a Verilator configuration that shows its ports to cocotb. Kept in build/netlist while nothing changes."""
    params = " ".join(f"-G {k}={v}" for k, v in parameters.items())
    # checks inside the RTL are not part of the netlist
    defs = " ".join(f"-D {k}={v}" for k, v in defines.items() if k != "P6_CHECKS")
    test = REPO_ROOT / (test_module.replace(".", "/") + ".py")
    look = sorted(set(re.findall(r"\b[a-z]\w*\.(?:\w+\.)*?([A-Za-z]\w*)\.value", test.read_text()))) if test_module else []
    keep = f"setattr -set keep 1 {' '.join('w:' + n for n in look)}; " if look else ""
    script = (f"plugin -i slang; read_slang --keep-hierarchy --max-constexpr-steps 200000000 {params} {defs} "
              f"{' '.join(str(s) for s in sources)} --top {top}; chformal -remove; {keep}"
              f"{'proc; bmuxmap; techmap t:$shiftx; opt_clean; setundef -random 7; ' if random_x else ''}synth -nofsm -top {top}; check -assert; "
              "write_verilog -noattr ")
    key = hashlib.sha256(script.encode() + b"".join(s.read_bytes() for s in sources)).hexdigest()[:12]
    out = REPO_ROOT / "build" / "netlist"
    out.mkdir(parents=True, exist_ok=True)
    v, vlt = out / f"{top}-{key}.v", out / f"{top}-{key}.vlt"
    with open(out / f"{top}-{key}.lock", "w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if not vlt.exists():
            yosys = TOOLS / "bin" / "yosys"
            subprocess.run([str(yosys) if yosys.exists() else "yosys", "-q", "-l", str(v.with_suffix(".log")), "-p", script + str(v)],
                           check=True, stdout=subprocess.DEVNULL)
            body = re.search(rf"^module \\?{top}\b.*?^endmodule", v.read_text(), re.S | re.M)[0]
            ports = re.findall(r"^  (?:input|output) (?:signed )?(?:\[[^]]*\] )?(\w+) ?;", body, re.M)
            assert ports, f"no ports found in {v}"
            vlt.write_text("`verilator_config\n" + "".join(
                f'public_flat_rw -module "{top}" -var "{p}"\n' for p in ports))
            with open(vlt, "a") as f:
                f.writelines(f'public_flat_rd -module "*" -var "{n}"\n' for n in look if n not in ports)
    return [v, vlt]
