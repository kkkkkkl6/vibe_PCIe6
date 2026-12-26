"""Shared helper to build and run a cocotb test on Verilator from pytest.

Usage inside a test file:

    def test_my_block():
        run_cocotb(filelist="rtl/ctrl/common/my_block.f", toplevel="my_block",
                   test_module="dv.test.my_block.test_my_block")

Environment variables:
    WAVES=1     dump an FST waveform (build/sim/<toplevel>/dump.fst)
    SEED=<n>    fix the random seed (otherwise cocotb picks one and logs it)
    NETLIST=1   test the gate netlist of Yosys instead of the RTL; NETLIST=x: with random values for X (dv/common/netlist.py)
    COV=1       line, toggle, state machine and functional coverage: files in build/cov/, merged by scripts/coverage.py
"""

from __future__ import annotations

import os
import uuid
from pathlib import Path
from typing import Mapping, Sequence

from cocotb_tools.runner import get_results, get_runner

from dv.common import netlist
from dv.cov import func
from dv.cov.fsm import write_checkers

REPO_ROOT = Path(__file__).resolve().parents[2]


def read_filelist(filelist: str | Path) -> list[Path]:
    """Read a .f filelist. Paths are relative to the repo root; '#' and '//' start comments.
    Lines starting with '-f' include another filelist."""
    sources: list[Path] = []
    for raw in (REPO_ROOT / filelist).read_text().splitlines():
        line = raw.split("//")[0].split("#")[0].strip()
        if not line:
            continue
        if line.startswith("-f "):
            sources += read_filelist(line[3:].strip())
        elif line.startswith("+") or line.startswith("-"):
            continue  # tool options (e.g. +incdir+) are handled by the caller
        else:
            sources.append(REPO_ROOT / line)
    return sources


def run_cocotb(
    filelist: str | Path,
    toplevel: str,
    test_module: str,
    parameters: Mapping[str, object] | None = None,
    defines: Mapping[str, object] | None = None,
    extra_sources: Sequence[Path] = (),
    build_args: Sequence[str] = (),
    testcase: str | None = None,
    build_name: str | None = None,
    extra_env: Mapping[str, str] | None = None,
    expect_tests: int | None = None,
    plusargs: Sequence[str] = (),
    pins_only: bool = False,
) -> None:
    """Build `toplevel` with Verilator and run the cocotb tests in `test_module`.
    expect_tests: if given, exactly this many cocotb tests must have run (and passed).
    pins_only: faster simulation of large designs; the test sees only the ports of the bench (dv/common/pins.vlt)."""
    waves = os.environ.get("WAVES", "0") == "1"
    seed = os.environ.get("SEED")
    build_dir = REPO_ROOT / "build" / "sim" / (build_name or toplevel)
    cov = os.environ.get("COV", "0") == "1"
    if cov:
        # lines and toggles from Verilator; states and transitions from the checkers of dv/cov/fsm.py
        build_args = [*build_args, "--coverage-line", "--coverage-toggle", "--coverage-user"]
        extra_sources = [*extra_sources, *write_checkers([*read_filelist(filelist), *extra_sources], build_dir / "cov_sv")]

    sources = [*read_filelist(filelist), *extra_sources]
    gates = os.environ.get("NETLIST", "0")
    if gates := gates if gates in ("1", "x") else None:
        sources, vlt = netlist.build(sources, toplevel, parameters or {}, defines or {}, gates == "x",
                                     test_module)
        sources, parameters, defines = [sources], {}, {}
        build_dir = REPO_ROOT / "build" / "sim_netlist" / sources[0].stem
        # one statement per gate and small files: otherwise the C++ compiler needs many GB for the CRC and FEC trees
        build_args = ["-fno-gate", "-fno-dfg", "-Wno-lint", "-Wno-style", "--output-split", "10000", "--output-split-cfuncs", "1000", str(vlt)]

    runner = get_runner("verilator")
    if pins_only or gates:
        # cocotb makes every signal of the design writable from outside. Verilator then takes all logic for logic that
        # hangs on an input and evaluates it at every event. Here only the signals named in dv/common/pins.vlt are visible.
        command = runner._build_command
        runner._build_command = lambda: [[a for a in c if a != "--public-flat-rw"] for c in command()]
        if gates:                    # large C++ files: two compilers at a time, less optimization
            public = runner._build_command
            runner._build_command = lambda: [["2" if c[i - 1:i] == ["-j"] else x for i, x in enumerate(c)] +
                                             ["OPT_FAST=-O1"] * (c[0] == "make") for c in public()]
        else:
            build_args = [*build_args, str(REPO_ROOT / "dv" / "common" / "pins.vlt")]
    runner.build(
        sources=sources,
        hdl_toplevel=toplevel,
        parameters=dict(parameters or {}),
        defines=dict(defines or {}),
        # waves=True makes the runner add FST tracing (needs zlib1g-dev + liblz4-dev).
        build_args=["-Wall", "-Wno-fatal", *build_args],
        build_dir=build_dir,
        waves=waves,
        timescale=("1ns", "1ps"),
    )
    cov_env = {}
    if cov:
        cov_dir = REPO_ROOT / "build" / "cov"
        cov_dir.mkdir(parents=True, exist_ok=True)
        func.write_empty(cov_dir)
        cov_env["P6_FUNC_COV"] = str(cov_dir)
    results_xml = build_dir / "results.xml"
    results_xml.unlink(missing_ok=True)  # a crash must not reuse old results
    runner.test(
        test_module=test_module,
        hdl_toplevel=toplevel,
        test_filter=testcase,
        build_dir=build_dir,
        test_dir=build_dir,  # sim outputs (dump.fst, logs) stay in build/sim/<top>/
        seed=seed,
        waves=waves,
        results_xml=str(results_xml),
        plusargs=list(plusargs),
        extra_env={"PYTHONPATH": os.pathsep.join(filter(None, [str(REPO_ROOT), os.environ.get("PYTHONPATH")])),
                   **cov_env, **(extra_env or {})},
    )
    if cov:
        (build_dir / "coverage.dat").rename(cov_dir / f"{build_name or toplevel}.{uuid.uuid4().hex[:8]}.dat")
    # The runner does not raise on failing cocotb tests, so check the results here.
    num_tests, num_failed = get_results(results_xml)
    if num_tests == 0 or num_failed:
        raise AssertionError(f"{toplevel}: {num_failed} of {num_tests} cocotb tests failed (see log above)")
    if expect_tests is not None:
        # count the test cases that ran (a test filter reports the others as skipped)
        import xml.etree.ElementTree as ET
        cases = list(ET.parse(results_xml).getroot().iter("testcase"))
        ran = sum(1 for c in cases if c.find("skipped") is None)
        if ran != expect_tests:
            raise AssertionError(f"{toplevel}: {ran} cocotb tests ran, expected {expect_tests}")
