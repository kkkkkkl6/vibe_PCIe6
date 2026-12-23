"""Legal transitions of every state machine of the controller, for FSM coverage (docs/FLOW.md, coverage).

run_cocotb adds one bound checker per state machine when COV=1. It counts every state and every transition listed here,
and stops the simulation at a transition that is in no list. The lists come from the design documents and the spec
sections named there, not from the RTL.
  arcs   must be seen in the tests (goal: 100 %)
  rare   legal, but not asked for: the reason is given"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path


@dataclass
class Fsm:
    module: str
    reg: str
    states: list[str]                                  # in the order of the encoding
    arcs: dict[str, str]                               # state -> states that may follow
    rare: dict[str, str] = field(default_factory=dict)  # "FROM TO" -> reason
    doc: str = ""


_NFM = "Idle data is for Non-Flit Mode: only the block test sends it"
_BLOCK = "only in the block tests: the LTSSM asks for TS first, with an EIEOSQ at 32 and 64 GT/s, whenever it leaves idle"
_ODD = "needs a change of the LTSSM state in just this unit"
_HS = dict(EI="EIEOS", TS="EIEOS SDS SKP EIOS", EIEOS="TS SKP", SDS="SKP", SKP="TS EIEOS FLIT", FLIT="SKP EIEOS EIOS", EIOS="EI")
_HS_RARE = {"EI TS": _BLOCK, "EI SDS": _BLOCK, "EIEOS SDS": _ODD, "EIEOS EIOS": _ODD, "SKP SDS": _ODD, "SKP EIOS": _ODD,
            "SDS EIOS": _ODD}

FSMS = [
    Fsm("p6_dll", "st_q", ["INACTIVE", "FEATURE", "INIT1", "INIT2", "ACTIVE"],
        dict(INACTIVE="FEATURE", FEATURE="INIT1 INACTIVE", INIT1="INIT2 INACTIVE", INIT2="ACTIVE INACTIVE", ACTIVE="INACTIVE"),
        doc="§3.2.1, Figure 3-2"),
    Fsm("p6_ltssm", "st_q",
        ["DETECT_QUIET", "DETECT_ACTIVE", "POLLING_ACTIVE", "POLLING_CONFIG", "CFG_LW_START", "CFG_LW_ACCEPT", "CFG_LN_WAIT",
         "CFG_LN_ACCEPT", "CFG_COMPLETE", "CFG_IDLE", "L0", "RCV_LOCK", "RCV_CFG", "RCV_IDLE", "HOT_RESET", "RCV_SPEED",
         "RCV_EQ", "L1", "L2"],
        dict(DETECT_QUIET="DETECT_ACTIVE", DETECT_ACTIVE="POLLING_ACTIVE DETECT_QUIET",
             POLLING_ACTIVE="POLLING_CONFIG DETECT_QUIET", POLLING_CONFIG="CFG_LW_START DETECT_QUIET",
             CFG_LW_START="CFG_LW_ACCEPT DETECT_QUIET", CFG_LW_ACCEPT="CFG_LN_WAIT DETECT_QUIET",
             CFG_LN_WAIT="CFG_LN_ACCEPT DETECT_QUIET", CFG_LN_ACCEPT="CFG_COMPLETE CFG_LN_WAIT DETECT_QUIET",
             CFG_COMPLETE="CFG_IDLE DETECT_QUIET", CFG_IDLE="L0 RCV_LOCK DETECT_QUIET", L0="RCV_LOCK L1 L2",
             RCV_LOCK="RCV_CFG RCV_EQ RCV_SPEED CFG_LW_START DETECT_QUIET", RCV_CFG="RCV_IDLE RCV_SPEED DETECT_QUIET",
             RCV_IDLE="L0 HOT_RESET CFG_LW_START RCV_LOCK DETECT_QUIET", HOT_RESET="DETECT_QUIET",
             RCV_SPEED="RCV_LOCK DETECT_QUIET", RCV_EQ="RCV_LOCK RCV_SPEED", L1="RCV_LOCK", L2="DETECT_QUIET"),
        doc="§4.2.7, Figure 4-42"),
    Fsm("p6_eq", "ph_q", ["PHASE0", "PHASE1", "PHASE2", "PHASE3"],
        dict(PHASE0="PHASE1", PHASE1="PHASE2 PHASE0", PHASE2="PHASE3 PHASE0 PHASE1", PHASE3="PHASE0 PHASE1"),
        doc="§4.2.7.4.2 (a new equalization starts in Phase 0 on an Upstream Port, in Phase 1 on a Downstream Port)"),
    Fsm("p6_eq", "sq_q", ["IDLE", "SEND", "ECHO", "EVAL", "CLR", "HOLD"],
        dict(IDLE="SEND", SEND="ECHO", ECHO="EVAL HOLD IDLE", EVAL="CLR", CLR="SEND", HOLD="IDLE"),
        {"SEND IDLE": "SEND lasts one clock: the end of the phase would have to fall on it",
         "EVAL IDLE": "no evaluation starts in the last third of the phase, and T_EVAL ends each one before the phase does",
         "CLR IDLE": "the same: T_ABORT ends it before the phase does"},
        doc="mac_arch.md, equalization"),
    Fsm("p6_pipe_ctrl", "st_q", ["RESET", "WAIT_PHY", "RUN"], dict(RESET="WAIT_PHY", WAIT_PHY="RUN"), doc="PIPE §8.2"),
    Fsm("p6_pipe_ctrl", "rch_q", ["NONE", "STBY", "OK", "SWITCH", "ACK", "END", "CFG"],
        dict(NONE="STBY", STBY="OK NONE", OK="SWITCH", SWITCH="ACK", ACK="END", END="CFG", CFG="NONE"), doc="PIPE §8.4.1"),
    Fsm("p6_l0p", "st_q", ["IDLE", "WAIT", "DOWN", "UP"],
        dict(IDLE="WAIT DOWN UP", WAIT="IDLE DOWN UP", DOWN="IDLE", UP="IDLE"), doc="§4.2.6.7, pm_arch.md §6"),
    Fsm("p6_pm", "st_q", ["ACT", "BLK", "REQ", "ENT", "LOW"],
        dict(ACT="BLK", BLK="ACT REQ", REQ="ACT BLK ENT", ENT="LOW BLK", LOW="ACT"), doc="§5.3.2.1, §5.4.1.3.1, pm_arch.md §3"),
    Fsm("p6_tl_rx", "ost_q", ["SEL", "HDR", "APP", "CFG", "ICPL", "DONE", "REG"],
        dict(SEL="HDR", HDR="APP CFG ICPL DONE REG", APP="DONE", CFG="ICPL", REG="ICPL DONE", ICPL="DONE", DONE="SEL"),
        doc="tl_arch.md §5"),
    Fsm("p6_tl_tx", "st_q", ["IDLE", "PRE", "PAY"], dict(IDLE="PRE", PRE="IDLE PAY", PAY="IDLE"),
        doc="tl_arch.md §4"),
    Fsm("p6_tx", "unit_q", ["EI", "SKP", "TS", "FLIT", "IDLE", "EIOS"],
        dict(EI="TS", SKP="TS FLIT EIOS", TS="SKP FLIT EIOS", FLIT="SKP TS EIOS", EIOS="EI"),
        {**{f"{a} {b}": _NFM for a, b in (("EI", "IDLE"), ("SKP", "IDLE"), ("TS", "IDLE"), ("FLIT", "IDLE"), ("IDLE", "SKP"),
                                          ("IDLE", "TS"), ("IDLE", "FLIT"), ("IDLE", "EIOS"))},
         "EI SKP": _BLOCK, "EI FLIT": _BLOCK}, doc="mac_arch.md §4"),
    Fsm("p6_tx32", "unit_q", ["EI", "TS", "EIEOS", "SDS", "SKP", "FLIT", "EIOS"], _HS, _HS_RARE, doc="mac_arch.md, 32 GT/s"),
    Fsm("p6_tx64", "unit_q", ["EI", "TS", "EIEOS", "SDS", "SKP", "FLIT", "EIOS"], _HS, _HS_RARE, doc="mac_arch.md, 64 GT/s"),
]


def checker(f: Fsm) -> str:
    """The checker module of one state machine and its bind."""
    n, w = len(f.states), max(1, (len(f.states) - 1).bit_length())
    code = {s: i for i, s in enumerate(f.states)}
    name = f"{f.module}_{f.reg}_cov"
    arcs = [(a, b) for a, to in f.arcs.items() for b in to.split()]
    rare = [tuple(k.split()) for k in f.rare]
    legal = " || ".join(f"(p == {w}'d{code[a]} && st == {w}'d{code[b]})" for a, b in arcs + rare)
    lines = [f"module {name} (input logic clk, input logic rst_n, input logic [{w - 1}:0] st);",
             f"  logic [{w - 1}:0] p;", "  logic v;",
             "  always_ff @(posedge clk or negedge rst_n) begin",
             "    if (!rst_n) begin", "      v <= 1'b0;", "      p <= '0;", "    end else begin", "      v <= 1'b1;", "      p <= st;",
             "    end", "  end", "  always_ff @(posedge clk) begin", "    if (rst_n) begin"]
    lines += [f"      state_{s}: cover (st == {w}'d{code[s]});" for s in f.states]
    lines += [f"      arc_{a}__{b}: cover (v && p == {w}'d{code[a]} && st == {w}'d{code[b]});" for a, b in arcs]
    lines += [f"      if (v && p != st && !({legal})) $fatal(1, \"{f.module}.{f.reg}: illegal transition %0d to %0d\", p, st);",
              f"      if (32'(st) >= {n}) $fatal(1, \"{f.module}.{f.reg}: illegal state %0d\", st);",
              "    end", "  end", "endmodule",
              f"bind {f.module} {name} u_{name} (.clk(clk), .rst_n(rst_n), .st({w}'({f.reg})));", ""]
    return "\n".join(lines)


def write_checkers(sources: list[Path], out: Path) -> list[Path]:
    """One file for each state machine whose module is among the sources."""
    names = {Path(s).stem for s in sources}
    files = []
    for f in FSMS:
        if f.module in names:
            out.mkdir(parents=True, exist_ok=True)
            p = out / f"{f.module}_{f.reg}_cov.sv"
            p.write_text(checker(f), encoding="utf-8")
            files.append(p)
    return files
