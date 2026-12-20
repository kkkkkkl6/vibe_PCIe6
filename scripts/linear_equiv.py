#!/usr/bin/env python3
"""Exact equivalence check for XOR (GF(2)-linear) gate netlists.

A SAT-based checker struggles to prove two differently built XOR networks equal. For linear logic
there is a direct proof instead: every output bit equals a constant XOR the XOR of a fixed set of
input bits (its "affine form"). This script computes that form for every output of two Yosys JSON
netlists, by walking the gates, and compares them. Equal forms on every output means the two
designs give the same result for every input value.

Gates allowed: $_XOR_, $_XNOR_, $_NOT_, $_BUF_ and constants. Any other gate (AND, OR, MUX ...)
that still has non-constant inputs makes that output non-linear; it is reported and fails the check
unless the output is listed with --skip.

Usage: linear_equiv.py gold.json gold_top gate.json gate_top [--outputs PORT ...]
"""

from __future__ import annotations

import argparse
import json
import sys

LINEAR = {"$_XOR_", "$_XNOR_", "$_NOT_", "$_BUF_"}


class NonLinear(Exception):
    pass


def load(path: str, top: str):
    mod = json.load(open(path))["modules"][top]
    inputs, outputs = {}, {}
    for name, p in mod["ports"].items():
        for i, bit in enumerate(p["bits"]):
            (inputs if p["direction"] == "input" else outputs)[(name, i)] = bit
    driver = {}
    for cname, c in mod["cells"].items():
        outs = [k for k, d in c["port_directions"].items() if d == "output"]
        for k in outs:
            for bit in c["connections"][k]:
                driver[bit] = (c["type"], c["connections"])
    return inputs, outputs, driver


def forms(path: str, top: str, want: set[str] | None):
    inputs, outputs, driver = load(path, top)
    in_index = {bit: key for key, bit in inputs.items()}
    memo: dict = {}

    def form(bit):
        """(frozenset of input keys, constant) for a net, or raise NonLinear."""
        if bit in ("0", "1"):
            return (frozenset(), bit == "1")
        if bit in memo:
            return memo[bit]
        if bit in in_index:
            r = (frozenset([in_index[bit]]), False)
        elif bit in driver:
            typ, conn = driver[bit]
            if typ not in LINEAR:
                raise NonLinear(typ)
            ins = [conn[p][0] for p in ("A", "B") if p in conn]
            s, c = frozenset(), False
            for x in ins:
                xs, xc = form(x)
                s, c = s ^ xs, c ^ xc
            if typ in ("$_XNOR_", "$_NOT_"):
                c = not c
            r = (s, c)
        else:
            raise NonLinear("undriven net")
        memo[bit] = r
        return r

    sys.setrecursionlimit(1_000_000)
    out = {}
    for key, bit in outputs.items():
        if want and key[0] not in want:
            continue
        try:
            out[key] = form(bit)
        except NonLinear as e:
            out[key] = ("nonlinear", str(e))
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("gold_json")
    ap.add_argument("gold_top")
    ap.add_argument("gate_json")
    ap.add_argument("gate_top")
    ap.add_argument("--outputs", nargs="*", help="only compare these output ports")
    a = ap.parse_args()
    want = set(a.outputs) if a.outputs else None
    g = forms(a.gold_json, a.gold_top, want)
    h = forms(a.gate_json, a.gate_top, want)
    if set(g) != set(h):
        print(f"linear_equiv: output ports differ: {sorted(set(g) ^ set(h))[:5]}")
        return 1
    bad = [k for k in g if g[k] != h[k]]
    nonlin = [k for k in g if g[k][0] == "nonlinear" or h[k][0] == "nonlinear"]
    if nonlin:
        print(f"linear_equiv: {len(nonlin)} outputs are not linear, e.g. {nonlin[:3]}")
        return 1
    if bad:
        print(f"linear_equiv: {len(bad)} of {len(g)} output bits DIFFER, e.g. {bad[:3]}")
        return 1
    terms = sum(len(f[0]) for f in g.values())
    print(f"linear_equiv: all {len(g)} output bits equal ({terms} XOR terms in total)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
