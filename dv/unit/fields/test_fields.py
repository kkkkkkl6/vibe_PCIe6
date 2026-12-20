"""M1 cross-check: the generated SystemVerilog package and the Python codec must agree bit for bit.

The SV side is dv/unit/fields/p6_fields_xcheck.sv (generated): for every struct it unpacks an
input vector into fields, and packs input fields into an output vector, using p6_fields_pkg.

Checks, for every struct:
  1. unpack: same vector into SV and Python -> same field values
  2. pack:   same field values into SV and Python -> same vector (Reserved bits 0)
  3. TLP type table: all 256 codes give the same info in SV and Python
Patterns: all zeros, all ones, a walking one over every bit, then random values.
"""

from __future__ import annotations

import os
import random

import cocotb
from cocotb.triggers import Timer

from dv.common.runner import run_cocotb
from refmodel import fields
from refmodel.fields_gen import FC_TYPES, ROUTES, STRUCTS

N_RANDOM = int(os.environ.get("XCHK_ITERS", "300"))
MAX_BITS = max(nb * 8 for nb, _ in STRUCTS.values())


def vector_patterns() -> list[int]:
    """Values (up to MAX_BITS wide); each struct uses the low bits that fit."""
    pats = [0, (1 << MAX_BITS) - 1]
    pats += [1 << b for b in range(MAX_BITS)]
    pats += [random.getrandbits(MAX_BITS) for _ in range(N_RANDOM)]
    return pats


def sig(dut, name: str):
    return getattr(dut, name)


@cocotb.test()
async def unpack_matches_python(dut):
    """SV unpack == Python unpack for every struct."""
    for pat in vector_patterns():
        vecs = {}
        for name, (nb, _f) in STRUCTS.items():
            v = pat & ((1 << (nb * 8)) - 1)
            vecs[name] = v
            sig(dut, f"{name}_vec_i").value = v
        await Timer(1, unit="ns")
        for name, v in vecs.items():
            exp = fields.unpack(name, v)
            for f, e in exp.items():
                got = int(sig(dut, f"{name}_{f}_o").value)
                assert got == e, f"{name}.{f}: SV {got:#x} != Python {e:#x} for vector {v:#x}"


@cocotb.test()
async def pack_matches_python(dut):
    """SV pack == Python pack for every struct; Reserved bits are 0."""
    for it in range(N_RANDOM + 2):
        exp_vec = {}
        for name, (_nb, fdefs) in STRUCTS.items():
            vals = {}
            for f, (w, _segs, _e, _c) in fdefs.items():
                vals[f] = 0 if it == 0 else ((1 << w) - 1 if it == 1 else random.getrandbits(w))
                sig(dut, f"{name}_{f}_i").value = vals[f]
            exp_vec[name] = fields.pack(name, vals, use_const=False)
        await Timer(1, unit="ns")
        for name, e in exp_vec.items():
            got = int(sig(dut, f"{name}_vec_o").value)
            assert got == e, f"{name}: SV {got:#x} != Python {e:#x}"
            assert got & fields.reserved_mask(name) == 0, f"{name}: Reserved bits not zero"


@cocotb.test()
async def tlp_type_table_matches_python(dut):
    """All 256 Type[7:0] codes decode the same in SV and Python."""
    for code in range(256):
        dut.tti_type_i.value = code
        await Timer(1, unit="ns")
        exp = fields.tlp_type_info(code)
        got = {
            "defined": bool(int(dut.tti_defined_o.value)),
            "fc": FC_TYPES[int(dut.tti_fc_o.value)],
            "has_data": bool(int(dut.tti_has_data_o.value)),
            "hdr_dw": int(dut.tti_hdr_dw_o.value),
            "route": ROUTES[int(dut.tti_route_o.value)],
        }
        for k, v in got.items():
            assert v == exp[k], f"type {code:#04x} {k}: SV {v} != Python {exp[k]}"


def test_fields_xcheck():
    run_cocotb(
        filelist="dv/unit/fields/fields.f",
        toplevel="p6_fields_xcheck",
        test_module="dv.unit.fields.test_fields",
    )
