"""Scrambler RTL vs. the Python model (refmodel/scrambler.py, itself checked against Appendix C),
for both polynomials, with random per-byte scramble / advance / init controls."""

from __future__ import annotations

import os
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly, RisingEdge

from dv.common.runner import run_cocotb
from refmodel.scrambler import LANE_SEEDS, Lfsr128b, Lfsr8b10b

NBYTES = 4


def model_cycle(lfsr, data, scr, adv, init):
    """Apply one clock of bytes to the Python LFSR with the same per-byte rules as the RTL."""
    out = []
    for b in range(NBYTES):
        saved = lfsr.state
        ks = lfsr.scramble_byte(0)  # keystream byte; advances 8 steps
        if not adv[b]:
            lfsr.state = saved
        out.append(data[b] ^ ks if scr[b] else data[b])
        if init[b]:
            lfsr.reset()
    return out


@cocotb.test()
async def random_controls(dut):
    gen3 = int(os.environ["SCR_GEN3"])
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    lane = random.randrange(8)
    dut.seed_i.value = LANE_SEEDS[lane]
    dut.rst_n.value = 0
    dut.valid_i.value = 0
    dut.load_i.value = 0
    await ClockCycles(dut.clk, 2)
    dut.rst_n.value = 1
    lfsr = Lfsr128b(lane) if gen3 else Lfsr8b10b()
    first = True
    for i in range(5000):
        await FallingEdge(dut.clk)
        data = [random.getrandbits(8) for _ in range(NBYTES)]
        scr = [random.random() < 0.8 for _ in range(NBYTES)]
        adv = [random.random() < 0.9 for _ in range(NBYTES)]
        init = [random.random() < 0.02 for _ in range(NBYTES)]
        load = first or random.random() < 0.01
        if load:
            lfsr.reset()
        first = False
        pack = lambda bits: sum(int(v) << j for j, v in enumerate(bits))  # noqa: E731
        dut.data_i.value = sum(d << (8 * j) for j, d in enumerate(data))
        dut.scramble_i.value, dut.advance_i.value, dut.init_i.value = pack(scr), pack(adv), pack(init)
        dut.load_i.value = int(load)
        dut.valid_i.value = 1
        await ReadOnly()
        exp = model_cycle(lfsr, data, scr, adv, init)
        got = int(dut.data_o.value)
        assert [(got >> (8 * j)) & 0xFF for j in range(NBYTES)] == exp, f"cycle {i}"
        await RisingEdge(dut.clk)


def _run(gen3: int):
    os.environ["SCR_GEN3"] = str(gen3)
    run_cocotb("dv/unit/scrambler/tb.f", "p6_scrambler", "dv.unit.scrambler.test_scrambler_rtl",
               parameters={"NBYTES": NBYTES, "GEN3": gen3}, build_name=f"p6_scrambler_gen3_{gen3}")


def test_scrambler_8b10b():
    _run(0)


def test_scrambler_128b():
    _run(1)
