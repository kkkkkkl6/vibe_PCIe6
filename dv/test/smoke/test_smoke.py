"""Toolchain smoke test (M0): cocotb + Verilator, run through pytest."""

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly, RisingEdge

from dv.common.runner import run_cocotb

WIDTH = 8
MAX = 199


@cocotb.test()
async def counter_matches_model(dut):
    """Random enable pattern; compare count and wrap with a Python model every cycle."""
    cocotb.start_soon(Clock(dut.clk, 1, unit="ns").start())
    dut.rst_n.value = 0
    dut.en.value = 0
    await ClockCycles(dut.clk, 2)
    dut.rst_n.value = 1

    model = 0
    for _ in range(2000):
        # Drive on the falling edge, check before the next rising edge.
        await FallingEdge(dut.clk)
        en = random.random() < 0.8
        dut.en.value = int(en)
        await ReadOnly()
        assert int(dut.count.value) == model, f"count {int(dut.count.value)} != {model}"
        assert int(dut.wrap.value) == int(en and model == MAX)
        if en:
            model = 0 if model == MAX else model + 1


@cocotb.test()
async def wrap_pulses_once_per_period(dut):
    """With en=1, wrap is high exactly once every MAX+1 cycles."""
    cocotb.start_soon(Clock(dut.clk, 1, unit="ns").start())
    dut.rst_n.value = 0
    dut.en.value = 1
    await ClockCycles(dut.clk, 2)
    dut.rst_n.value = 1

    wraps = []
    for cycle in range(3 * (MAX + 1)):
        await RisingEdge(dut.clk)
        await ReadOnly()
        if int(dut.wrap.value):
            wraps.append(cycle)
    assert len(wraps) == 3, wraps
    assert wraps[1] - wraps[0] == MAX + 1
    assert wraps[2] - wraps[1] == MAX + 1


def test_smoke_counter():
    run_cocotb(
        filelist="dv/test/smoke/smoke.f",
        toplevel="smoke_counter",
        test_module="dv.test.smoke.test_smoke",
        parameters={"WIDTH": WIDTH, "MAX": MAX},
    )
