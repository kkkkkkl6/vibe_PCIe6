"""Random simulation of the async FIFO against a Python queue.
(Correctness for all inputs is proven formally in dv/formal/p6_fifo_*.sby; this checks the real
clocking, including different clock frequencies for the async FIFO.)"""

from __future__ import annotations

import random
from collections import deque

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly, RisingEdge

from dv.common.runner import run_cocotb

N_ITEMS = 3000


async def _reset(dut, *rst_names):
    for r in rst_names:
        getattr(dut, r).value = 0
    await ClockCycles(dut.wr_clk if hasattr(dut, "wr_clk") else dut.clk, 3)
    for r in rst_names:
        getattr(dut, r).value = 1


@cocotb.test()
async def async_fifo_random(dut):
    # Write clock 3 ns, read clock 7 ns (the ratio does not matter for correctness).
    cocotb.start_soon(Clock(dut.wr_clk, 3, unit="ns").start())
    cocotb.start_soon(Clock(dut.rd_clk, 7, unit="ns").start())
    dut.wr_valid_i.value = 0
    dut.rd_ready_i.value = 0
    dut.wr_rst_n.value = 0
    dut.rd_rst_n.value = 0
    await ClockCycles(dut.rd_clk, 3)
    dut.wr_rst_n.value = 1
    dut.rd_rst_n.value = 1
    expected = [random.getrandbits(8) for _ in range(N_ITEMS)]

    # Drive on the falling edge and sample handshakes before the next rising edge, where the
    # transfer happens.
    async def writer():
        i = 0
        while i < N_ITEMS:
            await FallingEdge(dut.wr_clk)
            v = random.random() < 0.7
            dut.wr_valid_i.value = int(v)
            dut.wr_data_i.value = expected[i]
            await ReadOnly()
            if v and int(dut.wr_ready_o.value):
                i += 1
        await FallingEdge(dut.wr_clk)
        dut.wr_valid_i.value = 0

    cocotb.start_soon(writer())
    got = []
    while len(got) < N_ITEMS:
        await FallingEdge(dut.rd_clk)
        r = random.random() < 0.8
        dut.rd_ready_i.value = int(r)
        await ReadOnly()
        if r and int(dut.rd_valid_o.value):
            got.append(int(dut.rd_data_o.value))
    assert got == expected


def test_fifo_async():
    run_cocotb("dv/unit/fifo/fifo_async.f", "p6_fifo_async", "dv.unit.fifo.test_fifo_async",
               parameters={"WIDTH": 8, "DEPTH": 8})
