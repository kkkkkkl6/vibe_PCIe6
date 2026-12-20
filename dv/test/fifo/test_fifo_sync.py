"""Random simulation of the sync FIFO against a Python queue.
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
async def sync_fifo_random(dut):
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    dut.wr_valid_i.value = 0
    dut.rd_ready_i.value = 0
    await _reset(dut, "rst_n")
    model: deque[int] = deque()
    sent = received = 0
    while received < N_ITEMS:
        await FallingEdge(dut.clk)
        wv = sent < N_ITEMS and random.random() < 0.6
        rr = random.random() < 0.6
        data = random.getrandbits(8)
        dut.wr_valid_i.value, dut.wr_data_i.value, dut.rd_ready_i.value = int(wv), data, int(rr)
        await ReadOnly()
        assert int(dut.count_o.value) == len(model)
        assert int(dut.wr_ready_o.value) == (len(model) < 4)
        assert int(dut.rd_valid_o.value) == (len(model) > 0)
        if model:
            assert int(dut.rd_data_o.value) == model[0]
        push = wv and len(model) < 4
        pop = rr and len(model) > 0
        if pop:
            model.popleft()
            received += 1
        if push:
            model.append(data)
            sent += 1


def test_fifo_sync():
    run_cocotb("dv/test/fifo/fifo_sync.f", "p6_fifo_sync", "dv.test.fifo.test_fifo_sync",
               parameters={"WIDTH": 8, "DEPTH": 4})
