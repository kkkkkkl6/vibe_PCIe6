"""PCLK generator of the testbenches (PCLK is an input of the PHY, PIPE 7.1 §8.4.1).

The MAC asks for a rate on pclk_sel (PCLK Rate codes); the generator changes the period between two PCLK edges
without a short pulse, 3 to 20 cycles after the request, and reports the rate on pclk_cur."""

from __future__ import annotations

import os
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, Timer, ValueChange

PCLK_PS = {0: 16_000, 3: 2_000, 4: 1_000}      # PCLK Rate code -> period: 62.5, 500, 1000 MHz


async def _run(dut) -> None:
    cur = 0
    rng = random.Random(int(os.environ.get("SEED", "1")))
    dut.pclk_cur.value = 0
    clk = Clock(dut.pclk, PCLK_PS[0], unit="ps")
    clk.start()
    while True:
        await ValueChange(dut.pclk_sel)
        sel = int(dut.pclk_sel.value)
        if sel == cur:
            continue
        for _ in range(rng.randint(3, 20)):
            await FallingEdge(dut.pclk)
        clk.stop()
        cur = sel
        await Timer(PCLK_PS[cur], unit="ps")
        dut.pclk_cur.value = cur
        clk = Clock(dut.pclk, PCLK_PS[cur], unit="ps")
        clk.start()


def start_pclk(dut):
    return cocotb.start_soon(_run(dut))
