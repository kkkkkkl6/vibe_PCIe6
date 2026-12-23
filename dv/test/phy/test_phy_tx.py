"""p6_phy_tx (gearbox, level map, FFE) against refmodel.phy, every symbol of every block.

Random TxData and TxElecIdle at 2.5, 32 and 64 GT/s, any phase between PCLK and the DSP clock, also with a phase
that moves during traffic; coefficients that change during traffic (all presets and random legal sets); TxDataValid that stops and starts again (underflow), a DSP
clock that is too slow (overflow), and reset during traffic.
"""

from __future__ import annotations

import math
import random

import cocotb
import numpy as np
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge, Timer

from dv.common.runner import run_cocotb
from refmodel.phy import levels, tx

# PIPE Rate -> PCLK period, DSP clock period (ps), PAM4, PCLKs per word (phy_arch.md §3, §4)
RATES = {0: (16_000, 12_800, False, 2), 4: (2_000, 1_000, False, 1), 5: (1_000, 1_000, True, 1)}


def word_symbols(rate: int, data: int, ei: int) -> tuple[np.ndarray, np.ndarray]:
    """Symbol values and idle flags of one PIPE word, from PIPE Tables 6-1 and 6-5."""
    slices = [data >> 10 * i & 0x3FF for i in range(8)]
    if rate == 0:                                   # 10-bit symbols; one flag per 2 symbols = 20 bits
        bits = [s >> b & 1 for s in slices for b in range(10)]
        idle = [ei >> (i // 20) & 1 for i in range(80)]
        return levels.VALUE[levels.bits_to_levels(bits, False)], np.array(idle, dtype=bool)
    bits = [s >> b & 1 for s in slices for b in range(8)]
    if rate == 4:                                   # bytes, NRZ; one flag per 2 bytes = 16 UI
        return (levels.VALUE[levels.bits_to_levels(bits, False)],
                np.array([ei >> (i // 16) & 1 for i in range(64)], dtype=bool))
    # bytes, PAM4 (4 UI each); one flag per 4 bytes = 16 UI
    return levels.VALUE[levels.bits_to_levels(bits, True)], np.array([ei >> (i // 16) & 1 for i in range(32)], dtype=bool)


def random_coeffs(rng: random.Random) -> tx.Coeffs:
    if rng.random() < 0.6:
        return rng.choice([*tx.Q.values(), *tx.P.values(), tx.DEEMPH_2G5])
    while True:
        a, b, c = rng.randint(0, 3), rng.randint(0, 6), rng.randint(0, 8)
        co = tx.Coeffs(a, -b, tx.FS - a - b - c, -c)
        if tx.legal(co):
            return co


class Bench:
    def __init__(self, dut, rate: int, rng: random.Random):
        self.dut, self.rate, self.rng = dut, rate, rng
        self.pclk_ps, self.dsp_ps, self.pam4, self.every = RATES[rate]
        self.sym: list[np.ndarray] = []
        self.idle: list[np.ndarray] = []
        self.codes: list[np.ndarray] = []
        self.coeffs: list[tx.Coeffs] = []
        self.under = self.over = 0
        self.tasks = []

    async def start(self, dsp_ps: int | None = None, wander: float = 0.0) -> None:
        d = self.dut
        d.prst_n.value = 0
        d.dsp_rst_n.value = 0
        d.rate_i.value = self.rate
        d.tx_data_valid_i.value = 0
        d.tx_data_i.value = 0
        d.tx_elec_idle_i.value = 0xF
        self.set_coeffs(tx.Q[0])
        self.clocks = [Clock(d.pclk, self.pclk_ps, unit="ps"), Clock(d.dsp_clk, dsp_ps or self.dsp_ps, unit="ps")]
        self.clocks[0].start()
        await Timer(self.rng.randrange(1, self.dsp_ps), unit="ps")
        if wander:
            self.clocks.pop()
            self.wander_task = cocotb.start_soon(self.wandering_clock(wander))
        else:
            self.wander_task = None
            self.clocks[1].start()
        await Timer(5 * self.pclk_ps, unit="ps")
        await FallingEdge(d.pclk)
        d.prst_n.value = 1
        await FallingEdge(d.dsp_clk)
        d.dsp_rst_n.value = 1
        self.tasks = [cocotb.start_soon(self.collect()), cocotb.start_soon(self.watch_overflow())]

    async def stop(self) -> None:
        for t in self.tasks:
            t.cancel()
        for c in self.clocks:
            c.stop()
        if self.wander_task:
            self.wander_task.cancel()
        await Timer(100, unit="ns")

    async def wandering_clock(self, amp: float) -> None:
        """DSP clock with the right average rate whose phase moves by +/-amp clocks, 60 clocks per cycle."""
        d, now, n = self.dut, 0, 0
        while True:
            for half in (0, 1):
                n2 = n + half / 2
                edge = round(self.dsp_ps * (n2 + 1 + amp * math.sin(2 * math.pi * n2 / 60)))
                await Timer(max(1, edge - now), unit="ps")
                now = max(now + 1, edge)
                d.dsp_clk.value = 1 - half
            n += 1

    def set_coeffs(self, c: tx.Coeffs) -> None:
        d = self.dut
        self.now = c
        d.cm2_i.value, d.cm1_i.value, d.c0_i.value, d.cp1_i.value = c.cm2, -c.cm1, c.c0, -c.cp1

    async def collect(self) -> None:
        d = self.dut
        was = [0, 0]                                   # valid of the FFE input, 1 and 2 clocks ago
        while True:
            await FallingEdge(d.dsp_clk)               # inputs change here; outputs have settled
            raw = int(d.code_o.value)
            code = np.array([raw >> 8 * i & 0xFF for i in range(32)])
            code = np.where(code > 127, code - 256, code)
            if was[1]:
                self.codes.append(code)
                self.coeffs.append(self.now)
            else:
                assert not code.any(), "a code outside of a block"
            was = [int(d.valid.value), was[0]]
            self.under += int(d.underflow_o.value)
            if self.rng.random() < 0.02:
                self.set_coeffs(random_coeffs(self.rng))

    async def watch_overflow(self) -> None:
        while True:
            await FallingEdge(self.dut.pclk)
            self.over += int(self.dut.overflow_o.value)

    async def send(self, words: int, idle_prob: float) -> None:
        d = self.dut
        for _ in range(words):
            data = self.rng.getrandbits(80)
            ei = self.rng.getrandbits(4) if self.rng.random() < idle_prob else 0
            s, i = word_symbols(self.rate, data, ei)
            self.sym.append(s)
            self.idle.append(i)
            for k in range(self.every):
                await FallingEdge(d.pclk)
                d.tx_data_valid_i.value = int(k == 0)
                d.tx_data_i.value = data if k == 0 else self.rng.getrandbits(80)
                d.tx_elec_idle_i.value = ei if k == 0 else self.rng.getrandbits(4)
        await FallingEdge(d.pclk)
        d.tx_data_valid_i.value = 0

    def check(self) -> int:
        """All complete blocks of what was sent, with the coefficients each block saw."""
        sym, idle = np.concatenate(self.sym), np.concatenate(self.idle)
        blocks = len(sym) // 32
        assert len(self.codes) == blocks, (len(self.codes), blocks)
        for c in set(self.coeffs):
            ref = tx.ffe(sym, c, idle)
            for b in range(blocks):
                if self.coeffs[b] == c:
                    want = ref[32 * b:32 * b + 32]
                    if b == blocks - 1:                     # a rest shorter than a block is never sent
                        want = tx.ffe(sym[:32 * blocks], c, idle[:32 * blocks])[32 * b:]
                    assert np.array_equal(self.codes[b], want), (b, c, self.codes[b], want)
        return blocks

    def clear(self) -> None:
        self.sym, self.idle, self.codes, self.coeffs = [], [], [], []


async def _traffic(dut, rate: int) -> None:
    rng = random.Random(cocotb.RANDOM_SEED)
    total = 0
    for _ in range(3):                                      # three clock phases
        b = Bench(dut, rate, rng)
        await b.start()
        await b.send(400, 0.3)
        await Timer(40 * b.pclk_ps, unit="ps")
        assert b.over == 0 and b.under == 1                 # only at the end, when the words stop
        total += b.check()
        used = len(set(b.coeffs))
        await b.stop()
    dut._log.info("rate %d: %d blocks compared, %d coefficient sets in the last run", rate, total, used)
    assert total >= 3 * (400 * len(word_symbols(rate, 0, 0)[0]) // 32) and used > 3


@cocotb.test()
async def traffic_2g5(dut):
    await _traffic(dut, 0)


@cocotb.test()
async def traffic_32g(dut):
    await _traffic(dut, 4)


@cocotb.test()
async def traffic_64g(dut):
    await _traffic(dut, 5)


@cocotb.test()
async def stop_restart_reset(dut):
    """Words stop: one underflow, codes 0, and the next words come out complete. Then a reset during traffic."""
    rng = random.Random(cocotb.RANDOM_SEED)
    for rate in RATES:
        b = Bench(dut, rate, rng)
        await b.start()
        for k in range(1, 4):
            await b.send(40, 0.1)                           # a whole number of blocks at every rate
            await Timer(30 * b.pclk_ps, unit="ps")
            b.check()
            b.clear()
            assert (b.under, b.over) == (k, 0)
        task = cocotb.start_soon(b.send(100, 0.1))
        await Timer(37 * b.pclk_ps, unit="ps")
        dut.prst_n.value = 0
        dut.dsp_rst_n.value = 0
        await ReadOnly()
        assert int(dut.code_o.value) == 0
        task.cancel()
        await b.stop()
        b = Bench(dut, rate, rng)                           # after reset: nothing of the old words is left
        await b.start()
        await b.send(40, 0)
        await Timer(30 * b.pclk_ps, unit="ps")
        b.check()
        await b.stop()


@cocotb.test()
async def clock_wander(dut):
    """The phase between the clocks moves by +/-1 DSP clock: no hole and no loss (the start wait covers this)."""
    rng = random.Random(cocotb.RANDOM_SEED)
    for rate in RATES:
        for _ in range(4):
            b = Bench(dut, rate, rng)
            await b.start(wander=1.0)
            await b.send(300, 0.1)
            await Timer(40 * b.pclk_ps, unit="ps")
            assert (b.under, b.over) == (1, 0), (rate, b.under, b.over)
            b.check()
            await b.stop()


@cocotb.test()
async def overflow(dut):
    """DSP clock 30 % too slow: overflow_o reports it."""
    b = Bench(dut, 5, random.Random(cocotb.RANDOM_SEED))
    await b.start(dsp_ps=1_300)
    await b.send(200, 0)
    await RisingEdge(dut.pclk)
    assert b.over > 10
    await b.stop()


def test_phy_tx():
    run_cocotb("phy/rtl/phy_tx.f", "p6_phy_tx", "dv.test.phy.test_phy_tx", expect_tests=6)
