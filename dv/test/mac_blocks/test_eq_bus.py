"""Block test of p6_eq_bus: equalization jobs -> groups of message bus writes, and what the PHY writes back
(phy_arch.md §6). The PHY end of the bus is the model of test_msgbus.py.

  eq_bus_jobs   random jobs and data: right registers and values, one committed group per job, CFG first; TX is part of
                CFG; a job asked for again while it runs is done again with the new data; pend_o until the write_ack
  eq_bus_again  the same job asked for twice, 1 to 6 clocks apart: the PHY ends with the data of the second request
  eq_bus_hold   nothing starts while hold_i = 1
  eq_bus_phy    registers written by the PHY come out on the right port with the right value"""

from __future__ import annotations

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge

from dv.common.runner import run_cocotb
from dv.test.mac_blocks.test_msgbus import PhyEnd

CFG, TX, FS, RX, GET = range(5)


async def _start(dut):
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    for s in ("hold_i", "p2m_i", "go_i", "lo_i", "coef_i", "pam4r_i", "fs_i", "lf_i", "rx3_i", "idx_i"):
        getattr(dut, s).value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    await FallingEdge(dut.clk)


class Data:
    def __init__(self, dut, rng):
        r = rng.randrange
        self.cm2, self.cm1, self.c0, self.cp1 = r(8), r(64), r(64), r(64)
        self.lo, self.p4, self.fs, self.lf, self.rx3, self.idx = r(4) == 0, r(2), r(64), r(64), r(8), r(64)
        dut.coef_i.value = self.cm2 << 18 | self.cm1 << 12 | self.c0 << 6 | self.cp1
        dut.lo_i.value, dut.pam4r_i.value, dut.fs_i.value, dut.lf_i.value = int(self.lo), self.p4, self.fs, self.lf
        dut.rx3_i.value, dut.idx_i.value = self.rx3, self.idx

    def group(self, job: int) -> list[tuple[int, int]]:
        ctl1 = (0x004, self.p4 << 2)
        if job in (CFG, TX):
            v = (1, 0, 0, 0) if self.lo else (self.cm1, self.c0, self.cp1, self.cm2)
            g = list(zip((0x402, 0x403, 0x404, 0x409), v))
            return g + [(0x004, 0) if self.lo else ctl1] if job == CFG else g
        return {FS: [(0x406, self.fs), (0x407, self.lf), ctl1], RX: [(0x006, self.rx3)],
                GET: [(0x405, 0x80 | self.idx)]}[job]


async def _drain(dut, phy, limit=600) -> None:
    for _ in range(limit):
        phy.step()
        await FallingEdge(dut.clk)
        if not int(dut.pend_o.value) and not int(dut.busy_o.value):
            return
    raise AssertionError(f"jobs not finished: pend {int(dut.pend_o.value):05b}")


@cocotb.test()
async def eq_bus_jobs(dut):
    rng = random.Random(cocotb.RANDOM_SEED)
    await _start(dut)
    phy = PhyEnd(dut, rng)
    again = 0
    for _ in range(400):
        d = Data(dut, rng)
        go = rng.randrange(1, 32)
        phy.groups.clear()
        dut.go_i.value = go
        phy.step()
        await FallingEdge(dut.clk)
        dut.go_i.value = 0
        assert int(dut.pend_o.value) == go
        want = [d.group(j) for j in range(5) if go >> j & 1 and not (j == TX and go & 1)]
        if rng.random() < 0.3:
            # ask for the first job again after its writes are on the bus, with new data for the whole block
            for _ in range(40):
                phy.step()
                await FallingEdge(dut.clk)
                if phy.groups:
                    break
            job = next(j for j in range(5) if go >> j & 1)
            assert int(dut.pend_o.value) >> job & 1, "pend_o fell before the write_ack"
            d = Data(dut, rng)
            dut.go_i.value = 1 << job
            phy.step()
            await FallingEdge(dut.clk)
            dut.go_i.value = 0
            left = [j for j in range(5) if go >> j & 1 and j != job and not (j == TX and go & 1)]
            want = [want[0]] + [d.group(j) for j in sorted({job, *left})]
            again += 1
        await _drain(dut, phy)
        assert phy.groups == want, f"go {go:05b}: {phy.groups}, expected {want}"
        assert not int(dut.err_o.value)
    assert again > 50


@cocotb.test()
async def eq_bus_again(dut):
    rng = random.Random(cocotb.RANDOM_SEED)
    await _start(dut)
    phy = PhyEnd(dut, rng)
    twice = 0
    for k in range(300):
        job, gap = k % 5, rng.randrange(1, 7)
        phy.groups.clear()
        Data(dut, rng)
        dut.go_i.value = 1 << job
        for _ in range(gap):
            phy.step()
            await FallingEdge(dut.clk)
            dut.go_i.value = 0
        d = Data(dut, rng)
        dut.go_i.value = 1 << job
        phy.step()
        await FallingEdge(dut.clk)
        dut.go_i.value = 0
        await _drain(dut, phy)
        assert phy.groups[-1] == d.group(job), f"job {job}, {gap} clocks apart: {phy.groups}, expected {d.group(job)}"
        twice += len(phy.groups) == 2
    assert twice > 100


@cocotb.test()
async def eq_bus_hold(dut):
    rng = random.Random(cocotb.RANDOM_SEED)
    await _start(dut)
    phy = PhyEnd(dut, rng)
    for _ in range(30):
        Data(dut, rng)
        dut.hold_i.value, dut.go_i.value = 1, 0x1F
        phy.groups.clear()
        for _ in range(rng.randrange(10, 40)):
            phy.step()
            await FallingEdge(dut.clk)
            dut.go_i.value = 0
            assert not int(dut.m2p_o.value) and int(dut.pend_o.value) == 0x1F
        dut.hold_i.value = 0
        await _drain(dut, phy)
        assert len(phy.groups) == 4


@cocotb.test()
async def eq_bus_phy(dut):
    rng = random.Random(cocotb.RANDOM_SEED)
    await _start(dut)
    phy = PhyEnd(dut, rng)
    # address -> (name, mask of the value)
    regs = {0x00A: ("fom", 0xFF), 0x400: ("cm1", 63), 0x401: ("c0", 63), 0x402: ("cp1", 63), 0x407: ("cm2", 7),
            0x00C: ("fs32", 63), 0x00D: ("lf32", 63), 0x408: ("fs64", 63), 0x409: ("lf64", 63)}
    for _ in range(400):
        pick = rng.sample(sorted(regs), rng.randrange(1, 6))
        vals = {a: rng.randrange(256) for a in pick}
        want = {regs[a][0]: v & regs[a][1] for a, v in vals.items()}
        phy.write(list(vals.items()) + ([(0x123, 0xFF)] if rng.random() < 0.3 else []))   # an unknown register is ignored
        acked, got = phy.acked, {}
        for _ in range(60):
            phy.step()
            await FallingEdge(dut.clk)
            if int(dut.fom_v_o.value):
                got["fom"] = int(dut.fom_o.value)
            av, a = int(dut.ans_v_o.value), int(dut.ans_o.value)
            for i, (n, sh, m) in enumerate((("cm1", 12, 63), ("c0", 6, 63), ("cp1", 0, 63), ("cm2", 18, 7))):
                if av >> i & 1:
                    got[n] = a >> sh & m
            lv, lim = int(dut.lim_v_o.value), int(dut.lim_o.value)
            for i, n in enumerate(("fs32", "lf32", "fs64", "lf64")):
                if lv >> i & 1:
                    got[n] = lim >> 6 * i & 63
            if phy.acked > acked:
                break
        assert got == want, (vals, got, want)


def test_eq_bus():
    run_cocotb(filelist="dv/test/mac_blocks/eq_bus.f", toplevel="p6_eq_bus",
               test_module="dv.test.mac_blocks.test_eq_bus", expect_tests=4)
