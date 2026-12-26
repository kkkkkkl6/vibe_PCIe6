"""The adaptation blocks against Python, every output of every clock.

  p6_phy_adapt    random errors, decisions and sample signs; run, freeze, step size and load at any time; tap limits.
                  The reference is written here from phy_model.md §4, symbol by symbol
  p6_phy_agc      against refmodel.phy.rx.Agc with signals that need gain steps up and down; hold and load
  p6_phy_eye_mon  against refmodel.phy.rx.eye_monitor: lengths, modes, restart during a measurement; the sums at their
                  largest values (the longest measurement, every error beyond the limit of +/-127)
"""

from __future__ import annotations

import cocotb
import numpy as np
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge

from dv.common.runner import run_cocotb
from dv.test.phy.test_phy_rx_blocks import pack, reset, unpack
from refmodel.phy import levels, rx

ONE = 1 << 14


@cocotb.test()
async def adapt_random(dut):
    rng = np.random.default_rng(cocotb.RANDOM_SEED)
    Clock(dut.clk, 1000, unit="ps").start()
    for name in ("run_ffe_i", "run_dfe_i", "mu_i", "load_i", "load_taps_i", "load_d1_i", "code_neg_i", "level_i", "e_i"):
        getattr(dut, name).value = 0
    await reset(dut)
    n_clk = 8000
    neg = rng.random((n_clk + 4, 32)) < 0.5                       # sample signs, block by block
    acc, dacc = [0, 0, 0, 64 * ONE] + [0] * 8, 0
    late = None                                                   # result of the block before, with its settings
    s_last = -1                                                   # reset value: level number 0 or 1
    ffe = dfe = mu = 0
    push, at_limit, at_d1, loads = 0.0, 0, 0, 0
    for c in range(n_clk):
        if rng.random() < 0.03:
            ffe, dfe, mu = int(rng.random() < 0.8), int(rng.random() < 0.8), int(rng.integers(0, 15))
            push = float(rng.choice((0, 0, 0.5, 1)))              # errors that push one tap and d1 one way
            which, sign = int(rng.integers(0, 12)), int(rng.choice((-1, 1)))
        # the sample signs of block c came 3 clocks before its decisions
        x = np.concatenate((neg[c - 1][-11:] if c else np.zeros(11, bool), neg[c]))
        if c < 3:                                                 # these blocks were not given to the RTL
            x[:] = False
        elif c == 3:
            x[:11] = False
        s = levels.VALUE[rng.integers(0, 4, 32)]
        e = rng.integers(-600, 600, 32) * (rng.random(32) < 0.9)
        if push and rng.random() < push:
            r = np.where(x[11 - which:43 - which], -1, 1)
            e = np.abs(e) * r * sign
        load = rng.random() < 0.004
        lt, ld = rng.integers(-128, 128, 12), int(rng.integers(-32, 32))
        dut.run_ffe_i.value, dut.run_dfe_i.value, dut.mu_i.value, dut.load_i.value = ffe, dfe, mu, int(load)
        dut.load_taps_i.value, dut.load_d1_i.value = pack(lt, 8), ld & 0x3F
        dut.level_i.value, dut.e_i.value = pack((s + 3) // 2, 2), pack(e, 11)
        dut.code_neg_i.value = pack(neg[c + 3], 1)
        # reference: sums symbol by symbol
        gt, gd = [0] * 12, 0
        prev = s_last
        for n in range(32):
            sg = int(np.sign(e[n]))
            if sg:
                for k in range(12):
                    gt[k] += -sg if x[11 + n - k] else sg
                gd += sg if prev > 0 else -sg
            prev = int(s[n])
        s_last = prev
        if late is not None:
            pt, pd, pf, pdf, pm = late
            if pf:
                acc = [max(-128 * ONE, min(128 * ONE - 1, a - g * 2 ** (14 - pm))) for a, g in zip(acc, pt)]
            if pdf:
                dacc = max(-17 * ONE, min(18 * ONE - 1, dacc + pd * 2 ** (14 - pm)))
        if load:
            acc, dacc = [int(t) * ONE for t in lt], max(-17, min(17, ld)) * ONE
            loads += 1
        late = (gt, gd, ffe, dfe, mu)
        await FallingEdge(dut.clk)
        assert unpack(int(dut.taps_o.value), 8, n=12).tolist() == [a // ONE for a in acc], c
        assert dut.d1_o.value.to_signed() == dacc // ONE, c
        at_limit += any(a in (-128 * ONE, 128 * ONE - 1) for a in acc)
        at_d1 += dacc in (-17 * ONE, 18 * ONE - 1)
    dut._log.info("limits: taps %d clocks, d1 %d clocks; %d loads", at_limit, at_d1, loads)
    assert at_limit > 100 and at_d1 > 100 and loads > 10


@cocotb.test()
async def agc_random(dut):
    rng = np.random.default_rng(cocotb.RANDOM_SEED)
    Clock(dut.clk, 1000, unit="ps").start()
    for name in ("run_i", "load_i", "load_vga_i", "codes_i"):
        getattr(dut, name).value = 0
    dut.hi_i.value, dut.lo_i.value = rx.AGC_HI, rx.AGC_LO
    await reset(dut)
    dut.run_i.value = 1
    ref = rx.Agc()
    before = np.ones(32, dtype=int)                               # the sums have one pipeline stage
    volts, codes_seen, settled = 0.05, set(), 0
    for c in range(40000):
        if c % 8000 == 0:
            volts = [0.05, 0.0002, 0.02, 1.0, 0.004][c // 8000]   # up, to the end 63, down, to the end 0, up
        x = rx.adc(rng.normal(0, volts, 32) * rx.vga_gain(ref.vga))
        dut.codes_i.value = pack((x - 1) // 2, 6)
        ref.step(before)
        before = x
        await FallingEdge(dut.clk)
        assert int(dut.vga_o.value) == ref.vga and bool(int(dut.settled_o.value)) == ref.settled, c
        codes_seen.add(ref.vga)
        settled += ref.settled
    assert {0, 63} <= codes_seen and settled > 5000
    # hold: no steps, whatever the signal; load sets the code
    dut.run_i.value = 0
    dut.load_i.value, dut.load_vga_i.value = 1, 33
    await FallingEdge(dut.clk)
    dut.load_i.value = 0
    dut.codes_i.value = pack([31] * 32, 6)
    for _ in range(500):
        await FallingEdge(dut.clk)
        assert int(dut.vga_o.value) == 33 and int(dut.settled_o.value) == 0
    dut.run_i.value = 1
    for _ in range(3 * rx.AGC_WINDOW):
        await FallingEdge(dut.clk)
    assert int(dut.vga_o.value) == 32 and int(dut.level_o.value) == 63 * 32 * rx.AGC_WINDOW


@cocotb.test()
async def eye_random(dut):
    rng = np.random.default_rng(cocotb.RANDOM_SEED)
    Clock(dut.clk, 1000, unit="ps").start()
    for name in ("start_i", "len_i", "pam4_i", "off_i", "level_i", "z_i", "e_i"):
        getattr(dut, name).value = 0
    await reset(dut)

    async def block(sigma: float, pam4: bool) -> tuple[np.ndarray, np.ndarray]:
        s = rng.choice((-3, -1, 1, 3) if pam4 else (-3, 3), 32)
        z = np.clip(np.round(32 * s + rng.normal(0, sigma, 32)), -563, 562).astype(int)
        d = np.array([rx.slicer(int(v), pam4) for v in z])
        dut.level_i.value, dut.z_i.value, dut.e_i.value = pack((d + 3) // 2, 2), pack(z, 11), pack(z - 32 * d, 11)
        await FallingEdge(dut.clk)
        return z, d

    for run in range(60):
        pam4, ln = bool(rng.random() < 0.7), int(rng.integers(0, 8))
        sigma, off = float(rng.choice((2, 6, 12, 60, 300))), int(rng.integers(0, 128))
        dut.pam4_i.value, dut.len_i.value, dut.off_i.value = int(pam4), ln, off
        dut.start_i.value = 1
        await block(500, pam4)                                    # not part of the measurement
        dut.start_i.value = 0
        if run % 5 == 4:                                          # start again in the middle
            for _ in range(int(rng.integers(1, 2 ** ln + 1))):
                await block(500, pam4)
            dut.start_i.value = 1
            await block(500, pam4)
            dut.start_i.value = 0
        data = [await block(sigma, pam4) for _ in range(2 ** ln)]
        assert int(dut.done_o.value) == 0, run
        await block(500, pam4)                                    # the pipeline stage; not part of it either
        for _ in range(3):
            assert int(dut.done_o.value) == 1, run
            want = rx.eye_monitor(np.concatenate([z for z, _ in data]), np.concatenate([d for _, d in data]), pam4, off)
            got = (unpack(int(dut.up_o.value), 10, False, 3).tolist(), unpack(int(dut.down_o.value), 10, False, 3).tolist(),
                   int(dut.mse_o.value), int(dut.near_o.value), dut.sum_o.value.to_signed())
            assert got == (want.up, want.down, want.mse, want.near, want.err), (run, pam4, ln, sigma, off)
            await block(500, pam4)


@cocotb.test()
async def eye_largest(dut):
    Clock(dut.clk, 1000, unit="ps").start()
    for name in ("start_i", "len_i", "pam4_i", "off_i", "level_i", "z_i", "e_i"):
        getattr(dut, name).value = 0
    await reset(dut)
    n = 32 << 15
    for sign in (1, -1):
        level, z = (3, 562) if sign > 0 else (0, -563)
        e = z - 96 * sign
        dut.len_i.value, dut.off_i.value, dut.pam4_i.value = 15, 0, 1
        dut.level_i.value, dut.z_i.value, dut.e_i.value = pack([level] * 32, 2), pack([z] * 32, 11), pack([e] * 32, 11)
        dut.start_i.value = 1
        await FallingEdge(dut.clk)
        dut.start_i.value = 0
        for _ in range((1 << 15) + 1):
            assert int(dut.done_o.value) == 0
            await FallingEdge(dut.clk)
        assert int(dut.done_o.value) == 1
        assert dut.sum_o.value.to_signed() == sign * 127 * n and int(dut.mse_o.value) == 127 * 127 * n
        assert int(dut.near_o.value) == 0
        up, down = (unpack(int(v.value), 10, False, 3).tolist() for v in (dut.up_o, dut.down_o))
        assert (up, down) == (([1023, 1023, z - 64], [1023] * 3) if sign > 0 else ([1023] * 3, [-64 - z, 1023, 1023]))
    # every sample next to a threshold: the largest count
    dut.off_i.value, dut.level_i.value, dut.z_i.value = 127, pack([2] * 32, 2), pack([0] * 32, 11)
    dut.start_i.value = 1
    await FallingEdge(dut.clk)
    dut.start_i.value = 0
    for _ in range((1 << 15) + 1):
        await FallingEdge(dut.clk)
    assert int(dut.done_o.value) == 1 and int(dut.near_o.value) == n


def test_phy_adapt():
    run_cocotb("phy/rtl/phy_rx.f", "p6_phy_adapt", "dv.test.phy.test_phy_adapt", testcase="adapt_random", expect_tests=1)


def test_phy_agc():
    run_cocotb("phy/rtl/phy_rx.f", "p6_phy_agc", "dv.test.phy.test_phy_adapt", testcase="agc_random", expect_tests=1)


def test_phy_eye_mon():
    run_cocotb("phy/rtl/phy_rx.f", "p6_phy_eye_mon", "dv.test.phy.test_phy_adapt", testcase="eye_random", expect_tests=1)


def test_phy_eye_largest():
    run_cocotb("phy/rtl/phy_rx.f", "p6_phy_eye_mon", "dv.test.phy.test_phy_adapt", testcase="eye_largest", expect_tests=1)
