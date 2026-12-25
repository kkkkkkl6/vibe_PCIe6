"""The receiver RTL blocks against refmodel.phy, every output of every clock.

  p6_phy_rx_dsp      random codes, taps, d1 and mode (they change during traffic), large values that reach the limits
  p6_phy_cdr         the four detector settings with random samples; detector, gains and beta change at any time; the
                     limit of the frequency register
  p6_phy_rx_gearbox  random levels at the three rates: the words on RxCLK, reserved bits, RxCLK periods, RxValid
"""

from __future__ import annotations

import random

import cocotb
import numpy as np
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge
from cocotb.utils import get_sim_time

from dv.common.runner import run_cocotb
from refmodel.phy import cdr, levels, rx


def pack(values, width: int) -> int:
    out = 0
    for i, v in enumerate(values):
        out |= (int(v) & ((1 << width) - 1)) << width * i
    return out


def unpack(raw: int, width: int, signed: bool = True, n: int = 32) -> np.ndarray:
    v = np.array([raw >> width * i & ((1 << width) - 1) for i in range(n)], dtype=np.int64)
    return np.where(v >= 1 << (width - 1), v - (1 << width), v) if signed else v


async def reset(dut) -> None:
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1


# --------------------------------------------------------------------------------------------- DSP
@cocotb.test()
async def dsp_random(dut):
    rng = np.random.default_rng(cocotb.RANDOM_SEED)
    Clock(dut.clk, 1000, unit="ps").start()
    dut.codes_i.value = 0
    dut.taps_i.value = 0
    dut.d1_i.value = 0
    dut.pam4_i.value = 0
    ref = rx.RxDsp(pam4=False, taps=np.zeros(12, dtype=np.int64))
    await reset(dut)
    ref_out, compared, sat, d1s = [], 0, 0, set()
    taps, d1, pam4 = np.zeros(12, dtype=np.int64), 0, False
    # The first block after reset goes through y_q = 0 with prev = level 1, as in RxDsp.
    for clk in range(6000):
        if rng.random() < 0.1:
            kind = rng.integers(3)
            taps = (rng.integers(-128, 128, 12) if kind == 0 else rng.choice((-128, 127), 12) if kind == 1
                    else rng.integers(-15, 16, 12) + 60 * (np.arange(12) == 3))
            d1 = int(rng.integers(-17, 18)) if rng.random() < 0.7 else int(rng.choice((-17, 17)))
            pam4 = bool(rng.random() < 0.7)
        amp = 32 if rng.random() < 0.7 else 6
        codes = rng.integers(-amp, amp, 32) if rng.random() < 0.95 else np.full(32, rng.choice((-32, 31)))
        dut.codes_i.value = pack(codes, 6)
        dut.taps_i.value = pack(taps, 8)
        dut.d1_i.value = d1 & 0x3F
        dut.pam4_i.value = int(pam4)
        ref.load(taps, d1)
        ref.pam4 = pam4
        if clk == 0:
            # the empty blocks of the reset are sliced first (NRZ, z = 0): level 3 is the decision before this block
            ref.sp = 3
        ref_out.append(ref.step(2 * codes + 1))
        await FallingEdge(dut.clk)
        if clk >= 2:
            want = ref_out[clk - 2]
            assert np.array_equal(levels.VALUE[unpack(int(dut.level_o.value), 2, False)], want["s"]), clk
            assert np.array_equal(unpack(int(dut.z_o.value), 11), want["z"]), clk
            assert np.array_equal(unpack(int(dut.e_o.value), 11), want["e"]), clk
            assert np.array_equal(unpack(int(dut.x_o.value), 7), want["x"]), clk
            compared += 1
            sat += int(np.sum(np.abs(want["z"]) > 480))
            d1s.add(d1)
    dut._log.info("%d blocks compared, %d samples at the limit", compared, sat)
    assert compared == 5998 and sat > 1000 and {-17, 17} <= d1s


def test_phy_rx_dsp():
    run_cocotb("phy/rtl/phy_rx.f", "p6_phy_rx_dsp", "dv.test.phy.test_phy_rx_blocks", testcase="dsp_random",
               expect_tests=1)


# --------------------------------------------------------------------------------------------- CDR
@cocotb.test()
async def cdr_random(dut):
    rng = np.random.default_rng(cocotb.RANDOM_SEED)
    Clock(dut.clk, 1000, unit="ps").start()
    for name in ("det_i", "beta_i", "kp_i", "ki_i", "code_neg_i", "edge_neg_i", "level_i", "x_i", "e_i", "load_i", "load_integ_i"):
        getattr(dut, name).value = 0
    await reset(dut)
    loop = cdr.LoopFilter(0, 0, latency=2)                  # partial sums, result, phase
    # Bang-bang results of the last three clocks: they wait for the decisions of the same block.
    waiting, raw_last = [0, 0, 0], 1
    last = dict(x=1, s=1, e=1)
    det, beta, kp, ki, bias = 0, 0, 0, 0, 0.0
    seen, limit = set(), 0
    for clk in range(20000):
        if rng.random() < 0.05:
            det, beta = int(rng.integers(4)), int(rng.integers(-16, 16))
            kp = int(rng.integers(0, {1: 16, 2: 7, 3: 15}.get(det, 16)))      # below half a turn per clock
            ki = int(rng.integers(0, 16))
            bias = float(rng.choice((0, 0, 0.3, 1.0))) * float(rng.choice((-1, 1)))    # push the loop one way
        s = levels.VALUE[rng.integers(0, 4, 32)]
        x = 2 * rng.integers(-32, 32, 32) + 1
        s1 = np.concatenate(([last["s"]], s[:-1]))
        if rng.random() < abs(bias):                        # samples that follow the symbol before (or after)
            x = np.where((s1 if bias > 0 else np.append(s[1:], 1)) > 0, 1, -1) * np.abs(x)
        e = rng.integers(-700, 700, 32) * (rng.random(32) < 0.8)
        code, edge = rng.choice((-1, 1), 32), rng.choice((-1, 1), 32)
        dut.det_i.value, dut.beta_i.value, dut.kp_i.value, dut.ki_i.value = det, beta & 0x1F, kp, ki
        dut.code_neg_i.value, dut.edge_neg_i.value = pack(code < 0, 1), pack(edge < 0, 1)
        dut.level_i.value = pack((s + 3) // 2, 2)
        dut.x_i.value, dut.e_i.value = pack(x, 7), pack(e, 11)
        waiting.append(cdr.pd_bang_bang(code, raw_last, edge))
        raw_last = int(code[-1])
        bb = waiting.pop(0)
        pd = {0: 0, 1: bb, 2: cdr.pd_mueller_muller(x, s, last["x"], last["s"], beta),
              3: cdr.pd_sign_sign(e, s, last["e"], last["s"])}[det]
        last = dict(x=int(x[-1]), s=int(s[-1]), e=int(e[-1]))
        loop.kp, loop.ki = kp, ki
        load = rng.random() < 0.002
        value = int(rng.integers(-cdr.INT_MAX - 1, cdr.INT_MAX + 1))
        dut.load_i.value, dut.load_integ_i.value = int(load), value & 0x7FFFFFF
        loop.step(pd)
        if load:                                            # the phase still takes the step of this clock
            loop.integ = value
        await FallingEdge(dut.clk)
        assert int(dut.phase_code_o.value) == loop.code, (clk, det, kp, ki)
        assert dut.integ_o.value.to_signed() == loop.integ, (clk, det)
        seen.add(det)
        limit += loop.integ in (cdr.INT_MAX, -cdr.INT_MAX - 1)
    dut._log.info("frequency register at its limit in %d clocks", limit)
    assert seen == {0, 1, 2, 3} and limit > 50


def test_phy_cdr():
    run_cocotb("phy/rtl/phy_rx.f", "p6_phy_cdr", "dv.test.phy.test_phy_rx_blocks", testcase="cdr_random",
               build_args=["--assert"], defines={"P6_CHECKS": 1}, expect_tests=1)


# ----------------------------------------------------------------------------------------- gearbox
@cocotb.test()
async def gearbox_random(dut):
    rng = random.Random(cocotb.RANDOM_SEED)
    Clock(dut.clk, 1000, unit="ps").start()
    for rate, per_symbol, word_bits, periods in ((0, 1, 80, {2000, 3000}), (4, 1, 64, {2000}), (5, 2, 64, {1000})):
        dut.rst_n.value = 0
        dut.rate_i.value = rate
        dut.level_i.value = 0
        dut.stable_i.value = 0
        await reset(dut)
        bits: list[int] = []
        words: list[tuple[int, int, float]] = []

        async def collect():
            while True:
                await RisingEdge(dut.rx_clk_o)
                # what a flop on RxCLK takes at this edge: the value before it
                words.append((int(dut.rx_data_o.value), int(dut.rx_valid_o.value), get_sim_time("ps")))

        task = cocotb.start_soon(collect())
        stable_at = rng.randint(200, 300)
        for clk in range(3000):
            lv = [rng.randrange(4) if rate == 5 else 3 * rng.randrange(2) for _ in range(32)]
            for v in lv:
                bits += [v & 1, v >> 1] if per_symbol == 2 else [v >> 1]
            dut.level_i.value = pack(lv, 2)
            dut.stable_i.value = int(clk >= stable_at)
            await FallingEdge(dut.clk)
        task.cancel()
        flat: list[int] = []
        for data, _, _ in words:
            if rate == 0:
                flat += [data >> i & 1 for i in range(80)]
            else:
                assert all((data >> 10 * k + 8) & 3 == 0 for k in range(8))
                flat += [data >> 10 * k + i & 1 for k in range(8) for i in range(8)]
        # empty words at the start (reset values), then every bit in order
        lead = next(i for i in range(6) if flat[i * word_bits:(i + 4) * word_bits] == bits[:4 * word_bits])
        flat = flat[lead * word_bits:]
        assert flat == bits[:len(flat)] and len(bits) - len(flat) <= 5 * word_bits
        steps = {round(b[2] - a[2]) for a, b in zip(words[1:], words[2:])}
        assert steps == periods, (rate, steps)
        mean = (words[-1][2] - words[1][2]) / (len(words) - 2)
        assert abs(mean - 1000 * word_bits / 32 / per_symbol) < 2
        # RxCLK also runs before RxValid; RxValid rises once
        valid = [w[1] for w in words]
        assert valid == sorted(valid) and 30 < valid.count(0) < len(valid) - 100
        dut._log.info("rate %d: %d words, RxCLK periods %s ps", rate, len(words), sorted(steps))


def test_phy_rx_gearbox():
    run_cocotb("phy/rtl/phy_rx.f", "p6_phy_rx_gearbox", "dv.test.phy.test_phy_rx_blocks", testcase="gearbox_random",
               expect_tests=1)
