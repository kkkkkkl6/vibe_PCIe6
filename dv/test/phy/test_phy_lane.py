"""Lane bench (dv/phy/tb_phy_lane.sv): PRBS -> TX RTL -> driver and channel models -> ideal receiver.

  Models    volts sent and volts received against refmodel.phy, sample by sample, for several rates, channels, CTLE
            settings, presets and level mismatches
  Clean     no errors at 2.5, 32 and 64 GT/s, PRBS7 / 15 / 31
  Noise     PAM4 and NRZ error rates against the formula of the PH1 curve
  Knobs     noise, each kind of jitter, skew, crosstalk measured; polarity, Lane reversal, loss, bursts by their effect
"""

from __future__ import annotations

import math
import os

import cocotb
import numpy as np
import pytest
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, Timer

from dv.common.runner import REPO_ROOT, run_cocotb
from refmodel.phy import analysis, channel, levels, link, tx

RATE = {"2.5": (0, 16_000, 12_800), "32": (4, 2_000, 1_000), "64": (5, 1_000, 1_000)}
UNIT = tx.SWING_V / 3
DUMP = "phy_lane_dump.txt"
Z = 3.9
CLEAN = 0.002 * UNIT            # rest of the TX edge in the middle of the UI on the clean wire (test_phy_link.py)


class Bench:
    def __init__(self, dut):
        self.dut = dut
        self.clocks = []

    def set(self, **kw) -> None:
        for k, v in kw.items():
            getattr(self.dut, k + "_i").value = v

    def coeffs(self, c: tx.Coeffs) -> None:
        self.set(cm2=c.cm2, cm1=-c.cm1, c0=c.c0, cp1=-c.cp1)

    async def start(self, rate: str, order: int = 31, table: int | None = None, coeffs: tx.Coeffs = tx.Q[0], **kw):
        """Defaults: clean wire without CTLE, sampling in the middle of the UI (the edge is centered at 1 UI)."""
        d = self.dut
        code, pclk, dsp = RATE[rate]
        self.ppm = kw.get("ppm", 0.0)
        for c in self.clocks:
            c.stop()
        await Timer(50, unit="ns")
        d.rst_n.value = 0
        d.lane_rst_n.value = 0
        real = dict(rlm=1.0, noise=0.0, rj=0.0, dj=0.0, sj_amp=0.0, sj_freq=0.0, skew1=0.0, xt=0.0, ppm=0.0, phase=1.5, unit=UNIT)
        ints = dict(rate=code, order=order, tx_elec_idle=0, invert=0, loss=0, burst=0, swap=0, clear=0, dump=0,
                    seed=cocotb.RANDOM_SEED & 0x7FFFFFFF,
                    table=channel.table_index(rate, "none", None) if table is None else table)
        self.set(**{**real, **ints, **kw})
        self.coeffs(coeffs)
        self.clocks = [Clock(d.pclk, pclk, unit="ps"), Clock(d.dsp_clk, dsp, unit="ps")]
        for c in self.clocks:
            c.start()
        await Timer(5 * pclk, unit="ps")
        await FallingEdge(d.pclk)
        d.rst_n.value = 1
        d.lane_rst_n.value = 1
        await ClockCycles(d.pclk, 7)
        await FallingEdge(d.pclk)
        d.lane_rst_n.value = 3                       # Lane 1 starts its pattern later
        await self.blocks(60)

    async def blocks(self, n: int) -> None:
        await ClockCycles(self.dut.dsp_clk, n)
        await FallingEdge(self.dut.dsp_clk)

    async def clear(self) -> None:
        self.dut.clear_i.value = 1
        await self.blocks(1)
        self.dut.clear_i.value = 0

    def errors(self, lane: int = 0) -> tuple[int, int]:
        return int(self.dut.errors_o[lane].value), int(self.dut.symbols_o[lane].value)

    def locked(self) -> int:
        return int(self.dut.locked_o.value)

    async def dump(self, n: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """n blocks with their history: (volts sent, by symbol number), (receive times), (volts received)."""
        d = self.dut
        with open(DUMP, encoding="ascii") as f:
            f.seek(0, 2)
            await FallingEdge(d.dsp_clk)
            d.dump_i.value = 1
            await self.blocks(n)
            d.dump_i.value = 0
            await self.blocks(2)
            d.flush_i.value = not int(d.flush_i.value)
            await Timer(1, unit="ns")
            rows = [r.split() for r in f.read().splitlines()]
        sent = [r for r in rows if r[0] == "T"]
        got = [r for r in rows if r[0] == "R"]
        first = self.first = int(sent[0][1])
        assert [int(r[1]) for r in sent] == [first + 32 * i for i in range(len(sent))] and len(sent) >= n
        volts = np.array([[float(x) for x in r[2:]] for r in sent]).ravel()
        t = np.array([float(r[1]) for r in got])[:, None] + np.arange(32) * (1 + self.ppm * 1e-6)
        v = np.array([[float(x) for x in r[2:]] for r in got])
        # the receiver is behind the transmitter: use what has its whole history (66 UI) in the dump
        ok = t[:, 0] > first + 70
        assert ok.sum() >= n - 8
        return volts, t[ok].ravel() - first, v[ok].ravel()


def wire(volts: np.ndarray, rate: str, name: str, setting: int | None) -> link.Wire:
    w = link.Wire(np.zeros(len(volts), dtype=int), tx.Q[0],
                  channel.step_response(rate, channel.CHANNELS[name], setting), link.Impairments())
    w.a = np.concatenate((np.zeros(link.LEAD), volts))
    w.delta = np.concatenate(([0.0], np.diff(w.a)))
    return w


def prbs_volts(volts: np.ndarray, rate: str, c: tx.Coeffs, rlm: float) -> np.ndarray:
    """The volts the Python transmitter gives for the same pattern; the place in PRBS7 is found by trying all."""
    pam4 = rate == "64"
    per = 2 if pam4 else 1
    bits = levels.prbs(7, 127 * 2 + per * (len(volts) + 8), seed=127)
    for i in range(127):
        s = levels.VALUE[levels.bits_to_levels(bits[i:i + per * (len(volts) + 8)], pam4)]
        ref = tx.driver(tx.ffe(s, c), rlm)[4:4 + len(volts)]
        if np.allclose(ref, volts, atol=1e-9):
            return ref
    raise AssertionError("the volts sent are not a PRBS7 pattern with these coefficients")


@cocotb.test()
async def models_match_python(dut):
    b = Bench(dut)
    rng = np.random.default_rng(cocotb.RANDOM_SEED)
    cases = [("64", "long", 13, tx.Q[1], 1.0), ("64", "medium", 7, tx.Q[9], 0.95), ("64", "short", 0, tx.Q[6], 0.9),
             ("32", "long", 10, tx.P[7], 1.0), ("2.5", "long", 0, tx.DEEMPH_2G5, 1.0), ("64", "none", None, tx.Q[8], 1.0)]
    for rate, name, setting, c, rlm in cases:
        phase = float(rng.uniform(0, 4))
        await b.start(rate, order=7, table=channel.table_index(rate, name, setting), coeffs=c, rlm=rlm, phase=phase)
        volts, t, v = await b.dump(80)
        prbs_volts(volts, rate, c, rlm)
        ref = wire(volts, rate, name, setting).sample(t)
        err = float(np.max(np.abs(ref - v)))
        dut._log.info("%s %s CTLE %s: %d samples, largest difference %.2e V", rate, name, setting, len(v), err)
        assert err < 1e-7 and np.ptp(v) > 0.02
    # the table can change during traffic
    b.set(table=channel.table_index("64", "medium", 3))
    volts, t, v = await b.dump(40)
    assert np.max(np.abs(wire(volts, "64", "medium", 3).sample(t) - v)) < 1e-7


@cocotb.test()
async def clean_no_errors(dut):
    b = Bench(dut)
    for rate, order, c in (("2.5", 7, tx.DEEMPH_2G5), ("32", 31, tx.P[4]), ("64", 15, tx.Q[0]), ("64", 31, tx.Q[0])):
        unit = UNIT * (c.c0 + c.cp1) / 24
        await b.start(rate, order, coeffs=c, unit=unit)
        assert b.locked() == 3
        await b.clear()
        await b.blocks(4000)
        for lane in (0, 1):
            err, n = b.errors(lane)
            assert (err, n >= 127_000, int(dut.lost_o[lane].value)) == (0, True, 0), (rate, order, lane, err, n)
        assert int(dut.flow_errors_o.value) == 0


@cocotb.test()
async def noise_follows_theory(dut):
    b = Bench(dut)
    points = [("64", 1e-1, 6_000), ("64", 1e-2, 12_000), ("64", 1e-3, 30_000), ("64", 1e-4, 60_000),
              ("32", 1e-2, 12_000), ("32", 1e-3, 30_000)]
    for rate, want, blocks in points:
        pam4 = rate == "64"
        gap = UNIT if pam4 else 3 * UNIT
        lo, hi = 0.1, 10.0
        for _ in range(60):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if analysis.ser_awgn(mid, 1, pam4) > want else (lo, mid)
        await b.start(rate)
        assert b.locked() == 3
        b.set(noise=gap / lo)                        # after the lock
        await b.blocks(10)
        await b.clear()
        await b.blocks(blocks)
        (e0, n0), (e1, n1) = b.errors(0), b.errors(1)
        low, high = analysis.binomial_band(want, n0 + n1, Z)
        rate_seen = (e0 + e1) / (n0 + n1)
        bits = sum(int(dut.bit_errors_o[k].value) for k in (0, 1))
        dut._log.info("%s GT/s: theory %.1e, counted %.3e (%d errors), band %.2e .. %.2e", rate, want, rate_seen,
                      e0 + e1, low, high)
        assert low <= rate_seen <= high
        if pam4:       # one level up or down: 0-1 and 2-3 change one bit, 1-2 two bits (no Gray coding in the PHY)
            assert bits / (e0 + e1) == pytest.approx(4 / 3, rel=0.05 if want > 5e-4 else 0.1)
        else:
            assert bits == e0 + e1


@cocotb.test()
async def noise_and_jitter_knobs(dut):
    b = Bench(dut)
    await b.start("64", noise=0.02)
    volts, t, v = await b.dump(1500)
    e = v - wire(volts, "64", "none", None).sample(t)
    n = len(e)
    assert abs(e.mean()) < 4 * 0.02 / math.sqrt(n) and e.std() == pytest.approx(0.02, rel=4 / math.sqrt(2 * n))
    assert np.mean(np.abs(e) > 0.06) == pytest.approx(2 * analysis.q_func(3), rel=0.4)      # tails
    assert abs(np.corrcoef(e[1:], e[:-1])[0, 1]) < 4 / math.sqrt(n)

    st = channel.step_response("64", channel.CHANNELS["none"], None)
    slope = (st[channel.OSR + 1] - st[channel.OSR - 1]) / 2 * channel.OSR

    async def edge_times(**knob) -> tuple[np.ndarray, np.ndarray]:
        """Sampling in the middle of the edges: voltage error / slope = time error of each edge."""
        await b.start("64", phase=1.0, **knob)
        volts, t, v = await b.dump(1500)
        k = np.round(t - 1.0).astype(int)
        step = volts[k] - volts[k - 1]
        ok = np.abs(step) > 0.1
        err = (wire(volts, "64", "none", None).sample(t) - v)[ok] / (slope * step[ok])
        still = v[~ok] - volts[k][~ok]
        assert np.max(np.abs(still)) < 0.002          # no level change: no effect of jitter
        return k[ok], err

    _, j = await edge_times(rj=0.02)
    assert j.std() == pytest.approx(0.02, rel=0.04) and abs(j.mean()) < 0.001
    _, j = await edge_times(dj=0.06)
    assert np.allclose(np.abs(j), 0.03, atol=0.001) and abs(np.mean(j > 0) - 0.5) < 0.02
    k, j = await edge_times(sj_amp=0.05, sj_freq=1 / 320)
    a = np.column_stack((np.sin(2 * np.pi * k / 320), np.cos(2 * np.pi * k / 320)))
    fit, rest, *_ = np.linalg.lstsq(a, j, rcond=None)
    assert np.hypot(*fit) == pytest.approx(0.025, rel=0.02) and math.sqrt(rest[0] / len(j)) < 0.001


@cocotb.test()
async def slow_jitter_moves_everything(dut):
    """6 UI of slow jitter (the size of the Sj mask at 400 kHz): the same as Python, also far from its zero."""
    b = Bench(dut)
    await b.start("64", table=channel.table_index("64", "medium", 7), sj_amp=12.0, sj_freq=1 / 8000)
    seen = 0.0
    for _ in range(4):
        volts, t, v = await b.dump(20)
        w = wire(volts, "64", "medium", 7)
        k = np.arange(-link.LEAD, len(volts)) + b.first     # symbol numbers of the transmitter
        w.slow = 6.0 * np.sin(2 * np.pi * k / 8000)
        w.jit = w.slow
        assert np.max(np.abs(w.sample(t) - v)) < 1e-6
        seen = max(seen, float(np.max(np.abs(w.slow))))
        await b.blocks(40)
    assert seen > 5.5


@cocotb.test()
async def lane_knobs(dut):
    b = Bench(dut)
    await b.start("64")
    assert b.locked() == 3

    async def settle(blocks: int = 60) -> None:
        await b.blocks(blocks)
        await b.clear()
        await b.blocks(500)

    # a burst: exactly the 32 symbols of one block, on one Lane
    for lane in (0, 1):
        await b.clear()
        await FallingEdge(dut.dsp_clk)
        dut.burst_i.value = 1 << lane
        await FallingEdge(dut.dsp_clk)
        dut.burst_i.value = 0
        await b.blocks(50)
        assert (b.errors(lane)[0], b.errors(1 - lane)[0], b.locked()) == (32, 0, 3)
    # polarity: every symbol wrong, on that Lane only; back to normal afterwards
    b.set(invert=2)
    await b.blocks(60)
    assert b.locked() == 1 and int(dut.lost_o[1].value) == 1
    b.set(invert=0)
    await settle()
    assert b.locked() == 3 and b.errors(1)[0] == 0
    # loss of signal
    b.set(loss=1)
    await b.blocks(60)
    assert b.locked() == 2
    b.set(loss=0)
    await settle()
    assert b.locked() == 3
    # Lane reversal: receiver 0 follows Lane 1
    b.set(swap=1)
    await settle()
    assert b.locked() == 3 and b.errors(0)[0] == b.errors(1)[0] == 0
    b.set(loss=2)
    await b.blocks(60)
    assert b.locked() == 2                                  # Lane 1 off: receiver 0 is without a signal
    b.set(loss=0, swap=0)
    # skew of Lane 1: whole UIs move the pattern, half a UI samples in the edges
    b.set(skew1=5.0)
    await settle()
    assert b.locked() == 3 and b.errors(1)[0] == 0
    b.set(skew1=5.5)
    await b.blocks(100)
    assert b.locked() == 1
    b.set(skew1=0.0)
    await settle()
    assert b.locked() == 3
    # Electrical Idle: 0 V on the wire
    b.set(tx_elec_idle=0xF)
    await b.blocks(20)
    volts, _, v = await b.dump(20)
    assert not volts.any() and np.max(np.abs(v)) < 1e-12


@cocotb.test()
async def frequency_offset(dut):
    """Receiver 300 ppm slow: its sample times move by 32 * 1.0003 UI per block, and after 1 UI the pattern slips."""
    b = Bench(dut)
    await b.start("64", ppm=300.0)
    volts, t, v = await b.dump(20)
    assert np.allclose(np.diff(t[::32]), 32 * (1 + 300e-6), rtol=0, atol=1e-8)
    assert np.max(np.abs(wire(volts, "64", "none", None).sample(t) - v)) < 1e-7
    lost = 0
    for _ in range(6):                              # 1 UI per 104 blocks: the sampling point crosses the edges
        await b.blocks(52)
        lost = max(lost, int(dut.lost_o[0].value))
    assert lost >= 2


@cocotb.test()
async def crosstalk(dut):
    """Lane 0 receives xt times the clean signal of Lane 1. Lane 1 off: nothing is added."""
    b = Bench(dut)
    await b.start("64", xt=0.1)
    volts, t, v = await b.dump(600)
    e = v - wire(volts, "64", "none", None).sample(t)
    lv = np.round(e / (0.1 * UNIT))
    assert set(lv.astype(int)) == {-3, -1, 1, 3} and np.max(np.abs(e - lv * 0.1 * UNIT)) < 0.1 * CLEAN
    assert abs(np.corrcoef(e, v)[0, 1]) < 0.15              # another part of the pattern, not Lane 0 itself
    b.set(loss=2)
    await b.blocks(20)
    volts, t, v = await b.dump(20)
    assert np.max(np.abs(v - wire(volts, "64", "none", None).sample(t))) < 1e-7


CASES = ("models_match_python", "clean_no_errors", "noise_follows_theory", "noise_and_jitter_knobs",
         "slow_jitter_moves_everything", "lane_knobs", "frequency_offset", "crosstalk")


@pytest.mark.parametrize("case", CASES)
def test_phy_lane(case):
    table = REPO_ROOT / "build" / "phy" / f"step_tables.{case}.{os.getpid()}.hex"
    table.parent.mkdir(parents=True, exist_ok=True)
    channel.write_tables(table)
    try:
        run_cocotb("dv/phy/tb_phy_lane.f", "tb_phy_lane", "dv.test.phy.test_phy_lane", testcase=case, expect_tests=1,
                   build_args=["-O3", "--x-assign", "fast"],
                   plusargs=[f"+phy_tables={table}", f"+phy_dump={DUMP}"])
    finally:
        table.unlink()
