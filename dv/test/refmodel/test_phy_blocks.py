"""PHY reference models (refmodel/phy), block by block, against Chapter 8 values and plain rewrites.

  Levels     Figure 4-24 map; bit order; the EIEOS of refmodel.pam4 gives 32 UI of level 0, then level 3
  Presets    Tables 8-1 and 8-2 typed from the spec: coefficients, and the voltage ratios of Figure 8-6 measured
             on the FFE output; tap order of Figure 8-5; coefficient rules of §4.2.4.1
  RLM        Equation 8-8 with hand-calculated levels
  Channel    Table 8-8 limits; spectrum of the pulse response against the formulas; table length; causality
  CTLE       points read from Figure 8-38
  Receiver   ADC and slicer exhaustively; FFE, DFE and LMS against a symbol-by-symbol rewrite in this file
  CDR        phase detectors against their definitions, and their sign on a known pulse; loop filter
"""

from __future__ import annotations

import os

import numpy as np
import pytest

from refmodel import pam4 as coding
from refmodel.phy import analysis, cdr, channel, levels, link, rx, tx

SEED = int(os.environ.get("SEED", "1"))


# ------------------------------------------------------------------------------------------- levels
def test_levels():
    print("SEED", SEED)
    # Figure 4-24, unscrambled column: 00 01 10 11 -> level 0 1 2 3 -> -3 -1 +1 +3
    assert levels.VALUE.tolist() == [-3, -1, 1, 3] == list(coding.DC_VALUE)
    # 0xE4 = 11 10 01 00: the low pair is sent first
    assert levels.bits_to_levels(levels.bytes_to_bits(b"\xe4"), True).tolist() == [0, 1, 2, 3]
    assert levels.bits_to_levels(levels.bytes_to_bits(b"\x01"), True).tolist() == [1, 0, 0, 0]
    assert levels.bits_to_levels(levels.bytes_to_bits(b"\x05"), False).tolist() == [3, 0, 3, 0, 0, 0, 0, 0]
    eieos = levels.bits_to_levels(levels.bytes_to_bits(coding.eieos()), True)
    assert eieos.tolist() == [0] * 32 + [3] * 32
    bits = np.random.default_rng(SEED).integers(0, 2, 4096)
    for p in (True, False):
        assert np.array_equal(levels.levels_to_bits(levels.bits_to_levels(bits, p), p), bits)
    with pytest.raises(ValueError):
        levels.bits_to_levels(np.zeros(3), True)


@pytest.mark.parametrize("order,tap", [(7, 6), (15, 14), (31, 28)])
def test_prbs(order, tap):
    b = levels.prbs(order, 70000, seed=5).tolist()
    assert all(b[i] == b[i - order] ^ b[i - tap] for i in range(order, len(b)))
    if order < 31:
        period = (1 << order) - 1
        assert sum(b[:period]) == (period + 1) // 2                # one more 1 than 0
        assert b[:period] == b[period:2 * period]
        assert len({tuple(b[i:i + order]) for i in range(period)}) == period
    with pytest.raises(ValueError):
        levels.prbs(order, 10, seed=0)


# ------------------------------------------------------------------------------------------ TX FFE
# Table 8-2: preset -> (preshoot 2, preshoot 1, de-emphasis: dB, tolerance), c-2, c-1, c+1, Va, Vb, Vc1, Vc2 (/Vd)
TABLE_8_2 = {
    0: (((0, .5), (0, .5), (0, .5)), 0, 0, 0, 1, 1, 1, 1),
    1: (((0, .5), (1.6, .5), (0, .5)), 0, -.083, 0, .834, .834, 1, .834),
    2: (((0, .5), (3.5, .5), (0, .5)), 0, -.167, 0, .666, .666, 1, .666),
    3: (((0, .5), (0, .5), (-1.6, .5)), 0, 0, -.083, 1, .834, .834, .834),
    4: (((0, .5), (0, .5), (-3.5, .5)), 0, 0, -.167, 1, .666, .666, .666),
    5: (((-1.3, .5), (4.7, 1), (0, .5)), .042, -.208, 0, .584, .584, 1, .5),
    6: (((-1.6, .5), (3.5, .5), (-3.5, .5)), .042, -.125, -.125, .75, .5, .75, .416),
    7: (((-2.9, .5), (4.7, 1), (0, .5)), .083, -.208, 0, .584, .584, 1, .418),
    8: (((-3.5, .5), (6.0, 1), (0, .5)), .083, -.25, 0, .5, .5, 1, .334),
    9: (((-4.4, 1), (6.9, 1), (-1.6, .5)), .083, -.25, -.042, .5, .416, .916, .25),
}
# Table 8-1: preset -> (preshoot 1, de-emphasis: dB, tolerance)
TABLE_8_1 = {4: ((0, 1), (0, 1)), 1: ((0, 1), (-3.5, 1)), 0: ((0, 1), (-6, 1.5)), 9: ((3.5, 1), (0, 1)),
             8: ((3.5, 1), (-3.5, 1)), 7: ((3.5, 1), (-6, 1.5)), 5: ((1.9, 1), (0, 1)), 6: ((2.5, 1), (0, 1)),
             3: ((0, 1), (-2.5, 1)), 2: ((0, 1), (-4.4, 1.5))}


def measured(c: tx.Coeffs) -> dict:
    """Voltages of Figure 8-6 on the FFE output, as a fraction of full scale."""
    # 10 low, 10 high, 10 low: Va = first high UI, Vb = middle, Vc2 = last but one, Vc1 = last
    code = tx.ffe(np.array([-3] * 10 + [3] * 10 + [-3] * 10), c) / tx.CODE_MAX
    one = tx.ffe(np.array([-3] * 10 + [3] + [-3] * 10), c) / tx.CODE_MAX
    up = 2 * c.cm2 / tx.FS                # a single step down after the last UI also flips the C-2 symbol of Vc1
    return {"a": code[10], "b": code[14], "c1": code[19] + up, "c2": code[18], "d": one[10] + up}


def test_tap_order():
    # Figure 8-5: a lone symbol meets C-2 first, then C-1, C0, C+1
    s = np.zeros(9, dtype=int)
    s[4] = 1
    assert tx.ffe(s, tx.Coeffs(2, -6, 15, -1)).tolist() == [0, 0, 2, -6, 15, -1, 0, 0, 0]


def test_presets_64():
    for q, (db, cm2, cm1, cp1, *volts) in TABLE_8_2.items():
        c = tx.Q[q]
        assert (round(c.cm2 / 24, 3), round(c.cm1 / 24, 3), round(c.cp1 / 24, 3)) == (cm2, cm1, cp1), q
        v = measured(c)
        assert v["d"] == pytest.approx(1.0)
        for name, want in zip(("a", "b", "c1", "c2"), volts):
            assert v[name] == pytest.approx(want, abs=0.0025), (q, name)      # the table rounds the coefficients first
        got = (v["c2"] / v["b"], v["c1"] / v["b"], v["b"] / v["a"])
        for g, (want, tol) in zip(got, db):
            assert abs(20 * np.log10(g) - want) <= tol, (q, 20 * np.log10(g), want)


def test_presets_32():
    for p, (pre, de) in TABLE_8_1.items():
        v = measured(tx.P[p])
        assert tx.P[p].cm2 == 0
        assert abs(20 * np.log10(v["c1"] / v["b"]) - pre[0]) <= pre[1], p
        assert abs(20 * np.log10(v["b"] / v["a"]) - de[0]) <= de[1], p


def test_coefficient_rules():
    assert all(tx.legal(c) for c in (*tx.Q.values(), *tx.P.values(), tx.DEEMPH_2G5))
    for table in (tx.Q, tx.P):                                 # preset 10: boost limit, set by LF
        assert table[10].c0 - abs(table[10].cp1) == tx.LF
    bad = [(0, -7, 17, 0), (4, 0, 20, 0), (0, 0, 23, 0), (0, 0, 15, -9), (-1, 0, 23, 0), (0, 1, 23, 0), (0, 0, 23, 1)]
    assert not any(tx.legal(tx.Coeffs(*c)) for c in bad)


def test_driver_and_rlm():
    # by hand: Vmid = 0, ES1 = 0.12 / 0.4 = 0.3, ES2 = 0.14 / 0.4 = 0.35 -> min(0.9, 1.05, 1.1, 0.95)
    assert tx.rlm(np.array([-.4, -.12, .14, .4])) == pytest.approx(0.9)
    lv = np.array([-72, -24, 24, 72])
    assert tx.driver(lv) == pytest.approx([-.4, -.4 / 3, .4 / 3, .4])      # Figure 4-24 voltages
    for want in (1.0, 0.95, 0.9):
        v = tx.driver(lv, want)
        assert tx.rlm(v) == pytest.approx(want)
        assert np.all(np.diff(tx.driver(np.arange(-72, 73), want)) > 0) and v[3] == pytest.approx(0.4)


# ----------------------------------------------------------------------------------------- channel
def test_loss():
    # Table 8-8, 64 GT/s Non-Root Port: 3.6..4.6 dB at 1 GHz, 27.5..28.5 dB at 16 GHz; 32 dB with the RX package
    assert 3.6 <= channel.CAL.db(1e9) <= 4.6 and 27.5 <= channel.CAL.db(16e9) <= 28.5
    assert [round(float(channel.CHANNELS[c].db(16e9)), 6) for c in ("short", "medium", "long")] == [10, 20, 32]


def test_ctle_figure():
    # Figure 8-38, read by eye: DC gain at 10 MHz, peak of 3.5..4.1 dB near 15 GHz, -43.5 dB at 250 GHz
    for g in range(5, 16):
        f = np.logspace(7, np.log10(250e9), 4000)
        h = 20 * np.log10(np.abs(channel.ctle("64", f, g)))
        assert h[0] == pytest.approx(-g, abs=0.05)
        assert 3.4 <= h.max() <= 4.2 and 13e9 <= f[h.argmax()] <= 18e9
        assert h[-1] == pytest.approx(-43.5, abs=0.5)
    at_1g = [20 * np.log10(abs(channel.ctle("64", np.array([1e9]), g)[0])) for g in (5, 15)]
    assert at_1g == pytest.approx([-2.6, -11.0], abs=0.4)
    # Equation 8-14: gain at DC, and one value by hand arithmetic from the poles and zeros
    f, g = 16.0, 10 ** (-10 / 20)
    mag = (0.7425 * 28 * 28 / 0.45 * np.hypot(f, .45) * np.hypot(f, 9.5 * g)
           / (np.hypot(f, .7425) * np.hypot(f, 9.5) * np.hypot(f, 28) ** 2))
    h = np.abs(channel.ctle("32", np.array([1.0, 16e9]), 10))
    assert h == pytest.approx([g, mag], rel=1e-6)
    for bad in (-1, 16):
        with pytest.raises(ValueError):
            channel.ctle("64", np.array([1e9]), bad)


@pytest.mark.parametrize("rate,name,setting", [("64", "long", 13), ("64", "medium", 7), ("64", "short", 0),
                                               ("32", "long", 10), ("2.5", "long", 0)])
def test_pulse_response(rate, name, setting):
    r, loss = channel.RATES[rate], channel.CHANNELS[name]
    st = channel.step_response(rate, loss, setting)
    p = channel.pulse_response(st)
    # Spectrum of the pulse = sinc * edge * loss * CTLE. Written out here from the formulas.
    for f in (r.baud / 8, r.baud / 4, r.baud / 2):
        t = np.arange(len(p)) / channel.OSR / r.baud
        got = abs(np.sum(p * np.exp(-2j * np.pi * f * t))) / channel.OSR
        want = np.sinc(f / r.baud) * 10 ** (-loss.db(f) / 20) * abs(channel.ctle(rate, np.array([f]), setting)[0])
        want *= np.exp(-0.5 * (2 * np.pi * f * r.edge_10_90 / 2.563) ** 2)
        assert 20 * np.log10(got / want) == pytest.approx(0, abs=0.25), f
    peak = p.max()
    assert abs(st[0]) < 1e-3 * peak and np.all(np.abs(p[:channel.OSR // 4]) < 0.01 * peak)      # causal
    # The step settles at the DC gain (slowly: skin effect). The ISI cut off at 64 UI, rms over random
    # PAM4 data at the worst phase, is below 3 % of the main cursor. The whole receiver error on the 32 dB channel is
    # about 14 % (test_phy_link.py), so the cut changes it by less than 0.2 dB.
    full = channel.step_response(rate, loss, setting, span=1024)
    dc = 1.0 if rate == "2.5" else 10 ** (-setting / 20)
    assert full[-1] == pytest.approx(dc, abs=0.001) and np.array_equal(full[:len(st)], st)
    tail = channel.pulse_response(full)[len(st):].reshape(-1, channel.OSR)
    assert np.sqrt(5 * np.max(np.sum(tail ** 2, axis=0))) < 0.03 * peak


def test_wire_superposition():
    """Wire.sample against a direct convolution, and one edge moved by jitter."""
    rng = np.random.default_rng(SEED)
    st = channel.step_response("64", channel.CHANNELS["medium"], 5)
    sym = rng.choice((-3, -1, 1, 3), 400)
    w = link.Wire(sym, tx.Q[6], st, link.Impairments())
    a = tx.driver(tx.ffe(sym, tx.Q[6]))
    up = np.zeros(400 * channel.OSR)
    up[::channel.OSR] = a
    # beyond the table a step keeps its last value, so a pulse is SPAN + 1 UI long
    held = np.concatenate((st, np.full(channel.OSR, st[-1])))
    ref = np.convolve(up, channel.pulse_response(held))
    k = np.arange(100 * channel.OSR, 390 * channel.OSR)
    err = w.sample(k / channel.OSR) - ref[k]
    assert np.max(np.abs(err)) < 1e-9
    # one step at t = 100, early by 0.25 UI
    w = link.Wire(np.array([-3] * 100 + [3] * 50), tx.Q[0], st, link.Impairments())
    late = w.sample(np.array([103.0, 104.5]))
    w.jit[100 + link.LEAD] = -0.25
    assert w.sample(np.array([102.75, 104.25])) == pytest.approx(late)
    slow = link.Wire(sym, tx.Q[6], st, link.Impairments())
    t = np.arange(100, 300) + 0.4
    want = slow.sample(t)
    for shift in (-6.0, 6.0):                              # slow jitter of several UI is a shift in time
        slow.jit[:] = slow.slow[:] = shift
        assert slow.sample(t + shift) == pytest.approx(want, abs=1e-12)
    w.jit[90 + link.LEAD] = 0.3                     # no level change there: no effect
    assert w.sample(np.array([102.75, 104.25])) == pytest.approx(late)


# ---------------------------------------------------------------------------------------- receiver
def test_adc_and_slicer():
    lsb = rx.ADC_FS / 32
    for code in range(-32, 32):
        for off in (0.01, 0.5, 0.99):
            assert rx.adc(np.array([(code + off) * lsb]))[0] == 2 * code + 1
    assert rx.adc(np.array([-9.0, 9.0])).tolist() == [-63, 63]
    for z in range(-512, 512):
        near = min((-3, -1, 1, 3), key=lambda s: (abs(z - 32 * s), -s))
        assert rx.slicer(z, True) == near
        assert rx.slicer(z, False) == (3 if z >= 0 else -3)
    assert [rx.vga_gain(c) for c in (0, 40)] == pytest.approx([1, 10])
    for rms in (0.01, 0.05, 0.1249):
        c = rx.vga_for(rms)
        assert rms * rx.vga_gain(c) <= 0.125 < rms * rx.vga_gain(c + 1)
    assert (rx.vga_for(1.0), rx.vga_for(1e-6)) == (0, 63)


class PlainRx:
    """FFE, DFE, slicer and LMS written symbol by symbol with Python integers (no shared code)."""

    def __init__(self, taps, d1, mu, pam4, latency):
        self.late = [([0] * 12, 0)] * latency
        self.t = [t * 16384 for t in taps]
        self.d = d1 * 16384
        self.mu, self.pam4 = mu, pam4
        self.x = [1] * 11
        self.prev = -1

    def block(self, xs):
        taps, d1 = [t // 16384 for t in self.t], self.d // 16384
        gt, gd, out = [0] * 12, 0, []
        for x in xs:
            self.x.insert(0, x)
            self.x = self.x[:12]
            y = max(-512, min(511, (sum(a * b for a, b in zip(taps, self.x)) + 8) // 16))
            z = y - d1 * self.prev
            if self.pam4:
                s = 3 if z >= 64 else 1 if z >= 0 else -1 if z >= -64 else -3
            else:
                s = 3 if z >= 0 else -3
            e = z - 32 * s
            sg = (e > 0) - (e < 0)
            for j in range(12):
                gt[j] += sg * (1 if self.x[j] > 0 else -1)
            gd += sg * (1 if self.prev > 0 else -1)
            out.append((s, z, e, self.x[3]))
            self.prev = s
        self.late.append((gt, gd))
        gt, gd = self.late.pop(0)
        self.t = [max(-128 * 16384, min(128 * 16384 - 1, t - g * 2 ** (14 - self.mu))) for t, g in zip(self.t, gt)]
        self.d = max(-17 * 16384, min(18 * 16384 - 1, self.d + gd * 2 ** (14 - self.mu)))
        return out


@pytest.mark.parametrize("pam4", [True, False])
def test_rx_dsp(pam4):
    rng = np.random.default_rng(SEED)
    seen_sat, at_d1, at_tap = False, 0, 0
    for run in range(24):
        big = run % 2 == 0                                    # start at the limits: half the steps push outwards
        taps = rng.choice((-128, 127), 12) if big else rng.integers(-20, 20, 12) + 60 * (np.arange(12) == 3)
        d1 = int(rng.choice((-17, 17)) if big else rng.integers(-17, 18))
        mu = int(rng.integers(0 if big else 4, 12))
        dut = rx.RxDsp(pam4=pam4, taps=taps, d1=d1, mu=mu, adapt=True, latency=run % 5)
        ref = PlainRx(taps.tolist(), d1, mu, pam4, run % 5)
        for _ in range(30):
            x = 2 * rng.integers(-32, 32, 32) + 1
            got, want = dut.step(x), ref.block(x.tolist())
            for i, key in enumerate(("s", "z", "e", "x")):
                assert got[key].tolist() == [w[i] for w in want], (run, key)
            assert dut.taps.tolist() == [t // 16384 for t in ref.t] and dut.d1 == ref.d // 16384
            seen_sat |= bool(np.any(got["z"] + dut.d1 > 500))
            at_d1 += abs(dut.d1) == 17
            at_tap += int(np.sum((dut.taps == 127) | (dut.taps == -128)))
    print("limits reached: z", seen_sat, "d1", at_d1, "taps", at_tap)
    assert seen_sat and at_d1 > 20 and at_tap > 200
    dut = rx.RxDsp(taps=[500] * 12, d1=99)
    assert dut.taps.tolist() == [127] * 12 and dut.d1 == 17
    frozen = rx.RxDsp(taps=taps, d1=3)
    frozen.step(2 * rng.integers(-32, 32, 32) + 1)
    assert np.array_equal(frozen.taps, np.clip(taps, -128, 127)) and frozen.d1 == 3


def test_agc():
    """Gain steps by hand: one window left out at the start and after each step, one step per window, then settled."""
    a = rx.Agc(vga=5, hi=2000, lo=1000, window=2)
    seen = []
    for amp in [40] * 8 + [10] * 8 + [23] * 6:              # sums per window: 2560, 640, 1472
        a.step(np.array([amp, -amp] * 16))
        seen.append((a.vga, a.settled))
    assert [v for v, _ in seen] == [5] * 3 + [4] * 4 + [3] * 4 + [4] * 4 + [5] * 7
    assert [s for _, s in seen] == [False] * 19 + [True] * 3
    # the default limits hold VGA_TARGET: PAM4 with some ISI, 125 mV rms at the ADC
    rng = np.random.default_rng(SEED)
    s = rng.choice((-3, -1, 1, 3), 64 * 32 + 4)
    v = np.convolve(s, (0.15, 1.0, 0.45, 0.2, 0.1))[2:-2]
    total = int(np.sum(np.abs(rx.adc(v / v.std() * rx.VGA_TARGET)[:64 * 32])))
    assert rx.AGC_LO < total < rx.AGC_HI and rx.AGC_HI / rx.AGC_LO > 10 ** (0.5 / 20)


def test_eye_monitor():
    # by hand: thresholds -64, 0, 64
    z = np.array([-100, -70, -50, -3, 0, 40, 60, 64, 90])
    s = np.array([-3, -3, -1, -1, 1, 1, 1, 3, 3])
    r = rx.eye_monitor(z, s, True, 5)
    assert (r.up, r.down) == ([14, 0, 0], [6, 3, 4]) and r.height() == 3
    assert r.mse == sum(int(a - 32 * b) ** 2 for a, b in zip(z, s))
    assert r.near == 4                                      # -3, 0, 60, 64
    assert r.smallest_eye() == round(255 * 3 / 64)
    r = rx.eye_monitor(np.array([-90, -20, 15, 99]), np.array([-3, -3, 3, 3]), False, 20)
    assert (r.up, r.down, r.near, r.height(False)) == ([1023, 15, 1023], [1023, 20, 1023], 1, 35)
    assert r.smallest_eye(False) == round(255 * 35 / 192)
    # with right decisions it is the eye height of analysis.eye_heights
    rng = np.random.default_rng(SEED)
    s = rng.choice((-3, -1, 1, 3), 5000)
    z = 32 * s + np.clip(np.round(rng.normal(0, 5, 5000)), -20, 20).astype(int)
    r = rx.eye_monitor(z, s, True, 10)
    assert [u + d for u, d in zip(r.up, r.down)] == analysis.eye_heights(z, s)
    assert abs(r.smallest_eye() - analysis.smallest_eye(z, s, 32)) <= 1
    # figure of merit by hand: rms error 4 -> 255 * (1 - 4.75 * 4 / 32) = 103.6; 0 -> 255; 8 -> below 0
    for mse, pam4, want in ((16 * 1000, True, 103), (0, True, 255), (64 * 1000, True, 0), (16 * 1000, False, 204)):
        assert rx.EyeResult([0] * 3, [0] * 3, mse, 0, 1000).figure_of_merit(pam4) == want
    assert analysis.q_func(4.75) == pytest.approx(1e-6, rel=0.03)


def test_figure_of_merit_ranks_presets():
    """Short measurements on the 32 dB channel: each run ranks clearly different presets as the ideal receiver does."""
    st = channel.step_response("64", channel.CHANNELS["long"], 13)
    one = np.zeros(80, dtype=int)
    one[10] = 1
    ideal, seen = {}, {}
    for q in (0, 5, 9):
        h = link.Wire(one, tx.Q[q], st, link.Impairments())
        ideal[q] = min(rx.Equalizer(h.sample(np.arange(5, 75) + ph), m, 1e-3, 10.0).best_error()
                       for ph in np.arange(0, 1, 0.125) for m in range(5, 13))
        for seed in range(2):
            sym = link.training_symbols(np.random.default_rng(SEED + seed), True, 512)
            res = link.bring_up(link.Wire(sym, tx.Q[q], st, link.Impairments(noise=1e-3), seed=seed)).run(512)
            seen[q, seed] = rx.eye_monitor(res.z, res.s, True, 0).figure_of_merit()
    print("ideal error", ideal, "figure of merit", seen)
    assert ideal[0] < ideal[5] < ideal[9]
    for a, b in ((0, 5), (5, 9)):
        assert min(seen[a, s] for s in range(2)) > max(seen[b, s] for s in range(2))


def test_mmse_is_the_minimum():
    """Any small change of the taps makes the error larger, and the error is what a direct sum gives."""
    rng = np.random.default_rng(SEED)
    h = np.array([0.002, 0.012, 0.040, 0.018, 0.006, 0.002])
    s = rng.choice((-3, -1, 1, 3), 200000)
    k, gain, noise = 64 / rx.ADC_FS, 2.0, 5e-4
    x = np.convolve(s, h)[:len(s)] * k * gain
    x = x + rng.normal(0, np.hypot(noise * k * gain, np.sqrt(4 / 12)), len(x))
    win = np.lib.stride_tricks.sliding_window_view(x, 12)[:, ::-1]          # row i: main tap at sample i + 8
    cur = s[6:6 + len(win)]                                                 # main cursor h[2]
    prev = s[5:5 + len(win)]

    def rms(w, d1):
        return np.sqrt(np.mean((win @ w / 16 - d1 * prev - 32 * cur) ** 2))

    eq = rx.Equalizer(h, 2, noise, gain)
    w, d1 = eq.best()
    best = rms(w, d1)
    assert best == pytest.approx(eq.error(w, d1), rel=0.01) and abs(d1) <= rx.D1_MAX
    rough = np.round(w) + rng.integers(-4, 5, 12)
    assert rms(rough, 3) == pytest.approx(eq.error(rough, 3), rel=0.01)
    for j in range(12):
        for dw in (-2, 2):
            assert rms(w + dw * (np.arange(12) == j), d1) > best
    for dd in (-1, 1):
        assert abs(d1 + dd) > rx.D1_MAX or rms(w, d1 + dd) > best
    w0, none = eq.best(dfe=False)
    assert none == 0 and rms(w0, 0) > best


# --------------------------------------------------------------------------------------------- CDR
def test_phase_detectors():
    rng = np.random.default_rng(SEED)
    for _ in range(200):
        x, e = 2 * rng.integers(-32, 32, 33) + 1, rng.integers(-40, 41, 33)
        edge, s = 2 * rng.integers(-32, 32, 33) + 1, rng.choice((-3, -1, 1, 3), 33)
        beta = int(rng.integers(-8, 9))
        bb = mm = ss = xs = 0
        for n in range(1, 33):
            if (x[n] > 0) != (x[n - 1] > 0):
                bb += -1 if (edge[n] > 0) == (x[n] > 0) else 1
            mm += int(x[n] * s[n - 1] - x[n - 1] * s[n])
            xs += int(x[n] * s[n])
            ss += int(np.sign(e[n]) * np.sign(s[n - 1]) - np.sign(e[n - 1]) * np.sign(s[n]))
        assert cdr.pd_bang_bang(x[1:], x[0], edge[1:]) == bb
        assert cdr.pd_mueller_muller(x[1:], s[1:], x[0], s[0], beta) == mm - (beta * xs) // 16
        assert cdr.pd_sign_sign(e[1:], s[1:], e[0], s[0]) == ss


def test_phase_detector_sign():
    """Sampling early gives a positive result, sampling late a negative one, for all three detectors."""
    rng = np.random.default_rng(SEED)
    sym = rng.choice((-3, 3), 40000)
    st = channel.step_response("64", channel.CHANNELS["none"], None)
    w = link.Wire(sym, tx.Q[0], st, link.Impairments())
    n = np.arange(100, 30100)
    mid = 1.5                                            # edge centered at 1 UI, so the UI center is at 1.5
    for off, sign in ((-0.3, 1), (0.3, -1)):
        x, s = rx.adc(w.sample(n + mid + off) * 0.6), sym[n]
        e = x - np.sign(x) * 50                          # full level is x = +/-51
        edge = rx.adc(w.sample(n + mid + off - 0.5) * 0.6)
        assert np.sign(cdr.pd_bang_bang(x[1:], x[0], edge[1:])) == sign
        assert np.sign(cdr.pd_mueller_muller(x[1:], s[1:], x[0], s[0])) == sign
        assert np.sign(cdr.pd_sign_sign(e[1:], s[1:], e[0], s[0])) == sign


def test_loop_filter():
    lf = cdr.LoopFilter(kp=16, ki=8, latency=3)
    # pd = 1 for ever: the integral grows by 2^8 per block, adding (n * 2^8) >> 8 = n to the phase, plus 2^16
    got = [(lf.step(1), lf.phase)[1] for _ in range(8)]
    want, ph = [], 0
    for n in range(8):
        if n >= 3:
            ph += (1 << 16) + (n - 2)
        want.append(ph)
    assert got == want
    assert (lf.steps, lf.code) == (want[-1] >> 16, (want[-1] >> 16) % 64)
    lf = cdr.LoopFilter(kp=0, ki=20, latency=0)
    for _ in range(3000):
        lf.step(-500)
    assert lf.integ == -(4 << 24) and lf.ppm == pytest.approx(-4 / 64 / 32 * 1e6)      # limit
    assert 0 <= lf.code < 64 and lf.steps < 0


# ---------------------------------------------------------------------------------------- analysis
def test_analysis():
    # Gaussian tail table: Q(1) = 0.158655, Q(3) = 1.349898e-3, Q(4.753424) = 1e-6
    assert analysis.q_func(1) == pytest.approx(0.158655, rel=1e-5)
    assert analysis.ser_awgn(3, 1) == pytest.approx(1.5 * 1.349898e-3, rel=1e-6)
    assert analysis.ser_awgn(4.753424, 1, pam4=False) == pytest.approx(1e-6, rel=1e-4)
    # eyes by hand: gaps 1.5, 1, 2 with target spacing 2 * 1 -> FOM = 255 * 1 / 2
    y = np.array([-3.5, -3, -1.5, -1, 0, 1, 3.0])
    sent = np.array([-3, -3, -1, -1, 1, 1, 3])
    assert analysis.eye_heights(y, sent) == [1.5, 1.0, 2.0]
    assert analysis.smallest_eye(y, sent, 1) == 128
    assert analysis.smallest_eye(-y, sent, 1) == 0
    # residual ISI of two terms: every combination by hand
    isi, sigma = np.array([0.1, -0.05]), 0.2
    want = np.mean([1.5 * analysis.q_func((1 - 0.1 * a + 0.05 * b) / sigma)
                    for a in (-3, -1, 1, 3) for b in (-3, -1, 1, 3)])
    assert analysis.ser_statistical(isi, sigma) == pytest.approx(want, rel=1e-3)
    assert analysis.ser_statistical(np.array([]), 0.25) == pytest.approx(analysis.ser_awgn(1, 0.25))
