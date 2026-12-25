"""PHY reference models end to end (refmodel/phy/link.py): the PH1 "Done when" checks.

  Theory     PAM4 and NRZ symbol error rate with Gaussian noise only, against the textbook formula, over the
             range 1e-1 to 1e-5; the same through the ADC and the integer data path, against the exact rate for
             its thresholds
  Lossy      10, 20 and 32 dB channels with noise and jitter: the PAM4 eye at the ADC is closed (20 and 32 dB),
             the receiver starts from reset taps, and its eye is open with no errors
  Statistics residual ISI and noise after adaptation give an error rate below the 1e-6 FBER limit (§4.2.3.1.1);
             the statistical rate agrees with counted errors at higher noise
  LMS        close to the best possible taps (MMSE) for the same phase
  CDR        frequency offset up to +/-600 ppm (both ends +/-300 ppm); tones of the Sj mask, Figure 8-49
  NRZ        2.5 GT/s with the equalizer bypassed, 32 GT/s with it
"""

from __future__ import annotations

import functools
import os

import numpy as np
import pytest

from refmodel.phy import analysis, cdr, channel, link, rx, tx

SEED = int(os.environ.get("SEED", "1"))
RJ, DJ = 0.215 / 31.25, 0.938 / 31.25                 # UI: Table 8-14, 64 GT/s uncorrelated Rj and DjDD
NOISE = 1e-3                                          # V rms at the VGA input
SETUP = {"short": (5, 1), "medium": (7, 1), "long": (13, 1)}      # CTLE setting, preset
Z = 3.9                                               # band of +/-3.9 sigma: 1 in 10,000 false alarms


# ------------------------------------------------------------------------------------------ theory
@pytest.mark.parametrize("pam4", [True, False])
def test_awgn_matches_theory(pam4):
    print("SEED", SEED)
    rng = np.random.default_rng(SEED)
    n = 2_000_000
    sym = rng.choice((-3, -1, 1, 3) if pam4 else (-3, 3), n)
    st = channel.step_response("64", channel.CHANNELS["none"], None)
    v = np.concatenate([link.Wire(sym[i:i + 100_100], tx.Q[0], st, link.Impairments())
                        .sample(np.arange(50, 100_050) + 1.5) for i in range(0, 300_000, 100_000)])
    ref = np.concatenate([sym[i + 50:i + 100_050] for i in range(0, 300_000, 100_000)])
    unit = tx.SWING_V / 3
    assert np.max(np.abs(v - ref * unit)) < 0.002 * unit        # the wire is clean: only noise is left
    gap = unit if pam4 else 3 * unit
    for want in (1e-1, 3e-2, 1e-2, 1e-3, 1e-4, 1e-5):
        lo, hi = 0.1, 10.0                                      # noise that gives this rate
        for _ in range(60):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if analysis.ser_awgn(1, 1 / mid, pam4) > want else (lo, mid)
        sigma = gap / lo
        total = errors = 0
        while total < (6_000_000 if want < 1e-3 else 1_500_000):
            y = v + rng.normal(0, sigma, len(v))
            if pam4:
                dec = 2 * np.clip(np.floor(y / (2 * unit)), -2, 1) + 1
            else:
                dec = np.where(y >= 0, 3, -3)
            errors += int(np.count_nonzero(dec != ref))
            total += len(v)
        low, high = analysis.binomial_band(want, total, Z)
        print(f"theory {want:.0e} measured {errors / total:.3e} band {low:.2e} .. {high:.2e}")
        assert low <= errors / total <= high


def test_awgn_through_the_integer_path():
    """ADC + FFE (main tap only) + slicer: the exact error rate follows from which ADC codes give which symbol."""
    rng = np.random.default_rng(SEED + 1)
    unit = 0.075                                                # x = 16 per symbol unit, times 32 / 16 = T
    decide = {c: rx.slicer((32 * (2 * c + 1) + 8) >> 4, True) for c in range(-32, 32)}
    lsb = rx.ADC_FS / 32
    for sigma in (0.045, 0.03, 0.022):
        want = 0.0
        for s in (-3, -1, 1, 3):
            for c, dec in decide.items():
                if dec != s:
                    a = -np.inf if c == -32 else (c * lsb - s * unit) / sigma
                    b = np.inf if c == 31 else ((c + 1) * lsb - s * unit) / sigma
                    want += (analysis.q_func(a) - analysis.q_func(b)) / 4
        assert want == pytest.approx(analysis.ser_awgn(unit, sigma), rel=0.02)
        dsp = rx.RxDsp(taps=[0, 0, 0, 32] + [0] * 8)
        sym = rng.choice((-3, -1, 1, 3), 12_800 * 32)
        x = rx.adc(sym * unit + rng.normal(0, sigma, len(sym)))
        s = np.concatenate([dsp.step(b)["s"] for b in x.reshape(-1, 32)])
        rate = np.count_nonzero(s[3:] != sym[:-3]) / (len(sym) - 3)
        low, high = analysis.binomial_band(want, len(sym), Z)
        assert low <= rate <= high, (sigma, rate, want)


# ----------------------------------------------------------------------------------- lossy channel
@functools.lru_cache(maxsize=None)
def trained(name: str, ppm: float = 0.0, sj: tuple = (0.0, 0.0), payload: int = 3000):
    """Bring-up from reset taps, then `payload` blocks. Returns link, result, sent symbols, step response."""
    setting, preset = SETUP[name]
    rng = np.random.default_rng(SEED)
    sym = link.training_symbols(rng, True, payload)
    st = channel.step_response("64", channel.CHANNELS[name], setting)
    imp = link.Impairments(noise=NOISE, rj=RJ, dj=DJ, ppm=ppm, sj_amp=sj[0], sj_freq=sj[1])
    lk = link.bring_up(link.Wire(sym, tx.Q[preset], st, imp, seed=SEED))
    res = lk.run(payload)
    return lk, res, link.align(res, sym)[1], st


def residual(lk: link.Link, name: str, st: np.ndarray, phase: float):
    """Pulse through TX FFE, channel, VGA, ADC scale and FFE at a phase, in units of the target T, and noise."""
    _, preset = SETUP[name]
    code = np.zeros(120, dtype=int)
    code[20] = 1
    w = link.Wire(code, tx.Q[preset], st, link.Impairments())
    k = 64 / rx.ADC_FS * rx.vga_gain(lk.r.vga)
    x = w.sample(np.arange(0, 110) + phase) * k
    taps = lk.r.dsp.taps / 16
    y = np.convolve(x, taps)
    main = int(np.argmax(y))
    h = y / rx.TARGET
    h[main + 1] -= lk.r.dsp.d1 / rx.TARGET
    sigma = np.sqrt((NOISE * k) ** 2 + 4 / 12) * np.sqrt(np.sum(taps ** 2)) / rx.TARGET
    return h, main, sigma


@pytest.mark.parametrize("name", ["short", "medium", "long"])
def test_eye_opens(name):
    lk, res, sent, st = trained(name)
    before = analysis.eye_heights(res.x, sent)
    after = analysis.eye_heights(res.z, sent)
    low = analysis.smallest_eye(res.z, sent, rx.TARGET)
    fom = rx.eye_monitor(res.z, res.s, True, 0).figure_of_merit()
    print(name, "ADC eyes", before, "slicer eyes", after, "FOM", fom, "taps", lk.r.dsp.taps.tolist(), lk.r.dsp.d1)
    assert len(res.s) == 96_000 and np.array_equal(res.s, sent)
    if name != "short":
        assert max(before) < 0                                  # closed without FFE and DFE
    assert min(after) > 0.3 * 2 * rx.TARGET                     # open: more than 30 % of the ideal height
    assert low == pytest.approx(255 * min(after) / 64, abs=0.51)
    assert fom == pytest.approx(255 * (1 - 4.75 * float(np.std(res.z - 32 * sent)) / 32), abs=1.5) and fom > 60
    # Error rate from residual ISI and noise. Jitter: rms slope of the pulse times the rms jitter, as noise.
    phase = float(np.mean(res.phase)) / 64
    h, main, sigma = residual(lk, name, st, phase)
    d = (residual(lk, name, st, phase + 0.05)[0] - residual(lk, name, st, phase - 0.05)[0]) / 0.1
    jitter = np.sqrt(5 * np.sum(d ** 2)) * np.hypot(RJ, DJ / 2)
    isi = np.delete(h, main)
    ser = analysis.ser_statistical(isi[np.abs(isi) > 1e-4], float(np.hypot(sigma, jitter)), main=h[main])
    print(name, "statistical SER", ser)
    assert h[main] == pytest.approx(1, abs=0.1) and ser < 1e-6


@pytest.mark.parametrize("name", ["medium", "long"])
def test_lms_close_to_mmse(name):
    """The taps the LMS found against the best taps rounded to integers, same pulse and noise, no jitter.

    Not on the short channel: with little noise the sign-sign LMS stops about 4 dB above the minimum
    (phy_model.md §7); test_eye_opens checks the margin that is left.
    """
    lk, res, _, st = trained(name)
    one = np.zeros(100, dtype=int)
    one[20] = 1
    w = link.Wire(one, tx.Q[SETUP[name][1]], st, link.Impairments())
    h = w.sample(np.arange(15, 90) + np.mean(res.phase) / 64)
    eqs = [rx.Equalizer(h, main, NOISE, rx.vga_gain(lk.r.vga)) for main in range(4, 12)]
    best = min(eq.error(*(np.round(v) for v in eq.best())) for eq in eqs)
    got = min(eq.error(lk.r.dsp.taps, lk.r.dsp.d1) for eq in eqs)
    print(name, "error of the LMS taps", got, "of the rounded MMSE taps", best)
    assert got < 1.26 * best                                    # within 2 dB


def test_statistical_rate_matches_count():
    """Fixed taps without DFE (no error propagation) and enough noise to count errors."""
    lk, _, _, st = trained("medium")
    phase = lk.r.loop.steps
    rng = np.random.default_rng(SEED + 2)
    taps = lk.r.dsp.taps.copy()
    sym = rng.choice((-3, -1, 1, 3), 6004 * 32)
    for noise in (8e-3, 5.5e-3):
        w = link.Wire(sym, tx.Q[SETUP["medium"][1]], st, link.Impairments(noise=noise), seed=SEED + 3)
        rcv = link.Receiver(rx.RxDsp(taps=taps), cdr.LoopFilter(0, 0, phase=phase << cdr.PH_FRAC),
                            vga=lk.r.vga, detector="off")
        run = link.Link(w, rcv)
        run.run(4)
        res = run.run(5990)
        _, sent = link.align(res, sym)
        rate = np.count_nonzero(res.s != sent) / len(sent)
        h, main, sigma = residual(lk, "medium", st, phase / 64)
        h[main + 1] += lk.r.dsp.d1 / rx.TARGET                  # DFE off
        k = 64 / rx.ADC_FS * rx.vga_gain(lk.r.vga)
        sigma *= np.sqrt((noise * k) ** 2 + 1 / 3) / np.sqrt((NOISE * k) ** 2 + 1 / 3)
        want = analysis.ser_statistical(np.delete(h, main), float(sigma), main=h[main])
        print("noise", noise, "counted", rate, "statistical", want)
        assert rate == pytest.approx(want, rel=0.15)


# --------------------------------------------------------------------------------------------- CDR
@pytest.mark.parametrize("ppm", [-600, 600])
def test_frequency_offset(ppm):
    lk, res, sent, _ = trained("long", ppm=ppm)
    assert np.array_equal(res.s, sent)
    assert lk.r.loop.ppm == pytest.approx(-ppm, abs=20)
    drift = res.phase + ppm * 1e-6 * 64 * 32 * np.arange(len(res.phase))
    print("ppm", lk.r.loop.ppm, "phase wander", np.ptp(drift), "steps")
    assert np.ptp(drift) < 0.1 * 64 + 1                         # 0.1 UI, plus the one step the code moves in


def sj_mask(f: float) -> float:
    """Figure 8-49: UI peak to peak at 64 GT/s, common clock, 400 kHz and up."""
    return 1.9156e12 / f ** 1.9969 if f < 1e6 else 8.192e9 / f ** 1.6021 if f < 10e6 else 0.05


@pytest.mark.parametrize("freq", [400e3, 1e6, 2e6, 4e6, 10e6, 20e6, 100e6])
def test_sinusoidal_jitter(freq):
    """Tones of the Sj mask on the 32 dB channel, present during the bring-up too: no errors."""
    amp = sj_mask(freq)
    assert 0.05 <= amp < 12.5
    _, res, sent, _ = trained("long", sj=(amp, freq / 32e9))
    print(f"{freq / 1e6} MHz {amp:.3f} UI: rms error {np.std(res.z - 32 * sent):.2f}, moved {np.ptp(res.phase) / 64:.2f} UI")
    assert np.array_equal(res.s, sent)
    if freq in (400e3, 1e6):                                    # at least one period: the phase follows it
        assert np.ptp(res.phase) / 64 == pytest.approx(amp, abs=0.2)


def test_sign_sign_detector_holds_lock():
    """Taps frozen, then the detector is switched on the running link."""
    setting, preset = SETUP["long"]
    sym = link.training_symbols(np.random.default_rng(SEED), True, 3000)
    imp = link.Impairments(noise=NOISE, rj=RJ, dj=DJ, ppm=100)
    st = channel.step_response("64", channel.CHANNELS["long"], setting)
    lk = link.bring_up(link.Wire(sym, tx.Q[preset], st, imp, seed=SEED))
    lk.r.dsp.adapt = False
    lk.r.detector = "ss"
    # new loop state with an empty pipeline: the results still in it have another scale
    lk.r.loop = cdr.LoopFilter(9, 6, phase=lk.r.loop.phase, integ=lk.r.loop.integ)
    res = lk.run(3000)
    _, sent = link.align(res, sym)
    drift = res.phase + 100e-6 * 64 * 32 * np.arange(len(res.phase))
    print("sign-sign: phase wander", np.ptp(drift), "steps, ppm", lk.r.loop.ppm)
    assert np.array_equal(res.s, sent)
    assert np.ptp(drift) < 0.1 * 64 + 1 and lk.r.loop.ppm == pytest.approx(-100, abs=20)


# --------------------------------------------------------------------------------------------- NRZ
def test_nrz_2g5():
    """2.5 GT/s: main tap only, no DFE, bang-bang detector for the whole run (phy_arch.md §13)."""
    rng = np.random.default_rng(SEED)
    sym = rng.choice((-3, 3), 3010 * 32)
    st = channel.step_response("2.5", channel.CHANNELS["long"])
    w = link.Wire(sym, tx.DEEMPH_2G5, st, link.Impairments(noise=5e-3, rj=3.45 / 400, dj=20 / 400, ppm=600), seed=SEED)
    rcv = link.Receiver(rx.RxDsp(pam4=False), cdr.LoopFilter(*link.BB_GAIN), detector="bb")
    lk = link.Link(w, rcv)
    lk.run(600)
    res = lk.run(2400)
    _, sent = link.align(res, sym)
    assert np.array_equal(res.s, sent) and min(analysis.eye_heights(res.x, sent, False)) > 0


def test_nrz_32g():
    rng = np.random.default_rng(SEED)
    sym = link.training_symbols(rng, False, 2000)
    st = channel.step_response("32", channel.CAL.scaled(36.0), 10)         # 36 dB with package, Table 8-8 notes
    w = link.Wire(sym, tx.P[8], st, link.Impairments(noise=NOISE, rj=RJ, dj=DJ, ppm=-300), seed=SEED)
    lk = link.bring_up(w, pam4=False)
    res = lk.run(2000)
    _, sent = link.align(res, sym)
    assert np.array_equal(res.s, sent)
    assert min(analysis.eye_heights(res.z, sent, False)) > 0.3 * 6 * rx.TARGET
