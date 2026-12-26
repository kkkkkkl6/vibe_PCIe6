"""Receiver lane bench (dv/phy/tb_phy_rx_lane.sv): PRBS through TX, a lossy channel, front end and receiver RTL with
fixed taps. The receiver runs on its own clock, made by its CDR.

  Bit exact   decisions, slicer values, phase code and frequency register of a whole bring-up against refmodel.phy,
              fed with the ADC codes of the simulation; the codes themselves against the Python channel and ADC
  Lock        three channels with receiver clocks up to +/-600 ppm off: lock from reset, no errors, right RxData
              Also from 8 sampling points over the whole UI, with the clocks 600 ppm apart (SRNS, §4.2.8)
  Gain        the gain loop from both ends (code 0 and 63, where every sample is limited): the same gain, no errors
  Error rate  no error in 3.2 million symbols on the 32 dB channel: below 1e-6 (the FBER limit, PCIe 6.0 §4.2.3.1.1)
              with 95 % confidence; with more noise the counted rate agrees with the Python Lane
  Jitter      tones of the Sj mask, Figure 8-49
  Other       2.5 and 32 GT/s; signal lost and back; clock kept with the detector off
"""

from __future__ import annotations

import os

import cocotb
import numpy as np
import pytest
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, Timer

from dv.common.runner import REPO_ROOT, run_cocotb
from dv.phy.csr import PhyCsr
from dv.test.phy.test_phy_rx_blocks import pack, unpack
from refmodel.phy import cdr, channel, levels, link, rx, tx

RATE = {"2.5": (0, 16_000, 12_800, 400.0), "32": (4, 2_000, 1_000, 31.25), "64": (5, 1_000, 1_000, 31.25)}
DUMP = "phy_rx_dump.txt"
NOISE, RJ, DJ = 1e-3, 0.215 / 31.25, 0.938 / 31.25          # as in test_phy_link.py (Table 8-14 jitter)
OFF, BB, MM = 0, 1, 2
Z = 3.9
# Hand-set receiver settings: rate, channel -> CTLE, preset, VGA, taps, d1
SETUP = {
    ("64", "short"): (5, tx.Q[1], 0, (0, 1, 3, 36, -3, 3, -1, 0, 0, 0, 0, 0), 2),
    ("64", "medium"): (7, tx.Q[1], 3, (0, 1, -2, 59, -7, 1, -2, -1, 0, 0, 0, 0), 5),
    ("64", "long"): (13, tx.Q[1], 17, (-2, 4, -14, 72, -10, 2, 1, 0, 0, 0, 0, 0), 10),
    ("32", "long"): (10, tx.P[8], 22, (-4, 11, -21, 76, -12, -2, 0, -1, 0, 0, 0, 0), 10),
    ("2.5", "long"): (0, tx.DEEMPH_2G5, 0, (0, 0, 0, 64, 0, 0, 0, 0, 0, 0, 0, 0), 0),
}


class Bench:
    def __init__(self, dut):
        self.dut = dut
        self.clocks = []

    def set(self, **kw) -> None:
        for k, v in kw.items():
            getattr(self.dut, k + "_i").value = v

    def gains(self, det: int, pam4: bool = False) -> None:
        kp, ki = {OFF: (0, 0), BB: link.BB_GAIN, MM: link.MM_GAIN if pam4 else link.MM_GAIN_NRZ}[det]
        self.set(det=det, kp=kp, ki=ki, beta=link.BETA)

    async def start(self, rate: str, name: str, order: int = 31, salt: int = 0, **kw) -> None:
        """Transmitter on, receiver clock on, receiver still in reset."""
        d = self.dut
        self.rate, self.name = rate, name
        setting, c, vga, taps, d1 = SETUP[rate, name]
        code, pclk, dsp, ui = RATE[rate]
        d.rx_en_i.value = 0
        d.rst_n.value = 0
        d.rx_rst_n.value = 0
        for clk in self.clocks:
            clk.stop()
        await Timer(100, unit="ns")
        jit = 1.0 if rate != "2.5" else 0.5
        knobs = dict(ppm=0.0, noise=NOISE, rj=RJ * jit, dj=DJ * jit, sj_amp=0.0, sj_freq=0.0, ui_ps=ui)
        ints = dict(rate=code, order=order, levels03=int(rate == "64"), loss=0, clear=0, dump=0, stable=0, pam4=0,
                    seed=(cocotb.RANDOM_SEED + salt) & 0x7FFFFFFF, table=channel.table_index(rate, name, setting),
                    cm2=c.cm2, cm1=-c.cm1, c0=c.c0, cp1=-c.cp1, vga=vga, taps=pack(taps, 8), d1=d1 & 0x3F,
                    load=0, run_ffe=0, run_dfe=0, run_agc=0, mu=0, agc_hi=rx.AGC_HI, agc_lo=rx.AGC_LO, eye_start=0,
                    eye_len=0, eye_off=0, use_csr=0)
        d.csr_req_i.value = 0
        self.set(**{**knobs, **ints, **kw})
        self.gains(OFF)
        self.clocks = [Clock(d.pclk, pclk, unit="ps"), Clock(d.dsp_clk, dsp, unit="ps")]
        for clk in self.clocks:
            clk.start()
        await Timer(5 * pclk, unit="ps")
        await FallingEdge(d.pclk)
        d.rst_n.value = 1
        await ClockCycles(d.dsp_clk, 40)                    # the receiver starts 256 UI behind
        d.rx_en_i.value = 1
        await self.blocks(4)

    async def blocks(self, n: int) -> None:
        await ClockCycles(self.dut.rx_dsp_clk_o, n)
        await FallingEdge(self.dut.rx_dsp_clk_o)

    async def bring_up(self) -> None:
        """Bang-bang on two levels, Mueller-Müller, then PAM4 at 64 GT/s (link.bring_up without the LMS)."""
        d = self.dut
        d.rx_rst_n.value = 1
        await self.load()
        await self.blocks(6)
        self.gains(BB)
        await self.blocks(link.T_LOCK)
        if self.rate != "2.5":
            self.gains(MM)
            await self.blocks(1000)
        if self.rate == "64":
            self.set(levels03=0)
            await self.blocks(20)
            self.set(pam4=1)
            self.gains(MM, pam4=True)
            await self.blocks(400)
        self.set(stable=1)
        await self.blocks(200)
        assert int(d.locked_o.value) == 1 and int(d.pipe_locked_o.value) == 1, "no lock"

    async def load(self) -> None:
        """Taps, d1 and VGA from the inputs into the receiver."""
        self.dut.load_i.value = 1
        await self.blocks(1)
        self.dut.load_i.value = 0

    def pipe(self) -> tuple[int, int]:
        return int(self.dut.pipe_errors_o.value), int(self.dut.pipe_bits_o.value)

    async def count(self, blocks: int) -> tuple[int, int]:
        """Errors and symbols of the decisions; RxData on the PIPE side must tell the same story."""
        d = self.dut
        d.clear_i.value = 1
        await self.blocks(1)
        d.clear_i.value = 0
        pe0, pn0 = self.pipe()
        await self.blocks(blocks)
        e, n = int(d.errors_o.value), int(d.symbols_o.value)
        pe, pn = self.pipe()
        pe, pn = pe - pe0, pn - pn0
        assert int(d.lost_o.value) == 0 and n >= 32 * (blocks - 2) and int(d.flow_errors_o.value) == 0
        assert abs(pn - n * (2 if self.rate == "64" else 1)) <= 400
        assert (pe == 0) if e == 0 else (e * 0.5 < pe < e * 3)
        return e, n

    def ppm(self) -> float:
        return self.dut.integ_o.value.to_signed() / (1 << 24) / 64 / 32 * 1e6

    async def dump_on(self) -> None:
        self.file = open(DUMP, encoding="ascii")
        self.file.seek(0, 2)
        self.dut.dump_i.value = 1

    async def dump_off(self) -> dict:
        d = self.dut
        d.dump_i.value = 0
        await self.blocks(2)
        d.flush_i.value = not int(d.flush_i.value)
        await Timer(1, unit="ns")
        rows = [r.split() for r in self.file.read().splitlines()]
        self.file.close()
        return dict(phase=[int(r[0]) for r in rows], integ=[int(r[1]) for r in rows],
                    codes=[unpack(int(r[2], 16), 6) for r in rows],
                    edge=[unpack(int(r[3], 16), 1, False) for r in rows],
                    level=[unpack(int(r[4], 16), 2, False) for r in rows],
                    z=[unpack(int(r[5], 16), 11) for r in rows], t=[float(r[6]) for r in rows],
                    cfg=[tuple(int(x) for x in r[7:12]) for r in rows],
                    taps=[unpack(int(r[12], 16), 8, n=12) for r in rows], d1=[int(r[13]) for r in rows],
                    vga=[int(r[14]) for r in rows], lms=[tuple(int(x) for x in r[15:]) for r in rows])


@cocotb.test()
async def bit_exact(dut):
    """Python runs on the ADC codes of the simulation and must give the same decisions and the same phases."""
    b = Bench(dut)
    for name in ("long", "short"):
        await b.start("64", name, ppm=300.0)
        await b.dump_on()                                  # rows from before the end of the reset
        await b.blocks(2)
        await b.bring_up()
        r = await b.dump_off()
        _, _, _, taps, d1 = SETUP["64", name]
        n = len(r["phase"])
        # Row i is written half a clock after clock i. It holds the settings clock i took, the codes clock i + 1 takes,
        # and the decisions of the codes of row i - 3. Python starts one clock before the first bang-bang result.
        i0 = next(i for i in range(n) if r["cfg"][i][0] == BB) - 1
        xs = [2 * c + 1 for c in r["codes"]]

        def bang_bang(row: int) -> int:
            return cdr.pd_bang_bang(xs[row], int(xs[row - 1][-1]), 1 - 2 * r["edge"][row])

        dsp = rx.RxDsp(pam4=False, taps=np.array(taps), d1=d1)
        dsp.xh, dsp.sp = xs[i0 - 1][-(rx.N_TAPS - 1):], int(levels.VALUE[r["level"][i0 + 2][-1]])
        loop = cdr.LoopFilter(0, 0, latency=2)
        assert r["integ"][i0] == r["phase"][i0] == 0
        prev = dict(x=1, s=1)
        out = {}
        for i in range(i0, n - 1):
            det, beta, kp, ki, pam4 = r["cfg"][i + 1]
            dsp.pam4 = bool(pam4)
            out[i] = dsp.step(xs[i])
            pd = {OFF: 0, BB: bang_bang(i - 3)}.get(det)
            if i - 3 in out:
                o = out.pop(i - 3)
                assert np.array_equal(levels.VALUE[r["level"][i]], o["s"]), i
                assert np.array_equal(r["z"][i], o["z"]), i
                if det == MM:
                    pd = cdr.pd_mueller_muller(o["x"], o["s"], prev["x"], prev["s"], beta)
                prev = dict(x=int(o["x"][-1]), s=int(o["s"][-1]))
            loop.kp, loop.ki = kp, ki
            loop.step(pd)
            assert (r["phase"][i + 1], r["integ"][i + 1]) == (loop.code, loop.integ), (i, det)
        dut._log.info("%s: %d blocks equal, detectors %s", name, n - i0 - 4, sorted({c[0] for c in r["cfg"]}))
        assert n - i0 > 2000 and {c[0] for c in r["cfg"]} == {OFF, BB, MM} and {c[4] for c in r["cfg"]} == {0, 1}


@cocotb.test()
async def front_end_matches_python(dut):
    """ADC codes and edge signs against the Python channel, VGA and ADC, at the sample times of the interpolator."""
    b = Bench(dut)
    for name, ppm in (("long", -300.0), ("medium", 200.0)):
        await b.start("64", name, order=7, ppm=ppm, noise=0.0, rj=0.0, dj=0.0)
        await b.bring_up()
        await b.dump_on()
        await b.blocks(120)
        r = await b.dump_off()
        setting, c, vga, _, _ = SETUP["64", name]
        st = channel.step_response("64", channel.CHANNELS[name], setting)
        n = len(r["codes"])
        bits = levels.prbs(7, 2 * (32 * n + 400), seed=127)
        w = link.Wire(levels.VALUE[levels.bits_to_levels(bits, True)], c, st, link.Impairments())
        # Row i holds the codes of one block and, set half a clock later, the time of the next one.
        gain = rx.vga_gain(vga)
        lsb = rx.ADC_FS / 32
        codes, edge = np.array(r["codes"][1:]).ravel(), np.array(r["edge"][1:]).ravel()
        t = (np.array(r["t"][:-1])[:, None] + np.arange(32) * (1 + ppm * 1e-6)).ravel()
        t -= np.floor(t[0])                                # the place in the pattern (127 symbols) by trying all
        score = [np.sum(np.abs(rx.adc(w.sample(t[:128] + 100 + s) * gain) - 2 * codes[:128] - 1)) for s in range(127)]
        shift = 100 + int(np.argmin(score))
        v, ve = w.sample(t + shift) * gain, w.sample(t + shift - 0.5) * gain
        diff = (rx.adc(v) - 1) // 2 != codes
        near = np.abs(v / lsb - np.round(v / lsb)) < 0.01                # so close to a step that rounding decides
        dut._log.info("%s: %d codes, %d differ, %d away from a step", name, len(codes), diff.sum(), (diff & ~near).sum())
        assert not np.any(diff & ~near) and diff.mean() < 0.005
        clear = np.abs(ve) > 0.01 * lsb
        assert np.array_equal((ve < 0)[clear], edge[clear] == 1) and clear.mean() > 0.98
        assert len(np.unique(codes)) > 30


@cocotb.test()
async def lock_and_no_errors(dut):
    b = Bench(dut)
    for name in ("short", "medium", "long"):
        for ppm in (-600.0, 0.0, 600.0):
            await b.start("64", name, ppm=ppm)
            await b.bring_up()
            e, n = await b.count(4000)
            dut._log.info("%s %+.0f ppm: %d errors in %d symbols, loop at %.1f ppm", name, ppm, e, n, b.ppm())
            assert e == 0 and b.ppm() == pytest.approx(-ppm, abs=25)


@cocotb.test()
async def lock_from_every_phase(dut):
    """The receiver waits in reset while its clock drifts: 32 UI * 600 ppm a block, 52 blocks for 1 UI."""
    b = Bench(dut)
    phases, bad = set(), []
    for name in ("short", "medium", "long"):
        for ppm in (-600.0, 600.0):
            for k in range(8):
                await b.start("64", name, ppm=ppm, salt=k)
                await b.blocks(round(k * 52.1 / 8))
                phases.add(round(k * 52.1 / 8 * 32 * ppm * 1e-6 % 1, 1))
                await b.bring_up()
                e, n = await b.count(600)
                if e or abs(b.ppm() + ppm) > 25:
                    bad.append((name, ppm, k, e, round(b.ppm(), 1)))
    dut._log.info("48 starts, sampling points %s", sorted(phases))
    assert not bad, bad
    assert len(phases) >= 8


async def _target(dut, salt: int) -> None:
    b = Bench(dut)
    await b.start("64", "long", ppm=300.0, salt=salt)
    await b.bring_up()
    e, n = await b.count(50_100)
    dut._log.info("%d errors in %d symbols", e, n)
    assert e == 0 and n >= 1_600_000


@cocotb.test()
async def ber_target_a(dut):
    """With ber_target_b: 3.2 million symbols without an error. 0 of n: rate below 3.0 / n with 95 % confidence."""
    await _target(dut, 1)


@cocotb.test()
async def ber_target_b(dut):
    await _target(dut, 2)


def python_rate(noise: float) -> tuple[int, int]:
    """Symbol errors of the Python Lane with the same fixed taps."""
    setting, c, vga, taps, d1 = SETUP["64", "long"]
    rng = np.random.default_rng(11)
    sym = np.concatenate((rng.choice((-3, 3), 1700 * 32), rng.choice((-3, -1, 1, 3), 6500 * 32)))
    st = channel.step_response("64", channel.CHANNELS["long"], setting)
    w = link.Wire(sym, c, st, link.Impairments(noise=noise, rj=RJ, dj=DJ), seed=12)
    r = link.Receiver(rx.RxDsp(pam4=False, taps=np.array(taps), d1=d1), cdr.LoopFilter(*link.BB_GAIN), vga=vga,
                      detector="bb")
    lk = link.Link(w, r)
    lk.run(600)
    r.detector, r.beta, (r.loop.kp, r.loop.ki) = "mm", link.BETA, link.MM_GAIN_NRZ
    lk.run(1100)
    r.dsp.pam4, (r.loop.kp, r.loop.ki) = True, link.MM_GAIN
    lk.run(400)
    res = lk.run(6000)
    _, sent = link.align(res, sym)
    return int(np.count_nonzero(res.s != sent)), len(sent)


@cocotb.test()
async def error_rate_like_python(dut):
    b = Bench(dut)
    for noise in (5e-3, 4e-3):
        pe, pn = python_rate(noise)
        await b.start("64", "long")
        await b.bring_up()                                 # lock with the normal noise, then more
        b.set(noise=noise)
        await b.blocks(100)
        e, n = await b.count(12_000)
        p = (pe + e) / (pn + n)
        spread = Z * np.sqrt(p * (1 - p) * (1 / pn + 1 / n)) * 1.3          # errors come in small bursts (DFE)
        dut._log.info("noise %.1f mV: RTL %.3e (%d), Python %.3e (%d)", noise * 1e3, e / n, e, pe / pn, pe)
        assert min(e, pe) > 50 and abs(e / n - pe / pn) < spread


async def _jitter(dut, tones) -> None:
    b = Bench(dut)
    for f in tones:
        amp = 1.9156e12 / f ** 1.9969 if f < 1e6 else 8.192e9 / f ** 1.6021 if f < 10e6 else 0.05     # Figure 8-49
        await b.start("64", "long", sj_amp=amp, sj_freq=f / 32e9)
        await b.bring_up()
        e, n = await b.count(4000)
        dut._log.info("%.1f MHz, %.3f UI: %d errors in %d", f / 1e6, amp, e, n)
        assert e == 0


@cocotb.test()
async def sj_mask_low(dut):
    await _jitter(dut, (400e3, 1e6, 2e6))


@cocotb.test()
async def sj_mask_high(dut):
    await _jitter(dut, (4e6, 10e6, 20e6, 100e6))


@cocotb.test()
async def other_rates(dut):
    b = Bench(dut)
    for rate, ppm in (("2.5", 600.0), ("2.5", -300.0), ("32", -600.0), ("32", 300.0)):
        await b.start(rate, "long", ppm=ppm, noise=5e-3 if rate == "2.5" else NOISE)
        await b.bring_up()
        e, n = await b.count(4000)
        dut._log.info("%s GT/s %+.0f ppm: %d errors in %d, loop at %.1f ppm", rate, ppm, e, n, b.ppm())
        assert e == 0


@cocotb.test()
async def lost_signal_and_holdover(dut):
    b = Bench(dut)
    await b.start("64", "medium", ppm=200.0)
    await b.bring_up()
    # detector off: the loop goes on with the frequency it knows
    b.gains(OFF)
    await b.blocks(3)
    f0 = dut.integ_o.value.to_signed()
    e, _ = await b.count(100)
    assert e == 0 and dut.integ_o.value.to_signed() == f0 != 0
    b.gains(MM, pam4=True)
    assert (await b.count(1000))[0] == 0
    # signal lost: errors are seen; after a new bring-up everything is fine again
    b.set(loss=1)
    await b.blocks(300)
    assert int(dut.locked_o.value) == 0 and int(dut.lost_o.value) >= 1
    b.set(loss=0, levels03=1, pam4=0, stable=0)
    dut.rx_rst_n.value = 0
    b.gains(OFF)
    await b.blocks(5)
    await b.bring_up()
    assert (await b.count(2000))[0] == 0


async def self_tuning(b: Bench, blocks: tuple[int, int, int] = (link.T_LOCK, link.T_NRZ, link.T_PAM4), vga: int = 0) -> None:
    """Bring-up from reset values: gain from code 0, lock on two levels, gain again, LMS, then PAM4 (phy_model.md §6)."""
    d = b.dut
    b.set(taps=pack((0, 0, 0, 64, 0, 0, 0, 0, 0, 0, 0, 0), 8), d1=0, vga=vga)
    d.rx_rst_n.value = 1
    await b.load()

    async def gain_loop() -> None:
        b.set(run_agc=1, agc_hi=rx.AGC_HI_NRZ, agc_lo=rx.AGC_LO_NRZ)
        await b.blocks(3 * rx.AGC_WINDOW)
        for _ in range(140):                               # two windows per step of 0.5 dB
            if int(d.agc_settled_o.value):
                break
            await b.blocks(rx.AGC_WINDOW)
        assert int(d.agc_settled_o.value) == 1, "gain loop did not settle"
        b.set(run_agc=0)

    # Coarse gain, lock, then the gain again: before the lock the sampling point drifts over the UI, and the signal
    # level with it (up to 30 %).
    await gain_loop()
    b.gains(BB)
    await b.blocks(blocks[0])
    await gain_loop()
    b.gains(MM)
    b.set(run_ffe=1, run_dfe=1, mu=7)
    await b.blocks(blocks[1])
    b.set(levels03=0)
    await b.blocks(20)
    b.set(pam4=1, mu=9)
    b.gains(MM, pam4=True)
    await b.blocks(blocks[2])
    b.set(mu=11, stable=1)
    await b.blocks(300)


@cocotb.test()
async def adapts_from_reset(dut):
    """Nothing hand-set: gain, FFE and DFE find their values on each channel. Then no errors, and an open eye."""
    b = Bench(dut)
    for name, ppm in (("short", 300.0), ("medium", -300.0), ("long", 600.0)):
        await b.start("64", name, ppm=ppm)
        await self_tuning(b)
        assert int(dut.locked_o.value) == 1, "no lock"
        b.set(eye_len=9, eye_off=20)                        # 512 blocks
        dut.eye_start_i.value = 1
        await b.blocks(1)
        dut.eye_start_i.value = 0
        e, n = await b.count(3000)
        assert int(dut.eye_done_o.value) == 1
        up, down = unpack(int(dut.eye_up_o.value), 10, False, 3), unpack(int(dut.eye_down_o.value), 10, False, 3)
        taps, d1 = unpack(int(dut.taps_o.value), 8, n=12), dut.d1_o.value.to_signed()
        rms = np.sqrt(int(dut.eye_mse_o.value) / (512 * 32))
        eye = rx.EyeResult(up.tolist(), down.tolist(), int(dut.eye_mse_o.value), int(dut.eye_near_o.value), 512 * 32)
        dut._log.info("%s: %d errors in %d, VGA %d, taps %s d1 %d, rms error %.2f, eye %s, FOM %d", name, e, n,
                      int(dut.vga_o.value), taps.tolist(), d1, rms, (up + down).tolist(), eye.figure_of_merit())
        assert e == 0
        # The ADC range at the locked sampling point: measured by the gain loop with limits that never step
        vga = int(dut.vga_o.value)
        b.set(run_agc=1, agc_hi=(1 << 18) - 1, agc_lo=0)
        await b.blocks(3 * rx.AGC_WINDOW)
        db = 20 * np.log10(int(dut.agc_level_o.value) / np.sqrt(rx.AGC_HI * rx.AGC_LO))
        dut._log.info("%s: PAM4 level %.1f dB from the target", name, db)
        assert int(dut.vga_o.value) == vga and (abs(db) < 2 or (vga == 0 and db > 0))    # 0: no gain to take away
        assert min(up + down) > 0.3 * 64 and rms < 5.5
        # main tap and gain together: the same signal level at the slicer as with the hand-set values
        _, _, vga0, taps0, _ = SETUP["64", name]
        ratio = taps[3] * rx.vga_gain(vga) / (taps0[3] * rx.vga_gain(vga0))
        assert ratio == pytest.approx(1, abs=0.1)


@cocotb.test()
async def gain_from_both_ends(dut):
    b = Bench(dut)
    for name, ppm in (("short", -600.0), ("medium", 600.0), ("long", -600.0)):
        gains = []
        for vga in (0, 63):
            await b.start("64", name, ppm=ppm)
            await self_tuning(b, vga=vga)
            assert int(dut.locked_o.value) == 1, "no lock"
            b.set(eye_len=9, eye_off=20)
            dut.eye_start_i.value = 1
            await b.blocks(1)
            dut.eye_start_i.value = 0
            e, n = await b.count(1500)
            rms = np.sqrt(int(dut.eye_mse_o.value) / (512 * 32))
            gains.append(int(dut.vga_o.value))
            dut._log.info("%s from code %d: VGA %d, %d errors in %d, rms error %.2f", name, vga, gains[-1], e, n, rms)
            assert int(dut.eye_done_o.value) == 1 and e == 0 and rms < 5.5
        assert 0 <= gains[1] - gains[0] <= 2, (name, gains)        # the limits are 2 codes apart


@cocotb.test()
async def taps_match_python(dut):
    """The taps in the running loop against Python, block by block, through start, step size change and freeze."""
    b = Bench(dut)
    await b.start("64", "long", ppm=100.0)
    dut.rx_rst_n.value = 1
    b.set(vga=17)
    await b.dump_on()
    await b.blocks(20)
    b.set(vga=17)
    await self_tuning_short(b)
    r = await b.dump_off()
    n = len(r["phase"])
    i0 = 12 + next(i for i in range(n) if r["taps"][i][3] == 64 and r["lms"][i][0] == 0)
    dsp = rx.RxDsp(pam4=False, taps=r["taps"][i0], d1=r["d1"][i0])
    xs = [2 * c + 1 for c in r["codes"]]
    dsp.xh, dsp.sp = xs[i0 - 1][-(rx.N_TAPS - 1):], int(levels.VALUE[r["level"][i0 + 2][-1]])
    changes = 0
    for i in range(i0, n - 4):
        assert np.array_equal(r["taps"][i], dsp.taps) and r["d1"][i] == dsp.d1, i
        # row i: codes and taps that clock i + 1 takes; its errors meet the LMS settings of clock i + 4
        dsp.pam4 = bool(r["cfg"][i + 1][4])
        ffe, dfe, dsp.mu = r["lms"][i + 4]
        dsp.adapt, dsp.adapt_dfe = bool(ffe), bool(dfe)
        dsp.step(xs[i])
        changes += not np.array_equal(r["taps"][i + 1], r["taps"][i])
    seen = {x for x in r["lms"]}
    dut._log.info("%d blocks equal, taps changed %d times, settings %s", n - 4 - i0, changes, sorted(seen))
    assert n - i0 > 1500 and changes > 200 and len(seen) >= 5


async def self_tuning_short(b: Bench) -> None:
    """A shorter bring-up that passes through many settings."""
    b.set(taps=pack((0, 0, 0, 64, 0, 0, 0, 0, 0, 0, 0, 0), 8), d1=0)
    await b.load()
    await b.blocks(20)
    b.gains(BB)
    await b.blocks(400)
    b.gains(MM)
    for ffe, dfe, mu, blocks in ((1, 0, 7, 300), (1, 1, 7, 300), (0, 1, 5, 100), (0, 0, 5, 50), (1, 1, 8, 300)):
        b.set(run_ffe=ffe, run_dfe=dfe, mu=mu)
        await b.blocks(blocks)
    b.set(levels03=0)
    await b.blocks(20)
    b.set(pam4=1, mu=9)
    b.gains(MM, pam4=True)
    await b.blocks(300)


async def tune_by_registers(b: Bench, csr: PhyCsr, ctle: int) -> dict[str, int]:
    """The bring-up of self_tuning, done only with register accesses: what the firmware will do (PH5)."""
    d = b.dut

    async def ctrl(**f: int) -> None:
        await csr.write("rx_ctrl", **f)

    async def gain_loop() -> None:
        await ctrl(run_agc=1)
        await csr.settle()
        await b.blocks(3 * rx.AGC_WINDOW)
        for _ in range(140):
            if (await csr.read("rx_status"))["agc_settled"]:
                break
            await b.blocks(rx.AGC_WINDOW)
        else:
            raise AssertionError("gain loop did not settle")
        await ctrl(run_agc=0)

    await csr.write("rx_start", ctle=ctle, d1=0, vga=0)
    await csr.write_taps((0, 0, 0, 64, 0, 0, 0, 0, 0, 0, 0, 0))
    await csr.write("agc_hi", total=rx.AGC_HI_NRZ)
    await csr.write("agc_lo", total=rx.AGC_LO_NRZ)
    await csr.write("rx_cmd", load=1)
    await csr.settle()
    assert await csr.read_taps() == [0, 0, 0, 64] + [0] * 8
    await gain_loop()
    await ctrl(det=BB, kp=link.BB_GAIN[0], ki=link.BB_GAIN[1], beta=link.BETA)
    await b.blocks(link.T_LOCK)
    await gain_loop()
    await ctrl(det=MM, kp=link.MM_GAIN_NRZ[0], ki=link.MM_GAIN_NRZ[1], run_ffe=1, run_dfe=1, mu=7)
    await b.blocks(link.T_NRZ)
    b.set(levels03=0)                                      # the partner goes on with PAM4 data
    await b.blocks(20)
    await ctrl(pam4=1, kp=link.MM_GAIN[0], ki=link.MM_GAIN[1], mu=9)
    await b.blocks(link.T_PAM4)
    await ctrl(mu=11, stable=1)
    await csr.write("eye_ctrl", len=9, off=20)
    await csr.write("rx_cmd", eye_start=1)
    for _ in range(100):
        await b.blocks(32)
        if (await csr.read("rx_status"))["eye_done"]:
            break
    else:
        raise AssertionError("the eye measurement does not end")
    out = await csr.read("rx_now")
    out["rms"] = np.sqrt(((await csr.read("eye_mse_lo"))["mse"] | (await csr.read("eye_mse_hi"))["mse"] << 32) / 2 ** 14)
    out["eye"] = min([sum((await csr.read(f"eye{i}")).values()) for i in range(3)])
    out["freq"] = (await csr.read("cdr_freq"))["integ"] / (1 << 24) / 64 / 32 * 1e6
    out["taps"] = await csr.read_taps()
    return out


@cocotb.test()
async def tuned_by_registers(dut):
    b = Bench(dut)
    csr = PhyCsr(dut, dut.csr_clk)
    clk = Clock(dut.csr_clk, 4_000, unit="ps")               # 250 MHz, no relation to the receiver clock
    clk.start()
    for name, ppm in (("medium", 300.0), ("long", -600.0)):
        csr.shadow = dict.fromkeys(csr.shadow, 0)            # the reset of the bench resets the registers too
        await b.start("64", name, ppm=ppm, use_csr=1)
        dut.rx_rst_n.value = 1
        r = await tune_by_registers(b, csr, SETUP["64", name][0])
        e, n = await b.count(2500)
        dut._log.info("%s: %d errors in %d, VGA %d, taps %s d1 %d, rms error %.2f, eye %d, loop at %.1f ppm", name, e, n,
                      r["vga"], r["taps"], r["d1"], r["rms"], r["eye"], r["freq"])
        assert e == 0 and r["rms"] < 5.5 and r["eye"] > 0.3 * 64 and r["freq"] == pytest.approx(-ppm, abs=25)


CASES = ("bit_exact", "front_end_matches_python", "lock_and_no_errors", "ber_target_a", "ber_target_b",
         "error_rate_like_python", "sj_mask_low", "sj_mask_high", "other_rates", "lost_signal_and_holdover",
         "adapts_from_reset", "taps_match_python", "tuned_by_registers", "lock_from_every_phase", "gain_from_both_ends")


@pytest.mark.parametrize("case", CASES)
def test_phy_rx_lane(case):
    table = REPO_ROOT / "build" / "phy" / f"step_tables.{case}.{os.getpid()}.hex"
    table.parent.mkdir(parents=True, exist_ok=True)
    channel.write_tables(table)
    try:
        run_cocotb("dv/phy/tb_phy_rx_lane.f", "tb_phy_rx_lane", "dv.test.phy.test_phy_rx_lane", testcase=case,
                   expect_tests=1, build_args=["-O3", "--timing", "--assert"], defines={"P6_CHECKS": 1},
                   plusargs=[f"+phy_tables={table}", f"+phy_dump={DUMP}"])
    finally:
        table.unlink()
