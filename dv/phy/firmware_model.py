"""What the PHY firmware does, in Python, with register accesses only (dv/phy/csr.py). One object per Lane.

This is the reference for the C firmware (PH5): the same sequences, constants and order (docs/design/phy_seq.md).

  main loop   polls pipe_status; calibration requests first, then the receiver, then evaluations and trainings
  calibrate   settings for the new rate into the registers; the receiver takes them when its reset ends
  train       gain, bang-bang lock, gain again, LMS, choice of the CTLE setting; then PAM4 once the partner sends it
  evaluate    start from the taps and gain of the training, gain loop and LMS on the partner's new setting, eye
              measurement, figure of merit
Equalization mode, from the training until RxEqInProgress ends: when the partner changes its preset, the PAM4 decisions
go wrong for a while. With the normal integral gain the clock recovery then loses the frequency and slips. So the
frequency is held (KI_EQ), and each evaluation starts from the taps, gain and frequency of the training instead of what
the preset before has left.
Every wait looks at pipe_status: a new calibration, RxStandby, Electrical Idle or the end of the evaluation stops it.
"""

from __future__ import annotations

import math

from dv.phy.csr import PhyCsr
from refmodel.phy import link, rx

OFF, BB, MM = 0, 1, 2
BLOCK_NS = {0: 13, 4: 1, 5: 1}                  # 32 symbols
CTLE_STARTS = (9, 5, 1)                               # one per attempt of the training
LOCK_POINTS = (4, -2, -2)                             # beta of the Mueller-Müller detector, one per attempt
SHORT_CTLE, SHORT_POINT = 5, 0                        # beta when the first attempt ends at this CTLE setting or lower
RELEARN = 4                                           # ADC offset found, 1/16 LSB: learn the taps again
TRAIN_LIMIT = 20 * 64                                 # rms error, 1/64: a good receiver has 4 to 9, a lost clock 31 or more
MAIN_ONLY = (0, 0, 0, 64, 0, 0, 0, 0, 0, 0, 0, 0)
T_LOCK, T_LMS, T_CTLE, T_PAM4 = 600, 2500, 700, 2500                    # blocks
T_EVAL_GAIN, T_EVAL_LMS, T_EVAL_FINE = 1800, 3500, 2000
FOLLOW_LIMIT = 9 * 64                                  # PAM4, rms error in 1/64: above it the preset has changed
EVAL_TRIES = 2                                        # the sign-sign LMS ends in a worse place now and then
KI_EQ = 1                                             # frequency nearly fixed while the partner changes presets
FREQ_READS = 16                                       # the frequency register moves by some ppm: average
EQ_END_NS = 2_000_000                                 # no evaluation for this long: equalization is over
CHECK_NS, IDLE_NS = 400, 100                          # longest time without a look at pipe_status; main loop
EYE_LEN, EYE_LEN_EVAL = 9, 11                         # 512 blocks; 2048 for a figure of merit


class Stop(Exception):
    """The state of the PIPE interface changed: leave the sequence."""


class SimTime:
    """Time of the simulation. The comparison with the C firmware uses its own clock instead."""

    @staticmethod
    async def sleep(ns: float) -> None:
        from cocotb.triggers import Timer
        await Timer(ns, unit="ns")

    @staticmethod
    def now() -> float:
        from cocotb.utils import get_sim_time
        return get_sim_time("ns")


class PhyFirmware:
    def __init__(self, csr: PhyCsr, log=lambda *a: None, time=SimTime):
        self.csr, self.log, self.time = csr, log, time
        self.rate = 0
        self.trained = False          # the receiver works at this rate
        self.pam4 = False
        self.attempt = 0              # number of the training attempt at this rate
        self.ctle = CTLE_STARTS[0]
        self.offset = 0               # of this ADC: kept over rate changes
        self.following = False
        self.seq = None               # number of the evaluation in progress
        self.good = None              # taps, d1, gain at the end of the training
        self.eq_since = None          # equalization mode: time of the last evaluation or training
        self.eq_seen = False          # RxEqInProgress was 1
        self.times: dict[str, list[float]] = {}
        self.stopped = 0
        self.stop = False             # ends run() after the step in progress

    async def status(self) -> dict[str, int]:
        return await self.csr.read("pipe_status")

    async def eval_seq(self) -> int:
        return (await self.csr.read("pipe_eval"))["seq"]

    async def check(self) -> None:
        """Raises Stop if the sequence that runs makes no sense any more."""
        st = await self.status()
        if st["cal"] or st["standby"] or st["rx_idle"] or not st["p0"]:
            raise Stop
        if self.following and st["eval"]:
            raise Stop
        if self.seq is not None and not (st["eval"] and await self.eval_seq() == self.seq):
            raise Stop

    async def wait(self, blocks: int) -> None:
        end = self.time.now() + blocks * BLOCK_NS[self.rate]
        while (left := end - self.time.now()) > 0:
            await self.time.sleep(min(left, CHECK_NS))
            await self.check()

    async def ctrl(self, **fields: int) -> None:
        await self.csr.write("rx_ctrl", **fields)

    # ------------------------------------------------------------------ sequences
    async def start_values(self) -> None:
        """Receiver off, and the start values of the rate in the registers."""
        self.pam4, self.eq_since, self.ctle = False, None, CTLE_STARTS[self.attempt % len(CTLE_STARTS)]
        c = self.csr
        await self.ctrl(det=OFF, pam4=0, run_ffe=0, run_dfe=0, run_agc=0, stable=0, mu=0, kp=0, ki=0,
                        beta=LOCK_POINTS[self.attempt % len(LOCK_POINTS)])
        await c.write_taps(MAIN_ONLY)
        await c.write("rx_start", d1=0, vga=0, ctle=self.ctle if self.rate else 0)
        await c.write("rx_freq", integ=0)
        await c.write("agc_hi", total=rx.AGC_HI_NRZ)
        await c.write("agc_lo", total=rx.AGC_LO_NRZ)
        await c.write("eye_ctrl", len=EYE_LEN, off=16)

    async def calibrate(self, rate: int) -> None:
        """Before PhyStatus: nothing can be measured yet, the partner does not send."""
        self.rate, self.trained, self.attempt = rate, False, 0
        await self.start_values()

    async def gain(self) -> None:
        await self.ctrl(run_agc=1)
        await self.wait(3 * rx.AGC_WINDOW)
        for _ in range(140):
            if (await self.csr.read("rx_status"))["agc_settled"]:
                break
            await self.wait(rx.AGC_WINDOW)
        await self.ctrl(run_agc=0)

    async def measure(self, length: int = EYE_LEN) -> int:
        """rms error of the slicer in 1/64, over 2^length blocks."""
        await self.csr.write("eye_ctrl", len=length)
        await self.csr.write("rx_cmd", eye_start=1)
        while not (await self.csr.read("rx_status"))["eye_done"]:
            await self.wait(64)
        mse = (await self.csr.read("eye_mse_lo"))["mse"] | (await self.csr.read("eye_mse_hi"))["mse"] << 32
        return math.isqrt((mse << 12) // (32 << length))

    async def trim(self) -> int:
        """ADC offset, from the mean error of the last measurement (EYE_LEN). Both error and offset are seen through the
        sum of the taps. Half an LSB of offset costs up to half of the figure of merit."""
        gain = max(sum(await self.csr.read_taps()), 16) << EYE_LEN
        err = (await self.csr.read("eye_sum"))["err"]
        old = self.offset
        self.offset = max(-127, min(127, self.offset - (8 * err + gain) // (2 * gain)))          # 1/16 LSB
        await self.csr.write("rx_start", offset=self.offset)
        return self.offset - old

    async def train(self) -> None:
        """Two levels: NRZ rates, and TS0 at 64 GT/s. One attempt; `trained` tells if it worked.

        With much more CTLE than the channel needs, the Mueller-Müller detector has no stable point and the frequency
        runs away. The error shows it; the next attempt starts with a lower setting.
        """
        await self.start_values()                          # also after a training that was stopped, or a lost signal
        await self.csr.write("rx_cmd", load=1)
        if self.rate == 0:                                 # no equalizer at 2.5 GT/s
            await self.ctrl(det=BB, kp=link.BB_GAIN[0], ki=link.BB_GAIN[1])
            await self.wait(200)
        else:
            await self.gain()
            await self.ctrl(det=BB, kp=link.BB_GAIN[0], ki=link.BB_GAIN[1])
            await self.wait(T_LOCK)
            await self.gain()
            await self.ctrl(det=MM, kp=link.MM_GAIN_NRZ[0], ki=link.MM_GAIN_NRZ[1], run_ffe=1, run_dfe=1, mu=7)
            await self.wait(T_LMS)
            if not await self.sweep():
                self.log("no lock from CTLE %d", self.ctle)
                self.attempt += 1
                return
        if self.rate != 0:
            await self.eq_mode()
        await self.ctrl(stable=1)
        self.trained = True

    async def load(self, good: tuple) -> None:
        """Taps, d1, gain and frequency read before, back into the receiver."""
        taps, now, freq = good
        await self.csr.write("rx_freq", integ=freq)
        await self.csr.write_taps(taps)
        await self.csr.write("rx_start", d1=now["d1"], vga=now["vga"])
        await self.csr.write("rx_cmd", load=1)

    async def values(self) -> tuple:
        return await self.csr.read_taps(), await self.csr.read("rx_now"), (await self.csr.read("cdr_freq"))["integ"]

    async def sweep(self) -> bool:
        """CTLE setting with the smallest error; False if the receiver does not work. From the first setting outwards; the LMS follows each step.

        A direction ends when the error is 1.5 times the best one: far from the right setting the eye closes, the LMS
        goes wrong and does not come back. The other direction then starts again from the taps of the first setting.
        """
        err = await self.measure()
        if err > TRAIN_LIMIT:
            return False
        if abs(await self.trim()) >= RELEARN:              # what the LMS has learned with an offset is not good
            _, now, freq = await self.values()
            await self.load((MAIN_ONLY, {"d1": 0, "vga": now["vga"]}, freq))
            await self.wait(T_LMS)
        err = await self.measure()                         # without the offset: the errors are compared
        start, first = self.ctle, await self.values()
        seen = {start: err}
        best = (err, start, first)
        for way in (range(start + 2, 16, 2), range(start - 2, 0, -2)):
            await self.load(first)
            for setting in way:
                await self.csr.write("rx_start", ctle=setting)
                await self.wait(T_CTLE)
                seen[setting] = err = await self.measure()
                if err < best[0]:
                    best = (err, setting, await self.values())
                if 2 * err > 3 * best[0]:
                    break
        self.ctle = best[1]
        await self.csr.write("rx_start", ctle=self.ctle)
        await self.load(best[2])
        if self.ctle <= SHORT_CTLE and self.attempt % len(LOCK_POINTS) == 0:
            # A channel with little loss leaves a small post-cursor h(+1): with the lock point of a long channel the
            # receiver samples too early, on the slope. Not during the sweep: the errors would no longer compare.
            await self.ctrl(beta=SHORT_POINT)
            await self.wait(T_LMS)
        await self.wait(T_CTLE)
        await self.measure()
        await self.trim()
        self.log("CTLE sweep %s -> %d", dict(sorted(seen.items())), self.ctle)
        return best[0] <= TRAIN_LIMIT                      # the lock can also be lost while the taps are learned again

    async def to_pam4(self) -> None:
        await self.ctrl(pam4=1, kp=link.MM_GAIN[0], ki=KI_EQ, mu=9, run_ffe=1, run_dfe=1)
        self.pam4 = True
        await self.csr.write("agc_hi", total=rx.AGC_HI)
        await self.csr.write("agc_lo", total=rx.AGC_LO)
        await self.wait(T_PAM4)
        await self.ctrl(mu=11)

    async def eq_mode(self) -> None:
        """End of the training: keep the values of now as the start of every evaluation, and hold the frequency.

        This must be done before the MAC can know that the receiver works: from then on the partner may go on to PAM4
        and change its preset at any time. No LMS until PAM4 is announced: two-level errors would spoil the taps.
        """
        taps, now, _ = await self.values()
        freq = 0
        for _ in range(FREQ_READS):
            freq += (await self.csr.read("cdr_freq"))["integ"]
            await self.wait(50)
        self.good = (taps, now, freq // FREQ_READS)
        await self.ctrl(mu=11, ki=KI_EQ, **({"run_ffe": 0, "run_dfe": 0} if self.rate == 5 else {}))
        await self.load(self.good)
        self.eq_since, self.eq_seen = self.time.now(), False

    async def adapt(self) -> None:
        """From the values of the training to the preset the partner sends now."""
        await self.load(self.good)
        await self.ctrl(ki=KI_EQ, mu=9, run_agc=1)
        await self.wait(T_EVAL_GAIN)
        await self.ctrl(mu=7, run_agc=0)
        await self.wait(T_EVAL_LMS)

    async def follow(self) -> None:
        """Equalization mode, no evaluation: the partner may change its preset at any time, and the MAC must read its answer.

        The last request of the MAC (the best preset again) comes without an evaluation.
        """
        self.following = True
        try:
            await self.ctrl(mu=8, run_agc=1)
            if await self.measure() > (FOLLOW_LIMIT if self.pam4 else TRAIN_LIMIT):
                await self.adapt()
        finally:
            self.following = False

    async def eq_end(self) -> None:
        """The preset stays from now on: finer steps, then the normal gains."""
        self.eq_since = None
        await self.ctrl(ki=(link.MM_GAIN if self.pam4 else link.MM_GAIN_NRZ)[1], mu=10, run_agc=0)
        self.following = True
        try:
            await self.wait(T_EVAL_FINE)
        finally:
            self.following = False
        await self.ctrl(mu=11)

    async def evaluate(self, seq: int) -> None:
        self.seq = seq
        if self.eq_since is None:                          # equalization once more: hold the frequency again
            self.eq_seen = False
        self.eq_since = self.time.now()
        try:
            best = None
            for _ in range(EVAL_TRIES):
                await self.adapt()
                await self.ctrl(mu=10)                     # small steps: the taps move less during the measurement
                await self.wait(T_EVAL_FINE)
                rms64 = await self.measure(EYE_LEN_EVAL)
                if best is None or rms64 < best[0]:
                    best = (rms64, await self.values())
            if rms64 != best[0]:
                await self.load(best[1])
            fom = rx.figure_of_merit(best[0], self.pam4)
            await self.csr.write("pipe_fom", value=fom, seq=seq)
            await self.csr.write("pipe_cmd", fom=1)
            await self.ctrl(mu=11)
            self.eq_since = self.time.now()
        finally:
            self.seq = None

    # ------------------------------------------------------------------ main loop
    async def step(self) -> bool:
        """One look at the requests. True if there was something to do."""
        st = await self.status()
        t0 = self.time.now()
        name = None
        try:
            if st["cal"]:
                name = "calibrate"
                await self.calibrate(st["rate"])
                await self.csr.write("pipe_cmd", cal_done=1)
            elif st["standby"] or st["rx_idle"] or not st["p0"]:
                if self.trained and st["rx_idle"]:           # the signal is gone: RxValid 0, start again when it is back
                    self.trained = False
                    await self.start_values()
            elif not self.trained:
                name = "train"
                await self.train()
                name = "train" if self.trained else "train failed"
            elif self.rate == 5 and not self.pam4 and not st["restricted"]:
                name = "to_pam4"
                await self.to_pam4()
            elif st["eval"] and self.rate != 0:              # RxEqEval does not exist at 2.5 GT/s (PIPE Table 7-8)
                name = "evaluate"
                await self.evaluate(await self.eval_seq())
            elif st["train"]:
                name = "retrain"
                await self.ctrl(mu=8)
                await self.wait(T_EVAL_LMS)
                await self.ctrl(mu=11)
                await self.csr.write("pipe_train", seq=st["train_seq"])
                await self.csr.write("pipe_cmd", train_done=1)
            elif self.eq_since is not None:
                self.eq_seen |= bool(st["eq"])
                if (self.eq_seen and not st["eq"]) or t0 - self.eq_since > EQ_END_NS:
                    name = "eq_end"
                    await self.eq_end()
                elif self.rate == 4 or self.pam4:
                    name = "follow"
                    await self.follow()
        except Stop:
            self.stopped += 1
            if self.trained:                                 # an evaluation or RxEqTraining: back to slow tracking
                await self.ctrl(run_agc=0, mu=11)
            self.log("firmware: %s stopped at rate %d", name, self.rate)
            return True
        if name:
            self.times.setdefault(name, []).append(self.time.now() - t0)
        return name is not None

    async def run(self) -> None:
        while not self.stop:
            if not await self.step():
                await self.time.sleep(IDLE_NS)
