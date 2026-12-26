"""The C firmware on the host (fw/, built with gcc) against the Python reference dv/phy/firmware_model.py.

Both run against the same imitation of a PHY Lane (dv/phy/fake_lane.py), with requests of the MAC, Electrical Idle and
RxStandby at random moments. They must make the same accesses, in the same order, at the same times.

  test_same_accesses   40 random stories, one Lane; every sequence completes and is interrupted many times
  test_lanes           16 Lanes with different stories on one CPU: each makes the accesses it would make alone
  test_slow_cpu        a CPU that needs time for each access: 16 Lanes train and evaluate at once, within the limits
  test_lane_without_lock   one of 4 Lanes never locks: it is never reported as trained, starts again and again with each
                       CTLE setting, and the other Lanes train and evaluate within the limits on a slow CPU
  test_math            square root and figure of merit against Python
"""

from __future__ import annotations

import collections
import math
import os
import random

from dv.phy.csr import registers
from dv.phy.fake_lane import FakeLane, run_python
from dv.phy.firmware_c import M32, HostFirmware, build
from refmodel.phy import rx

SEED = int(os.environ.get("SEED", "1"))


def run_c(seeds: list[int], t0: int) -> tuple[list[FakeLane], list]:
    lanes = [FakeLane(s, t0) for s in seeds]

    def sleep(ns: int) -> None:
        for lane in lanes:
            lane.sleep(ns)

    fw = HostFirmware(len(lanes), lambda l, a: lanes[l].read(a), lambda l, a, v: lanes[l].write(a, v),
                      lambda: lanes[0].t, sleep)
    end = max(lane.end for lane in lanes)
    while lanes[0].t < end:
        ns = fw.poll()
        if ns:
            sleep(ns)
    states = [fw.state(l) for l in range(len(lanes))]
    fw.close()
    return lanes, states


def compare(name: str, py: FakeLane, c: FakeLane) -> None:
    """At the end of the story the C run stops at once, the Python run after the sequence that runs then."""
    for i, (a, b) in enumerate(zip(py.log, c.log)):
        assert a == b, f"{name}, access {i}: Python {a}, C {b}"
    last = py.end - py.t0 - 1_000
    assert sum(x[0] < last for x in py.log) == sum(x[0] < last for x in c.log) > 0, name


def test_same_accesses():
    print("SEED", SEED)
    total: collections.Counter = collections.Counter()
    for k in range(40):
        # some stories cross the wrap of the 32-bit time
        t0 = (1 << 32) - 50_000 if k % 4 == 0 else 1_000 * k
        py, fw = run_python(1000 * SEED + k, t0)
        (c,), (state,) = run_c([1000 * SEED + k], t0)
        compare(f"story {k}", py, c)
        total.update(py.done)
        total.update({n: len(v) for n, v in fw.times.items()})
        total["stopped"] += state.stopped
        total["accesses"] += len(c.log)
    print(dict(total))
    for name, least in (("cal", 100), ("train", 80), ("to_pam4", 15), ("evaluate", 20), ("retrain", 5), ("eq_end", 5),
                        ("stopped", 60), ("train failed", 5)):
        assert total[name] >= least, (name, dict(total))


def test_lanes():
    seeds = [1000 * SEED + 500 + k for k in range(16)]
    lanes, _ = run_c(seeds, 5_000)
    for k, (seed, c) in enumerate(zip(seeds, lanes)):
        compare(f"Lane {k}", run_python(seed, 5_000)[0], c)


class DeafLane(FakeLane):
    """A Lane that never locks: every rms error is above the limit of the training."""

    def read(self, addr: int) -> int:
        if self.addr[addr] == "eye_mse_lo":
            self.mse = 40 ** 2 * (32 << self.eye_len)
            self.log.append((self.t - self.t0, "R", "eye_mse_lo", self.mse))
            return self.mse
        return super().read(addr)


def slow_cpu(access_ns: int, n: int, deaf: int | None = None) -> tuple[float, float]:
    """All Lanes get the same requests: 64 GT/s, PAM4, one evaluation. Longest training and evaluation in ns, without
    the Lane `deaf`, which never locks."""
    lanes = [DeafLane(7, 0) if k == deaf else FakeLane(7, 0) for k in range(n)]
    for lane in lanes:
        lane.best_ctle = 9
        lane.st.update(cal=1, rate=5, p0=1, standby=1)
        lane.story = [(50_000, 0, "signal", dict(standby=0, rx_idle=0))]

    def spend(ns: int) -> None:
        while ns > 0:
            for lane in lanes:
                lane.sleep(min(ns, 400))
            ns -= 400

    def read(l: int, a: int) -> int:
        spend(access_ns)
        return lanes[l].read(a)

    def write(l: int, a: int, v: int) -> None:
        spend(access_ns)
        lanes[l].write(a, v)

    fw = HostFirmware(n, read, write, lambda: lanes[0].t, spend)
    good = [l for l in range(n) if l != deaf]

    def until(cond, limit: float) -> float:
        t0 = lanes[0].t
        while not cond():
            ns = fw.poll()
            if ns:
                spend(ns)
            assert lanes[0].t - t0 < limit
        return lanes[0].t - t0

    until(lambda: lanes[0].t > 50_000 and all(lane.done["cal"] for lane in lanes), 5_000_000)
    train = until(lambda: all(fw.state(l).trained for l in good), 24_000_000)
    for lane in lanes:
        lane.st["restricted"] = 0
    until(lambda: all(fw.state(l).pam4 for l in good), 24_000_000)
    for lane in lanes:
        lane.st.update(eval=1, eval_seq=1, eq=1)
    evaluate = until(lambda: all(lanes[l].done["eval"] for l in good), 24_000_000)
    if deaf is not None:
        until(lambda: fw.state(deaf).attempt >= 6, 24_000_000)
        st, log = fw.state(deaf), lanes[deaf].log
        assert not st.trained and not lanes[deaf].done["eval"]
        stable = registers()["rx_ctrl"][1]["stable"][0]
        assert not any(op == "W" and name == "rx_ctrl" and v >> stable & 1 for _, op, name, v in log)     # RxValid
        ctle = [v >> 16 & 15 for _, op, name, v in log if op == "W" and name == "rx_start"]
        assert [c for i, c in enumerate(ctle) if i == 0 or c != ctle[i - 1]][-6:-1] in ([9, 5, 1, 9, 5], [5, 1, 9, 5, 1],
                                                                                       [1, 9, 5, 1, 9]), ctle
    fw.close()
    return train, evaluate


def test_slow_cpu():
    for n in (1, 4, 16):
        for access_ns in (12, 200, 400, 1000):
            train, evaluate = slow_cpu(access_ns, n)
            print(f"{n} Lanes, {access_ns} ns per access: training {train / 1000:.0f} us, evaluation {evaluate / 1000:.0f} us")
            if access_ns <= 400:
                assert evaluate < 2_000_000 / 2 and train < 12_000_000 / 2          # half of the limits (§4.2.7.4.2)


def test_lane_without_lock():
    for deaf in range(4):
        train, evaluate = slow_cpu(400, 4, deaf)
        assert evaluate < 2_000_000 / 2 and train < 12_000_000 / 2                   # half of the limits (§4.2.7.4.2)


def test_math():
    lib = build()
    rng = random.Random(SEED)
    values = [0, 1, 2, 3, 4, (1 << 64) - 1, (1 << 46) - 1] + [n * n + d for n in (5, 1000, M32) for d in (-1, 0)]
    values += [rng.getrandbits(rng.randint(1, 64)) for _ in range(5000)]
    for v in values:
        assert lib.phy_isqrt(v) == math.isqrt(v), v
    for pam4 in (True, False):
        for rms64 in range(0, 1400):
            assert lib.phy_figure_of_merit(rms64, pam4) == rx.figure_of_merit(rms64, pam4), (rms64, pam4)
