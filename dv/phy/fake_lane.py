"""Imitation of a PHY Lane for tests of the firmware without a simulator.

A register file whose answers depend on time and on what was written before, with requests of the MAC, Electrical Idle
and RxStandby at random moments. `log` holds every access: (time, "R" or "W", register, value).
"""

from __future__ import annotations

import collections
import random

from dv.phy.csr import PhyCsr, registers
from dv.phy.firmware_model import IDLE_NS, PhyFirmware

M32 = 0xFFFFFFFF


class FakeLane:
    """Registers of one Lane. The story (what the MAC and the partner do, and when) comes from the seed."""

    def __init__(self, seed: int, t0: int):
        self.t = t0                                       # ns
        self.t0 = t0
        self.rng = random.Random(seed)                    # used in the order of the accesses
        self.log: list[tuple] = []
        self.addr = {a: n for n, (a, _) in registers().items()}
        self.st = dict(eval=0, restricted=1, train=0, cal=1, p0=0, standby=0, rx_idle=1, rate=0, eval_seq=0, train_seq=0,
                       eq=0)
        self.eye_end = self.gain_end = None
        self.ctle = self.eye_len = self.train_answer = 0
        self.best_ctle = self.rng.randrange(1, 16)
        self.done: collections.Counter = collections.Counter()
        self.story = sorted(self._story(random.Random(seed + 1)))

    def _story(self, rng: random.Random) -> list[tuple[int, int, str, dict]]:
        out, t, n = [], self.t0 + 1_000, 0

        def at(what: str, **change: int) -> None:
            nonlocal n
            out.append((t, n, what, change))
            n += 1

        at("p0", p0=1, rx_idle=0)
        for _ in range(rng.randint(3, 7)):
            t += rng.choice((300, 4_000, 20_000, 60_000))
            rate = rng.choice((0, 4, 5, 5, 5))
            at("rate", cal=1, rate=rate, standby=1, rx_idle=1, restricted=int(rate == 5), eq=0, eval=0)
            t += rng.randint(500, 3_000)
            at("listen", standby=0)
            t += rng.randint(0, 2_000)
            at("signal", rx_idle=0)
            t += rng.choice((2_000, 9_000, 45_000, 45_000))
            at("pam4", restricted=0)
            t += rng.choice((200, 5_000))
            for _ in range(rng.randint(0, 6)):
                what = rng.choice(("eval", "eval", "eval", "train", "idle", "standby", "power"))
                if what == "eval":
                    at("eval", eval=1, eq=1, eval_seq=-1)          # -1: the next number
                    t += rng.choice((900, 8_000, 40_000, 40_000))
                    at("eval end", eval=0)
                elif what == "train":
                    at("train", train=1, train_seq=-1)
                    t += rng.choice((1_500, 8_000))
                    at("train end", train=0)
                elif what == "idle":
                    at("idle", rx_idle=1)
                    t += rng.randint(100, 3_000)
                    at("signal", rx_idle=0)
                    t += rng.choice((5_000, 45_000))
                elif what == "standby":
                    at("standby", standby=1)
                    t += rng.randint(100, 3_000)
                    at("listen", standby=0)
                else:
                    at("P1", p0=0)
                    t += rng.randint(100, 3_000)
                    at("P0", p0=1)
                t += rng.randint(100, 3_000)
            if rng.random() < 0.7:
                at("eq end", eq=0)
                t += 5_000
                if rng.random() < 0.5:                             # equalization once more at the same rate
                    at("eval again", eval=1, eq=rng.getrandbits(1), eval_seq=-1)    # RxEqInProgress may be missing
                    t += rng.choice((900, 40_000, 40_000))
                    at("eval end", eval=0)
                    t += 3_000
                    at("eq end", eq=0)
                    t += 5_000
            elif rng.random() < 0.3:
                t += 2_100_000                                     # equalization mode ends by time
        self.end = t + 60_000
        return out

    def sleep(self, ns: int) -> None:
        assert 0 < ns <= 400
        self.t += ns
        while self.story and self.story[0][0] <= self.t:
            _, _, _, change = self.story.pop(0)
            change = {k: (self.st[k] + 1) % 4096 if v == -1 else v for k, v in change.items()}
            self.st.update(change)

    def read(self, addr: int) -> int:
        name = self.addr[addr]
        v = 0
        if name == "pipe_status":
            f = registers()[name][1]
            v = sum(self.st[k] << f[k][0] for k in self.st if k != "eval_seq")
        elif name == "pipe_eval":
            v = self.st["eval_seq"]
        elif name == "rx_status":
            v = int(self.eye_end is not None and self.t >= self.eye_end) << 1 | int(self.rng.random() < 0.3) << 2
        elif name == "eye_mse_lo":
            rms = 4 + abs(self.ctle - self.best_ctle) * self.rng.uniform(0.2, 1.5) + self.rng.random()
            if self.rng.random() < 0.05:
                rms = self.rng.uniform(256.01, 256.3)       # just above 2^32 at length 11: small without the upper register
            elif self.rng.random() < 0.1:
                rms = self.rng.uniform(19.95, 20.5)                # near the limit of a lock
            self.mse = int(rms ** 2 * (32 << self.eye_len))
            v = self.mse & M32
        elif name == "eye_mse_hi":
            v = self.mse >> 32
        elif name == "eye_sum":
            v = int(self.rng.uniform(-1, 1) ** 3 * (40 << 5 + self.eye_len)) & 0xFFFFFFF
        elif name.startswith("rx_taps_now") or name in ("rx_now", "cdr_freq"):
            v = self.rng.getrandbits({"rx_now": 22, "cdr_freq": 27}.get(name, 32))
        else:
            raise AssertionError(f"read of {name}")
        self.log.append((self.t - self.t0, "R", name, v))
        return v

    def write(self, addr: int, v: int) -> None:
        name = self.addr[addr]
        self.log.append((self.t - self.t0, "W", name, v))
        if name == "rx_start":
            self.ctle = v >> 16 & 15
        elif name == "eye_ctrl":
            self.eye_len = v & 15
        elif name == "rx_cmd" and v & 2:
            self.eye_end = self.t + (1 << self.eye_len)
        elif name == "pipe_train":
            self.train_answer = v & 0xFFF
        elif name == "pipe_cmd":
            for bit, key in ((1, "eval"), (2, "train"), (4, "cal")):
                if v & bit and (key != "train" or self.train_answer == self.st["train_seq"]):
                    self.done[key] += 1
                    self.st[key] = 0


class FakeCsr(PhyCsr):
    def __init__(self, lane: FakeLane):
        self.lane, self.shadow = lane, {name: 0 for name in registers()}

    async def _access(self, wr: int, addr: int, data: int) -> int:
        if wr:
            self.lane.write(addr, data)
            return 0
        return self.lane.read(addr)


class FakeTime:
    def __init__(self, lane: FakeLane):
        self.lane = lane

    async def sleep(self, ns: float) -> None:
        self.lane.sleep(int(ns))

    def now(self) -> int:
        return self.lane.t


def run_python(seed: int, t0: int) -> tuple[FakeLane, PhyFirmware]:
    lane = FakeLane(seed, t0)
    fw = PhyFirmware(FakeCsr(lane), time=FakeTime(lane))

    async def loop() -> None:
        while lane.t < lane.end:
            if not await fw.step():
                await fw.time.sleep(IDLE_NS)

    try:
        loop().send(None)                                 # nothing in it waits for a simulator: one send runs it all
    except StopIteration:
        return lane, fw
    raise AssertionError("the firmware waits for something else than FakeTime")
