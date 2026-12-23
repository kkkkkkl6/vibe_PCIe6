"""Link channel model: the wires between two ports, with the impairments a real board has.

Two sides, "a" and "b". Side a lane i connects to side b lane i, or to lane n-1-i when the
channel is built with lane reversal (n = number of connected lanes = min(lanes_a, lanes_b)).

Per wire and direction:
  skew     extra delay in UI (bit times), so lanes arrive at different times (§4.2.5.12)
  invert   D+ and D- swapped: every bit flipped (§4.2.5.5)
  ber      random bit errors at this bit error rate
  fber     first bit error rate: errors that start a burst, as a receiver with a DFE makes them (§4.2.3.1.4 note).
           At 64 GT/s the error moves the PAM4 level by one, and in each following UI it goes on with probability
           `burst`, with the opposite sign; it ends where the level cannot move. Below 64 GT/s: flipped bits
Lanes with no wire report "no receiver" to receiver detection and see Electrical Idle.

Bits are moved as (bits, valid, n) with bit 0 first; valid = 0 means Electrical Idle. At 64 GT/s two bits are one
PAM4 level, and inverted wires turn level L into 3 - L. Each end has its own line rate: a wire keeps line time
(rates.py), so the delay in ns stays the same at every rate, and a receiver at another rate than the bits on the
wire sees activity with random contents.
"""

from __future__ import annotations

import math
import random
from collections import deque
from dataclasses import dataclass, field
from typing import Callable

from .eqtab import PRESET_24
from .rates import BIT_UNITS, R2G5, R64G, TICK_UNITS


class _Wire:
    __slots__ = ("flip_once", "segs", "credit", "spare", "invert", "ber", "underflows", "bit_errors", "fber", "burst",
                 "gap", "err", "bursts")

    def __init__(self, delay_ui: int, invert: bool, ber: float) -> None:
        # pieces sent at one rate: [rate, bits, valid, number of bits]; the delay is a run of idle bits at the front
        self.segs: deque[list[int]] = deque([[R2G5, 0, 0, delay_ui]])
        self.credit = 0        # units taken from the wire that the receiver has not been given yet
        self.spare = 0         # the same, less than one bit (or PAM4 level): kept for the next rate change
        self.invert = invert
        self.ber = ber
        self.flip_once = False          # tests: flip one bit of the next word
        self.underflows = 0
        self.bit_errors = 0
        self.fber = 0.0
        self.burst = 0.0
        self.gap = -1          # valid bits until the next first error; -1: not drawn yet
        self.err = 0           # error of the last UI if the burst goes on (level change; NRZ: 1), else 0
        self.bursts = 0

    def set_fber(self, fber: float, burst: float = 0.0) -> None:
        self.fber, self.burst, self.gap, self.err = fber, burst, -1, 0

    def _first_errors(self, bits: int, valid: int, n: int, rng: random.Random, rate: int) -> int:
        g = 2 if rate == R64G else 1
        if self.gap < 0:
            self.gap = int(math.log(1.0 - rng.random()) / math.log(1.0 - self.fber))
        if self.gap >= n and not self.err:      # nothing here (idle bits count too: they carry no data)
            self.gap -= n
            return bits
        for k in range(0, n, g):
            e, first = 0, False
            if self.gap < g:                    # a new error starts in this UI
                self.gap = int(math.log(1.0 - rng.random()) / math.log(1.0 - self.fber))
                e, first = rng.choice((-1, 1)), True
            else:
                self.gap -= g
            if self.err and not first:          # the burst of the UI before goes on
                e = -self.err
            self.err = 0
            if not e or not valid >> k & 1:
                continue
            if g == 2:
                lv = bits >> k & 3
                if first and not 0 <= lv + e <= 3:
                    e = -e                      # the outer levels have one neighbour
                if not 0 <= lv + e <= 3:
                    continue
                self.bit_errors += (lv ^ (lv + e)).bit_count()
                bits ^= (lv ^ (lv + e)) << k
            else:
                bits ^= 1 << k
                self.bit_errors += 1
            self.bursts += first
            if rng.random() < self.burst:
                self.err = e
        return bits

    def push(self, bits: int, valid: int, n: int, rng: random.Random, rate: int = R2G5) -> None:
        if self.invert:
            bits ^= valid
        if self.flip_once and valid:
            self.flip_once = False
            bits ^= 1 << rng.choice([k for k in range(n) if valid >> k & 1])
            self.bit_errors += 1
        if self.ber:
            for k in range(n):
                if rng.random() < self.ber and valid >> k & 1:
                    bits ^= 1 << k
                    self.bit_errors += 1
        if self.fber:
            bits = self._first_errors(bits, valid, n, rng, rate)
        if not self.segs or self.segs[-1][0] != rate:
            self.segs.append([rate, 0, 0, 0])
        s = self.segs[-1]
        s[1] |= (bits & valid) << s[3]
        s[2] |= valid << s[3]
        s[3] += n

    def pop(self, n: int, rng: random.Random, rate: int = R2G5) -> tuple[int, int]:
        if self.segs and not self.credit:
            s = self.segs[0]
            if s[0] == rate and s[3] >= n:
                return self._take(s, n)
        # the rate changes inside this piece of line time, or the wire is empty
        u = BIT_UNITS[rate]
        if self.credit >= n * u:
            self.credit -= n * u
            return 0, 0
        out = val = 0
        g = 2 if rate == R64G else 1       # keep the two bits of a PAM4 level together
        carry = self.credit + self.spare   # units of line time taken from the wire and not delivered
        pos = carry // (g * u) * g         # bits delivered so far (idle for the credit)
        carry -= pos * u
        self.credit = self.spare = 0
        while True:
            if pos >= n:
                self.spare = carry
                return out, val
            while self.segs and not self.segs[0][3]:
                self.segs.popleft()
            if not self.segs:
                self.underflows += 1       # missing bits come out as idle
                return out, val
            s = self.segs[0]
            if s[0] == rate:
                k = min(s[3], n - pos)
                bits, valid = self._take(s, k)
            else:
                us, need = BIT_UNITS[s[0]], (n - pos) * u - carry
                b = -(-need // us)
                b = min(s[3], b + (b & 1 if s[0] == R64G else 0))      # whole PAM4 levels
                _, seen = self._take(s, b)
                k = min(n - pos, (carry + b * us) // (g * u) * g)
                carry += b * us - k * u
                if pos + k == n:
                    self.credit, carry = carry, 0
                valid = (1 << k) - 1 if seen else 0
                bits = rng.getrandbits(k) & valid if k else 0
            out |= bits << pos
            val |= valid << pos
            pos += k

    @staticmethod
    def _take(s: list[int], n: int) -> tuple[int, int]:
        m = (1 << n) - 1
        out = s[1] & m, s[2] & m
        s[1] >>= n
        s[2] >>= n
        s[3] -= n
        return out


@dataclass
class ChannelConfig:
    lanes_a: int
    lanes_b: int
    reversal: bool = False
    # per connected wire (index = side-a lane): skew in UI and polarity, for each direction
    skew_ab: list[int] = field(default_factory=list)
    skew_ba: list[int] = field(default_factory=list)
    invert_ab: list[bool] = field(default_factory=list)
    invert_ba: list[bool] = field(default_factory=list)
    ber: float = 0.0
    base_delay_ui: int = 40  # flight time common to all lanes
    seed: int = 1

    @property
    def n_wires(self) -> int:
        return min(self.lanes_a, self.lanes_b)

    @staticmethod
    def random(lanes_a: int, lanes_b: int, rng: random.Random, *, reversal: bool = False,
               max_skew_ui: int = 50, polarity: bool = True, **kw) -> "ChannelConfig":
        """Random skew (0..max_skew_ui; 50 UI = 20 ns = LRX-SKEW at 2.5 GT/s, Table 8-11) and
        random polarity on each wire and direction."""
        n = min(lanes_a, lanes_b)
        return ChannelConfig(
            lanes_a, lanes_b, reversal,
            skew_ab=[rng.randint(0, max_skew_ui) for _ in range(n)],
            skew_ba=[rng.randint(0, max_skew_ui) for _ in range(n)],
            invert_ab=[polarity and rng.random() < 0.5 for _ in range(n)],
            invert_ba=[polarity and rng.random() < 0.5 for _ in range(n)],
            seed=rng.getrandbits(32), **kw)


class LinkChannel:
    def __init__(self, cfg: ChannelConfig) -> None:
        self.cfg = cfg
        self.rng = random.Random(cfg.seed)
        n = cfg.n_wires

        def get(lst: list, i: int, default):
            return lst[i] if i < len(lst) else default

        self.wire_ab = [_Wire(cfg.base_delay_ui + get(cfg.skew_ab, i, 0), get(cfg.invert_ab, i, False), cfg.ber)
                        for i in range(n)]
        self.wire_ba = [_Wire(cfg.base_delay_ui + get(cfg.skew_ba, i, 0), get(cfg.invert_ba, i, False), cfg.ber)
                        for i in range(n)]
        self._listeners: list[Callable[[int], None]] = []
        # transmitter equalization, per side and lane: (time of the last change, coefficients); FS / LF per rate
        self.now = 0.0         # line time in ticks
        self.tx_eq: dict[str, dict[int, tuple]] = {"a": {}, "b": {}}
        self.fs_lf: dict[str, dict[int, tuple[int, int]]] = {"a": {}, "b": {}}
        self.sends_ts0: dict[str, float | None] = {"a": None, "b": None}    # since when a side sends TS0
        self.ts0_end: dict[str, float] = {"a": 0.0, "b": 0.0}               # ... and when it stopped
        r = random.Random(cfg.seed ^ 0x5EED)
        self.best_eq = {(s, i, rate): PRESET_24[rate][r.randrange(11)]
                        for s in "ab" for i in range(max(cfg.lanes_a, cfg.lanes_b)) for rate in PRESET_24}

    # -------- topology
    def b_lane(self, a_lane: int) -> int | None:
        """Side-b lane wired to side-a lane `a_lane` (None if not connected)."""
        n = self.cfg.n_wires
        if a_lane >= n:
            return None
        return n - 1 - a_lane if self.cfg.reversal else a_lane

    def _wire(self, side: str, lane: int) -> int | None:
        """Wire index (= side-a lane) for a lane on either side."""
        if side == "a":
            return lane if lane < self.cfg.n_wires else None
        n = self.cfg.n_wires
        if lane >= n:
            return None
        return n - 1 - lane if self.cfg.reversal else lane

    def receiver_present(self, side: str, lane: int) -> bool:
        return self._wire(side, lane) is not None

    # -------- transmitter equalization
    def _far(self, side: str, lane: int) -> tuple[str, int]:
        w = self._wire(side, lane)
        assert w is not None
        return ("b", self.b_lane(w)) if side == "a" else ("a", w)

    def set_tx_eq(self, side: str, lane: int, coef: tuple, delay: float = 0.0) -> None:
        old = self.tx_eq[side].get(lane)
        if old is None or old[1] != coef:
            self.tx_eq[side][lane] = (self.now + delay, coef)

    def peer_eq(self, side: str, lane: int) -> tuple | None:
        s, l = self._far(side, lane)
        return self.tx_eq[s].get(l)

    def peer_fs_lf(self, side: str, rate: int) -> tuple[int, int] | None:
        return self.fs_lf["b" if side == "a" else "a"].get(rate)

    def fom(self, side: str, lane: int, rate: int) -> int:
        """Figure of merit (0-255) of the signal `side` receives: each Lane and direction has a best setting of the
        far transmitter, and the value drops with the distance from it."""
        eq, fslf = self.peer_eq(side, lane), self.peer_fs_lf(side, rate)
        if eq is None or fslf is None:
            return 0
        best = self.best_eq[(*self._far(side, lane), rate)]
        d = sum(abs(c * 24 / fslf[0] - b) for c, b in zip(eq[1], best))
        return max(1, round(250 - 12 * d))

    def delay(self, side: str, lane: int) -> float:
        """Flight time in ticks from `side` to the far end."""
        w = self._wire(side, lane)
        skew = self.cfg.skew_ab if side == "a" else self.cfg.skew_ba
        return (self.cfg.base_delay_ui + (skew[w] if w < len(skew) else 0)) * BIT_UNITS[R2G5] / TICK_UNITS

    # -------- data
    def push(self, side: str, lane: int, bits: int, valid: int, n: int, rate: int = R2G5) -> None:
        w = self._wire(side, lane)
        if w is not None:
            (self.wire_ab if side == "a" else self.wire_ba)[w].push(bits, valid, n, self.rng, rate)

    def pop(self, side: str, lane: int, n: int, rate: int = R2G5) -> tuple[int, int]:
        w = self._wire(side, lane)
        if w is None:
            return 0, 0
        return (self.wire_ba if side == "a" else self.wire_ab)[w].pop(n, self.rng, rate)

    # -------- time: a side that owns the clock calls advance(); listeners run their side
    def add_listener(self, fn: Callable[[float], None]) -> None:
        self._listeners.append(fn)

    def advance(self, ticks: float) -> None:
        """`ticks` (4 ns each) of line time have passed."""
        self.now += ticks
        for fn in self._listeners:
            fn(ticks)

    @property
    def underflows(self) -> int:
        return sum(w.underflows for w in self.wire_ab + self.wire_ba)

    @property
    def bit_errors(self) -> int:
        return sum(w.bit_errors for w in self.wire_ab + self.wire_ba)


class DirectPort:
    """Connects a LinkPartner straight to one side of a channel (no PIPE in between).
    Receiver detection and power changes complete at once."""

    def __init__(self, channel: LinkChannel, side: str, num_lanes: int) -> None:
        self.ch, self.side, self.num_lanes = channel, side, num_lanes
        self._detect: list[bool] | None = None
        self.rate = R2G5

    def set_rate(self, rate: int) -> None:
        self.rate = rate

    def rx_chunk(self, n: int) -> list[tuple[int, int]]:
        return [self.ch.pop(self.side, i, n, self.rate) for i in range(self.num_lanes)]

    def tx_chunk(self, chunks: list[tuple[int, int]], n: int) -> None:
        for i, (bits, valid) in enumerate(chunks):
            self.ch.push(self.side, i, bits, valid, n, self.rate)

    def start_detect(self) -> None:
        self._detect = [self.ch.receiver_present(self.side, i) for i in range(self.num_lanes)]

    def detect_result(self) -> list[bool] | None:
        res, self._detect = self._detect, None
        return res

    def set_power(self, p: str) -> None:
        pass

    # equalization
    def now(self) -> float:
        return self.ch.now

    def set_fs_lf(self, rate: int, fs: int, lf: int) -> None:
        self.ch.fs_lf[self.side][rate] = (fs, lf)

    def set_tx_eq(self, lane: int, coef: tuple, delay: float = 0.0) -> None:
        self.ch.set_tx_eq(self.side, lane, coef, delay)

    def peer_eq(self, lane: int) -> tuple | None:
        return self.ch.peer_eq(self.side, lane)

    def peer_fs_lf(self, rate: int) -> tuple[int, int] | None:
        return self.ch.peer_fs_lf(self.side, rate)

    def fom(self, lane: int) -> int:
        return self.ch.fom(self.side, lane, self.rate)

    def delay(self, lane: int) -> float:
        return self.ch.delay(self.side, lane)

    def sending_ts0(self, on: bool) -> None:
        if on != (self.ch.sends_ts0[self.side] is not None):
            self.ch.sends_ts0[self.side] = self.ch.now if on else None
            self.ch.ts0_end[self.side] = self.ch.now

    def power_ready(self) -> bool:
        return True
