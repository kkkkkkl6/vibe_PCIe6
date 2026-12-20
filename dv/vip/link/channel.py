"""Link channel model: the wires between two ports, with the impairments a real board has.

Two sides, "a" and "b". Side a lane i connects to side b lane i, or to lane n-1-i when the
channel is built with lane reversal (n = number of connected lanes = min(lanes_a, lanes_b)).

Per wire and direction:
  skew     extra delay in UI (bit times), so lanes arrive at different times (§4.2.5.12)
  invert   D+ and D- swapped: every bit flipped (§4.2.5.5)
  ber      random bit errors at this bit error rate
Lanes with no wire report "no receiver" to receiver detection and see Electrical Idle.

Bits are moved as (bits, valid, n) with bit 0 first; valid = 0 means Electrical Idle.
"""

from __future__ import annotations

import random
from dataclasses import dataclass, field
from typing import Callable


class _Wire:
    __slots__ = ("buf", "vbuf", "nb", "invert", "ber", "underflows", "bit_errors")

    def __init__(self, delay_ui: int, invert: bool, ber: float) -> None:
        self.buf = 0
        self.vbuf = 0
        self.nb = delay_ui     # the delay is a run of idle bits at the front
        self.invert = invert
        self.ber = ber
        self.underflows = 0
        self.bit_errors = 0

    def push(self, bits: int, valid: int, n: int, rng: random.Random) -> None:
        if self.invert:
            bits ^= valid
        if self.ber:
            for k in range(n):
                if rng.random() < self.ber and valid >> k & 1:
                    bits ^= 1 << k
                    self.bit_errors += 1
        self.buf |= (bits & valid) << self.nb
        self.vbuf |= valid << self.nb
        self.nb += n

    def pop(self, n: int) -> tuple[int, int]:
        if self.nb < n:
            self.underflows += 1
            self.nb = n  # missing bits come out as idle
        m = (1 << n) - 1
        out = (self.buf & m, self.vbuf & m)
        self.buf >>= n
        self.vbuf >>= n
        self.nb -= n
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

    # -------- data
    def push(self, side: str, lane: int, bits: int, valid: int, n: int) -> None:
        w = self._wire(side, lane)
        if w is not None:
            (self.wire_ab if side == "a" else self.wire_ba)[w].push(bits, valid, n, self.rng)

    def pop(self, side: str, lane: int, n: int) -> tuple[int, int]:
        w = self._wire(side, lane)
        if w is None:
            return 0, 0
        return (self.wire_ba if side == "a" else self.wire_ab)[w].pop(n)

    # -------- time: a side that owns the clock calls advance(); listeners run their side
    def add_listener(self, fn: Callable[[int], None]) -> None:
        self._listeners.append(fn)

    def advance(self, nbits: int) -> None:
        for fn in self._listeners:
            fn(nbits)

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

    def rx_chunk(self, n: int) -> list[tuple[int, int]]:
        return [self.ch.pop(self.side, i, n) for i in range(self.num_lanes)]

    def tx_chunk(self, chunks: list[tuple[int, int]], n: int) -> None:
        for i, (bits, valid) in enumerate(chunks):
            self.ch.push(self.side, i, bits, valid, n)

    def start_detect(self) -> None:
        self._detect = [self.ch.receiver_present(self.side, i) for i in range(self.num_lanes)]

    def detect_result(self) -> list[bool] | None:
        res, self._detect = self._detect, None
        return res

    def set_power(self, p: str) -> None:
        pass

    def power_ready(self) -> bool:
        return True
