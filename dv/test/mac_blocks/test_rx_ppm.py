"""Clock tolerance of the receive Lane at 32 and 64 GT/s (p6_rx_skp_drop and the elastic buffer in p6_rx_lane).

Streams of the reference transmitters go in on RxCLK, up to 600 ppm faster or slower than PCLK. Every bit must come out
on PCLK, in order, except a part of each SKP Ordered Set: 4 SKP Symbols at 32 GT/s, 8 bytes at 64 GT/s (§4.3.6.7). The
part is a whole number of periods of the SKP pattern, so the expected stream is exact.

  offsets  short streams at every bit position, both polarities: SKPs in training sets and in a Data Stream, EIOS
           (stays whole at 64 GT/s, loses its last 4 symbols at 32 GT/s: 66h looks like 99h), Electrical Idle between them
  long     SKPs as far apart as allowed (375 / 750 Blocks) at -600, 0 and +600 ppm, for many times the 1666 clocks in
           which one word too many arrives. Before it 20,000 words without RxValid, as while the receiver trains: they
           must not fill the elastic buffer
"""

from __future__ import annotations

import json
import os
import random

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, Timer

from dv.common.runner import run_cocotb
from dv.test.mac_blocks.test_rx_hs import Lane


class Stream:
    """A Lane's stream and the same stream without the part that is taken out of each SKP. Lists of bits."""

    def __init__(self, rate: int, rng: random.Random, invert: bool):
        self.lane = Lane(rate, rng.randrange(8), False, rng)
        self.rate, self.rng, self.inv = rate, rng, int(invert)
        self.want: list[int] = []
        self.done = 0

    def _take(self, cut: int = 0) -> None:
        """What the transmitter has added; cut: bits left out at the start of the SKP Symbols."""
        out = self.lane.out
        new = out[self.done:]
        self.done = len(out)
        bits = new if self.rate == 32 else [x >> k & 1 for x in new for k in (0, 1)]
        if cut:
            at = 2 if self.rate == 32 else 0                      # after the Sync Header
            bits = bits[:at] + bits[at + cut:]
        self.want += bits

    def noise(self, n: int) -> None:                              # 32 GT/s: bits; 64 GT/s: levels
        self.lane.out += [self.rng.randrange(2 if self.rate == 32 else 4) for _ in range(n)]
        self._take()

    def ts(self, n: int) -> None:
        for k in range(n):
            if k % 32 == 0:
                self.lane.eieosq()
            self.lane.ts(k)
        self._take()

    def skp(self, control: bool) -> None:
        self.lane.skp(control)
        self._take(32 if self.rate == 32 else 64)

    def sds(self) -> None:
        self.lane.sds()
        self._take()

    def data(self, n: int) -> None:
        self.lane.tx.send_data(self.rng.randbytes(16 * n))
        self._take()

    def eios(self) -> None:
        self.lane.tx.send_eios()
        self._take(32 if self.rate == 32 else 0)

    def words(self) -> list[int]:
        w = 1 if self.rate == 32 else 2
        n = 64 // w
        self.noise(-len(self.lane.out) % n)
        s, inv = self.lane.out, ((1 << 64) - 1) * self.inv
        return [sum(x << (w * k) for k, x in enumerate(s[i:i + n])) ^ inv for i in range(0, len(s), n)]

    def expected(self) -> list[int]:
        return [b ^ self.inv for b in self.want]


def spread(word: int) -> int:
    return sum((word >> 8 * k & 0xFF) << 10 * k for k in range(8))


@cocotb.test()
async def rx_ppm(dut):
    cfg = json.loads(os.environ["RX_PPM_CFG"])
    dut._log.info("test config (seed included; rerun with SEED=n): %s", cfg)
    rng = random.Random(cfg["seed"])
    rate, long = cfg["rate"], cfg["long"]
    streams = []
    unit = 64 if rate == 32 else 32
    for k in range(2 if long else 2 * unit):
        s = Stream(rate, rng, bool(k & 1))
        s.noise(k // 2 % unit if not long else rng.randrange(unit))
        if long:
            for i in range(12):
                n = 375 if rate == 32 else 750
                s.ts(n - (n // 33 + 1) * (2 if rate == 32 else 1)) if i % 2 else s.data(n)
                s.skp(i % 4 == 0)
        else:
            s.ts(3)
            s.skp(False)
            s.ts(2)
            s.sds()
            s.skp(True)
            s.data(5)
            for _ in range(k % 3 + 1):                            # an odd or even number of half words is removed
                s.skp(False)
                s.data(3)
            s.eios()
        streams.append(s)

    for n in ("rx_data", "pol_en_i", "pol_clr_i", "flush_i"):
        getattr(dut, n).value = 0
    dut.hs_i.value, dut.r64_i.value, dut.rx_idle.value = 1, int(rate == 64), 1
    dut.rst_n.value = dut.arst_n.value = 0
    Clock(dut.clk, 10_000, unit="ps").start()
    Clock(dut.rx_clk, 10_000 - cfg["ppm"] // 100, unit="ps").start()      # ppm > 0: the partner is faster
    await Timer(100, unit="ns")
    dut.rst_n.value = dut.arst_n.value = 1
    await Timer(100, unit="ns")
    got: list[int] = []

    async def watch():
        while True:
            await FallingEdge(dut.clk)
            if int(dut.raw_valid_o.value) and not int(dut.idle_o.value) | int(dut.f_data.value) >> 80:
                w = int(dut.raw_word_o.value)
                got.extend(w >> k & 1 for k in range(64))

    task = cocotb.start_soon(watch())
    if long:                                                          # the receiver trains: far more words than a slip
        for _ in range(20_000):
            await FallingEdge(dut.rx_clk)
        fill = int(dut.u_ebuf.wr_bin_q.value) - int(dut.u_ebuf.rd_bin_q.value) & 15
        assert fill <= 4, f"{fill} words in the elastic buffer before the data"
    for k, s in enumerate(streams):
        got.clear()
        words = s.words()
        for w in words:
            await FallingEdge(dut.rx_clk)
            dut.rx_data.value, dut.rx_idle.value = spread(w), 0
        for _ in range(20):
            await FallingEdge(dut.rx_clk)
            dut.rx_data.value, dut.rx_idle.value = rng.getrandbits(80), 1
        want = s.expected()
        # the first word after Electrical Idle is still marked idle; half a word may be left at the end
        n = len(want) - 64
        a, b = got, want[64:]
        assert n - 32 <= len(a) <= n, f"stream {k}: {len(a)} bits out, {n} expected"
        if a != b[:len(a)]:
            i = next(i for i, (x, y) in enumerate(zip(a, b)) if x != y)
            raise AssertionError(f"stream {k}: first difference at bit {i} of {len(a)}")
    task.cancel()
    dut._log.info("%d streams, %d words in the last one", len(streams), len(words))


@pytest.mark.parametrize("long, ppm", [(0, 0), (1, 600), (1, 0), (1, -600)])
@pytest.mark.parametrize("rate", [32, 64])
def test_rx_ppm(rate, long, ppm):
    c = dict(rate=rate, long=long, ppm=ppm, seed=int(os.environ.get("SEED", "3")) * 1000 + rate + ppm)
    run_cocotb("rtl/ctrl/mac/p6_mac.f", "p6_rx_lane", "dv.test.mac_blocks.test_rx_ppm", testcase="rx_ppm", expect_tests=1,
               extra_env={"RX_PPM_CFG": json.dumps(c)})
