"""p6_rx_skp_drop alone: random streams at 32 and 64 GT/s, one after the other, in both polarities.

Received SKP Ordered Sets of every legal length (32 GT/s: 8 to 24 symbols, §4.2.8.2; 64 GT/s: 24 to 56, §4.2.8.3) at any
bit position and any distance, also back to back; Electrical Idle of 1 to 20 words between the streams, a change of the
rate during it, reset in the middle of a stream. Checked, bit by bit:
  * from an Ordered Set as transmitted (16 / 40 symbols) or longer exactly 32 / 64 bits are taken, from one too short
    for the pattern search none, else none or all of them; nothing else is changed, lost or doubled
  * at most the last half word before Electrical Idle is missing
  * Electrical Idle: the first four words stay, then at least two and at most three of four
"""

from __future__ import annotations

import os
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, Timer

from dv.common.runner import run_cocotb
from dv.test.mac_blocks.test_rx_hs import Lane
from dv.test.mac_blocks.test_rx_ppm import spread
from refmodel import pam4

CUT = {32: 32, 64: 64}
FIND = {32: 2 * 32, 64: 5 * 32}                           # bits of the pattern in whole half words that start a cut


def segments(rate: int, rng: random.Random, blocks: int) -> list[tuple[list[int], int]]:
    """(bits, SKP body bits or 0) of one stream."""
    ln = Lane(rate, rng.randrange(8), False, rng)
    out, done = [], 0

    def take(body: int = 0) -> None:
        nonlocal done
        new, done = ln.out[done:], len(ln.out)
        out.append((new if rate == 32 else [x >> k & 1 for x in new for k in (0, 1)], body))

    ln.out += [rng.randrange(2 if rate == 32 else 4) for _ in range(rng.randrange(1, 65 if rate == 32 else 33))]
    take()
    for _ in range(blocks):
        if rng.random() < 0.3:
            n = rng.randint(1, 5)                         # groups of SKP
            if rate == 32:
                ln.tx.send_skp(bool(rng.getrandbits(1)), n)
                take(32 * n)
            else:
                whole = pam4.skp(rng.getrandbits(1), ln.tx.lfsr.state, False)
                assert len(whole) == 40
                for x in whole[:8] * n + whole[24:]:
                    ln.tx._sym(x, pam4.Kind.RAW_HOLD)
                take(64 * n)
        else:
            ln.tx.send_data(rng.randbytes(16)) if rng.random() < 0.5 else ln.ts(3)
            take()
    return out


def check(rate: int, segs: list[tuple[list[int], int]], got: list[int], stat: dict) -> None:
    at = open_ = 0                                        # open_: a last SKP whose end is not seen, shortened or not
    for k, (bits, body) in enumerate(segs):
        if at >= len(got):
            assert sum(len(b) for b, _ in segs[k:]) <= 64, "the end of the stream is missing"
            return
        head = 2 if rate == 32 and body else 0
        short = bits[:head] + bits[head + CUT[rate]:]
        # the bits after it as well (32 at most: an SKP that follows may be shortened too)
        tail = [x for b, _ in segs[k + 1:k + 2] for x in b][:32]
        whole_ok, short_ok = (all(x == y for x, y in zip(v + tail, got[at:])) for v in (bits, short))
        if body >= FIND[rate] + 31:
            want = short
            assert short_ok, f"segment {k}: {body} bits of SKP not shortened as expected"
        elif not body or body < FIND[rate]:
            want = bits
            assert whole_ok, f"segment {k} (SKP bits {body}): changed"
        else:
            assert whole_ok or short_ok, f"segment {k} (SKP bits {body})"
            want = bits if whole_ok else short
            open_ = CUT[rate] if whole_ok and short_ok else 0
        if body:
            stat[(rate, body, len(want) < len(bits))] = stat.get((rate, body, len(want) < len(bits)), 0) + 1
        at += len(want)
    assert at - open_ - 32 <= len(got) <= at + 64, (at, len(got))


def mark_model(halves: list[int]) -> list[int]:
    """64 GT/s: data_o[8] of each word given out. Of each run of 5 or more equal half words of the pattern F0h 0Fh (at any UI)
    the 4th and 5th are left out; the word with the next half word that is kept has the marker."""
    pat = {(0xF00F >> r | 0xF00F << 16 - r) & 0xFFFF for r in range(0, 16, 2)}
    kept, run, prev, after = [], 0, None, False
    for i, h in enumerate(halves):
        skp = h >> 16 == h & 0xFFFF and h & 0xFFFF in pat
        run = 0 if not skp else run + 1 if h == prev else 1
        prev = h
        if run == 5:
            kept.pop()
            after = True
            continue
        kept.append(after)
        after = False
    return [int(a or b) for a, b in zip(kept[::2], kept[1::2])]


@cocotb.test()
async def skp_drop(dut):
    seed = int(os.environ.get("SEED", "1"))
    rng = random.Random(seed)
    dut._log.info("SEED=%d", seed)
    for n in ("hs_i", "r64_i", "data_i", "rst_n"):
        getattr(dut, n).value = 0
    dut.idle_i.value = 1
    Clock(dut.clk, 1000, unit="ps").start()
    await Timer(5, unit="ns")
    dut.rst_n.value = 1
    out: list[tuple[int, int]] = []

    async def watch():
        while True:
            await FallingEdge(dut.clk)
            if int(dut.valid_o.value) and int(dut.rst_n.value):
                out.append((int(dut.idle_o.value), int(dut.data_o.value)))

    cocotb.start_soon(watch())
    stat: dict = {}
    resets = n_marks = 0
    for _ in range(400):
        rate = rng.choice((32, 64))
        inv = rng.getrandbits(1)
        segs = segments(rate, rng, rng.randint(1, 40))
        s = [b for bits, _ in segs for b in bits]
        s += [0] * (-len(s) % 64)
        words = [sum(b << k for k, b in enumerate(s[i:i + 64])) ^ (((1 << 64) - 1) * inv) for i in range(0, len(s), 64)]
        dut.hs_i.value, dut.r64_i.value = 1, int(rate == 64)          # in Electrical Idle
        idles = rng.randint(1, 20)
        out.clear()
        for _ in range(idles):
            dut.idle_i.value, dut.data_i.value = 1, spread(0x9999999999999999)
            await FallingEdge(dut.clk)
        cut_short = rng.random() < 0.1
        for w in words[:len(words) // 2 + 1] if cut_short else words:
            dut.idle_i.value, dut.data_i.value = 0, spread(w)
            await FallingEdge(dut.clk)
        if cut_short:
            dut.rst_n.value = 0
            dut.idle_i.value = 1
            await FallingEdge(dut.clk)
            dut.rst_n.value = 1
            resets += 1
            continue
        dut.idle_i.value = 1
        for _ in range(3):
            await FallingEdge(dut.clk)
        got = [(w >> 10 * (k // 8) + k % 8 & 1) ^ inv for i, w in out if not i for k in range(64)]
        assert all(w & 0xC0300C0300C0300C0300 & ~(1 << 8) == 0 for i, w in out if not i)
        marks = [w >> 8 & 1 for i, w in out if not i]
        want = mark_model([w >> 32 * k & 0xFFFFFFFF for w in words for k in (0, 1)]) if rate == 64 else [0] * len(marks)
        assert marks == want[:len(marks)] and len(want) - len(marks) <= 1, "markers of shortened SKP Ordered Sets"
        n_marks += sum(marks)
        check(rate, segs, got, stat)
    # Electrical Idle alone
    dut.rst_n.value = 0
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    out.clear()
    for _ in range(404):
        await FallingEdge(dut.clk)
    assert all(i for i, _ in out) and 200 <= len(out) - 4 <= 310, len(out)
    dut._log.info("%d resets; (rate, SKP bits, shortened): %s", resets, dict(sorted(stat.items())))
    assert n_marks > 300, n_marks
    assert resets > 10 and all(sum(v for k, v in stat.items() if k[0] == r) > 300 for r in (32, 64))


def test_skp_drop():
    run_cocotb("rtl/ctrl/mac/p6_mac.f", "p6_rx_skp_drop", "dv.test.mac_blocks.test_skp_drop", expect_tests=1)
