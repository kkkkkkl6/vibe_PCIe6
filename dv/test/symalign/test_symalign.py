"""p6_rx_symalign against a Python model: random streams of TS (16 symbols), SKP Ordered Sets with
1 to 5 SKP symbols (§4.2.8.1: a received SKP OS may have been changed by a Retimer), data blocks
(multiples of 8 symbols) and garbage before the first COM, fed in 8-symbol words with random gaps.
Expected: Ordered Sets at symbol 0, SKP Ordered Sets removed, skp_o on the first word after one,
stamp_o = arrival time of the word's last symbol (stamp_i is the time of symbol 0 of each input
word, in symbol times mod 128; lane deskew compares these times).
symalign_stream: in a Data Stream (stream_i = 1) single symbols of the data are COM, SKP or another K symbol (one flipped
bit): they stay where they are (§4.2.1.1.3). SKP Ordered Sets are removed as before, and TS1 that start anywhere in the data
(partner goes to Recovery) are aligned from the second one on. moved_o comes once then, if they do not start at symbol 0 of a
word, and never before."""

from __future__ import annotations

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge

from dv.common.runner import run_cocotb

K = 0x100
COM, SKP, PAD = K | 0xBC, K | 0x1C, K | 0xF7
N_UNITS = 3000


def _stream(rng: random.Random):
    """Returns (symbols in, expected words out as (tuple of 8 symbols, skp flag, stream index of
    the word's last symbol))."""
    # 0-7 symbols before the first COM: the bit aligner locks on a comma, so the first word
    # always holds a COM somewhere
    syms = [rng.randrange(256) for _ in range(rng.randrange(0, 8))]
    words = []
    pending_skp = False
    for u in range(N_UNITS):
        r = 0.5 if u == 0 else rng.random()   # start with a TS
        if r < 0.25:
            unit = [SKP] * rng.randint(1, 5)
            syms += [COM] + unit
            pending_skp = True
            continue
        if r < 0.65:
            unit = [COM, rng.choice([PAD, rng.randrange(32)]), rng.choice([PAD, rng.randrange(16)])] + \
                   [rng.randrange(256) for _ in range(5)] + [0x4A] * 8
        else:
            unit = [rng.randrange(256) for _ in range(8 * rng.randint(1, 4))]
        start = len(syms)
        syms += unit
        for i in range(0, len(unit), 8):
            words.append((tuple(unit[i:i + 8]), pending_skp if i == 0 else False, start + i + 7))
            if i == 0:
                pending_skp = False
    return syms, words


def _pack(word):
    v = 0
    for i, s in enumerate(word):
        v |= ((s & 0x1FF) << (10 * i))   # sym_t = {err, k, d}: k is bit 8
    return v


def _unpack(v):
    return tuple(((v >> (10 * i)) & 0x1FF) for i in range(8))


@cocotb.test()
async def symalign_random(dut):
    rng = random.Random(cocotb.RANDOM_SEED)
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    dut.rst_n.value = 0
    dut.flush_i.value = 0
    dut.valid_i.value = 0
    dut.stamp_i.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    syms, expect = _stream(rng)
    base = rng.randrange(128)
    expect = [(w, skp, (base + last) & 0x7F) for w, skp, last in expect]
    syms += [0] * 16
    got = []

    async def collect():
        while True:
            await RisingEdge(dut.clk)
            if int(dut.valid_o.value):
                got.append((_unpack(int(dut.syms_o.value)), bool(int(dut.skp_o.value)),
                            int(dut.stamp_o.value)))
            assert not int(dut.overflow_o.value), "buffer overflow"

    cocotb.start_soon(collect())
    for i in range(0, len(syms) - 7, 8):
        await FallingEdge(dut.clk)
        dut.valid_i.value = 1
        dut.syms_i.value = _pack(syms[i:i + 8])
        dut.stamp_i.value = (base + i) & 0x7F
        await FallingEdge(dut.clk)
        dut.valid_i.value = 0
        if rng.random() < 0.3:
            await ClockCycles(dut.clk, rng.randint(1, 3))
    await ClockCycles(dut.clk, 20)
    n = min(len(got), len(expect))
    assert n >= len(expect) - 2, f"only {len(got)} of {len(expect)} words out"
    for k in range(n):
        assert got[k] == expect[k], f"word {k}: got {got[k]}, expected {expect[k]}"


@cocotb.test()
async def symalign_stream(dut):
    rng = random.Random(cocotb.RANDOM_SEED + 1)
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    dut.rst_n.value = 0
    dut.flush_i.value = 0
    dut.valid_i.value = 0
    dut.stream_i.value = 1
    await ClockCycles(dut.clk, 3)
    false_com = 0
    for _ in range(200):
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 2)
        dut.rst_n.value = 1
        # as at the start of a stream: aligned, by a SKP Ordered Set
        syms, words = [COM, SKP, SKP, SKP], []
        for f in range(4):
            flit = [rng.randrange(256) for _ in range(64)]
            if rng.random() < 0.7:
                # not symbol 0 (a SKP there is the same as a longer SKP Ordered Set) and not two COMs 16 symbols apart
                pos = rng.randrange(1, 48)
                flit[pos] = rng.choice([COM, COM, COM, SKP, PAD])
                false_com += flit[pos] == COM and pos % 8 != 0
            words += [(tuple(flit[i:i + 8]), i == 0 and (f in (0, 2))) for i in range(0, 64, 8)]
            syms += flit
            if f == 1:
                syms += [COM] + [SKP] * rng.randint(1, 5)
        n_data = len(words)
        cut = rng.randrange(0, 40)
        syms += [rng.randrange(256) for _ in range(cut)]
        ts = [COM, 3, 1] + [rng.randrange(256) for _ in range(5)] + [0x4A] * 8
        syms += ts * 4
        syms += [0] * 16
        got, moved = [], []

        async def collect():
            while True:
                await RisingEdge(dut.clk)
                if int(dut.moved_o.value):
                    moved.append(len(got))
                if int(dut.valid_o.value):
                    got.append((_unpack(int(dut.syms_o.value)), bool(int(dut.skp_o.value))))
                assert not int(dut.overflow_o.value), "buffer overflow"

        task = cocotb.start_soon(collect())
        for i in range(0, len(syms) - 7, 8):
            await FallingEdge(dut.clk)
            dut.valid_i.value = 1
            dut.syms_i.value = _pack(syms[i:i + 8])
            await FallingEdge(dut.clk)
            dut.valid_i.value = 0
        await ClockCycles(dut.clk, 10)
        task.cancel()
        assert got[:n_data] == words, next((k, g, w) for k, (g, w) in enumerate(zip(got, words)) if g != w)
        n_ts = sum(g[0] == tuple(ts[:8]) and h[0] == tuple(ts[8:]) for g, h in zip(got[n_data:], got[n_data + 1:]))
        assert len(moved) == (cut % 8 != 0) and min(moved, default=n_data) >= n_data, f"moved_o after {moved} words, {cut} symbols"
        assert n_ts >= 3, f"{n_ts} of 4 TS1 seen after {n_data} data words"
    assert false_com > 100, false_com


def test_symalign():
    run_cocotb(filelist="dv/test/symalign/tb.f", toplevel="p6_rx_symalign",
               test_module="dv.test.symalign.test_symalign", expect_tests=2)
