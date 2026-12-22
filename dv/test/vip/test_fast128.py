"""The table-driven lanes of the VIP (dv/vip/link/fast128.py) give the same bits and levels as the reference lanes."""

from __future__ import annotations

import random

import pytest

from dv.vip.link import fast128
from refmodel import nrz32, pam4
from refmodel.scrambler import Lfsr128b


@pytest.mark.parametrize("lane", range(8))
def test_lfsr(lane):
    rng = random.Random(lane)
    a, b = Lfsr128b(lane), fast128.FastLfsr(lane)
    for _ in range(2000):
        if rng.random() < 0.1:
            a.advance(32)
            b.advance(32)
        x = rng.randrange(256)
        assert a.scramble_byte(x) == b.scramble_byte(x) and a.state == b.state


@pytest.mark.parametrize("precode", [False, True])
def test_lane64(precode):
    rng = random.Random(3)
    a, b = pam4.LaneTx(5, precode), fast128.Tx64(5, precode)
    ra, rb = pam4.LaneRx(5, precode), fast128.Rx64(5, precode)
    half = pam4.ts_half("ts_1b1b", ts_id=pam4.C.TS1_ID_1B)
    for _ in range(20):
        d = rng.randbytes(64)
        for t in (a, b):
            t.send_eieos()
            t.send_ts(half)
            t.send_sds()
            t.send_data(d)
            t.send_skp()
            t.send_data(d[:32])
        assert a.levels == b.levels and a.parity == b.parity and a.t_prev == b.t_prev
        for r in (ra, rb):
            r.reseed()
            r.ts(a.levels[64:128])
            r.os_raw(a.levels[128:256])
            assert r.data(a.levels[256:512]) == d
        assert ra.lfsr.state == rb.lfsr.state and ra.r_prev == rb.r_prev
        a.levels.clear()
        b.levels.clear()


def test_lane32():
    rng = random.Random(4)
    a, b = nrz32.LaneTx(2), fast128.Tx32(2)
    r = fast128.Rx32(2)
    for _ in range(20):
        d = rng.randbytes(48)
        for t in (a, b):
            t.send_eieos()
            t.send_ts(nrz32.ts(False, bytes(9)))
            t.send_data(d)
        assert a.bits == b.bits
        assert r.block(a.bits)[0] == "eieos" and r.block(a.bits[130:])[0] == "ts1"
        assert b"".join(r.block(a.bits[130 * k:])[1] for k in (2, 3, 4)) == d
        a.bits.clear()
        b.bits.clear()


def test_pack():
    rng = random.Random(5)
    for table, width in ((fast128.BITS, 1), (fast128.LEVELS, 2)):
        x = rng.getrandbits(64)
        assert fast128.pack(list(fast128.unpack(x, table, 64)), width) == x
