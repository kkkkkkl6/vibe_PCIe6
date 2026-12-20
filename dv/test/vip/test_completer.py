"""VIP completer rules (§2.2.9, §2.3.1.1): Byte Count, Lower Address and RCB / MPS splitting."""

from __future__ import annotations

import random

from dv.vip.tl.completer import Memory, read_completions, read_span


def test_read_span():
    assert read_span(0x100, 1, 0xF, 0) == (0x100, 4)
    assert read_span(0x100, 1, 0x6, 0) == (0x101, 2)
    assert read_span(0x100, 1, 0x0, 0) == (0x100, 1)       # no bytes enabled: Byte Count 1
    assert read_span(0x100, 1, 0x9, 0) == (0x100, 4)       # non-contiguous: first to last enabled
    assert read_span(0x100, 4, 0xE, 0x3) == (0x101, 16 - 1 - 2)


def test_random_splits():
    rng = random.Random(3)
    mem = Memory()
    for _ in range(3000):
        n = rng.randint(1, 128)
        addr = rng.randrange(0, 4096 - 4 * n + 1, 4)
        fbe = rng.choice([0xF, 0xE, 0xC, 0x8])
        lbe = 0 if n == 1 else rng.choice([0xF, 0x7, 0x3, 0x1])
        mps, rcb = rng.choice([128, 256, 512]), rng.choice([64, 128])
        first, total = read_span(addr, n, fbe, lbe)
        cpls = read_completions(mem, addr, n, fbe, lbe, mps=mps, rcb=rcb, rng=rng)
        got = b""
        pos = first
        for i, c in enumerate(cpls):
            assert c["byte_count"] == (total - (pos - first)) & 0xFFF
            assert c["lower_addr"] == pos & 0x7F
            assert len(c["data"]) <= mps and len(c["data"]) % 4 == 0
            dw = pos & ~3
            end = dw + len(c["data"])
            if i < len(cpls) - 1:
                assert end % rcb == 0, (addr, n, i, end)
            useful = min(total - (pos - first), end - pos)
            got += c["data"][pos - dw:pos - dw + useful]
            pos = end
        assert got == mem.read(first, total)
