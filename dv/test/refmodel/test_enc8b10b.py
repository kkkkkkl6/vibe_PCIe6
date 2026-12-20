"""8b/10b model vs. Appendix B (Tables B-1, B-2), plus code properties."""

from __future__ import annotations

import random
import re

import pytest

from dv.common.spec import pages, requires_spec
from refmodel import enc8b10b as e

ROW = re.compile(r"\b([DK]\d+\.\d)\s+([0-9A-F]{2})\s+[01]{3}\s+[01]{5}\s+([01]{6})\s+([01]{4})\s+([01]{6})\s+([01]{4})")


def appendix_b_rows():
    text = " ".join(pages("appendix", 1531, 1540).split())
    return ROW.findall(text)


@requires_spec
def test_appendix_b_tables():
    rows = appendix_b_rows()
    data = [r for r in rows if r[0].startswith("D")]
    special = [r for r in rows if r[0].startswith("K")]
    assert len(data) == 256 and len(special) == 12, (len(data), len(special))
    for name, hexval, n6, n4, p6, p4 in rows:
        byte, k = int(hexval, 16), name.startswith("K")
        assert e.encode(byte, k, -1)[0] == int(n6 + n4, 2), f"{name} RD-"
        assert e.encode(byte, k, +1)[0] == int(p6 + p4, 2), f"{name} RD+"


def test_known_symbols():
    assert e.encode(e.K28_5, True, -1)[0] == 0b0011111010  # COM, RD-
    assert e.encode(e.K28_5, True, +1)[0] == 0b1100000101  # COM, RD+
    assert e.encode(0x00, False, -1)[0] == 0b1001110100    # D0.0, RD-


@pytest.mark.parametrize("k", [False, True])
def test_round_trip_all_codes(k):
    codes = sorted(e.K_CODES) if k else range(256)
    for rd in (-1, 1):
        for b in codes:
            sym, rd2 = e.encode(b, k, rd)
            assert e.decode(sym, rd) == (b, k, rd2)


def test_stream_dc_balance_and_run_length():
    rng = random.Random(7)
    enc, dec = e.Encoder(), e.Decoder()
    bits = ""
    for _ in range(20000):
        k = rng.random() < 0.05
        b = rng.choice(sorted(e.K_CODES)) if k else rng.getrandbits(8)
        sym = enc(b, k)
        assert dec(sym) == (b, k)
        bits += f"{sym:010b}"
    # Running disparity stays within +-1 at symbol boundaries, and no more than 5 equal bits in a row.
    assert max(len(r) for r in re.findall(r"0+|1+", bits)) <= 5
    disp = 0
    for i in range(0, len(bits), 10):
        disp += bits[i:i + 10].count("1") * 2 - 10
        assert -2 <= disp <= 2


def test_decode_detects_errors():
    sym, _ = e.encode(0x00, False, -1)
    with pytest.raises(e.DecodeError):
        e.decode(sym, +1)                   # right code, wrong disparity
    with pytest.raises(e.DecodeError):
        e.decode(0b0000000000, -1)          # not a code at all
