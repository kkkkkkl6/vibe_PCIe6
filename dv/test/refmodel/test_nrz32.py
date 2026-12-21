"""32 GT/s Lane coding model (refmodel/nrz32.py) against hand-made vectors from the spec's tables.

  Block bits     Sync Header order and the EIEOS bit pattern (§4.2.2.1, Table 4-37, Figure 4-46)
  Ordered Sets   EIOS, SDS, Standard and Control SKP bytes typed from Tables 4-32, 4-42, 4-52, 4-53
  Scrambling     the first Data Block after an EIEOS is the Appendix C.2 Lane 0 sequence
  Precoding      Figure 4-20 worked by hand, previous bit 1b at each Block boundary
  DC Balance     symbols 14 / 15 chosen from the balance after symbol 11, recomputed from the bits
  Round trip     random Blocks, precoding on / off, several Lanes, SKP of 8 to 24 symbols
"""

from __future__ import annotations

import os
import random

import pytest

from refmodel import nrz32
from refmodel.nrz32 import C

SEED = int(os.environ.get("SEED", "1"))


def _wire(tx: nrz32.LaneTx, n0: int = 0) -> bytes:
    """Payload bytes on the wire of the single Block sent since bit n0."""
    return nrz32.bits_to_bytes(tx.bits[n0 + 2:])


def test_sync_header_and_eieos_bits():
    tx = nrz32.LaneTx(0)
    tx.send_eieos()
    assert tx.bits == [1, 0] + ([0] * 32 + [1] * 32) * 2      # Ordered Set 01b: H0 = 1 first
    tx.bits = []
    tx.send_data(bytes(16))
    assert tx.bits[:2] == [0, 1]                              # Data 10b: H0 = 0 first


def test_ordered_set_bytes():
    assert nrz32.eieos().hex() == "00000000ffffffff" * 2      # Table 4-37
    assert nrz32.eios().hex() == "66" * 16                    # Table 4-32
    assert nrz32.sds().hex() == "e1" + "87" * 15              # Table 4-42
    # Table 4-52: LFSR 5A1234h -> [22:16] 5Ah, [15:8] 12h, [7:0] 34h; LFSR[22] = 1
    assert nrz32.skp_standard(0x5A1234, True, 1).hex() == "99" * 12 + "e1da1234"
    assert nrz32.skp_standard(0x5A1234, True, 0).hex() == "99" * 12 + "e15a1234"
    assert nrz32.skp_standard(0x5A1234, False, 1).hex() == "99" * 12 + "e15a1234"   # ~LFSR[22] = 0
    assert nrz32.skp_standard(0x1A1234, False, 0).hex() == "99" * 12 + "e19a1234"   # ~LFSR[22] = 1
    # Table 4-53, No Command: symbol 4N+2 bits 6:0 = 38h, symbol 4N+3 = 9Ch. d[14:0] has bits 3, 4, 5,
    # 9, 10, 11, 14 set: CRC[0] = d3^d5^d9^d10^d11 = 1, CRC[1] = d4^d10^d11^d14 = 0, CRC[2] =
    # d3^d9^d10^d14 = 0, CRC[3] = d3^d4^d9^d10^d11 = 1, CRC[4] = d4^d5^d9^d10^d11 = 1 -> 19h.
    # Margin Parity: 3 + 7 ones -> 0.
    assert nrz32.skp_control(0).hex() == "99" * 12 + "7819389c"
    assert nrz32.skp_control(1).hex() == "99" * 12 + "78f9389c"


def test_data_after_eieos_is_appendix_c2():
    tx = nrz32.LaneTx(0)
    tx.send_data(bytes(32))                                   # move the LFSR away from its seed
    tx.send_eieos()
    n0 = len(tx.bits)
    tx.send_data(bytes(16))
    assert _wire(tx, n0)[0] == 0x6C                           # Appendix C.2, first value for Lane 0


def test_precoding_by_hand():
    """Figure 4-20: out = in ^ previous out, starting from 1b. Scrambled input bits 1,0,0,1,1,0,1,0
    give 0,0,0,1,0,0,1,1. Lane 0 scrambles the first byte with 6Ch, so data = 59h ^ 6Ch."""
    for _ in range(2):                                        # the same in every Block after an EIEOS
        tx = nrz32.LaneTx(0, precode=True)
        tx.send_eieos()
        n0 = len(tx.bits)
        tx.send_data(bytes([0x59 ^ 0x6C]) + bytes(15))
        assert tx.bits[n0 + 2:n0 + 10] == [0, 0, 0, 1, 0, 0, 1, 1]
        # symbol 0 of a TS is not precoded; symbol 1 starts from previous bit 1b
        tx.send_eieos()
        n0 = len(tx.bits)
        tx.send_ts(nrz32.ts(False, bytes(9)))
        assert _wire(tx, n0)[0] == 0x1E
        ref = nrz32.LaneTx(0)
        ref.send_eieos()
        ref.send_ts(nrz32.ts(False, bytes(9)))
        assert tx.bits[n0 + 10] == ref.bits[130 + 10] ^ 1


def test_ts1_parity():
    # Symbols 6-9 = 01h, 00h, 00h, 00h: one 1 -> parity bit set; 03h: two 1s -> clear
    assert nrz32.ts(False, bytes([0, 0, 0, 0, 0, 0x01, 0, 0, 0]))[9] == 0x80
    assert nrz32.ts(False, bytes([0, 0, 0, 0, 0, 0x03, 0, 0, 0]))[9] == 0x00
    assert nrz32.ts(False, bytes([0, 0, 0, 0, 0, 0, 0, 0, 0x40]))[9] == 0xC0
    assert nrz32.ts(True, bytes([0, 0, 0, 0, 0, 1, 0, 0, 0x45]))[9] == 0x45      # a TS2 has no parity bit


@pytest.mark.parametrize("precode", [False, True])
def test_dc_balance(precode):
    rng = random.Random(SEED)
    tx = nrz32.LaneTx(2, precode)
    dc, seen = 0, set()
    for _ in range(3000):
        n0 = len(tx.bits)
        tx.send_ts(nrz32.ts(rng.random() < 0.5, rng.randbytes(9)))
        raw = _wire(tx, n0)
        at11 = dc + sum(2 * bin(x).count("1") - 8 for x in raw[:12])
        dc = at11 + sum(2 * bin(x).count("1") - 8 for x in raw[12:])
        if at11 > 31:
            assert raw[14:] == b"\x20\x08"
            seen.add("both+")
        elif at11 < -31:
            assert raw[14:] == b"\xdf\xf7"
            seen.add("both-")
        elif at11 > 15:
            assert raw[15] == 0x08
            seen.add("one+")
        elif at11 < -15:
            assert raw[15] == 0xF7
            seen.add("one-")
        assert dc == tx.dc and abs(dc) < 200
    assert seen == {"both+", "both-", "one+", "one-"}


@pytest.mark.parametrize("precode", [False, True])
@pytest.mark.parametrize("lane", [0, 3, 6, 15])
def test_round_trip(lane, precode):
    rng = random.Random(SEED * 100 + 2 * lane + precode)
    tx, rx = nrz32.LaneTx(lane, precode), nrz32.LaneRx(lane, precode)
    exp = []
    for _ in range(600):
        k = rng.choice(["ts1", "ts2", "eieos", "eios", "sds", "skp", "skpc", "data", "data", "data"])
        body = None
        if k in ("ts1", "ts2"):
            body = nrz32.ts(k == "ts2", rng.randbytes(9))
            tx.send_ts(body)
        elif k == "data":
            body = rng.randbytes(16)
            tx.send_data(body)
        elif k in ("skp", "skpc"):
            n = rng.randint(1, 5)
            body = (n, tx.parity, tx.last_data, tx.lfsr.state)
            tx.send_skp(k == "skpc", n)
        else:
            getattr(tx, f"send_{k}")()
        exp.append((k, body))
    pos = 0
    for k, body in exp:
        par = rx.parity
        got, sym, used = rx.block(tx.bits[pos:pos + 2 + 192])
        assert got == k
        pos += used
        if k in ("ts1", "ts2"):
            assert sym[:14] == body and nrz32.ts_valid(sym)
        elif k == "data":
            assert sym == body
        elif k in ("skp", "skpc"):
            n, p, after_data, lfsr = body
            assert len(sym) == 4 * n + 4 and p == par
            assert sym[4 * n:] == (nrz32.skp_control(par, n) if k == "skpc" else
                                   nrz32.skp_standard(rx.lfsr.state, after_data, par, n))[4 * n:]
            assert rx.lfsr.state == lfsr
    assert pos == len(tx.bits)


def test_bad_sync_header():
    rx = nrz32.LaneRx(0)
    for h in ([0, 0], [1, 1]):
        assert rx.block(h + [0] * 128)[0] == "bad_sync"


def test_constants_are_the_spec_values():
    assert (C.SYNC_OS, C.SYNC_DATA) == (0b01, 0b10)
    assert (C.DCB14_LESS1, C.DCB15_LESS1, C.DCB14_LESS0, C.DCB15_LESS0) == (0x20, 0x08, 0xDF, 0xF7)
