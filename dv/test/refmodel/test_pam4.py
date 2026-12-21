"""64 GT/s lane coding model (refmodel/pam4.py) against the spec's tables and examples.

  Gray coding    Figure 4-24 / §4.2.3.1.3 mapping, both directions
  Precoding      Tables 4-7 and 4-8 typed from the spec (every entry), and the Table 4-9 example
                 (channel error and DFE burst: two bit errors in G'n)
  Margin CRC     the §4.2.8.2 equations equal polynomial division by x^5 + x^2 + 1
  Ordered Sets   EIEOS = 32 UI of level 0 then 32 UI of level 3 (Table 4-38); TS0 only levels 0 / 3
                 and never precoded (§4.2.3.1.2/.4); SKP payload fields (Table 4-54, Figure 4-57)
  Round trip     random Lane streams (TS1/TS2/TS0, EIEOS, EIOS, SDS, SKP, data; precoding on/off;
                 Lanes 0-7) decoded by LaneRx: same bytes, valid TS halves, DC Balance symbols when the
                 running balance is past +/-47, Data Parity in each SKP
"""

from __future__ import annotations

import os
import random

import pytest

from refmodel import pam4
from refmodel.pam4 import C

SEED = int(os.environ.get("SEED", "1"))


def test_gray():
    # Figure 4-24: values 00, 01, 10, 11 before Gray coding become 00, 01, 11, 10
    assert [pam4.gray(g) for g in range(4)] == [0b00, 0b01, 0b11, 0b10]
    assert all(pam4.gray(pam4.gray(g)) == g for g in range(4))


# Table 4-7: rows Pn = 00, 01, 11, 10; columns Tn-1 = 00, 01, 11, 10; entries Tn
TABLE_4_7 = {0b00: (0b00, 0b11, 0b01, 0b10), 0b01: (0b01, 0b00, 0b10, 0b11),
             0b11: (0b11, 0b10, 0b00, 0b01), 0b10: (0b10, 0b01, 0b11, 0b00)}
# Table 4-8: rows R'n = 00, 01, 11, 10; columns R'n-1 = 00, 01, 11, 10; entries P'n
TABLE_4_8 = {0b00: (0b00, 0b01, 0b11, 0b10), 0b01: (0b01, 0b10, 0b00, 0b11),
             0b11: (0b11, 0b00, 0b10, 0b01), 0b10: (0b10, 0b11, 0b01, 0b00)}
COLS = (0b00, 0b01, 0b11, 0b10)


def test_precode_tables():
    for p, row in TABLE_4_7.items():
        for prev, t in zip(COLS, row):
            assert pam4.precode_tx(p, prev) == t, (p, prev)
    for r, row in TABLE_4_8.items():
        for prev, pp in zip(COLS, row):
            assert pam4.precode_rx(r, prev) == pp, (r, prev)


def test_table_4_9_example():
    gn = [0b10, 0b11, 0b10, 0b11, 0b00, 0b01, 0b00, 0b01]
    pn = [0b11, 0b10, 0b11, 0b10, 0b00, 0b01, 0b00, 0b01]
    tn = [3, 3, 0, 2, 2, 3, 1, 0]
    rpn = [3, 2, 1, 1, 3, 2, 1, 0]            # R'n: channel error in UI 1 plus DFE burst in UIs 2-5
    ppn = [3, 1, 3, 2, 0, 1, 3, 1]
    gpn = [0b10, 0b01, 0b10, 0b11, 0b00, 0b01, 0b10, 0b01]
    assert [pam4.gray(g) for g in gn] == pn
    t, prev = [], 0
    for p in pn:
        prev = pam4.precode_tx(p, prev)
        t.append(prev)
    assert t == tn
    pp = [pam4.precode_rx(r, rprev) for r, rprev in zip(rpn, [0] + rpn[:-1])]
    assert pp == ppn
    assert [pam4.gray(p) for p in pp] == gpn
    # only UIs 1 and 6 carry a bit error after precoding (the point of the example)
    assert [i for i in range(8) if gpn[i] != gn[i]] == [1, 6]
    assert all(bin(gpn[i] ^ gn[i]).count("1") == 1 for i in (1, 6))


def _poly_crc(d: int, msb_first: bool) -> int:
    """Remainder of d(x) * x^5 divided by x^5 + x^2 + 1."""
    bits = [(d >> i) & 1 for i in range(15)]
    order = bits[::-1] if msb_first else bits
    reg = 0
    for b in order:
        fb = ((reg >> 4) & 1) ^ b
        reg = (reg << 1) & 0x1F
        if fb:
            reg ^= 0b00101
    return reg


def test_margin_crc_is_the_polynomial():
    rng = random.Random(SEED)
    ds = [0, 0x7FFF] + [1 << i for i in range(15)] + [rng.getrandbits(15) for _ in range(200)]
    ok = [all(pam4.margin_crc(d) == _poly_crc(d, m) for d in ds) for m in (True, False)]
    assert any(ok), "the Margin CRC equations are not division by x^5 + x^2 + 1 in either bit order"


def test_eieos_and_ts0_levels():
    tx = pam4.LaneTx(3, precode=True)
    tx.send_eieos()
    assert tx.levels == [0] * 32 + [3] * 32
    tx.levels = []
    half = pam4.ts_half("ts0", ts_id=C.TS0_ID, ec=1, eq1=0b1010, eq4=0b0101)
    tx.send_ts(half, ts0=True)
    assert set(tx.levels) <= {0, 3}, "TS0 must use only levels 0 and 3"
    assert pam4.levels_to_bytes(tx.levels[:4])[0] == C.TS0_ID


def test_skp_lfsr_payload_fields():
    """Figure 4-58 / Table 4-55: LFSR payload, type 1b, parity bits, two copies of LFSR[22:0]."""
    for par in (0, 1):
        for lfsr in (0x000000, 0x7FFFFF, 0x1DBFBC, 0x5A5A5A & 0x7FFFFF):
            pl = int.from_bytes(pam4.skp(par, lfsr)[32:], "little")
            for base in (0, 20, 40, 60):
                assert (pl >> base) & 1 == 1, "PHY Payload Type 1b (LFSR)"
                assert (pl >> (base + 1)) & 0b111 == 0b111 * par, "Port / Retimer 1 / Retimer 2 Parity"
            copy0 = ((pl >> 4) & 0xFFFF) | ((pl >> 24) & 0x7F) << 16
            copy1 = ((pl >> 32) & 0xFF) | ((pl >> 44) & 0x7FFF) << 8
            assert copy0 == copy1 == lfsr
            p = bin(lfsr).count("1") & 1
            assert (pl >> 31) & 1 == p and (pl >> 59) & 1 == p, "even parity of LFSR[22:0]"


def test_margin_payload_fields():
    for par in (0, 1):
        pl = pam4.phy_payload(par)
        for base in (0, 20, 40, 60):
            assert (pl >> base) & 1 == 0, "PHY Payload Type 0 (Margin)"
            assert (pl >> (base + 1)) & 0b111 == 0b111 * par, "Port / Retimer 1 / Retimer 2 Parity"
        for rcv, typ, use, pay in (((pl >> 13) & 7, (pl >> 16) & 7, (pl >> 19) & 1, (pl >> 24) & 0xFF),
                                   ((pl >> 45) & 7, (pl >> 48) & 7, (pl >> 51) & 1, (pl >> 52) & 0xFF)):
            assert (rcv, typ, use, pay) == (0, 0b111, 0, 0x9C), "No Command (§4.2.18.1)"
        d = 0x9C << 7 | 0b111 << 3
        assert (pl >> 8) & 0x1F == pam4.margin_crc(d)
        assert ((pl >> 36) & 0xF) | ((pl >> 44) & 1) << 4 == pam4.margin_crc(d)
    assert pam4.skp(0)[:32].hex() == "f00ff00f" * 6 + "fff000f0" * 2
    assert pam4.skp(1, ts0=True)[32:] == bytes([0xF0] * 8)


def _stream(rng: random.Random, n: int):
    """Random Ordered Sets and data, as a transmitter may send them."""
    ops = []
    for _ in range(n):
        k = rng.choice(["ts1", "ts2", "ts0", "eieos", "eios", "sds", "skp", "data", "data"])
        if k in ("ts1", "ts2"):
            ops.append((k, pam4.ts_half("ts_1b1b", ts_id=C.TS1_ID_1B if k == "ts1" else C.TS2_ID_1B,
                                        sym1=rng.randrange(256), sym2=rng.randrange(256), sym3=rng.randrange(256),
                                        sym4=rng.randrange(256), link_speeds=0b10111,
                                        speed_change=rng.randrange(2), training_ctrl=rng.choice((0, 1)))))
        elif k == "ts0":
            ops.append((k, pam4.ts_half("ts0", ts_id=C.TS0_ID, ec=rng.randrange(4), eq1=rng.randrange(16),
                                        eq4=rng.randrange(16), eq5=rng.randrange(4))))
        elif k == "data":
            ops.append((k, rng.randbytes(rng.choice((8, 16, 64)))))
        else:
            ops.append((k, None))
    return ops


@pytest.mark.parametrize("precode", [False, True])
@pytest.mark.parametrize("lane", [0, 5])
def test_round_trip(lane, precode):
    rng = random.Random(SEED * 100 + lane * 2 + precode)
    tx = pam4.LaneTx(lane, precode)
    rx = pam4.LaneRx(lane, precode)
    ops = _stream(rng, 400)
    rx_par = 0                       # Data Parity seen by the receiver since the last SKP / SDS
    for k, v in ops:
        n0 = len(tx.levels)
        dc0 = tx.dc
        getattr(tx, {"ts1": "send_ts", "ts2": "send_ts", "ts0": "send_ts", "eieos": "send_eieos",
                     "eios": "send_eios", "sds": "send_sds", "skp": "send_skp", "data": "send_data"}[k])(
            *(() if v is None else (v,)), **({"ts0": True} if k == "ts0" else {}))
        lv = tx.levels[n0:]
        if k in ("ts1", "ts2", "ts0"):
            sym, ts0, dc = rx.ts(lv)
            assert ts0 == (k == "ts0")
            raw = pam4.levels_to_bytes(lv)
            if dc0 > 47 or dc0 < -47:
                want = 0x00 if dc0 > 47 else 0xFF
                assert raw[7] == raw[15] == want and dc == (True, True), f"DC Balance symbol, dc {dc0}"
            else:
                mask = 0xAA if ts0 else 0xFF
                for h in (0, 1):
                    if not dc[h]:
                        assert pam4.ts_half_valid(sym, h, dc[h]), (k, h, sym.hex())
                        assert bytes(x & mask for x in sym[8 * h + 1:8 * h + 7]) == \
                            bytes(x & mask for x in v[1:7])
                    assert sym[8 * h] == v[0]
        elif k == "eieos":
            assert rx.hold(lv) == pam4.eieos()
            rx.reseed()
        elif k == "skp":
            got = rx.hold(lv)
            assert got[:32] == pam4.skp(0)[:32]
            pl = int.from_bytes(got[32:], "little")
            assert (pl >> 1) & 1 == rx_par, "Data Parity of the SKP = parity of the data since the last SKP / SDS"
            lf = ((pl >> 4) & 0xFFFF) | ((pl >> 24) & 0x7F) << 16
            assert lf == rx.lfsr.state, "the SKP carries the scrambler LFSR (the receiver's is the same)"
            rx_par = 0
        elif k in ("eios", "sds"):
            assert rx.os_raw(lv) == (pam4.eios() if k == "eios" else pam4.sds() * 2)
            if k == "sds":
                rx_par = 0
        else:
            assert rx.data(lv) == v
            for b in rx.scrambled:
                rx_par ^= bin(b).count("1") & 1


def test_dc_balance_symbols_are_used():
    """A long run of TS1 with a strong bias drives the running DC Balance past 47: Symbols 7 and 15
    become 00h (balance > +47) or FFh (< -47), unscrambled, which pulls it back."""
    tx = pam4.LaneTx(0)
    half = pam4.ts_half("ts_1b1b", ts_id=C.TS1_ID_1B, sym1=0xFF, sym2=0xFF, sym3=0xFF, sym4=0xFF,
                        link_speeds=0b10111)
    seen = set()
    for _ in range(400):
        dc0 = tx.dc
        n0 = len(tx.levels)
        tx.send_ts(half)
        raw = pam4.levels_to_bytes(tx.levels[n0:])
        if dc0 > 47:
            assert raw[7] == raw[15] == 0x00
            seen.add("00")
        elif dc0 < -47:
            assert raw[7] == raw[15] == 0xFF
            seen.add("FF")
        assert -DC_MAX <= tx.dc <= DC_MAX
    assert seen, "the running DC Balance never went past +/-47"


DC_MAX = pam4.DC_LIMIT
