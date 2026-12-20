"""TLP codec and flit packing/unpacking, including the Table 4-15 placement example."""

from __future__ import annotations

import random

import pytest

from refmodel import flit, tlp
from refmodel.flit import FlitPacker, TlpExtractor


# ----------------------------------------------------------------------------- TLP codec


def _random_tlp(rng: random.Random) -> tlp.Tlp:
    kind = rng.choice(["mwr", "mrd", "cfgrd", "cfgwr", "cpl", "cpld", "msg", "msgd"])
    addr = rng.choice([rng.getrandbits(32) & ~3, (rng.getrandbits(30) << 34) | (rng.getrandbits(32) & ~3)])
    if kind == "mwr":
        n = rng.randint(1, 64)
        be = rng.choice([None, 0x1])
        return tlp.mem_write(addr, bytes(rng.getrandbits(8) for _ in range(4 * n)), tag=rng.getrandbits(14),
                             first_be=be, last_be=None if be is None or n == 1 else 0xF)
    if kind == "mrd":
        return tlp.mem_read(addr, rng.randint(1, 1024), tag=rng.getrandbits(14))
    if kind == "cfgrd":
        return tlp.cfg_read(rng.getrandbits(16), rng.getrandbits(10), tag=rng.getrandbits(14))
    if kind == "cfgwr":
        return tlp.cfg_write(rng.getrandbits(16), rng.getrandbits(10), bytes(4), tag=rng.getrandbits(14))
    if kind == "cpl":
        return tlp.completion(rng.getrandbits(16), rng.getrandbits(16), rng.getrandbits(14), 0, status=1)
    if kind == "cpld":
        n = rng.randint(1, 32)
        return tlp.completion(rng.getrandbits(16), rng.getrandbits(16), rng.getrandbits(14), 4 * n,
                              lower_addr=rng.getrandbits(7), data=bytes(4 * n))
    if kind == "msg":
        return tlp.message(0x30, route=0)
    return tlp.message(0x7E, route=0b100, data=bytes(rng.getrandbits(8) for _ in range(8)))


def test_tlp_round_trip_and_size():
    rng = random.Random(21)
    for _ in range(2000):
        t = _random_tlp(rng)
        raw = t.to_bytes()
        assert tlp.size_dw(raw) * 4 == len(raw)
        assert tlp.Tlp.from_bytes(raw) == t


def test_tlp_examples():
    # MWr32 1 DW: 3 DW header, no OHC (implied byte enables), 1 DW payload.
    t = tlp.mem_write(0x1000, b"\x11\x22\x33\x44")
    assert t.size_dw == 4 and t.ohc == b""
    # Non-default byte enables need OHC-A1 (§2.2.5.2).
    t = tlp.mem_write(0x1000, bytes(4), first_be=0x3)
    assert t.dw0["ohc"] == 1 and t.size_dw == 5
    # Config requests always carry OHC-A3; 64-bit addresses use the 4-DW header.
    assert tlp.cfg_read(0x0100, 0).size_dw == 4
    assert tlp.mem_read(0x1_0000_0000, 1).size_dw == 4
    # Length 0 means 1024 DW.
    t = tlp.mem_write(0, bytes(4096))
    assert t.dw0["length"] == 0 and tlp.size_dw(t.to_bytes()) == 3 + 1024


def test_prefix_belongs_to_following_tlp():
    prefix = bytes([0x8D, 0x80, 0, 0])  # Flit Mode local prefix, dedicated credit
    t = tlp.mem_write(0x40, bytes(8))
    raw = prefix + t.to_bytes()
    parsed = tlp.Tlp.from_bytes(raw)
    assert parsed.prefixes == [prefix] and parsed.hdr == t.hdr


# ----------------------------------------------------------------------------- flits


def test_table_4_15_example():
    """§4.2.3.4.1 Table 4-15 (x16): the second flit of the example, DW by DW.
    Previous flit: a 57-DW filler TLP, then the first 2 DW of TLP 19 (3-DW header + 1 DW data)."""
    p = FlitPacker()
    hi = 0x1_0000_0000
    p.push(tlp.mem_write(0x0, bytes(4 * 54)).to_bytes())      # filler: 57 DW
    t19 = p.push(tlp.mem_write(0x100, bytes(4)).to_bytes())   # 3 DW hdr + 1 DW data
    t20 = p.push(tlp.mem_write(hi, bytes(4)).to_bytes())      # 4 DW hdr + 1 DW data
    p.idle()
    t21 = p.push(tlp.mem_write(hi, bytes(8)).to_bytes())      # 4 DW hdr + 2 DW data
    p.idle()
    t22 = p.push(tlp.mem_read(0x200, 1).to_bytes())           # 3 DW hdr
    t23 = p.push(tlp.mem_write(hi, bytes(24)).to_bytes())     # 4 DW hdr + 6 DW data
    p.idle()
    p.idle()
    t24 = p.push(tlp.mem_write(0x300, bytes(80)).to_bytes())  # 3 DW hdr + 20 DW data
    flits = p.flits_ready()
    assert len(flits) == 2
    slots = flits[1][1]
    expected = ([(t19, 2), (t19, 3)] + [(t20, i) for i in range(5)] + ["NOP"]
                + [(t21, i) for i in range(6)] + ["NOP"] * 2
                + [(t22, i) for i in range(3)] + [(t23, i) for i in range(10)] + ["NOP"] * 7
                + [(t24, i) for i in range(23)])
    got = ["NOP" if s.kind == "nop" else (s.ref, s.dw) for s in slots]
    assert got == expected


def test_nop_padding_rule():
    p = FlitPacker()
    p.push(tlp.mem_read(0, 1).to_bytes())  # 3 DW
    p.idle()                               # NOP at DW 3 only (next boundary is DW 4)
    p.push(tlp.mem_read(0, 1).to_bytes())  # DW 4..6
    p.flush()
    (bytes_, slots), = p.flits_ready()
    assert [s.kind for s in slots[:8]] == ["tlp"] * 3 + ["nop"] + ["tlp"] * 3 + ["nop"]


def test_max_8_tlps_per_half():
    p = FlitPacker()
    for _ in range(40):
        p.push(tlp.mem_read(0, 1).to_bytes())  # 3-DW TLPs: 10 would fit in a half
    p.flush()
    for _bytes, slots in p.flits_ready():
        for half in (slots[:32], slots[32:]):
            assert len({s.ref for s in half if s.kind == "tlp"}) <= 8


def test_pack_build_check_extract_round_trip():
    rng = random.Random(31)
    sent = [_random_tlp(rng).to_bytes() for _ in range(400)]
    p = FlitPacker()
    for raw in sent:
        if rng.random() < 0.2:
            p.idle()
        if rng.random() < 0.1:
            raw = bytes([0x8D, 0x80, 0, 0]) + raw  # with a local prefix
        p.push(raw)
    p.flush()
    ex = TlpExtractor()
    got = []
    for seq, (tlp_bytes, _slots) in enumerate(p.flits_ready()):
        f = flit.build(tlp_bytes, dict(flit_usage=1, seq_num=(seq + 1) % 1024))
        # Corrupt one byte: FEC must fix it.
        bad = bytearray(f)
        bad[rng.randrange(256)] ^= rng.randrange(1, 256)
        chk = flit.check(bytes(bad))
        assert chk.valid and chk.tlp_bytes == tlp_bytes and chk.dlp["seq_num"] == (seq + 1) % 1024
        got += ex.feed(chk.tlp_bytes)
    assert [g[-len(s):] for g, s in zip(got, sent)] == sent
    assert len(got) == len(sent)


def test_crc_catches_what_fec_cannot():
    rng = random.Random(41)
    f = flit.build(bytes(rng.getrandbits(8) for _ in range(236)), dict(flit_usage=1, seq_num=1))
    caught = 0
    for _ in range(500):
        bad = bytearray(f)
        for p in rng.sample(range(0, 249, 3), 2):  # two bad bytes in group 0
            bad[p] ^= rng.randrange(1, 256)
        caught += not flit.check(bytes(bad)).valid
    assert caught == 500


def test_build_rejects_wrong_size():
    with pytest.raises(ValueError):
        flit.build(bytes(10), bytes(6))
