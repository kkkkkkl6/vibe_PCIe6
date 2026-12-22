"""Block test of p6_ts_map: TS0 / TS1 / TS2 symbols at 32 and 64 GT/s against the VIP codec (dv/vip/link/codec.py),
which packs them with the generated field tables (Tables 4-25, 4-26, 4-28, 4-29).

  ts_map_tx   random equalization fields -> symbols, every kind of TS in every phase
  ts_map_rx   symbols of the codec, with random Reserved bits -> fields"""

from __future__ import annotations

import random

import cocotb
from cocotb.triggers import Timer

from dv.common.runner import run_cocotb
from dv.vip.link.codec import EqInfo, eq_symbols32, eq_symbols64, eq_ts_symbol, ts0_symbols

NL = 4
ODD = 0xAA            # bits of a TS0 symbol that carry information (Table 4-29)


def pack_eq(e: EqInfo) -> int:
    """eq_ts_t. FS and LF travel in the places of C-1 and C0."""
    cm2, cm1, c0, cp1 = (0, e.fs, e.lf, 0) if e.fs or e.lf else e.coef
    c = cm2 << 18 | cm1 << 12 | c0 << 6 | cp1
    return (e.ec << 30 | e.rst << 29 | e.use_preset << 28 | e.preset << 24 | c << 3 | e.reject << 2 |
            e.precode << 1 | e.extend)


def rand_eq(rng: random.Random, kind: str) -> EqInfo:
    """Only what the TS can carry in its phase, so that the fields read back are the fields sent."""
    b = lambda: rng.random() < 0.5                                             # noqa: E731
    ec, preset, ext = rng.randrange(4), rng.randrange(11), b()
    fslf = dict(fs=rng.randrange(1, 64), lf=rng.randrange(64))
    if kind == "ts0":
        if ec < 2:
            return EqInfo(ec, preset=preset, extend=ext, **fslf)
        if ec == 3:
            return EqInfo(3, extend=ext)
        if b():
            return EqInfo(2, b(), preset, True, extend=ext)
        return EqInfo(2, b(), 0, False, (rng.randrange(8), rng.randrange(16), rng.randrange(64), rng.randrange(32)),
                      extend=ext)
    if kind == "ts1_32" and ec == 1:
        return EqInfo(1, b(), preset, b(), (0, 0, 0, 0), reject=b(), precode=b(), extend=ext, **fslf)
    if kind == "ts1_32":
        coef = (0, rng.randrange(64), rng.randrange(64), rng.randrange(64))
    else:
        coef = (rng.randrange(8), rng.randrange(16), rng.randrange(64), rng.randrange(32))
    return EqInfo(ec, b(), preset, b(), coef, 0, 0, b(), b(), ext)


def lanes(v, w: int) -> list[int]:
    return [int(v.value) >> w * i & (1 << w) - 1 for i in range(NL)]


def join(vals: list[int], w: int) -> int:
    return sum(v << w * i for i, v in enumerate(vals))


async def _idle(dut) -> None:
    for s in ("rate64_i", "nums_i", "pad_only_i", "ts2_i", "ts0_i", "eq_ts_i", "req_eq_i", "eq_i", "link_pad_i", "link_i",
              "lane_pad_i", "lane_i", "rate_id_i", "ctrl_i", "own_link_i", "own_lane_i", "rx_valid_i", "rx32_i", "rx64_i"):
        getattr(dut, s).value = 0
    await Timer(1, "ns")


@cocotb.test()
async def ts_map_tx(dut):
    rng = random.Random(cocotb.RANDOM_SEED)
    await _idle(dut)
    for _ in range(3000):
        kind = rng.choice(("ts0", "ts1_32", "ts1_64", "eq_ts2"))
        es = [rand_eq(rng, kind) for _ in range(NL)]
        rid, link, ln = rng.randrange(256), rng.randrange(256), [rng.randrange(16) for _ in range(NL)]
        dut.eq_i.value = join([pack_eq(e) for e in es], 32)
        dut.ts0_i.value, dut.ts2_i.value = int(kind == "ts0"), int(kind == "eq_ts2")
        dut.eq_ts_i.value = int(kind == "eq_ts2")
        dut.rate_id_i.value, dut.link_i.value, dut.lane_i.value = rid, link, join(ln, 8)
        await Timer(1, "ns")
        t32, t64, s6 = lanes(dut.tx32_o, 72), lanes(dut.tx64_o, 48), lanes(dut.eq_sym_o, 8)
        for i, e in enumerate(es):
            b32, b64 = t32[i].to_bytes(9, "little"), t64[i].to_bytes(6, "little")
            if kind == "ts0":
                want = bytes(x & ODD for x in ts0_symbols(e)[1:7])
                assert bytes(x & ODD for x in b64) == want, (e, b64.hex(), want.hex())
            elif kind == "ts1_64":
                assert b64[:4] == eq_symbols64(e), (e, b64.hex())
            elif kind == "ts1_32":
                assert b32[:5] == bytes([link, ln[i], 0, rid, 0])
                assert b32[5:] == eq_symbols32(e), (e, b32.hex())
            else:
                want = eq_ts_symbol((e.preset, e.precode))
                assert s6[i] == want and b32[5:] == bytes([0, want, 0x45, 0x45]), (e, b32.hex())


@cocotb.test()
async def ts_map_rx(dut):
    rng = random.Random(cocotb.RANDOM_SEED)
    await _idle(dut)
    for _ in range(3000):
        kind = rng.choice(("ts0", "ts1_32", "ts1_64", "eq_ts2"))
        es = [rand_eq(rng, kind) for _ in range(NL)]
        r64, r32 = [], []
        for e in es:
            if kind == "ts0":
                s = int.from_bytes(bytes(x & ODD for x in ts0_symbols(e)[1:7]), "little")
                r64.append(3 << 48 | s)
            elif kind == "ts1_64":
                r64.append(1 << 48 | int.from_bytes(eq_symbols64(e) + bytes([0x2E, 0]), "little"))
            elif kind == "ts1_32":
                sym = bytes([1, 2, 0, 0x2F, 0]) + eq_symbols32(e)
                # bit 7 of symbol 9 is the parity bit: the map must not look at it
                r32.append(int.from_bytes(sym, "little") | rng.randrange(2) << 71)
            else:
                sym = bytes([1, 2, 0, 0x2F, 0, 0, eq_ts_symbol((e.preset, e.precode)), 0x45, 0x45])
                r32.append(1 << 72 | int.from_bytes(sym, "little"))
        dut.rate64_i.value, dut.rx_valid_i.value = int(bool(r64)), 0xF
        dut.rx64_i.value, dut.rx32_i.value = join(r64, 50), join(r32, 73)
        await Timer(1, "ns")
        assert int(dut.ts_valid_o.value) == 0xF
        for e, t in zip(es, lanes(dut.ts_o, 73)):
            eq, ts0, eqts, ts2 = t >> 35 & 0xFFFF_FFFF, t >> 72, t >> 71 & 1, t >> 34 & 1
            assert (ts0, eqts, ts2) == (kind == "ts0", kind == "eq_ts2", kind == "eq_ts2"), kind
            want = pack_eq(EqInfo(preset=e.preset, precode=e.precode) if kind == "eq_ts2" else e)
            assert eq == want, f"{kind} {e}: {eq:08x}, expected {want:08x}"


def test_ts_map():
    run_cocotb(filelist="dv/test/mac_blocks/ts_map.f", toplevel="p6_ts_map",
               test_module="dv.test.mac_blocks.test_ts_map", expect_tests=2)
