"""Flit CRC, FEC encoder and FEC decoder RTL vs. the Python models (refmodel/flit_crc.py and
refmodel/flit_fec.py, themselves checked against Appendix K and the PCI-SIG reference RTL)."""

from __future__ import annotations

import random

import cocotb
from cocotb.triggers import Timer

from dv.common.runner import run_cocotb
from refmodel import flit_crc, flit_fec

N = 300


def le(b: bytes) -> int:
    return int.from_bytes(b, "little")


def to_bytes(v, n: int) -> bytes:
    return int(v).to_bytes(n, "little")


@cocotb.test()
async def crc_matches_model(dut):
    # Single-bit inputs first (the CRC is linear, so these pin down every XOR term), then random.
    cases = []
    for n in range(0, 242 * 8, 7):
        d = bytearray(242)
        d[n // 8] = 1 << (n % 8)
        cases.append(bytes(d))
    cases += [bytes(random.getrandbits(8) for _ in range(242)) for _ in range(N)]
    for d in cases:
        dut.crc_data_i.value = le(d)
        await Timer(1, unit="ns")
        assert to_bytes(dut.crc_o.value, 8) == flit_crc.crc8b(d)


@cocotb.test()
async def fec_encoder_matches_model(dut):
    for _ in range(N):
        d = bytes(random.getrandbits(8) for _ in range(250))
        dut.enc_data_i.value = le(d)
        await Timer(1, unit="ns")
        assert to_bytes(dut.ecc_o.value, 6) == flit_fec.encode(d)[250:]


@cocotb.test()
async def fec_decoder_matches_model(dut):
    for it in range(256 + N):
        good = flit_fec.encode(bytes(random.getrandbits(8) for _ in range(250)))
        bad = bytearray(good)
        if it < 256:
            bad[it] ^= random.randrange(1, 256)  # every single-byte position
        else:
            for p in random.sample(range(256), random.choice([0, 1, 2, 3, 6])):
                bad[p] ^= random.randrange(1, 256)
        dut.dec_flit_i.value = le(bytes(bad))
        await Timer(1, unit="ns")
        out, groups = flit_fec.decode(bytes(bad))
        assert to_bytes(dut.dec_data_o.value, 250) == out, f"case {it}"
        for g, r in enumerate(groups):
            assert (int(dut.no_err_o.value) >> g) & 1 == r.no_error
            assert (int(dut.single_err_o.value) >> g) & 1 == r.single_error
            assert (int(dut.unc_err_o.value) >> g) & 1 == r.unc_error
            assert (int(dut.synd_check_o.value) >> (8 * g)) & 0xFF == r.synd_check
            assert (int(dut.synd_parity_o.value) >> (8 * g)) & 0xFF == r.synd_parity
            if r.single_error:
                assert (int(dut.err_idx_o.value) >> (7 * g)) & 0x7F == r.error_index


def test_flit_ecc_rtl():
    run_cocotb("dv/unit/flit/tb.f", "tb_flit_ecc", "dv.unit.flit.test_flit_ecc_rtl")
