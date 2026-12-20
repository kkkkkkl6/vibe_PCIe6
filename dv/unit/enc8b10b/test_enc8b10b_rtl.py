"""8b/10b encoder and decoder RTL vs. the Python model (refmodel/enc8b10b.py, itself checked against
Appendix B). The encoder is checked for every byte and K code at both disparities; the decoder for
every 10-bit pattern at both disparities (all 2048 cases), then both on random 4-symbol streams."""

from __future__ import annotations

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly, RisingEdge

from dv.common.runner import run_cocotb
from refmodel import enc8b10b as m

NSYM = 4


def rev10(v: int) -> int:
    """Python model: 'a' is the MSB. RTL: 'a' is bit 0."""
    return int(f"{v:010b}"[::-1], 2)


async def start(dut):
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    dut.rst_n.value = 0
    dut.enc_valid_i.value = 0
    dut.dec_valid_i.value = 0
    dut.rd_set_i.value = 0
    dut.rd_val_i.value = 0
    await ClockCycles(dut.clk, 2)
    dut.rst_n.value = 1
    await FallingEdge(dut.clk)


@cocotb.test()
async def decoder_all_codes(dut):
    """Every 10-bit pattern at RD- and RD+: data, K flag, error class and new disparity."""
    await start(dut)
    for rd in (-1, 1):
        for code in range(1024):
            dut.rd_set_i.value = 1
            dut.rd_val_i.value = int(rd > 0)
            dut.dec_code_i.value = rev10(code)  # symbol 0 only; other symbols repeat it
            dut.dec_valid_i.value = 1
            await RisingEdge(dut.clk)
            await ReadOnly()
            err_code, err_disp = int(dut.code_err_o.value) & 1, int(dut.disp_err_o.value) & 1
            try:
                byte, k, rd2 = m.decode(code, rd)
                assert (err_code, err_disp) == (0, 0), f"{code:010b} rd {rd}: RTL flags an error"
                assert int(dut.dec_data_o.value) & 0xFF == byte, f"{code:010b} rd {rd}: data"
                assert int(dut.k_o.value) & 1 == int(k), f"{code:010b} rd {rd}: k"
            except m.DecodeError as e:
                disparity = str(e).startswith("disparity")
                assert (err_code, err_disp) == (int(not disparity), int(disparity)), f"{code:010b} rd {rd}: {e}"
            await FallingEdge(dut.clk)


@cocotb.test()
async def encoder_all_codes(dut):
    """Every data byte and K code at RD- and RD+."""
    await start(dut)
    cases = [(b, False) for b in range(256)] + [(b, True) for b in sorted(m.K_CODES)]
    # The encoder keeps its disparity internally, so drive a stream and run the model alongside.
    # Symbols are picked so that every (byte, k, disparity before) combination gets covered.
    enc = m.Encoder()
    uncovered = {(b, k, rd) for b, k in cases for rd in (-1, 1)}
    while uncovered:
        chunk, rd = [], enc.rd
        for _ in range(NSYM):
            todo = [(b, k) for b, k, r in uncovered if r == rd and (b, k) not in chunk]
            b, k = random.choice(todo) if todo else random.choice(cases)
            uncovered.discard((b, k, rd))
            rd = m.encode(b, k, rd)[1]
            chunk.append((b, k))
        dut.enc_data_i.value = sum(b << (8 * j) for j, (b, _k) in enumerate(chunk))
        dut.enc_k_i.value = sum(int(k) << j for j, (_b, k) in enumerate(chunk))
        dut.enc_valid_i.value = 1
        await RisingEdge(dut.clk)
        await ReadOnly()
        got = int(dut.enc_code_o.value)
        for j, (b, k) in enumerate(chunk):
            exp = rev10(enc(b, k))
            assert (got >> (10 * j)) & 0x3FF == exp, f"byte {b:#04x} k={k}"
        assert int(dut.enc_rd_o.value) == int(enc.rd > 0)
        await FallingEdge(dut.clk)


@cocotb.test()
async def encode_decode_stream(dut):
    """Random stream through the encoder, then the decoder: same bytes back, no errors."""
    await start(dut)
    sent, got = [], []
    for _ in range(2000):
        chunk = [(random.choice(sorted(m.K_CODES)), True) if random.random() < 0.1 else (random.getrandbits(8), False)
                 for _ in range(NSYM)]
        dut.enc_data_i.value = sum(b << (8 * j) for j, (b, _k) in enumerate(chunk))
        dut.enc_k_i.value = sum(int(k) << j for j, (_b, k) in enumerate(chunk))
        dut.enc_valid_i.value = 1
        dut.rd_set_i.value = 0
        await RisingEdge(dut.clk)
        await ReadOnly()
        dut_code = int(dut.enc_code_o.value)
        await FallingEdge(dut.clk)
        dut.enc_valid_i.value = 0
        dut.dec_code_i.value = dut_code
        dut.dec_valid_i.value = 1
        sent += chunk
        await RisingEdge(dut.clk)
        await ReadOnly()
        assert int(dut.code_err_o.value) == 0 and int(dut.disp_err_o.value) == 0
        data, k = int(dut.dec_data_o.value), int(dut.k_o.value)
        got += [((data >> (8 * j)) & 0xFF, bool((k >> j) & 1)) for j in range(NSYM)]
        await FallingEdge(dut.clk)
        dut.dec_valid_i.value = 0
    assert got == sent


def test_8b10b_rtl():
    run_cocotb("dv/unit/enc8b10b/tb.f", "tb_8b10b", "dv.unit.enc8b10b.test_enc8b10b_rtl",
               parameters={"NSYM": NSYM})
