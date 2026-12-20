"""Python FEC model vs. the PCI-SIG reference FEC RTL (Appendix J attachments), run in Verilator.

The reference RTL is part of the spec, so this test only runs where the local spec attachments are
present. It checks encoding, and decoding with 0, 1, 2 and many bad bytes, byte for byte and flag
for flag."""

from __future__ import annotations

import random

import cocotb
from cocotb.triggers import Timer

from dv.common.runner import run_cocotb
from dv.common.spec import ATT_DIR, requires_attachments
from refmodel import flit_fec

N = 400


def _le(b: bytes) -> int:
    return int.from_bytes(b, "little")


def _bytes(v, n: int) -> bytes:
    return int(v).to_bytes(n, "little")


@cocotb.test()
async def encoder_matches(dut):
    rng = random.Random(1)
    for _ in range(N):
        data = bytes(rng.getrandbits(8) for _ in range(250))
        dut.enc_in.value = _le(data)
        await Timer(1, unit="ns")
        assert _bytes(dut.enc_out.value, 256) == flit_fec.encode(data)


@cocotb.test()
async def decoder_matches(dut):
    rng = random.Random(2)
    cases = 0
    for it in range(N + 256):
        good = flit_fec.encode(bytes(rng.getrandbits(8) for _ in range(250)))
        bad = bytearray(good)
        if it < 256:
            bad[it] ^= rng.randrange(1, 256)                 # every single-byte position
        else:
            for p in rng.sample(range(256), rng.choice([0, 1, 2, 3, 6, 20])):
                bad[p] ^= rng.randrange(1, 256)
        dut.dec_in.value = _le(bytes(bad))
        await Timer(1, unit="ns")
        out, groups = flit_fec.decode(bytes(bad))
        assert _bytes(dut.dec_out.value, 250) == out, f"case {it}: corrected data differs"
        for g, r in enumerate(groups):
            assert int(dut.no_error.value) >> g & 1 == r.no_error, f"case {it} group {g} no_error"
            assert int(dut.single_error.value) >> g & 1 == r.single_error, f"case {it} group {g} single"
            assert int(dut.unc_error.value) >> g & 1 == r.unc_error, f"case {it} group {g} unc"
            if r.single_error:
                assert int(getattr(dut, f"err_byte{g}").value) == r.error_index, f"case {it} group {g} index"
        cases += 1
    assert cases == N + 256


@requires_attachments
def test_fec_vs_reference_rtl():
    srcs = [ATT_DIR / f for f in ("ecc_84to86_encoder.sv", "ecc_86to84_decoder.sv",
                                  "ecc_250to256_encoder.sv", "ecc_256to250_decoder.sv")]
    run_cocotb(
        filelist="dv/unit/refmodel/ref_fec.f",
        toplevel="ref_fec_wrap",
        test_module="dv.unit.refmodel.test_fec_vs_ref_rtl",
        extra_sources=srcs,
        build_args=[f"-I{ATT_DIR}", "-Wno-lint", "-Wno-style"],
    )
