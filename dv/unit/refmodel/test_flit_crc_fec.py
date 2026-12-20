"""Flit CRC vs. the Appendix K generator matrix, and flit FEC vs. the reference alpha table plus
error-correction properties. (The FEC model is also run against the PCI-SIG reference RTL in
test_fec_vs_ref_rtl.py.)"""

from __future__ import annotations

import random
import re

from dv.common.spec import attachment, requires_attachments
from refmodel import flit_crc, flit_fec
from refmodel.gf256 import POLY_CRC, POLY_FEC, field


@requires_attachments
def test_crc_matches_appendix_k_generator_matrix():
    """The CRC is linear, so checking every single-bit input against its matrix row checks it fully.
    gen_matrix.txt: 1936 rows from data bit (241,7) down to (0,0); 8 columns = flit bytes 249..242."""
    rows = [bytes.fromhex(l) for l in attachment("gen_matrix.txt").read_text().splitlines() if l.strip()]
    assert len(rows) == 1936
    for r, expected in enumerate(rows):
        byte, bit = 241 - r // 8, 7 - r % 8
        data = bytearray(242)
        data[byte] = 1 << bit
        assert flit_crc.crc8b(bytes(data)) == expected[::-1], f"row {r} (byte {byte}, bit {bit})"


@requires_attachments
def test_fec_alpha_table_matches_reference():
    """alpha_powers.vh lists alpha^i for i = 255 down to 0 (SV array [255:0] written MSB first)."""
    text = attachment("alpha_powers.vh").read_text()
    first = text.split("alpha_power_i_to_i")[0]
    vals = [int(v, 16) for v in re.findall(r"8'h([0-9a-fA-F]{1,2})", first)]
    assert len(vals) == 256
    gf = field(POLY_FEC)
    table = list(reversed(vals))  # table[i] = alpha^i
    assert table[:255] == [gf.pow_alpha(i) for i in range(255)]


def test_crc_generator_roots_and_linearity():
    gf = field(POLY_CRC)
    g = flit_crc.generator()
    for i in range(1, 9):  # g(alpha^i) = 0
        x, acc = gf.pow_alpha(i), 0
        for c in g:
            acc = gf.mul(acc, x) ^ c
        assert acc == 0
    rng = random.Random(5)
    a, b = bytes(rng.getrandbits(8) for _ in range(242)), bytes(rng.getrandbits(8) for _ in range(242))
    ab = bytes(x ^ y for x, y in zip(a, b))
    assert flit_crc.crc8b(ab) == bytes(x ^ y for x, y in zip(flit_crc.crc8b(a), flit_crc.crc8b(b)))
    assert flit_crc.crc8b(bytes(242)) == bytes(8)


def _random_flit(rng):
    return flit_fec.encode(bytes(rng.getrandbits(8) for _ in range(250)))


def test_fec_corrects_every_single_byte_error():
    rng = random.Random(11)
    flit = _random_flit(rng)
    out, groups = flit_fec.decode(flit)
    assert out == flit[:250] and all(g.no_error for g in groups)
    for pos in range(256):
        bad = bytearray(flit)
        bad[pos] ^= rng.randrange(1, 256)
        out, groups = flit_fec.decode(bytes(bad))
        assert out == flit[:250], f"byte {pos} not corrected"
        assert sum(g.single_error for g in groups) == 1 and not any(g.unc_error for g in groups)


def test_fec_burst_up_to_16_bits_is_corrected():
    """3-way interleave: any burst of up to 16 bits on one Lane touches at most one byte per group
    (§4.2.3.4.4). On the wire a Lane carries consecutive flit bytes, so a 3-byte burst is the case."""
    rng = random.Random(12)
    flit = _random_flit(rng)
    for start in range(0, 254):
        bad = bytearray(flit)
        for p in range(start, start + 3):
            bad[p] ^= rng.randrange(1, 256)
        out, groups = flit_fec.decode(bytes(bad))
        assert out == flit[:250], f"burst at {start}"


def test_fec_two_errors_in_a_group_are_not_silently_accepted():
    """Two bad bytes in one group: the ECC either flags it uncorrectable or miscorrects; in the
    second case the flit CRC must catch it (checked in test_flit.py)."""
    rng = random.Random(13)
    flit = _random_flit(rng)
    flagged = 0
    for _ in range(300):
        bad = bytearray(flit)
        i, j = rng.sample(range(83), 2)
        bad[3 * i] ^= rng.randrange(1, 256)
        bad[3 * j] ^= rng.randrange(1, 256)
        out, groups = flit_fec.decode(bytes(bad))
        assert out != flit[:250] or groups[0].unc_error
        flagged += groups[0].unc_error
    assert flagged > 0
