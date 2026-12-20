"""Flit FEC: 3-way interleaved single-byte-correcting ECC (PCIe 6.0 §4.2.3.4.4).

GF(2^8) with primitive polynomial x^8+x^4+x^3+x^2+1. Flit bytes 0..249 (TLP + DLP + CRC) are split
into 3 groups by position mod 3; each group is a code word of 84 data bytes plus 2 ECC bytes:
  * data index i of group g is flit byte 3*i + g (i < 83); index 83 is flit byte 249 for group 0
    and 0 for groups 1 and 2
  * check  = sum over i of data[i] * a^(84 - i)        (GF(2^8) multiply-add)
  * parity = XOR of data[0..83]
ECC byte placement in the flit: 250 = check1, 251 = check2, 252 = check0,
253 = parity1, 254 = parity2, 255 = parity0 (Table 4-15: ECC1[0] ECC2[0] ECC0[0] ECC1[1] ECC2[1] ECC0[1]).

Decoding a group: syndromes Sp = parity XOR received parity, Sc = check XOR received check.
A single bad data byte at index j with error value e gives Sp = e and Sc = e * a^(84 - j), so
j = 84 - (log Sc - log Sp) mod 255. Only Sp set -> the parity byte itself is bad (index 85);
only Sc set -> the check byte is bad (index 84); j >= 84 otherwise -> uncorrectable.
"""

from __future__ import annotations

from dataclasses import dataclass

from refmodel.gf256 import POLY_FEC, field

FEC_IN_BYTES = 250
FLIT_BYTES = 256
GROUP_DATA = 84
CHECK_POS = {0: 252, 1: 250, 2: 251}
PARITY_POS = {0: 255, 1: 253, 2: 254}


def group_data(flit: bytes, g: int) -> list[int]:
    d = [flit[3 * i + g] for i in range(83)]
    d.append(flit[249] if g == 0 else 0)
    return d


def group_ecc(data84: list[int]) -> tuple[int, int]:
    """(check, parity) for one 84-byte group."""
    gf = field(POLY_FEC)
    check = parity = 0
    for i, b in enumerate(data84):
        parity ^= b
        check ^= gf.mul(b, gf.pow_alpha(GROUP_DATA - i))
    return check, parity


def encode(data250: bytes) -> bytes:
    """Return the full 256-byte flit (input bytes followed by 6 ECC bytes)."""
    if len(data250) != FEC_IN_BYTES:
        raise ValueError(f"expected {FEC_IN_BYTES} bytes, got {len(data250)}")
    out = bytearray(data250) + bytearray(6)
    for g in range(3):
        check, parity = group_ecc(group_data(data250, g))
        out[CHECK_POS[g]] = check
        out[PARITY_POS[g]] = parity
    return bytes(out)


@dataclass
class GroupResult:
    synd_check: int
    synd_parity: int
    no_error: bool
    single_error: bool
    unc_error: bool
    error_index: int  # 0..83 data index, 84 = check byte, 85 = parity byte; 0 if none/uncorrectable
    error_magnitude: int


def _flit_pos(g: int, idx: int) -> int:
    if idx == 84:
        return CHECK_POS[g]
    if idx == 85:
        return PARITY_POS[g]
    if idx == 83:
        return 249 if g == 0 else -1  # groups 1, 2: index 83 is padding, not in the flit
    return 3 * idx + g


def decode(flit: bytes) -> tuple[bytes, list[GroupResult]]:
    """Correct up to one bad byte per group. Returns (corrected bytes 0..249, per-group results).

    Like the reference RTL, a group whose syndromes point at data index >= 84 is uncorrectable and
    left unchanged; an error pointing at the padding byte of groups 1 and 2 is treated the same way
    as any other single error inside the code word (it changes no flit byte)."""
    if len(flit) != FLIT_BYTES:
        raise ValueError(f"expected {FLIT_BYTES} bytes, got {len(flit)}")
    gf = field(POLY_FEC)
    out = bytearray(flit[:FEC_IN_BYTES])
    results = []
    for g in range(3):
        check, parity = group_ecc(group_data(flit, g))
        sc = check ^ flit[CHECK_POS[g]]
        sp = parity ^ flit[PARITY_POS[g]]
        r = GroupResult(sc, sp, False, False, False, 0, sp)
        if sc == 0 and sp == 0:
            r.no_error = True
        elif sc == 0:
            r.single_error, r.error_index = True, 85
        elif sp == 0:
            r.single_error, r.error_index, r.error_magnitude = True, 84, sc
        else:
            j = GROUP_DATA - ((gf.log[sc] - gf.log[sp]) % 255)
            if j < 0 or j >= GROUP_DATA:
                r.unc_error = True
            else:
                r.single_error, r.error_index = True, j
                pos = _flit_pos(g, j)
                if 0 <= pos < FEC_IN_BYTES:
                    out[pos] ^= sp
        results.append(r)
    return bytes(out), results
