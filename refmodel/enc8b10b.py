"""8b/10b encoder and decoder (PCIe 6.0 §4.2.1.1, Appendix B; same code as ANSI X3.230 / IEEE 802.3 clause 36).

Built from the 5b/6b and 3b/4b sub-block tables and the running-disparity rule, not from the full
Appendix B table, so the Appendix B table is an independent check (dv/test/refmodel/test_enc8b10b.py).

A 10-bit symbol is an int whose bits, from MSB to LSB, are a b c d e i f g h j (the spec's column
order). Bit 'a' is sent first. Running disparity (rd) is -1 or +1.
"""

from __future__ import annotations

# 5b/6b: EDCBA value -> (code when rd = -1, code when rd = +1), as 'abcdei' strings.
_6B = {
    0: ("100111", "011000"), 1: ("011101", "100010"), 2: ("101101", "010010"), 3: ("110001", "110001"),
    4: ("110101", "001010"), 5: ("101001", "101001"), 6: ("011001", "011001"), 7: ("111000", "000111"),
    8: ("111001", "000110"), 9: ("100101", "100101"), 10: ("010101", "010101"), 11: ("110100", "110100"),
    12: ("001101", "001101"), 13: ("101100", "101100"), 14: ("011100", "011100"), 15: ("010111", "101000"),
    16: ("011011", "100100"), 17: ("100011", "100011"), 18: ("010011", "010011"), 19: ("110010", "110010"),
    20: ("001011", "001011"), 21: ("101010", "101010"), 22: ("011010", "011010"), 23: ("111010", "000101"),
    24: ("110011", "001100"), 25: ("100110", "100110"), 26: ("010110", "010110"), 27: ("110110", "001001"),
    28: ("001110", "001110"), 29: ("101110", "010001"), 30: ("011110", "100001"), 31: ("101011", "010100"),
}
_6B_K28 = ("001111", "110000")

# 3b/4b: HGF value -> (code when rd = -1, code when rd = +1), as 'fghj' strings.
_4B_D = {0: ("1011", "0100"), 1: ("1001", "1001"), 2: ("0101", "0101"), 3: ("1100", "0011"),
         4: ("1101", "0010"), 5: ("1010", "1010"), 6: ("0110", "0110"), 7: ("1110", "0001")}
_4B_A7 = ("0111", "1000")
_4B_K = {0: ("1011", "0100"), 1: ("0110", "1001"), 2: ("1010", "0101"), 3: ("1100", "0011"),
         4: ("1101", "0010"), 5: ("0101", "1010"), 6: ("1001", "0110"), 7: ("0111", "1000")}

# Valid K codes: K28.0-7, K23.7, K27.7, K29.7, K30.7.
K_CODES = frozenset([0x1C, 0x3C, 0x5C, 0x7C, 0x9C, 0xBC, 0xDC, 0xFC, 0xF7, 0xFB, 0xFD, 0xFE])
K28_5 = 0xBC  # COM
K28_0 = 0x1C  # SKP
K23_7 = 0xF7  # PAD


def _next_rd(code: str, rd: int) -> int:
    ones = code.count("1")
    if ones * 2 == len(code):
        return rd
    return 1 if ones * 2 > len(code) else -1


def encode(byte: int, k: bool, rd: int) -> tuple[int, int]:
    """Encode one byte. Returns (10-bit symbol, new running disparity)."""
    if not 0 <= byte < 256 or rd not in (-1, 1):
        raise ValueError("bad input")
    x, y = byte & 0x1F, byte >> 5
    i = 0 if rd < 0 else 1
    if k:
        if byte not in K_CODES:
            raise ValueError(f"K{x}.{y} is not a valid special symbol")
        six = _6B_K28[i] if x == 28 else _6B[x][i]
    else:
        six = _6B[x][i]
    rd = _next_rd(six, rd)
    i = 0 if rd < 0 else 1
    if k:
        four = _4B_K[y][i] if x == 28 else _4B_A7[i]
    elif y == 7 and ((rd < 0 and x in (17, 18, 20)) or (rd > 0 and x in (11, 13, 14))):
        four = _4B_A7[i]  # alternate D.x.A7 avoids a run of five equal bits
    else:
        four = _4B_D[y][i]
    rd = _next_rd(four, rd)
    return int(six + four, 2), rd


# Decode table: (symbol, rd before) -> (byte, k)
_DEC: dict[tuple[int, int], tuple[int, bool]] = {}
for _rd in (-1, 1):
    for _b in range(256):
        _DEC[(encode(_b, False, _rd)[0], _rd)] = (_b, False)
    for _b in K_CODES:
        _DEC[(encode(_b, True, _rd)[0], _rd)] = (_b, True)


class DecodeError(Exception):
    pass


def decode(symbol: int, rd: int) -> tuple[int, bool, int]:
    """Decode one symbol. Returns (byte, is_k, new rd). Raises DecodeError on a code that is not
    valid for the current running disparity (a code or disparity error)."""
    hit = _DEC.get((symbol, rd))
    if hit is None:
        if (symbol, -rd) in _DEC:
            raise DecodeError(f"disparity error: {symbol:010b} with rd {rd:+d}")
        raise DecodeError(f"invalid 10-bit code {symbol:010b}")
    s = f"{symbol:010b}"
    rd = _next_rd(s[6:], _next_rd(s[:6], rd))
    return hit[0], hit[1], rd


class Encoder:
    def __init__(self, rd: int = -1):
        self.rd = rd

    def __call__(self, byte: int, k: bool = False) -> int:
        sym, self.rd = encode(byte, k, self.rd)
        return sym


class Decoder:
    def __init__(self, rd: int = -1):
        self.rd = rd

    def __call__(self, symbol: int) -> tuple[int, bool]:
        byte, k, self.rd = decode(symbol, self.rd)
        return byte, k
