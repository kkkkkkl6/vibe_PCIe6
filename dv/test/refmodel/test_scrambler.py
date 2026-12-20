"""Scrambler models vs. the Appendix C examples (C.1: 8b/10b, C.2: 128b/130b Lane 0)."""

from __future__ import annotations

import random
import re

from dv.common.spec import pages, requires_spec
from refmodel.scrambler import LANE_SEEDS, Lfsr128b, Lfsr8b10b

DATA_HEADER = " ".join(f"{i:02X}" for i in range(16))


def _example_tables(text: str, digits: int) -> tuple[list[int], list[int]]:
    """Appendix C prints the LFSR values (rows of 8 after a 2-digit row label, `digits` hex digits
    each), then the scrambled bytes of an all-zero input (rows of 16 after a row label)."""
    text = " ".join(text.split())
    lfsr_part, data_part = text.split("listed below", 1)[1].split("produces the following", 1)
    lfsr_part = re.sub(r"\b\d, [0-9A-F]\b", " ", lfsr_part)  # column headers "0, 8  1, 9 ..."
    lfsr = [int(t, 16) for t in re.findall(rf"\b[0-9A-F]{{{digits}}}\b", lfsr_part)]
    data_part = data_part.split(":", 1)[1].replace(DATA_HEADER, " ")
    toks = re.findall(r"\b[0-9A-F]{2,3}\b", data_part)
    data = [int(t, 16) for i, t in enumerate(toks) if i % 17 != 0]  # drop the row labels
    return lfsr, data


def _run(lfsr, n: int) -> tuple[list[int], list[int]]:
    states, out = [], []
    for _ in range(n):
        states.append(lfsr.state)
        out.append(lfsr.scramble_byte(0))
    return states, out


@requires_spec
def test_appendix_c1_8b10b():
    text = pages("appendix", 1544, 1546).split("At 2.5 GT/s")[0]
    exp_lfsr, exp_data = _example_tables(text, 4)
    assert len(exp_lfsr) == 128 and len(exp_data) >= 128
    states, out = _run(Lfsr8b10b(), len(exp_data))
    assert states[:128] == exp_lfsr
    assert out == exp_data


@requires_spec
def test_appendix_c2_128b130b_lane0():
    exp_lfsr, exp_data = _example_tables(pages("appendix", 1547, 1548), 6)
    assert len(exp_lfsr) == 128 and len(exp_data) == 128
    states, out = _run(Lfsr128b(0), 128)
    assert states == exp_lfsr
    assert out == exp_data


def test_first_values():
    # First entries of the Appendix C.1 and C.2 example tables.
    l8 = Lfsr8b10b()
    assert l8.state == 0xFFFF and l8.scramble_byte(0) == 0xFF and l8.state == 0xE817
    l128 = Lfsr128b(0)
    assert l128.state == 0x1DBFBC and l128.scramble_byte(0) == 0x6C and l128.state == 0x498C2E


def test_descramble_undoes_scramble():
    rng = random.Random(3)
    for lane in range(8):
        tx, rx = Lfsr128b(lane), Lfsr128b(lane)
        data = [rng.getrandbits(8) for _ in range(1000)]
        assert [rx.descramble_byte(tx.scramble_byte(b)) for b in data] == data
    assert len(set(LANE_SEEDS)) == 8


def test_lfsr_period():
    # The polynomial is primitive: the state sequence repeats only after 2^16 - 1 steps.
    lfsr = Lfsr8b10b()
    seen = set()
    for _ in range((1 << 16) - 1):
        seen.add(lfsr.state)
        lfsr.advance(1)
    assert len(seen) == (1 << 16) - 1 and lfsr.state == 0xFFFF
