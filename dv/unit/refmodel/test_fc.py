"""Flow-control credit math vs. a simple unbounded-integer reference, across counter wrap-around."""

from __future__ import annotations

import random

import pytest

from refmodel.fc import FIELD_SIZE, RxCredits, TxCredits, credits_for


def test_credits_for():
    assert credits_for(0) == (1, 0)
    assert credits_for(1) == (1, 1)
    assert credits_for(4) == (1, 1)
    assert credits_for(5) == (1, 2)
    assert credits_for(1024) == (1, 256)


@pytest.mark.parametrize("fs", sorted({v for pair in FIELD_SIZE.values() for v in pair}))
def test_gate_matches_reference_across_wrap(fs):
    rng = random.Random(fs)
    window = rng.randint(1, (1 << fs) // 2)  # credits the receiver can have outstanding
    tx = TxCredits(fs)
    tx.init_limit(window)
    total_consumed, total_limit = 0, window
    for _ in range(20000):
        need = rng.randint(0, 40)
        ref_ok = total_consumed + need <= total_limit
        assert tx.can_send(need) == ref_ok
        if ref_ok:
            tx.consume(need)
            total_consumed += need
        if rng.random() < 0.5:  # receiver frees some space
            freed = rng.randint(0, total_consumed + window - total_limit)
            total_limit += freed
            tx.update_limit(total_limit)
    assert total_consumed > (1 << fs)  # the counters wrapped at least once


def test_infinite_credits():
    tx = TxCredits(8)
    tx.init_limit(0)
    assert tx.infinite and tx.can_send(10_000)


def test_receiver_overflow_detection():
    rx = RxCredits(12)
    rx.init(100)
    assert rx.receive(60)        # within the allocation
    assert rx.receive(40)        # exactly used up
    assert not rx.receive(1)     # one credit too many -> Receiver Overflow
