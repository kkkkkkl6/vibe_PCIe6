"""Flow-control credit math vs. a simple unbounded-integer reference, across counter wrap-around."""

from __future__ import annotations

import random

import pytest

from refmodel.fc import BLOCK, FIELD_SIZE, RxCredits, SharedRx, SharedTx, TxCredits, block_charge, credits_for, RX_SLACK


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


# ----------------------------------------------------------------------------- Flit Mode shared credits


def test_block_charge():
    assert block_charge(0, 1) == (4, 3)
    assert block_charge(3, 1) == (0, 2)
    assert block_charge(2, 5) == (4, 1)
    assert block_charge(0, 0) == (0, 0)
    assert block_charge(1, 9) == (8, 0)


@pytest.mark.parametrize("fs, advertised", [(8, 32), (12, 256), (12, 4), (8, 8), (14, 1000)])
def test_shared_tx_rx_in_step(fs, advertised):
    """A sender and a receiver with a buffer of `advertised` credits: random TLPs, random freeing
    order in time (FIFO order of TLPs). The buffer never holds more than advertised + RX_SLACK, the
    receiver never sees an overflow, and nothing deadlocks."""
    rng = random.Random(fs * 7 + advertised)
    tx, rx = SharedTx(fs), SharedRx(fs)
    tx.init_limit(rx.init(advertised))
    in_buffer: list[int] = []        # credits of each TLP waiting in the receiver, oldest first
    sent = 0
    for step in range(30000):
        need = rng.choice([1, 1, 1, 2, 3, 5, 8, 32]) if advertised >= 32 else rng.randint(1, min(4, advertised))
        if tx.can_send(need) and rng.random() < 0.6:
            tx.consume(need)
            assert rx.receive(need), "receiver overflow"
            in_buffer.append(need)
            sent += need
            assert sum(in_buffer) <= advertised + RX_SLACK
        elif in_buffer and rng.random() < 0.7:
            tx.update_limit(rx.free(in_buffer.pop(0)))
    while in_buffer:
        tx.update_limit(rx.free(in_buffer.pop(0)))
    # Everything freed: no deadlock, any TLP that fits the advertisement can be sent.
    for need in range(1, advertised + 1):
        assert tx.can_send(need)
    assert sent > (1 << fs)


def test_release_after_four_deadlocks():
    """Why the receiver repeats the block math: releasing only once 4 credits were freed leaves the
    sender stuck with NP data = 4 credits (1-credit TLPs, then a 2-credit TLP)."""
    tx = SharedTx(12)
    tx.init_limit(4)
    for _ in range(3):
        tx.consume(1)                 # 1 block of 4 taken, 1 credit left in it
    freed_lazy = 3                     # all 3 TLPs freed, but < 4: nothing released
    assert freed_lazy < BLOCK and not tx.can_send(2)
    rx = SharedRx(12)
    rx.init(4)
    for _ in range(3):
        rx.receive(1)
        tx.update_limit(rx.free(1))    # mirrored: the block is released with the first TLP
    assert tx.can_send(2)


def test_shared_infinite():
    tx = SharedTx(8)
    tx.init_limit(0)
    assert tx.infinite and tx.consume(100) == 0
