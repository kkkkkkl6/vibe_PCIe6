"""VIP flit retry + Data Link Layer against itself (no simulator): two link partners, each with a
FlitLink, train to L0, reach DL_Active and exchange Payload Flits, with and without corrupted flits."""

from __future__ import annotations

import os
import random

import pytest

from dv.vip.link.channel import ChannelConfig
from dv.vip.link.config import LinkConfig, Role
from dv.vip.link.flitlink import DL_ACTIVE, FC_TYPES, FlitLink, FlitLinkConfig
from dv.vip.link.sim import LinkPair

SEED = int(os.environ.get("SEED", "1"))


def _pair(width: int, n: int, seed: int, cfg: FlitLinkConfig | None = None) -> tuple[LinkPair, random.Random]:
    print(f"random seed {seed} (base SEED={SEED})")
    rng = random.Random(seed)
    p = LinkPair.build(LinkConfig(Role.DOWNSTREAM, width), LinkConfig(Role.UPSTREAM, width),
                       ChannelConfig.random(width, width, rng, reversal=True))
    for x in (p.a, p.b):
        x.flit_link = FlitLink(cfg or FlitLinkConfig(), name=x.cfg.name)
        for _ in range(n):
            x.flit_link.tlp_source.append(rng.randbytes(236))
    return p, rng


def _corrupt(rng: random.Random, f: bytes, nbytes: int) -> bytes:
    b = bytearray(f)
    for k in rng.sample(range(250), nbytes):
        b[k] ^= rng.randrange(1, 256)
    return bytes(b)


def _run(p: LinkPair, n: int, max_ticks: int = 3_000_000) -> None:
    p.run_to_l0()
    a, b = p.a.flit_link, p.b.flit_link
    for _ in range(max_ticks // 1000):
        p.run(1000)
        if len(a.delivered) >= n and len(b.delivered) >= n:
            break


def _check(p: LinkPair, n: int) -> None:
    for x, y in ((p.a, p.b), (p.b, p.a)):
        fl, other = x.flit_link, y.flit_link
        assert fl.dl == DL_ACTIVE and fl.tx_phase == "NORMAL", (fl.dl, fl.tx_phase)
        assert fl.delivered == other.sent_tlp_areas and len(fl.delivered) == n, \
            f"{x.cfg.name} received {len(fl.delivered)} of {n} (or out of order)"
        assert fl.remote_feature == other.cfg.feature_support
        for i in range(6):
            kind, shared = FC_TYPES[i % 3], i >= 3
            assert fl.remote_fc[(kind, shared)] == other.cfg.init_fc(kind, shared)
        assert not fl.errors and fl.stats["protocol_errors"] == 0, (fl.errors, fl.stats)


@pytest.mark.parametrize("width", [1, 4, 16])
def test_clean(width):
    n = 40 if width == 1 else 200
    p, _ = _pair(width, n, SEED * 10 + width)
    _run(p, n)
    _check(p, n)
    assert p.a.flit_link.stats["replays"] == 0 and p.b.flit_link.stats["replays"] == 0


@pytest.mark.parametrize("rate", [0.05, 0.12])
def test_crc_errors_both_ways(rate):
    """Flits with several bad bytes fail the CRC: Nak, replay, nothing lost or repeated."""
    n = 200
    p, rng = _pair(4, n, SEED * 100 + int(rate * 100))
    for x in (p.a, p.b):
        x.flit_link.tx_corrupt = lambda f, info: _corrupt(rng, f, 4) if rng.random() < rate else None
    _run(p, n)
    _check(p, n)
    for x in (p.a, p.b):
        s = x.flit_link.stats
        assert s["rx_invalid"] > 0 and s["tx_naks"] > 0 and s["replays"] > 0, s


def test_fec_corrects_single_bytes():
    """One bad byte per flit: the FEC fixes it, no flit is invalid, no replay."""
    n = 150
    p, rng = _pair(4, n, SEED * 7)
    for x in (p.a, p.b):
        x.flit_link.tx_corrupt = lambda f, info: _corrupt(rng, f, 1)
    _run(p, n)
    _check(p, n)
    for x in (p.a, p.b):
        assert x.flit_link.stats["rx_invalid"] == 0 and x.flit_link.stats["replays"] == 0


def test_replay_timeout():
    """No valid flit gets through in either direction for a while, so neither side receives Acks
    or Naks: both replay timeouts (Replay Schedule Rule 0) fire, and all flits still arrive once.
    (Blocking one direction only would make the other side Nak and replay until REPLAY_NUM rolls
    over, which needs Recovery, M8.)"""
    n = 150
    p, rng = _pair(4, n, SEED * 13, FlitLinkConfig(replay_timeout=64))
    a, b = p.a.flit_link, p.b.flit_link
    blackout = {"on": False}
    a.tx_corrupt = lambda f, info: _corrupt(rng, f, 8) if blackout["on"] else None
    b.tx_corrupt = lambda f, info: _corrupt(rng, f, 8) if blackout["on"] else None
    p.run_to_l0()
    for _ in range(400):
        if len(a.delivered) >= 30:
            break
        p.run(500)
    assert len(a.delivered) >= 30, f"only {len(a.delivered)} flits delivered before the blackout"
    blackout["on"] = True
    p.run(96 * 256 // 4)          # about 96 flits: one replay timeout (64), no REPLAY_NUM rollover
    blackout["on"] = False
    _run(p, n)
    _check(p, n)
    assert a.stats["replay_timeouts"] > 0 and b.stats["replay_timeouts"] > 0, (a.stats, b.stats)


def test_link_down_resets_dll():
    """Physical LinkUp = 0 takes the Data Link Layer back to DL_Inactive with default values."""
    p, _ = _pair(2, 10, SEED * 17)
    _run(p, 10)
    fl = p.a.flit_link
    fl.set_link(False, False)
    assert fl.dl == "DL_Inactive" and fl.NEXT_TX_FLIT_SEQ_NUM == 1 and fl.ACKD_FLIT_SEQ_NUM == 1023
    assert fl.tx_phase == "IDLE" and not fl.retry_buf and fl.remote_feature is None
