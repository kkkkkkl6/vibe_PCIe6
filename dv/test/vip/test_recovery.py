"""VIP self-test without a simulator (M8): Recovery and Hot Reset at 2.5 GT/s between two VIP link
partners with FlitLinks (Downstream Port on side a, Upstream Port on side b).

  - Recovery from L0 while Payload Flits flow (§4.2.7.4.1, .4, .5; §4.2.7.5): directed on either
    side, every TLP area still arrives once and in order, the flit layer goes through the IDLE Flit
    and Sequence Number Handshake phases again (§4.2.3.4.2.1.1).
  - REPLAY_NUM rollover (§4.2.3.4.2.1.7) puts the Port into Recovery.
  - Sequence Number Handshake Phase longer than 256 flits asks for Recovery (§4.2.3.4.2.1.2).
  - Hot Reset (§4.2.7.11, §4.2.7.4.4-5) directed by the Downstream Port, in Flit Mode (Hot Reset bit
    in the TS2 of Recovery.RcvrCfg) and Non-Flit Mode (TS1 with the Hot Reset bit in Recovery.Idle):
    LinkUp = 0, the Data Link Layer returns to DL_Inactive, the Link trains again.
"""

from __future__ import annotations

import os
import random

import pytest

from dv.vip.link.channel import ChannelConfig
from dv.vip.link.config import LinkConfig, Role
from dv.vip.link.flitlink import DL_ACTIVE, DL_INACTIVE, FlitLink, FlitLinkConfig
from dv.vip.link.partner import (DETECT_QUIET, HOT_RESET, L0, RCV_CFG, RCV_IDLE, RCV_LOCK)
from dv.vip.link.sim import LinkPair

SEED = int(os.environ.get("SEED", "1"))


def _pair(width: int, n: int, seed: int, *, flit: bool = True, cfg: FlitLinkConfig | None = None):
    print(f"random seed {seed} (base SEED={SEED})")
    rng = random.Random(seed)
    p = LinkPair.build(LinkConfig(Role.DOWNSTREAM, width, flit_mode=flit),
                       LinkConfig(Role.UPSTREAM, width, flit_mode=flit),
                       ChannelConfig.random(width, width, rng, reversal=True))
    if flit:
        for x in (p.a, p.b):
            x.flit_link = FlitLink(cfg or FlitLinkConfig(), name=x.cfg.name)
            for _ in range(n):
                x.flit_link.tlp_source.append(rng.randbytes(236))
    return p, rng


def _run_until(p: LinkPair, cond, max_ticks: int, step: int = 100) -> None:
    for _ in range(max_ticks // step):
        if cond():
            return
        p.run(step)
    raise TimeoutError(f"condition not met after {max_ticks} ticks: a={p.a.state} b={p.b.state}\n"
                       f"a warnings: {p.a.warnings[-5:]}\nb warnings: {p.b.warnings[-5:]}")


def _delivered_all(p: LinkPair, n: int) -> bool:
    return len(p.a.flit_link.delivered) >= n and len(p.b.flit_link.delivered) >= n


def _check_data(p: LinkPair, n: int) -> None:
    for x, y in ((p.a, p.b), (p.b, p.a)):
        fl, other = x.flit_link, y.flit_link
        assert fl.dl == DL_ACTIVE, fl.dl
        assert fl.delivered == other.sent_tlp_areas and len(fl.delivered) == n, \
            f"{x.cfg.name} received {len(fl.delivered)} of {n} (or out of order / repeated)"
        assert not fl.errors and fl.stats["protocol_errors"] == 0, (fl.errors, fl.stats)


def _went_through_recovery(x) -> None:
    for t in ((L0, RCV_LOCK), (RCV_LOCK, RCV_CFG), (RCV_CFG, RCV_IDLE), (RCV_IDLE, L0)):
        assert t in x.transitions, f"{x.cfg.name}: transition {t} not taken"


@pytest.mark.parametrize("width", [1, 4, 16])
@pytest.mark.parametrize("side", ["a", "b"])
def test_retrain_under_traffic(width, side):
    """One side is directed to Recovery in the middle of the traffic; the other follows when it
    receives TS1 in L0. Both return to L0 and every TLP area arrives once and in order."""
    n = 40 if width == 1 else 160
    p, _ = _pair(width, n, SEED * 31 + width + (side == "b"))
    p.run_to_l0()
    _run_until(p, lambda: len(p.a.flit_link.delivered) >= n // 4 and len(p.b.flit_link.delivered) >= n // 4,
               2_000_000)
    (p.a if side == "a" else p.b).retrain()
    _run_until(p, lambda: _delivered_all(p, n), 4_000_000)
    _check_data(p, n)
    for x in (p.a, p.b):
        assert x.state == L0 and x.stats["recoveries"] == 1, (x.state, x.stats)
        assert not x.warnings, x.warnings
        _went_through_recovery(x)
        # the IDLE Flit Handshake ran twice: Configuration.Idle and Recovery.Idle
        assert x.flit_link.stats["idle_handshakes"] == 2, x.flit_link.stats
        assert x.flit_link.tx_phase == "NORMAL"


def test_retrain_twice_and_back_to_back():
    """Recovery entered again soon after the first one ended, then once more while traffic runs."""
    n = 200
    p, _ = _pair(4, n, SEED * 37)
    p.run_to_l0()
    for k in range(3):
        _run_until(p, lambda k=k: len(p.b.flit_link.delivered) >= (k + 1) * n // 5, 2_000_000)
        (p.a if k % 2 else p.b).retrain()
        _run_until(p, lambda: p.a.state == L0 and p.b.state == L0 and p.a.stats["recoveries"] == k + 1, 400_000,
                   step=10)
    _run_until(p, lambda: _delivered_all(p, n), 4_000_000)
    _check_data(p, n)
    assert p.a.stats["recoveries"] == 3 and p.b.stats["recoveries"] == 3


def test_rollover_enters_recovery():
    """Every flit from a to b is corrupted: b sends Naks, a replays until FLIT_REPLAY_NUM rolls over
    (4th replay at 2.5 GT/s), which puts a into Recovery. The corruption ends there; after Recovery
    all TLP areas arrive once and in order."""
    n = 120
    p, rng = _pair(4, n, SEED * 41)
    a, b = p.a.flit_link, p.b.flit_link
    blackout = {"on": False}

    def corrupt(f, info):
        if not blackout["on"]:
            return None
        g = bytearray(f)
        for k in rng.sample(range(250), 8):
            g[k] ^= rng.randrange(1, 256)
        return bytes(g)

    a.tx_corrupt = corrupt
    p.run_to_l0()
    _run_until(p, lambda: len(b.delivered) >= 20, 2_000_000)
    blackout["on"] = True
    _run_until(p, lambda: p.a.state == RCV_LOCK, 2_000_000, step=10)
    blackout["on"] = False
    assert a.stats["rollovers"] == 1 and a.stats["replays"] == 3, a.stats
    _run_until(p, lambda: _delivered_all(p, n), 4_000_000)
    _check_data(p, n)
    assert p.a.stats["recoveries"] == 1 and p.b.stats["recoveries"] == 1
    _went_through_recovery(p.a)


def test_seq_handshake_timeout():
    """§4.2.3.4.2.1.2: a Port still in the Sequence Number Handshake Phase after sending 256 flits
    (8b/10b) must enter Recovery. The far side never answers, so the phase never ends."""
    fl = FlitLink(FlitLinkConfig(), name="t")
    fl.set_link(True, True)
    assert fl.tx_phase == "SEQ"
    for k in range(256):
        assert not fl.recovery_req, f"Recovery asked for after only {k} flits"
        fl.next_tx_flit()
    assert fl.recovery_req and fl.stats["seq_timeouts"] == 1 and fl.tx_phase == "SEQ"
    fl.enter_idle_handshake()
    assert not fl.recovery_req and fl.tx_phase == "IDLE" and fl.rx_phase == "IDLE"


@pytest.mark.parametrize("flit", [True, False], ids=["flit", "nonflit"])
def test_hot_reset(flit):
    """The Downstream Port is directed to Hot Reset: both ends pass Recovery and Hot Reset
    (LinkUp = 0, DL_Inactive), go to Detect and train again; traffic flows after the new DL_Active."""
    n = 60
    p, rng = _pair(4, n, SEED * 43 + flit, flit=flit)
    p.run_to_l0()
    if flit:
        _run_until(p, lambda: len(p.b.flit_link.delivered) >= 10, 2_000_000)
    else:
        p.run(2000)
    p.a.set_hot_reset(True)
    _run_until(p, lambda: p.a.state == HOT_RESET and p.b.state == HOT_RESET, 400_000, step=10)
    for x in (p.a, p.b):
        assert not x.link_up
        if flit:
            assert x.flit_link.dl == DL_INACTIVE and DL_INACTIVE in x.flit_link.dl_history
            x.flit_link.tlp_source.clear()   # TLPs not sent yet are dropped with the reset (§2.9.1)
    p.a.set_hot_reset(False)
    _run_until(p, lambda: p.a.state == DETECT_QUIET or p.a.t - p.a.t_enter > 0 and p.a.state != HOT_RESET,
               400_000, step=10)
    _run_until(p, lambda: p.a.state == L0 and p.b.state == L0, 2_000_000)
    for x in (p.a, p.b):
        assert x.stats["hot_resets"] == 1, x.stats
        assert (RCV_IDLE, HOT_RESET) in x.transitions and (HOT_RESET, DETECT_QUIET) in x.transitions
        assert not x.warnings, x.warnings
    if flit:
        # fresh epoch: the old retry state is gone (unacknowledged flits are lost with the reset), new
        # traffic flows from sequence number 1 and arrives once and in order
        a, b = p.a.flit_link, p.b.flit_link
        assert a.NEXT_TX_FLIT_SEQ_NUM == 1 and b.NEXT_TX_FLIT_SEQ_NUM == 1
        da, db, sa, sb = len(a.delivered), len(b.delivered), len(a.sent_tlp_areas), len(b.sent_tlp_areas)
        for x in (p.a, p.b):
            for _ in range(20):
                x.flit_link.tlp_source.append(rng.randbytes(236))
        _run_until(p, lambda: len(a.delivered) >= da + 20 and len(b.delivered) >= db + 20, 2_000_000)
        assert a.delivered[da:] == b.sent_tlp_areas[sb:] and b.delivered[db:] == a.sent_tlp_areas[sa:]
