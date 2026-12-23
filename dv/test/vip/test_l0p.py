"""VIP self-test without a simulator (M10): L0p (§4.2.6.7), two link partners with FlitLinks at 32 and 64 GT/s.

  - random width changes asked for by both ends while Payload Flits flow: every TLP area arrives once and in order, no
    Recovery, no Framing Error, the Lanes that are off are electrically idle, every legal width is used
  - the protocol: Nak, L0p disabled, lost Ack and lost Request, both ends asking at the same time, priority
  - Recovery at a reduced width goes back to the configured width
  - the checks fire: EIOS on the wrong Lanes, a request too soon, a request that is not allowed
"""

from __future__ import annotations

import os
import random

import pytest

from dv.vip.link.channel import ChannelConfig
from dv.vip.link.config import LinkConfig, Role
from dv.vip.link.flitlink import DL_ACTIVE, FlitLink, FlitLinkConfig
from dv.vip.link.l0p import IDLE, L0p
from dv.vip.link.partner import L0
from dv.vip.link.rates import R32G, R64G
from dv.vip.link.sim import LinkPair
from refmodel.fields_gen import LinkSpeeds

SEED = int(os.environ.get("SEED", "1"))


def _pair(width: int, rate: int, seed: int, **kw):
    print(f"random seed {seed} (base SEED={SEED})")
    rng = random.Random(seed)
    sp = LinkSpeeds.UPTO_64G if rate == R64G else LinkSpeeds.UPTO_32G
    p = LinkPair.build(LinkConfig(Role.DOWNSTREAM, width, link_speeds=sp), LinkConfig(Role.UPSTREAM, width, link_speeds=sp),
                       ChannelConfig.random(width, width, rng, reversal=True, max_skew_ui=12))
    for k, x in enumerate((p.a, p.b)):
        x.flit_link = FlitLink(FlitLinkConfig(seed=seed + k), name=x.cfg.name)
        L0p(x, seed=seed + k, **kw)
    p.run_to_l0()
    p.a.change_speed()
    _until(p, lambda: all(x.state == L0 and x.rate == rate and x.flit_link.dl == DL_ACTIVE and
                          x.flit_link.tx_phase == "NORMAL" for x in (p.a, p.b)), 60_000)
    return p, rng


def _until(p, cond, ticks: int, step: int = 5) -> None:
    for _ in range(ticks // step):
        if cond():
            return
        p.run(step)
    raise TimeoutError([(x.state, x.rate, x.l0p.state, x.l0p.target, len(x.rx_act), len(x.hs_tx.act) if x.hs_tx else 0,
                         x.l0p.stats, x.l0p.errors[:3], x.warnings[-3:]) for x in (p.a, p.b)])


def _settled(p) -> bool:
    return all(x.l0p.state == IDLE for x in (p.a, p.b)) and p.a.l0p.width == p.b.l0p.width


def _change(p, x, width: int, prio: int = 0) -> None:
    _until(p, lambda: x.l0p.request(width, prio), 4_000)
    _until(p, lambda: _settled(p) and x.l0p.width == width, 40_000)


def _check(p, recoveries: int = 0) -> None:
    for x, y in ((p.a, p.b), (p.b, p.a)):
        fl = x.flit_link
        assert fl.delivered == y.flit_link.sent_tlp_areas[:len(fl.delivered)], "lost, repeated or out of order"
        assert not fl.errors and not x.l0p.errors and not x.warnings, (fl.errors, x.l0p.errors[:3], x.warnings[:3])
        s = x.stats
        assert s["framing_errors"] == 0 and s["flits_bad"] == 0 and s["flit_cut"] == 0, s
        assert fl.stats["rx_invalid"] == 0 and fl.stats["replays"] == 0, fl.stats


@pytest.mark.parametrize("rate", [R32G, R64G])
@pytest.mark.parametrize("width", [2, 4, 16])
def test_width_changes_under_traffic(width, rate):
    p, rng = _pair(width, rate, SEED * 53 + width + rate)
    rec = [x.stats["recoveries"] for x in (p.a, p.b)]
    widths = [w for w in (1, 2, 4, 8, 16) if w <= width]
    seen = set()
    for x in (p.a, p.b):                           # never without traffic
        x.flit_link.tlp_pull = lambda: rng.randbytes(236)
    for _ in range(4 if width == 2 else 9):
        w = rng.choice([v for v in widths if v != p.a.l0p.width])
        _change(p, rng.choice((p.a, p.b)), w)
        seen.add(w)
        n = [len(x.flit_link.delivered) for x in (p.a, p.b)]
        p.run(300)
        assert all(len(x.flit_link.delivered) > k for x, k in zip((p.a, p.b), n)), "no traffic at this width"
        for x in (p.a, p.b):                       # §4.2.6.7: the other Lanes are in Electrical Idle
            assert [not x.rx_idle[i] for i in x.phys_of] == [k < w for k in range(width)], (w, x.rx_idle)
    assert len(seen) >= min(3, len(widths) - 1), seen
    _check(p)
    assert [x.stats["recoveries"] for x in (p.a, p.b)] == rec, "Recovery during the width changes"


def test_protocol():
    p, rng = _pair(4, R64G, SEED * 59)
    a, b = p.a.l0p, p.b.l0p
    # Nak: refused, nothing changes; priority may not be refused
    b.nak_prob = 1.0
    _until(p, lambda: a.request(2), 4_000)
    _until(p, lambda: a.state == IDLE, 2_000)
    assert a.stats["naks_rx"] == 1 and b.stats["naks_tx"] == 1 and a.width == 4
    _change(p, p.a, 2, prio=1)
    # up: never refused
    _change(p, p.a, 4)
    b.nak_prob = 0.0
    # a lost Ack: the EIOS of the other end counts as one
    _until(p, lambda: _settled(p) and a.now - a.t_done > 1_100, 4_000)
    b.drop_tx = 1
    _change(p, p.a, 1)
    assert a.stats["implied_acks"] == 1, a.stats
    # a lost Request, and a lost Ack for more width: asked again after 2 us
    _until(p, lambda: a.now - a.t_done > 1_100, 4_000)
    a.drop_tx = 1
    b.drop_tx = 1
    _change(p, p.a, 4)
    assert a.stats["retries"] == 2, a.stats
    # both at the same time: the higher width wins; with priority the lower one; the same width: the Downstream Port
    for wa, wb, prio, won in ((2, 1, (0, 0), 2), (1, 4, (1, 0), 1), (4, 2, (0, 0), 4), (2, 1, (1, 1), 1), (4, 4, (0, 0), 4)):
        _until(p, lambda: _settled(p) and min(a.now - a.t_done, b.now - b.t_done) > 1_100, 8_000)
        if a.width == won:
            _change(p, p.a, {1: 2, 2: 4, 4: 2}[won])
            _until(p, lambda: min(a.now - a.t_done, b.now - b.t_done) > 1_100, 8_000)
        ra = a.request(wa, prio[0]) if a.width != wa else False
        rb = b.request(wb, prio[1]) if b.width != wb else False
        _until(p, lambda: _settled(p) and a.width == won, 40_000)
        assert ra or rb
    assert a.stats["won_races"] + b.stats["won_races"] >= 2, (a.stats, b.stats)
    # L0p Enable = 0: every request is refused
    _until(p, lambda: _settled(p) and min(a.now - a.t_done, b.now - b.t_done) > 1_100, 8_000)
    n = b.stats["naks_tx"]
    b.enabled = False
    assert a.request(1 if a.width != 1 else 2)
    _until(p, lambda: a.state == IDLE, 2_000)
    assert b.stats["naks_tx"] == n + 1 and not b.request(1)
    _check(p)


@pytest.mark.parametrize("rate", [R32G, R64G])
def test_recovery_restores_the_width(rate):
    p, rng = _pair(4, rate, SEED * 61 + rate)
    for k, w in enumerate((1, 2)):
        for x in (p.a, p.b):
            for _ in range(60):
                x.flit_link.tlp_source.append(rng.randbytes(236))
        _change(p, p.a, w)
        p.run(100)
        n = p.a.stats["recoveries"]
        (p.a if k else p.b).retrain()
        _until(p, lambda: p.a.stats["recoveries"] > n and all(x.state == L0 and x.flit_link.tx_phase == "NORMAL"
                                                              for x in (p.a, p.b)), 20_000)
        assert p.a.l0p.width == p.b.l0p.width == 4 == len(p.a.hs_tx.act)
        p.run(300)
        assert all(not i for i in p.a.rx_idle)
    _until(p, lambda: all(not x.flit_link.tlp_source and len(x.flit_link.delivered) == 120 for x in (p.a, p.b)), 60_000)
    for x, y in ((p.a, p.b), (p.b, p.a)):
        assert x.flit_link.delivered == y.flit_link.sent_tlp_areas and not x.l0p.errors, x.l0p.errors


def test_checks_fire():
    p, _ = _pair(4, R64G, SEED * 67)
    a, b = p.a.l0p, p.b.l0p
    _change(p, p.a, 2)
    # too soon after the last change
    a.t_done = -1e9
    assert a.request(4)
    _until(p, lambda: b.errors, 2_000)
    assert "after the last change" in b.errors[0], b.errors
    b.errors.clear()
    _until(p, lambda: _settled(p) and a.width == 4, 40_000)
    # a smaller width although Hardware Autonomous Width Disable is set, any request although L0p is off
    b.peer_may_shrink = b.peer_may_ask = False
    _change(p, p.a, 2)
    assert len(b.errors) == 2, b.errors
    b.errors.clear()
    # EIOS on other Lanes than agreed: the LTSSM goes to Recovery
    b.peer_may_shrink = b.peer_may_ask = True
    _until(p, lambda: a.now - a.t_done > 1_100, 4_000)
    n = p.b.stats["recoveries"]
    p.a.hs_tx.down = 1
    _until(p, lambda: p.b.stats["recoveries"] > n, 8_000)
    # the skew decides which of the two checks sees it first: the one per Lane or the one for the whole slot
    assert any("EIOS" in w and "without an agreement" in w for w in p.b.warnings), (p.b.warnings, b.errors)
