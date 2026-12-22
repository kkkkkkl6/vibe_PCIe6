"""VIP self-test without a simulator: speed changes between two VIP link partners (Recovery.Speed).

After L0 at 2.5 GT/s one end is directed to change the speed. Both must pass Recovery.RcvrLock, RcvrCfg,
Speed, RcvrLock, RcvrCfg and Idle (§4.2.7.4) and reach L0 at the highest common rate; the Link uses No
Equalization Needed (§4.2.7.3.6). Then: error-free IDLE Flits, a Recovery at the new rate, and L0 again."""

from __future__ import annotations

import os
import random

import pytest

from dv.vip.link.channel import ChannelConfig
from dv.vip.link.config import LinkConfig, Role
from dv.vip.link.partner import L0, RCV_CFG, RCV_IDLE, RCV_LOCK, RCV_SPEED
from dv.vip.link.rates import R2G5, R32G, R64G
from dv.vip.link.sim import LinkPair
from refmodel.fields_gen import LinkSpeeds

SEED = int(os.environ.get("SEED", "1"))
UP_PATH = [RCV_LOCK, RCV_CFG, RCV_SPEED, RCV_LOCK, RCV_CFG, RCV_IDLE, L0]


def _pair(width, speeds_a=LinkSpeeds.UPTO_64G, speeds_b=LinkSpeeds.UPTO_64G, **kw):
    print(f"SEED={SEED} (rerun with SEED={SEED})")
    rng = random.Random(SEED * 1000 + width)
    # up to 12 UI of 400 ps: LRX-SKEW is 5 ns at 32 and 64 GT/s (Table 8-11)
    ch = ChannelConfig.random(width, width, rng, reversal=width > 1, max_skew_ui=12)
    return LinkPair.build(LinkConfig(Role.DOWNSTREAM, width, link_speeds=speeds_a, **kw),
                          LinkConfig(Role.UPSTREAM, width, link_speeds=speeds_b), ch)


def _to_l0(p, n0, ticks=20_000):
    for _ in range(ticks):
        p.tick()
        if all(x.state == L0 and len(x.history) > n for x, n in zip((p.a, p.b), n0)):
            return
    raise TimeoutError([(x.state, x.rate, x.warnings, x.history[-8:]) for x in (p.a, p.b)])


def _eieos_rules(x, rate):
    """§4.2.5.3: the first EIEOSQ after the speed change (two EIEOS at 32 GT/s, four at 64 GT/s), then one
    after 32 TS. The first TS2 received in Recovery.RcvrCfg restarts the count once: 31 + 32 TS at most."""
    for i, rx in x.hs_rx.items():
        assert rx.first_group == {R32G: 2, R64G: 4}[rate], f"lane {i}: {rx.first_group} EIEOS first"
        assert rx.max_ts1_run <= 32 and rx.max_ts_run <= 63, f"lane {i}: {rx.max_ts1_run} TS1, {rx.max_ts_run} TS"


def _clean(p, rate, width, ticks=600):
    before = [(x.stats["idle_flits_rx"], x.stats["framing_errors"]) for x in (p.a, p.b)]
    p.run(ticks)
    for x, (idle, fe) in zip((p.a, p.b), before):
        assert x.state == L0 and x.rate == rate and not x.warnings, (x.state, x.rate, x.warnings)
        assert x.stats["framing_errors"] == fe and x.stats["flits_bad"] == 0 and x.stats["l0_errors"] == 0, x.stats
        per_tick = {R2G5: 1, R32G: 16, R64G: 32}[rate] * width / 256
        assert x.stats["idle_flits_rx"] - idle > 0.95 * ticks * per_tick - 3, x.stats
    assert p.channel.underflows == 0


@pytest.mark.parametrize("starter", ["a", "b"])
@pytest.mark.parametrize("width,speeds,rate", [(1, LinkSpeeds.UPTO_64G, R64G), (4, LinkSpeeds.UPTO_64G, R64G),
                                               (16, LinkSpeeds.UPTO_64G, R64G), (1, LinkSpeeds.UPTO_32G, R32G),
                                               (4, LinkSpeeds.UPTO_32G, R32G)])
def test_speed_change(width, speeds, rate, starter):
    p = _pair(width, speeds_b=speeds)
    p.run_to_l0()
    n0 = [len(x.history) for x in (p.a, p.b)]
    getattr(p, starter).change_speed()
    _to_l0(p, n0)
    for x, n in zip((p.a, p.b), n0):
        assert [s for _, s in x.history[n:]] == UP_PATH, x.history[n:]
        assert x.stats["speed_changes"] == 1 and x.stats["eios_rx"] >= width
        # §4.2.7.4.3: at least 800 ns = 200 ticks in Recovery.Speed
        t = {s: t for t, s in reversed(x.history[n:])}
        assert x.history[n + 3][0] - t[RCV_SPEED] >= 200
    _clean(p, rate, width)
    for x in (p.a, p.b):
        _eieos_rules(x, rate)
    n0 = [len(x.history) for x in (p.a, p.b)]
    getattr(p, starter).retrain()
    _to_l0(p, n0)
    assert [s for _, s in p.a.history[n0[0]:]] == [RCV_LOCK, RCV_CFG, RCV_IDLE, L0]
    _clean(p, rate, width)


def test_no_speed_change_without_noeq():
    """One side asks for full equalization (00b): the speed change is refused and the Link stays in L0."""
    p = _pair(2, enh_link=0)
    p.run_to_l0()
    p.a.change_speed()
    p.run(3000)
    assert p.a.state == p.b.state == L0 and p.a.rate == R2G5
    assert any("not possible" in w for w in p.a.warnings)


def test_rate_that_fails():
    """64 GT/s does not work in one direction: Recovery.RcvrLock times out and the Link goes back to the rate at
    which Recovery was entered (§4.2.7.4.1, changed_speed_recovery)."""
    p = _pair(2)
    p.run_to_l0()
    n0 = [len(x.history) for x in (p.a, p.b)]
    good = p.a.port.rx_chunk

    def bad(n):
        return [(p.channel.rng.getrandbits(n) & v, v) for _, v in good(n)] if p.a.rate == R64G else good(n)

    p.a.port.rx_chunk = bad
    p.b.change_speed()
    _to_l0(p, n0, ticks=300_000)
    for x in (p.a, p.b):
        assert x.rate == R2G5 and x.stats["speed_changes"] == 2, (x.rate, x.stats, x.history)
