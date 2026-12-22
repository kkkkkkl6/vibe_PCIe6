"""VIP self-test without a simulator: equalization between two VIP link partners (§4.2.4, §4.2.7.4.2).

Both ends advertise Equalization Bypass (or one of them No Equalization Needed). The Downstream Port must take the
Link from 2.5 to 32 and 64 GT/s on its own, with Recovery.Equalization once at each rate, and every Lane must end with
the best setting its receiver has tried."""

from __future__ import annotations

import os
import random
from dataclasses import replace

import pytest

from dv.vip.link.channel import ChannelConfig
from dv.vip.link.config import LinkConfig, Role
from dv.vip.link.eqtab import preset_coef
from dv.vip.link.partner import L0, RCV_CFG, RCV_EQ, RCV_IDLE, RCV_LOCK, RCV_SPEED
from dv.vip.link.rates import R2G5, R32G, R64G
from dv.vip.link.sim import LinkPair
from refmodel.fields_gen import LinkSpeeds

SEED = int(os.environ.get("SEED", "1"))
EQ_PATH = [RCV_LOCK, RCV_CFG, RCV_SPEED, RCV_LOCK, RCV_EQ, RCV_LOCK, RCV_CFG, RCV_IDLE, L0]
DSP_PH, USP_PH = [1, 2, 3], [0, 1, 2, 3]


def _pair(width, enh=(1, 1), speeds=LinkSpeeds.UPTO_64G, a=None, b=None):
    print(f"SEED={SEED} (rerun with SEED={SEED})")
    rng = random.Random(SEED * 1000 + width)
    ch = ChannelConfig.random(width, width, rng, reversal=width > 1, max_skew_ui=12)
    return LinkPair.build(
        LinkConfig(Role.DOWNSTREAM, width, enh_link=enh[0], eq_seed=rng.getrandbits(32), **(a or {})),
        LinkConfig(Role.UPSTREAM, width, enh_link=enh[1], link_speeds=speeds, eq_seed=rng.getrandbits(32),
                   **(b or {})), ch)


def _l0_count(x):
    return sum(st == L0 for _, st in x.history)


def _run(p, visits, limit=60_000):
    """Until both ends have entered L0 `visits` times (1: 2.5 GT/s, 2: 32 GT/s, 3: 64 GT/s)."""
    for _ in range(limit):
        p.tick()
        if all(_l0_count(x) >= visits for x in (p.a, p.b)):
            return
        assert not p.a.warnings and not p.b.warnings, (p.a.warnings, p.b.warnings)
    raise TimeoutError([(x.state, x.rate, x.eq.phase, x.warnings, x.history[-8:]) for x in (p.a, p.b)])


def _after_l0(x):
    """States after the first L0."""
    h = [st for _, st in x.history]
    return h[h.index(L0) + 1:]


def _check(p, rates):
    for x in (p.a, p.b):
        assert not x.warnings, x.warnings
        assert x.eq.phases == [(r, k) for r in rates for k in (DSP_PH if x.eq.dsp else USP_PH)], x.eq.phases
        assert x.stats["eq_runs"] == len(rates) == x.stats["speed_changes"]
        for r in rates:
            for i in x.cfg_lanes:
                tried = [t for t in x.eq.log if t[:2] == (r, i)]
                assert {t[2][0] for t in tried} == {"preset", "coef"}
                assert {t[3] for t in tried} == {True, False}, "no request was rejected"
                assert x.eq.best[(r, i)][1] == max(t[4] for t in tried if t[3])
        for i, rx in x.hs_rx.items():
            assert rx.max_ts_run <= 63 and rx.max_free_run > 64, (i, rx.max_ts_run, rx.max_free_run)
    # what one side kept is what the other side sends with
    r = rates[-1]
    for x, y in ((p.a, p.b), (p.b, p.a)):
        for i in x.cfg_lanes:
            kind, v = x.eq.best[(r, i)][0]
            want = preset_coef(r, v, y.cfg.eq_fs) if kind == "preset" else v
            assert x.port.peer_eq(i)[1] == want


@pytest.mark.parametrize("enh", [(1, 1), (1, 2), (2, 1)])
@pytest.mark.parametrize("width", [1, 4, 16])
def test_equalization(width, enh):
    p = _pair(width, enh)
    _run(p, 3)
    for x in (p.a, p.b):
        assert _after_l0(x) == EQ_PATH * 2 and x.rate == R64G, x.history
    _check(p, [R32G, R64G])
    before = [x.stats["idle_flits_rx"] for x in (p.a, p.b)]
    p.run(400)
    for x, k in zip((p.a, p.b), before):
        assert x.state == L0 and x.stats["l0_errors"] == 0 and x.stats["flits_bad"] == 0
        assert x.stats["idle_flits_rx"] - k > 0.9 * 400 * 32 * width / 256 - 3
    assert p.channel.underflows == 0


@pytest.mark.parametrize("pre_a,pre_b", [((True, True), (False, False)), ((False, True), (True, False))])
def test_precoding(pre_a, pre_b):
    """Each Port asks for precoding per rate; the other one must use it for that rate only."""
    p = _pair(2, a=dict(eq_precode=pre_a), b=dict(eq_precode=pre_b, eq_usp_ts2=False))
    for k in range(2):
        _run(p, 2 + k)
        for x, y, pre in ((p.a, p.b, pre_a), (p.b, p.a, pre_b)):
            assert all(rx.ref.precode == pre[k] for rx in x.hs_rx.values())
            assert all(tx.precode == pre[k] for tx in y.hs_tx.tx.values())
    p.run(300)
    assert all(x.state == L0 and x.stats["l0_errors"] == 0 and not x.warnings for x in (p.a, p.b))


def test_32g_only():
    p = _pair(2, speeds=LinkSpeeds.UPTO_32G)
    _run(p, 2)
    p.run(3000)
    _check(p, [R32G])
    assert p.a.state == L0 and p.a.rate == R32G


def test_reserved_starting_preset():
    """A Reserved preset in the EQ TS2: the Upstream Port starts with another one and says so in Phase 0."""
    p = _pair(1, a=dict(eq_partner_preset=13))
    _run(p, 2)
    assert p.a.stats["eq_runs"] == 1 and p.b.eq.bad_given == {0: 13}


def test_no_answer():
    """One end stops in Phase 2: both go back to 2.5 GT/s after the time limits."""
    p = _pair(1)
    p.a.eq._respond = lambda ec: None
    p.b.cfg.eq_answer_ticks = 1 << 60
    for _ in range(200_000):
        p.tick()
        if all(_l0_count(x) == 2 for x in (p.a, p.b)):
            break
    for x in (p.a, p.b):
        assert x.rate == R2G5 and x.stats["speed_changes"] == 2 and (R32G, -1) in x.eq.phases, x.history
        assert _after_l0(x)[3:6] == [RCV_LOCK, RCV_EQ, RCV_SPEED]


def _drop_setting(eq):
    """Answers in the TS, but the transmitter stays as it is."""
    real = eq.p.port.set_tx_eq
    eq.p.port.set_tx_eq = lambda lane, coef, delay=0: None if eq.phase >= 2 else real(lane, coef)


def _late_setting(eq):
    """The new setting is on the wire 1.6 us after the answer."""
    port = eq.p.port
    port.set_tx_eq = lambda lane, coef, delay=0: port.ch.set_tx_eq(port.side, lane, coef, 400 if eq.phase >= 2 else 0)


def _wrong_fs(eq):
    _patch(eq, lambda e: replace(e, fs=e.fs // 2) if e.fs else e)


def _no_precode_bit(eq):
    _patch(eq, lambda e: replace(e, precode=False))


def _patch(eq, fn):
    """fn changes the equalization fields of every TS sent."""
    real = eq.ts_fields

    def fields(i):
        kind, e = real(i)
        return kind, fn(e)
    eq.ts_fields = fields


FAULTS = {
    "rejects_all": (dict(eq_reject=tuple(range(11))), None, "reject"),
    "setting_not_used": ({}, _drop_setting, "should give"),
    "setting_late": ({}, _late_setting, "effective after"),
    "wrong_fs": ({}, _wrong_fs, "FS/LF"),
    "precoding_not_shown": ({}, _no_precode_bit, "Precoding"),
}


@pytest.mark.parametrize("fault", list(FAULTS))
def test_eq_checks_fire(fault):
    """Every rule the other end can break is reported by this one."""
    cfg, inject, text = FAULTS[fault]
    p = _pair(1, a=dict(eq_precode=(True, True)), b=cfg)
    if inject:
        inject(p.b.eq)
    for _ in range(60_000):
        p.tick()
        if p.a.warnings:
            break
    assert p.a.warnings and text in p.a.warnings[0], p.a.warnings
