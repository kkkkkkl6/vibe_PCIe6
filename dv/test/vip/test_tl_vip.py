"""VIP Transaction Layer against itself (no simulator): the VIP Root Complex enumerates the VIP
Endpoint model and runs random reads and writes with a scoreboard, over the full VIP link (LTSSM,
flit retry, DLL), with shared credits, UpdateFC and ordering."""

from __future__ import annotations

import os
import random

import pytest

from dv.vip.link.channel import ChannelConfig
from dv.vip.link.config import LinkConfig, Role
from dv.vip.link.flitlink import FlitLink, FlitLinkConfig
from dv.vip.link.sim import LinkPair
from dv.vip.tl.completer import Memory
from dv.vip.tl.ep_model import EndpointModel, EpConfig
from dv.vip.tl.rc import RcConfig, RootComplex
from dv.vip.tl.tl import TlConfig, TransactionLayer

SEED = int(os.environ.get("SEED", "1"))


def _build(width: int, seed: int, rc_tl: TlConfig | None = None, ep_tl: TlConfig | None = None,
           ep_adv: dict | None = None, rc_adv: dict | None = None):
    rng = random.Random(seed)
    p = LinkPair.build(LinkConfig(Role.DOWNSTREAM, width), LinkConfig(Role.UPSTREAM, width),
                       ChannelConfig.random(width, width, rng, reversal=True))
    rc_adv = rc_adv or {"P": (32, 256), "NP": (32, 4), "CPL": (0, 0)}       # a Root Port: infinite Cpl
    ep_adv = ep_adv or {"P": (32, 256), "NP": (32, 4), "CPL": (32, 256)}
    p.a.flit_link = FlitLink(FlitLinkConfig(shared_fc=rc_adv), name="rc")
    p.b.flit_link = FlitLink(FlitLinkConfig(shared_fc=ep_adv), name="ep")
    rtl = rc_tl or TlConfig(seed=seed)
    rtl.adv = rc_adv
    etl = ep_tl or TlConfig(seed=seed + 1)
    etl.adv = ep_adv
    rc = RootComplex(TransactionLayer(p.a.flit_link, rtl, "rc"), RcConfig())
    ep = EndpointModel(TransactionLayer(p.b.flit_link, etl, "ep"), EpConfig(max_width=width))
    rc.ep_init = lambda i: Memory()
    return p, rc, ep, rng


def _run(p, rc, ep, max_ticks: int = 4_000_000) -> None:
    p.run_to_l0()
    t = 0
    while rc.busy and t < max_ticks:
        p.run(16)
        t += 16
        rc.tick()
        ep.tick()
    assert not rc.busy, "sequence did not finish"


def _check_clean(rc, ep) -> None:
    errs = rc.errors + ep.errors + rc.tl.errors + ep.tl.errors + rc.tl.fl.errors + ep.tl.fl.errors
    assert not errs, errs[:10]


@pytest.mark.parametrize("width", [1, 4, 16])
def test_enumerate_and_random_rw(width):
    p, rc, ep, rng = _build(width, SEED * 31 + width)
    rc.start(rc.enumerate_ep())
    _run(p, rc, ep)
    e = rc.enum
    assert e.get("done") and e["vid"] == 0x1234 and e["did"] == 0x0006
    assert e["cap_order"] == [0x01, 0x10] and e["port_type"] == 0 and e["flit_mode_supported"]
    assert [(b["index"], b["size"], b["is64"], b["pref"]) for b in e["bars"]] == \
        [(0, 1 << 20, True, True), (2, 1 << 12, False, False)]
    assert ep.bus == 1 and e["mps"] == 512
    res = {}
    rc.start(rc.random_rw(1000 if width != 1 else 300, rng, results=res))
    _run(p, rc, ep)
    _check_clean(rc, ep)
    assert res["reads"] > 100 and res["writes"] > 100, res
    assert ep.stats["ur"] == 0


def test_small_credits_and_slow_receiver():
    """Few credits and a slow receiver on both sides: the credit gates stall and UpdateFC frees them."""
    small = {"P": (8, 40), "NP": (4, 4), "CPL": (8, 40)}
    p, rc, ep, rng = _build(4, SEED * 41, rc_tl=TlConfig(service_prob=0.3, idle_prob=0.3),
                            ep_tl=TlConfig(service_prob=0.2, service_max=2, idle_prob=0.2), ep_adv=small,
                            rc_adv=small)
    rc.start(rc.enumerate_ep())
    _run(p, rc, ep)
    res = {}
    rc.start(rc.random_rw(400, rng, results=res))
    _run(p, rc, ep)
    _check_clean(rc, ep)
    assert rc.tl.stats["credit_stalls"] > 0 and ep.tl.stats["credit_stalls"] > 0, (rc.tl.stats, ep.tl.stats)


def test_unsupported_requests():
    """Reads outside the BARs, to Function 1, and with Memory Space Enable Clear get UR completions."""
    p, rc, ep, rng = _build(4, SEED * 43)

    def seq():
        yield from rc.enumerate_ep()
        bar2 = rc.enum["bars"][1]
        from dv.vip.tl.rc import Request
        r = yield Request("mrd", bar2["base"] + bar2["size"], 1)          # just past BAR2
        assert r.status == 1, r
        r = yield rc.cfg_rd(0x00, fn=1)
        assert r.status == 1, r
        cmd = (yield rc.cfg_rd(0x04)).dw & 0xFFFF
        yield rc.cfg_wr(0x04, cmd & ~0x2, be=0x3)                          # Memory Space Enable off
        r = yield Request("mrd", bar2["base"], 1)
        assert r.status == 1, r
        yield rc.cfg_wr(0x04, cmd, be=0x3)

    rc.start(seq())
    _run(p, rc, ep)
    _check_clean(rc, ep)
    assert ep.stats["ur"] == 3 and rc.stats["ur"] == 3
