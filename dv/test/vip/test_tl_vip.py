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
from dv.vip.tl.tl import TlConfig, TransactionLayer, fc_class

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


def check_order(tl) -> None:
    """§2.4.1 on what one VIP TL put on the wire: a Posted TLP never passes an older Posted one, and a
    Non-Posted request or a completion never passes an older Posted TLP (A2a, B2a, C2a, D2a; no RO or
    IDO is used). TLP bytes are unique here (tags, addresses), so each is found by value."""
    order = {}
    for i, b in enumerate(tl.queued_log):
        order.setdefault(b, []).append(i)
    seen = {}
    pos = []
    for b in tl.sent_log:
        k = seen.get(b, 0)
        seen[b] = k + 1
        pos.append((order[b][k], fc_class(b)))
    posted_q = sorted(q for q, c in pos if c == "P")
    p_done = 0                                  # Posted TLPs already on the wire
    sent_p = set()
    for q, c in pos:
        if c == "P":
            older = sum(1 for x in posted_q if x < q)
            assert all(x in sent_p for x in posted_q[:older]), f"Posted TLP {q} passed an older Posted TLP"
            sent_p.add(q)
        else:
            older = [x for x in posted_q if x < q]
            missing = [x for x in older if x not in sent_p]
            assert not missing, f"{c} TLP {q} passed older Posted TLPs {missing[:3]}"
        p_done += c == "P"


def _check_clean(rc, ep) -> None:
    check_order(rc.tl)
    check_order(ep.tl)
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


def _tl_with_credits(p_fc, np_fc, cpl_fc):
    """A VIP TL in DL_Active whose partner advertised these shared credits (header, data), scale 01b."""
    from dv.vip.link.flitlink import DL_ACTIVE, Fc
    fl = FlitLink(FlitLinkConfig(), name="unit")
    fl.dl = DL_ACTIVE
    for k, (h, d) in (("P", p_fc), ("NP", np_fc), ("CPL", cpl_fc)):
        fl.remote_fc[(k, True)] = Fc(1, h, 1, d)
        fl.remote_fc[(k, False)] = Fc(1, 0, 1, 0)
    return TransactionLayer(fl, TlConfig(), "unit")


def _drain(tl) -> list[bytes]:
    from refmodel import flit as flitmodel
    ext = flitmodel.TlpExtractor()
    out = []
    while (a := tl._pull_area()) is not None:
        out += ext.feed(a)
    return out


def test_tl_ordering_directed():
    """§2.4.1 in the VIP TL with credits chosen so the rules matter: a read and a completion queued
    behind a Posted write that has no credits must wait (B2a, D2a); a Posted write queued behind a
    read that has no credits must go (A3 / A5b: Posted must be able to pass)."""
    from refmodel import tlp as tlpmod
    tl = _tl_with_credits((4, 4), (32, 4), (32, 64))
    w1 = tlpmod.mem_write(0x1000, bytes(64)).to_bytes()       # 4 data credits: all P data
    w2 = tlpmod.mem_write(0x2000, bytes(64)).to_bytes()       # no P credits left: blocked
    rd = tlpmod.mem_read(0x3000, 1, tag=5).to_bytes()
    cp = tlpmod.completion(0, 0, 7, 4, data=bytes(4)).to_bytes()
    for t in (w1, w2, rd, cp):
        tl.send(t)
    assert _drain(tl) == [w1], "a read or completion passed a Posted write blocked by credits"
    tl.tx_fc[("P", "H")].update_limit(8)                      # the receiver frees P credits
    tl.tx_fc[("P", "D")].update_limit(8)
    assert _drain(tl) == [w2, cp, rd]
    # Posted passes a Non-Posted request that has no credits
    tl = _tl_with_credits((32, 64), (4, 4), (32, 64))
    r1 = tlpmod.mem_read(0x10, 1, tag=1).to_bytes()
    r2 = [tlpmod.mem_read(0x20 * i, 1, tag=10 + i).to_bytes() for i in range(4)]   # NP header credits run out
    w = tlpmod.mem_write(0x4000, bytes(8)).to_bytes()
    tl.send(r1)
    for t in r2:
        tl.send(t)
    tl.send(w)
    got = _drain(tl)
    assert w in got and got.index(w) < len(got), got
    assert [t for t in got if t != w] == ([r1] + r2)[:len(got) - 1], "Non-Posted order changed"
    assert len(got) - 1 < 5, "more reads sent than the NP credits allow"
