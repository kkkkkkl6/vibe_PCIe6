"""p6_tl_rx on its own: random TLP streams, packed into flit TLP areas by the Python model
(refmodel.flit.FlitPacker: NOP rules, 8 TLPs per half, TLPs across flits), are fed at up to the
x16 line rate at 64 GT/s (one flit every 2 clocks), within the credits the DUT advertises and releases.

Checked against what each TLP must do (§2.3, docs/design/tl_arch.md §5.1):
  to the application   memory requests that hit a BAR, completions: header fields and payload
  to the config space  CfgRd0 / CfgWr0 to Function 0: register, byte enables, data, destination
  core completions     config completions and UR completions for Non-Posted requests
  dropped              malformed TLPs, Posted UR, messages; local prefixes are removed
  ordering             a Non-Posted request or a completion never leaves before an older Posted TLP
  credits              all credits come back when everything has been processed
"""

from __future__ import annotations

import os
import random
from collections import deque

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge

from dv.common.runner import run_cocotb
from dv.test.core.app_agent import (BEAT_DW, K_CPL, K_CPLD, K_MRD, K_MWR, hdr_unpack)
from refmodel import fields
from refmodel import flit as flitmodel
from refmodel import tlp as tlpmod
from refmodel.fc import SharedTx

BAR0, BAR0_BITS = 0x1_2340_0000, 20
BAR2, BAR2_BITS = 0x8000_0000, 12
MPS = 512
ADV = {"P": (8, 40), "NP": (4, 4), "CPL": (8, 40)}     # small: the rings wrap many times
OWN = 0x0100


def _gen(rng: random.Random, i: int) -> tuple[bytes, dict]:
    """One random TLP and what must happen to it."""
    tag = rng.choice([i & 0xFF, rng.randrange(1 << 14), 0x3FFF])        # 8-, 10- and 14-bit Tags
    rid = rng.choice([0x0000, 0x0008])
    k = rng.choices(["mwr", "mrd", "cfgrd", "cfgwr", "cfg_fn1", "cpld", "cpl", "mwr_out", "mrd_out",
                     "mwr_big", "msg", "mrd_bad_be", "cfg_no_ohc"],
                    [20, 20, 5, 5, 2, 8, 3, 3, 3, 2, 2, 2, 2])[0]
    pre = rng.random() < 0.05          # a local Flit Mode prefix in front (dropped by the DUT)
    e = dict(kind=k, prefix=pre)
    if k in ("mwr", "mrd", "mrd_bad_be"):
        bar, base, bits = rng.choice([(0, BAR0, BAR0_BITS), (2, BAR2, BAR2_BITS)])
        n = rng.choice([1, 2, 3, 4, rng.randint(1, MPS // 4)])
        if k == "mrd" and rng.random() < 0.05:
            n = 1024                                       # 4 KB read: Length field 0
        off = rng.randrange(0, (1 << bits) - 4 * n + 1, 4)
        if (off & 0xFFF) + 4 * n > 0x1000:
            off &= ~0xFFF
        addr = base + off
        fbe, lbe = 0xF, (0 if n == 1 else 0xF)
        if rng.random() < 0.3:
            fbe = rng.choice([0xE, 0xC, 0x8]) if n > 1 else rng.randint(0, 15)
            lbe = 0 if n == 1 else rng.choice([0x7, 0x3, 0x1])
        if k == "mrd_bad_be":
            n, lbe = max(n, 2), 0                          # Last DW BE 0 with length > 1: malformed
            if (off & 0xFFF) + 4 * n > 0x1000:
                addr = base
            e.update(route="drop", mal=1)
            return _with_pre(tlpmod.mem_read(addr, n, requester_id=rid, tag=tag, first_be=fbe, last_be=lbe), pre), e
        if k == "mwr":
            data = rng.randbytes(4 * n)
            t = tlpmod.mem_write(addr, data, requester_id=rid, first_be=fbe, last_be=lbe)
            e.update(route="app", cls="P", h=dict(kind=K_MWR, addr=addr, len=n & 0x3FF, first_be=fbe, last_be=lbe,
                                                    req_id=rid, bar=bar), data=data)
        else:
            t = tlpmod.mem_read(addr, n, requester_id=rid, tag=tag, first_be=fbe, last_be=lbe)
            e.update(route="app", cls="NP", h=dict(kind=K_MRD, addr=addr, len=n & 0x3FF, first_be=fbe, last_be=lbe,
                                                     req_id=rid, tag=tag, bar=bar), data=b"")
        return _with_pre(t, pre), e
    if k in ("cfgrd", "cfgwr", "cfg_fn1"):
        reg, be = rng.randrange(0, 1024), rng.choice([0xF, 0x1, 0x3, 0xC])
        fn = 1 if k == "cfg_fn1" else 0
        dest = 0x0100 | fn
        if k == "cfgwr":
            d = rng.randbytes(4)
            t = tlpmod.cfg_write(dest, reg, d, requester_id=rid, tag=tag, first_be=be)
            e.update(route="cfg", cls="NP", cfg=dict(wr=1, reg=reg, be=be, wdata=d, dest=dest),
                     ic=dict(kind=K_CPL, status=0, tag=tag, req_id=rid))
        elif k == "cfgrd":
            t = tlpmod.cfg_read(dest, reg, requester_id=rid, tag=tag, first_be=be)
            e.update(route="cfg", cls="NP", cfg=dict(wr=0, reg=reg, be=be, wdata=None, dest=dest),
                     ic=dict(kind=K_CPLD, status=0, tag=tag, req_id=rid))
        else:
            t = tlpmod.cfg_read(dest, reg, requester_id=rid, tag=tag, first_be=be)
            e.update(route="ic", cls="NP", ic=dict(kind=K_CPL, status=1, tag=tag, req_id=rid), ur=1)
        return _with_pre(t, pre), e
    if k in ("cpld", "cpl"):
        n = rng.randint(1, 64) if k == "cpld" else 0
        data = rng.randbytes(4 * n)
        la, bc, st = rng.randrange(0, 128), rng.randint(1, 4096), 0 if k == "cpld" else rng.choice([0, 1, 4])
        t = tlpmod.completion(0x0000, OWN, tag, bc, la, data, status=st)
        e.update(route="app", cls="CPL", h=dict(kind=K_CPLD if n else K_CPL, len=n, tag=tag, req_id=OWN,
                                                  cpl_id=0, byte_count=bc & 0xFFF or 4096, lower_addr=la,
                                                  cpl_status=st), data=data)
        return _with_pre(t, pre), e
    if k == "cfg_no_ohc":
        # a Cfg request must carry OHC-A3; without it the request is an Unsupported Request (§2.2.1.2)
        hdr = fields.to_bytes("tlp_cfg", fields.pack("tlp_cfg", tlp_type=0x04, length=1, ohc=0, requester_id=rid,
                                                        tag=tag, dest_bdf=0x0100, reg_num=rng.randrange(1024)))
        e.update(route="ic", cls="NP", ic=dict(kind=K_CPL, status=1, tag=tag, req_id=rid), ur=1)
        return _with_pre(tlpmod.Tlp(hdr), pre), e
    if k == "mwr_out":
        t = tlpmod.mem_write(BAR2 + (1 << BAR2_BITS), rng.randbytes(8))
        e.update(route="drop", ur=1)
    elif k == "mrd_out":
        t = tlpmod.mem_read(BAR0 - 0x1000, 1, requester_id=rid, tag=tag)
        e.update(route="ic", cls="NP", ic=dict(kind=K_CPL, status=1, tag=tag, req_id=rid), ur=1)
    elif k == "mwr_big":
        t = tlpmod.mem_write(BAR0, rng.randbytes(MPS + 4))
        e.update(route="drop", mal=1)
    else:
        t = tlpmod.message(0x7F, route=0b100)
        e.update(route="drop", msg=1)
    return _with_pre(t, pre), e


def _with_pre(t: tlpmod.Tlp, pre: bool) -> bytes:
    b = t.to_bytes()
    return (bytes([0x8D, 0, 0, 0]) + b) if pre else b


def _class(b: bytes) -> str:
    from dv.vip.tl.tl import fc_class
    return fc_class(b)


class _Ports:
    """dut.<name> for a port called <name>, <name>_i or <name>_o."""

    def __init__(self, dut) -> None:
        self._dut = dut

    def __getattr__(self, name):
        if name.startswith("_"):
            raise AttributeError(name)
        for n in (name + "_i", name + "_o", name):
            try:
                return getattr(self._dut, n)
            except AttributeError:
                continue
        raise AttributeError(name)


async def _reset(dut, d) -> None:
    dut.rst_n.value = 0
    d.rx_tlp_valid.value = 0
    d.rx_tlp.value = 0
    d.own_id.value = OWN
    d.mse.value = 1
    d.mps.value = 2
    d.bar0_base.value = BAR0
    d.bar2_base.value = BAR2
    d.app_ready.value = 0
    d.app_np_ok.value = 0
    d.cfg_ack.value = 0
    d.cfg_rdata.value = 0
    d.ic_ready.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1


async def run_stream(dut, rng: random.Random, n_tlps: int, tasks: list) -> None:
    """Send n_tlps random TLPs and check everything that comes out (see the module docstring)."""
    d = _Ports(dut)

    tlps = [_gen(rng, i) for i in range(n_tlps)]
    # sender credits (what the DUT advertised), limits from the DUT's CREDITS_ALLOCATED outputs
    tx = {}
    for k, (ah0, ad0) in ADV.items():
        tx[(k, "H")] = SharedTx(8)
        tx[(k, "D")] = SharedTx(12)
        tx[(k, "H")].init_limit(ah0)
        tx[(k, "D")].init_limit(ad0)
    order = {"P": [], "NP": [], "CPL": []}
    p_before = []         # number of app-bound Posted TLPs sent before each TLP
    exp_cfg, exp_ic = deque(), deque()
    exp_ev = dict(malformed=0, ur=0, msg=0, prefix=0)
    got = {"P": [], "NP": [], "CPL": []}
    got_cfg, got_ic = [], []
    ev = dict(malformed=0, ur=0, msg=0, prefix=0, overflow=0)
    p_app_out = 0
    viol = []

    async def feeder():
        packer = flitmodel.FlitPacker()
        areas = deque()
        prefix_tids: set[int] = set()

        def take_ready():
            # finished flits; ev_prefix pulses once per chunk (DW 0-31, 32-58) holding a prefix
            for a, slots in packer.flits_ready():
                chunks = {k // 32 for k, sl in enumerate(slots)
                          if sl.kind == "tlp" and sl.ref in prefix_tids and sl.dw == 0}
                exp_ev["prefix"] += len(chunks)
                areas.append(a)
        p_app_sent = 0
        i = 0
        while i < len(tlps) or areas or packer._cur:
            # refresh limits from the DUT's UpdateFC values
            ah, ad = int(d.alloc_h.value), int(d.alloc_d.value)
            for c, k in enumerate(("P", "NP", "CPL")):
                tx[(k, "H")].update_limit((ah >> (8 * c)) & 0xFF)
                tx[(k, "D")].update_limit((ad >> (12 * c)) & 0xFFF)
            while not areas and i < len(tlps):
                b, e = tlps[i]
                core = b[4:] if e["prefix"] else b
                k = _class(core)
                from dv.vip.tl.tl import tlp_credits
                hh, dd = tlp_credits(core)
                if not (tx[(k, "H")].can_send(hh) and tx[(k, "D")].can_send(dd)):
                    break
                tx[(k, "H")].consume(hh)
                tx[(k, "D")].consume(dd)
                if rng.random() < 0.2:
                    packer.idle()
                tid = packer.push(b)
                if e["prefix"]:
                    prefix_tids.add(tid)
                e["p_before"] = p_app_sent
                if e["route"] == "app" and e["cls"] == "P":
                    p_app_sent += 1
                for key in ("mal", "ur", "msg"):
                    if e.get(key):
                        exp_ev[{"mal": "malformed"}.get(key, key)] += 1
                if e["route"] == "app":
                    order[e["cls"]].append(i)
                if e["route"] == "cfg":
                    exp_cfg.append((i, e))
                if e["route"] in ("cfg", "ic"):
                    exp_ic.append((i, e))
                i += 1
                take_ready()
            if not areas and packer._cur and (i >= len(tlps) or rng.random() < 0.3):
                packer.flush()
                take_ready()
            if areas:
                d.rx_tlp.value = int.from_bytes(areas.popleft(), "little")
                d.rx_tlp_valid.value = 1
                await ReadOnly()
                # the split keeps up with the line: a flit is never refused
                assert int(d.rx_tlp_ready.value), "flit refused at the x16 64 GT/s line rate"
                await RisingEdge(dut.clk)
                d.rx_tlp_valid.value = 0
                await ClockCycles(dut.clk, 1 if rng.random() < 0.8 else rng.randint(1, 30))
            else:
                await RisingEdge(dut.clk)

    async def sinks():
        nonlocal p_app_out
        beats, hdr = [], None
        cfg_wait = 0
        while True:
            d.app_ready.value = int(rng.random() < 0.6)
            d.app_np_ok.value = int(rng.random() < 0.6)
            d.ic_ready.value = int(rng.random() < 0.7)
            ack = int(d.cfg_valid.value) and cfg_wait == 0
            d.cfg_ack.value = ack
            d.cfg_rdata.value = 0xC0DE0000 | int(d.cfg_reg.value) if ack else 0
            await ReadOnly()
            for k in ev:
                ev[k] += int(getattr(d, "ev_" + k).value)
            if int(d.cfg_valid.value) and int(d.cfg_ack.value):
                got_cfg.append(dict(wr=int(d.cfg_wr.value), reg=int(d.cfg_reg.value), be=int(d.cfg_be.value),
                                    wdata=int(d.cfg_wdata.value).to_bytes(4, "little"),
                                    dest=int(d.cfg_dest.value), p_out=p_app_out))
            if int(d.ic_valid.value) and int(d.ic_ready.value):
                h = hdr_unpack(int(d.ic_hdr.value))
                got_ic.append(dict(kind=h["kind"], status=h["cpl_status"], tag=h["tag"], req_id=h["req_id"],
                                   data=int(d.ic_data.value), p_out=p_app_out))
            if int(d.app_valid.value) and int(d.app_ready.value):
                if int(d.app_sop.value):
                    hdr, beats = hdr_unpack(int(d.app_hdr.value)), []
                beats.append(int(d.app_data.value).to_bytes(4 * BEAT_DW, "little"))
                if int(d.app_eop.value):
                    k = {K_MWR: "P", K_MRD: "NP"}.get(hdr["kind"], "CPL")
                    got[k].append((hdr, b"".join(beats), p_app_out))
                    if k == "P":
                        p_app_out += 1
            cfg_wait = rng.randint(0, 3) if int(d.cfg_valid.value) and cfg_wait == 0 and not ack else \
                max(0, cfg_wait - 1)
            await RisingEdge(dut.clk)

    tasks.append(cocotb.start_soon(sinks()))
    await feeder()
    for _ in range(200):
        await ClockCycles(dut.clk, 100)
        if all(len(got[k]) == len(order[k]) for k in order) and len(got_ic) == len(exp_ic):
            break
    await ClockCycles(dut.clk, 50)

    # ---- application TLPs: per class, in order, fields and data
    for k in order:
        assert len(got[k]) == len(order[k]), f"{k}: got {len(got[k])} of {len(order[k])}"
        for idx, (h, data, p_out) in zip(order[k], got[k]):
            e = tlps[idx][1]
            for f, v in e["h"].items():
                assert h[f] == v, f"TLP {idx} ({e['kind']}): {f} = {h[f]:#x}, expected {v:#x}"
            n = len(e["data"])
            assert data[:n] == e["data"], f"TLP {idx}: payload differs"
            assert all(b == 0 for b in data[n:]), f"TLP {idx}: bytes past the payload not 0"
            if k != "P" and p_out < e["p_before"]:
                viol.append((idx, p_out, e["p_before"]))
    # ---- config requests and core completions, in Non-Posted order
    assert len(got_cfg) == len(exp_cfg), (len(got_cfg), len(exp_cfg))
    for g, (idx, e) in zip(got_cfg, exp_cfg):
        c = e["cfg"]
        assert (g["wr"], g["reg"], g["be"], g["dest"]) == (c["wr"], c["reg"], c["be"], c["dest"]), (idx, g, c)
        if c["wr"]:
            assert g["wdata"] == c["wdata"], (idx, g, c)
        if g["p_out"] < e["p_before"]:
            viol.append((idx, g["p_out"], e["p_before"]))
    assert len(got_ic) == len(exp_ic), (len(got_ic), len(exp_ic))
    for g, (idx, e) in zip(got_ic, exp_ic):
        c = e["ic"]
        assert (g["kind"], g["status"], g["tag"], g["req_id"]) == (c["kind"], c["status"], c["tag"], c["req_id"]), \
            (idx, e["kind"], g, c)
        if c["kind"] == K_CPLD:
            assert g["data"] == 0xC0DE0000 | e["cfg"]["reg"], (idx, hex(g["data"]))
    assert not viol, f"ordering: NP/Cpl before an older Posted TLP: {viol[:5]}"
    # ---- events
    assert ev["overflow"] == 0
    for k in ("malformed", "ur", "msg"):
        assert ev[k] == exp_ev[k], (k, ev, exp_ev)
    assert ev["prefix"] == exp_ev["prefix"] and ev["prefix"] > 0, (ev, exp_ev)
    # ---- all credits back: the sender can use the full advertisement again
    ah, ad = int(d.alloc_h.value), int(d.alloc_d.value)
    for c, k in enumerate(("P", "NP", "CPL")):
        tx[(k, "H")].update_limit((ah >> (8 * c)) & 0xFF)
        tx[(k, "D")].update_limit((ad >> (12 * c)) & 0xFFF)
        assert tx[(k, "H")].can_send(ADV[k][0]) and tx[(k, "D")].can_send(ADV[k][1]), k
    dut._log.info("app %s cfg %d ic %d events %s", {k: len(v) for k, v in got.items()}, len(got_cfg), len(got_ic), ev)
    for t in tasks:
        t.cancel()
    tasks.clear()


def _seed(dut) -> random.Random:
    seed = int(os.environ.get("RX_SEED", "3"))
    dut._log.info("seed %d (rerun with SEED=n)", seed)
    return random.Random(seed)


@cocotb.test(timeout_time=2, timeout_unit="ms")       # a lost credit or TLP must not hang the test
async def tl_rx_random(dut):
    rng = _seed(dut)
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    await _reset(dut, _Ports(dut))
    await run_stream(dut, rng, int(os.environ.get("N_TLPS", "1500")), [])


@cocotb.test(timeout_time=2, timeout_unit="ms")       # a lost credit or TLP must not hang the test
async def tl_rx_reset_mid_traffic(dut):
    """Reset while flits are arriving and TLPs wait in the rings: afterwards nothing old comes out,
    all credits are back at the advertised values, and a new stream is handled correctly."""
    rng = _seed(dut)
    d = _Ports(dut)
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    await _reset(dut, d)
    tasks: list = []
    run = cocotb.start_soon(run_stream(dut, rng, 3000, tasks))
    await ClockCycles(dut.clk, rng.randint(2000, 6000))
    run.cancel()
    for t in tasks:
        t.cancel()
    d.rx_tlp_valid.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    for name in ("app_valid", "cfg_valid", "ic_valid"):
        assert int(getattr(d, name).value) == 0, f"{name} during reset"
    ah, ad = int(d.alloc_h.value), int(d.alloc_d.value)
    for c, k in enumerate(("P", "NP", "CPL")):
        assert (ah >> (8 * c)) & 0xFF == ADV[k][0] and (ad >> (12 * c)) & 0xFFF == ADV[k][1], f"{k} credits after reset"
    dut.rst_n.value = 1
    for _ in range(50):
        await RisingEdge(dut.clk)
        for name in ("app_valid", "cfg_valid", "ic_valid"):
            assert int(getattr(d, name).value) == 0, f"stale {name} after reset"
    await run_stream(dut, rng, 400, [])


def test_tl_rx():
    params = {"P_HDR": ADV["P"][0], "P_DATA": ADV["P"][1], "NP_HDR": ADV["NP"][0], "NP_DATA": ADV["NP"][1],
              "CPL_HDR": ADV["CPL"][0], "CPL_DATA": ADV["CPL"][1], "BAR0_BITS": BAR0_BITS, "BAR2_BITS": BAR2_BITS}
    run_cocotb(filelist="rtl/ctrl/tl/tl.f", toplevel="p6_tl_rx", test_module="dv.test.tl.test_tl_rx",
               parameters=params, build_name="p6_tl_rx", expect_tests=2, defines={"P6_CHECKS": 1},
               build_args=["--assert"], extra_env={"RX_SEED": os.environ.get("SEED", "3")})
