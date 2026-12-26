"""p6_tl_rx on its own: random TLP streams, packed into flit TLP areas by the Python model
(refmodel.flit.FlitPacker: NOP rules, 8 TLPs per half, TLPs across flits), are fed at up to the
x16 line rate at 64 GT/s (one flit every 2 clocks), within the credits the DUT advertises and releases.

Checked against what each TLP must do (§2.3, docs/design/tl_arch.md §5.1):
  to the application   memory requests that hit a BAR, completions: header fields and payload
  to the config space  CfgRd0 / CfgWr0 to Function 0: register, byte enables, data, destination
  core completions     config completions and UR completions for Non-Posted requests
  dropped              malformed TLPs, Posted UR, messages; local prefixes are removed
  errors               exactly one record per bad TLP: AER bit, advisory case or not (§6.2.3.2.4), header DW as the
                       Header Log shows them (§7.8.4.8); poisoned TLPs (§2.7.2.1); which messages are accepted (Table F-1)
  ordering             a Non-Posted request or a completion never leaves before an older Posted TLP
  credits              all credits come back when everything has been processed
  registers            1- and 2-DW reads and writes of BAR4 (MSI-X structures): address, byte enables, data; the
                       completion of a read with its Byte Count and Lower Address; longer ones are Unsupported Requests
  completions          p6_tl_cpl_track is played by the test: at random a completion matches no request, then it is
                       dropped and reported as an Unexpected Completion, before any poison (§6.2.3.2.3)
"""

from __future__ import annotations

import os
import random
from collections import deque

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, ReadOnly, ReadWrite, RisingEdge

from dv.common.runner import run_cocotb
from dv.cov import func
from dv.test.core.app_agent import (BEAT_DW, K_CPL, K_CPLD, K_MRD, K_MWR, hdr_unpack)
from dv.vip.tl.completer import read_span
from refmodel import fields
from refmodel import flit as flitmodel
from refmodel import tlp as tlpmod
from refmodel.fc import SharedTx

BAR0, BAR0_BITS = 0x1_2340_0000, 20              # the bases and our ID are drawn again in each test (_seed)
BAR2, BAR2_BITS = 0x8000_0000, 12
BAR4 = 0x8000_5000
MPS = 512
ADV = {"P": (8, 40), "NP": (4, 4), "CPL": (8, 40)}     # small: the rings wrap many times
OWN = 0x0100


def _gen(rng: random.Random, i: int, kind: str | None = None) -> tuple[bytes, dict]:
    """One random TLP and what must happen to it."""
    tag = rng.choice([i & 0xFF, rng.randrange(1 << 14), 0x3FFF])        # 8-, 10- and 14-bit Tags
    rid = rng.choice([0x0000, 0x0008, rng.getrandbits(16)])
    k = kind or rng.choices(["mwr", "mrd", "cfgrd", "cfgwr", "cfg_fn1", "cpld", "cpl", "mwr_out", "mrd_out",
                     "mwr_big", "msg", "mrd_bad_be", "cfg_no_ohc", "mwr_ep", "cpld_ep", "cfgwr_ep", "cpl_err",
                             "reg_wr", "reg_rd", "reg_long", "reg_wr_ep", "rsvd", "unsup", "mrdlk", "cpl_lk", "cross4k", "nodata_ep"],
                    [20, 20, 5, 5, 2, 8, 3, 3, 3, 2, 9, 2, 2, 3, 3, 3, 2, 4, 4, 2, 3, 6, 5, 3, 2, 3, 3])[0]
    if k in ("mwr_ep", "cpld_ep", "cfgwr_ep", "reg_wr_ep"):
        while True:                    # the same TLP with EP = 1
            b, e = _gen(rng, i, k[:-3])
            if not e["prefix"]:
                return _poison(b, e)
    if k == "nodata_ep":               # EP is Reserved in a TLP without data (§2.7.2): not poisoned, nothing is reported
        while True:
            b, e = _gen(rng, i, rng.choice(["mrd", "cfgrd", "cpl", "reg_rd"]))
            if not e["prefix"]:
                b = bytearray(b)
                b[6] |= 0x80
                return bytes(b), dict(e, kind="nodata_ep")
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
            e.update(route="drop", mal=1, err=(18, 0))
            return _with_pre(tlpmod.mem_read(addr, n, requester_id=rid, tag=tag, first_be=fbe, last_be=lbe), pre), e
        if k == "mwr":
            data = rng.randbytes(4 * n)
            t = tlpmod.mem_write(addr, data, requester_id=rid, first_be=fbe, last_be=lbe)
            e.update(route="app", cls="P", h=dict(kind=K_MWR, addr=addr, len=n & 0x3FF, first_be=fbe, last_be=lbe,
                                                    req_id=rid, bar=bar), data=data)
        else:
            rs = rng.choice([None, None, rng.randrange(256)])           # Requester Segment (OHC-C)
            t = tlpmod.mem_read(addr, n, requester_id=rid, tag=tag, first_be=fbe, last_be=lbe, req_seg=rs)
            e.update(route="app", cls="NP", h=dict(kind=K_MRD, addr=addr, len=n & 0x3FF, first_be=fbe, last_be=lbe,
                                                     req_id=rid, tag=tag, bar=bar, seg_v=int(rs is not None),
                                                     seg=rs or 0), data=b"")
        return _with_pre(t, pre), e
    if k == "cross4k":                 # a request over a 4 KB boundary (inside BAR0) is Malformed (§2.2.7)
        n = rng.randint(2, MPS // 4)
        off = rng.randrange(1, 1 << BAR0_BITS - 12) * 0x1000 - 4 * rng.randint(1, n - 1)
        t = tlpmod.mem_write(BAR0, rng.randbytes(4 * n), requester_id=rid) if rng.random() < 0.5 else \
            tlpmod.mem_read(BAR0, n, requester_id=rid, tag=tag)
        t.hdr = t.hdr[:-4] + (BAR0 + off & 0xFFFFFFFF).to_bytes(4, "big")
        e.update(route="drop", mal=1, err=(18, 0))
        return _with_pre(t, pre), e
    if k in ("cfgrd", "cfgwr", "cfg_fn1"):
        reg, be = rng.randrange(0, 1024), rng.choice([0xF, 0x1, 0x3, 0xC])
        fn = 1 if k == "cfg_fn1" else 0
        dest = rng.getrandbits(13) << 3 | fn                            # any Bus and Device Number (§2.2.6.2)
        if k == "cfgwr":
            d = rng.randbytes(4)
            seg = rng.choice([None, rng.randrange(256)])                # Destination Segment, DSV
            t = tlpmod.cfg_write(dest, reg, d, requester_id=rid, tag=tag, first_be=be, segment=seg)
            e.update(route="cfg", cls="NP", cfg=dict(wr=1, reg=reg, be=be, wdata=d, dest=dest,
                                                     seg=0 if seg is None else 0x100 | seg),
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
        # the Destination Segment does not matter to the Requester (§2.2.1.2)
        cid = rng.getrandbits(16)
        t = tlpmod.completion(cid, OWN, tag, bc, la, data, status=st, dest_seg=rng.choice([None, rng.randrange(256)]))
        e.update(route="app", cls="CPL", h=dict(kind=K_CPLD if n else K_CPL, len=n, tag=tag, req_id=OWN,
                                                  cpl_id=cid, byte_count=bc & 0xFFF or 4096, lower_addr=la,
                                                  cpl_status=st), data=data, cpl_ur=int(st == 1), cpl_ca=int(st == 4))
        return _with_pre(t, pre), e
    if k == "cfg_no_ohc":
        # a Cfg request must carry OHC-A3; without it the request is an Unsupported Request (§2.2.1.2)
        hdr = fields.to_bytes("tlp_cfg", fields.pack("tlp_cfg", tlp_type=0x04, length=1, ohc=0, requester_id=rid,
                                                        tag=tag, dest_bdf=0x0100, reg_num=rng.randrange(1024)))
        e.update(route="ic", cls="NP", ic=dict(kind=K_CPL, status=1, tag=tag, req_id=rid), ur=1)
        return _with_pre(tlpmod.Tlp(hdr), pre), e
    if k in ("reg_wr", "reg_rd", "reg_long"):
        n = rng.choice([1, 2]) if k != "reg_long" else rng.choice([3, 4, 16])
        a = rng.randrange(0, 0x1000 - 4 * n + 1, 4)
        fbe, lbe = rng.choice([(0xF, 0xF), (0xF, 0xF), (rng.choice([0x8, 0xC, 0xE]), rng.choice([0x1, 0x3, 0x7]))])
        lbe = 0 if n == 1 else lbe
        if k == "reg_wr" or (k == "reg_long" and rng.random() < 0.5):
            data = rng.randbytes(4 * n)
            t = tlpmod.mem_write(BAR4 + a, data, requester_id=rid, first_be=fbe, last_be=lbe)
            e.update(route="drop", reg=(1, a, n, fbe | lbe << 4, data))
        else:
            t = tlpmod.mem_read(BAR4 + a, n, requester_id=rid, tag=tag, first_be=fbe, last_be=lbe,
                                req_seg=rng.choice([None, rng.randrange(256)]))
            first, total = read_span(a, n, fbe, lbe)
            e.update(route="ic", cls="NP", reg=(0, a, n, fbe | lbe << 4, b""),
                     ic=dict(kind=K_CPLD, status=0, tag=tag, req_id=rid, bc=total, la=first & 0x7F, n=n))
        if k == "reg_long":
            del e["reg"]
            e["ur"] = 1
            if e["route"] == "ic":
                e["ic"].update(kind=K_CPL, status=1)
        return _with_pre(t, pre), e
    if k in ("rsvd", "unsup", "cpl_lk"):
        # a Reserved Type: Unsupported Request, or Unexpected Completion for FC Type CPL (§2.2.1.2); requests this
        # Endpoint does not support: UR (§2.3.1); CplLk / CplDLk: it never sends MRdLk, so they are Unexpected (§2.3.2)
        ty = rng.choice({"rsvd": RSVD, "unsup": UNSUP, "cpl_lk": [0x0B, 0x4B]}[k])
        ti = fields.tlp_type_info(ty)
        atomic = {0x4C: 1, 0x4D: 1, 0x4E: 2, 0x6C: 1, 0x6D: 1, 0x6E: 2}.get(ty)     # operands in the payload
        n = rng.choice([1, 2]) * atomic if atomic else 1 if k == "unsup" else rng.randint(1, 16)
        w = [ty << 24 | n, rid << 16 | tag] + [rng.getrandbits(32) for _ in range(ti["hdr_dw"] - 2)]
        if k != "unsup" and ti["fc"] == "PR":
            w[1] = rng.getrandbits(32)                     # nothing is known about these fields
        t = tlpmod.Tlp(b"".join(x.to_bytes(4, "big") for x in w), b"", rng.randbytes(4 * n) if ti["has_data"] else b"")
        if ti["fc"] == "CPL":
            e.update(route="drop", unexp=1)
        elif ti["fc"] == "PR":
            e.update(route="drop", ur=1)
        else:
            e.update(route="ic", cls="NP", ur=1, ic=dict(kind=K_CPL, status=1, tag=tag, req_id=rid, la=0,
                                                         bc=4 * n // atomic if atomic else 4))
        return _with_pre(t, pre), e
    if k == "mrdlk":                                       # only Legacy Endpoints support it: UR with CplLk (§6.5.2)
        n = rng.randint(1, 8)
        base = rng.choice([BAR0, BAR2, BAR4, 0x55_0000_0000])
        a = base + rng.randrange(0, 0x1000 - 4 * n + 1, 4)
        fbe, lbe = rng.choice([0xF, 0xE, 0xC]), 0 if n == 1 else rng.choice([0xF, 0x7])
        b = bytearray(tlpmod.mem_read(a, n, requester_id=rid, tag=tag, first_be=fbe, last_be=lbe).to_bytes())
        b[0] = {0x03: 0x01, 0x20: 0x21}[b[0]]
        first, total = read_span(a, n, fbe, lbe)
        e.update(route="ic", cls="NP", ur=1, ic=dict(kind=K_CPL, status=1, tag=tag, req_id=rid, bc=total,
                                                     la=first & 0x7F, lock=1))
        return (bytes([0x8D, 0, 0, 0]) if pre else b"") + bytes(b), e
    if k == "cpl_err":
        st = rng.choice([1, 2, 4, 7])          # UR, RRS, CA, Reserved (§2.3.2)
        t = tlpmod.completion(0, OWN, tag, 4, 0, b"", status=st)
        e.update(route="app", cls="CPL", h=dict(kind=K_CPL, req_id=OWN, tag=tag, cpl_status=st), data=b"",
                 cpl_ca=int(st == 4), cpl_ur=int(st != 4))
    elif k == "mwr_out":
        t = tlpmod.mem_write(BAR2 + (1 << BAR2_BITS), rng.randbytes(8))
        e.update(route="drop", ur=1)
    elif k == "mrd_out":
        t = tlpmod.mem_read(BAR0 - 0x1000, 1, requester_id=rid, tag=tag, req_seg=rng.choice([None, rng.randrange(256)]))
        e.update(route="ic", cls="NP", ic=dict(kind=K_CPL, status=1, tag=tag, req_id=rid), ur=1)
    elif k == "mwr_big":
        t = tlpmod.mem_write(BAR0, rng.randbytes(MPS + 4))
        e.update(route="drop", mal=1)
    else:
        code, route, n, tc, res = rng.choice(MSGS)
        t = tlpmod.message(code, route=route, requester_id=rid, data=rng.randbytes(4 * n), tc=tc,
                           dw2=rng.choice([0, 0x01000000]))
        if route == 2 and rng.random() < 0.5:
            t = tlpmod.message(code, route=route, requester_id=rid, data=b"", dw2=0x01010000)   # to Function 1
            res = "ur"
        e.update(route="drop", **{"ok": dict(msg=1), "ur": dict(ur=1), "mal": dict(mal=1)}[res])
        if code == 0x50 and res == "ok":
            e["spl"] = int.from_bytes(t.payload, "little") & 0x3FF
    return _with_pre(t, pre), e


REG_DATA = 0x1122334455667788

# Type codes from Table 2-5 (fields table). Local prefixes and the NOP are not TLPs of a class
RSVD = [t for t in range(256) if fields.tlp_type_info(t)["fc"] != "NONE" and not fields.tlp_type_info(t)["defined"]
        and not tlpmod.is_prefix_type(t)]
UNSUP = [0x02, 0x42, 0x05, 0x45, 0x5B, 0x7B, 0x4C, 0x4D, 0x4E, 0x6C, 0x6D, 0x6E]     # IO, Cfg Type 1, DMWr, AtomicOps

# Message Code, routing, payload DW, TC -> accepted, Unsupported Request or malformed (Table F-1, §2.2.8.x, §2.3.1)
MSGS = [(0x7F, 4, 0, 0, "ok"), (0x7F, 0, 2, 3, "ok"), (0x7F, 2, 0, 0, "ok"),            # Vendor_Defined Type 1
        (0x7E, 4, 0, 0, "ur"),                                                         # Vendor_Defined Type 0
        (0x00, 3, 0, 0, "ok"), (0x00, 3, 0, 1, "mal"), (0x00, 4, 0, 0, "ur"),           # Unlock; TC; routing
        (0x14, 4, 0, 0, "ok"), (0x19, 3, 0, 0, "ok"), (0x19, 3, 0, 5, "mal"),           # PM messages
        (0x50, 4, 1, 0, "ok"), (0x50, 4, 1, 0, "ok"), (0x50, 4, 1, 2, "mal"), (0x50, 4, 0, 0, "ur"),   # slot power
        (0x40, 4, 0, 0, "ok"), (0x48, 4, 0, 0, "ok"), (0x42, 4, 0, 0, "ur"),            # ignored; not one of them
        (0x20, 4, 0, 0, "ur"), (0x30, 0, 0, 0, "ur"), (0x18, 0, 0, 0, "ur"), (0x10, 4, 0, 0, "ur"),
        (0x20, 4, 0, 1, "mal"), (0x33, 0, 0, 7, "mal"), (0x18, 0, 0, 2, "mal"), (0x10, 4, 0, 1, "ur")]


def _segment(b: bytes) -> tuple[int, int]:
    """Requester Segment of a memory read (OHC-C): it goes back in the completion (§2.2.1.2, §2.2.9.2)."""
    t = tlpmod.Tlp.from_bytes(b[4:] if b[0] == 0x8D else b)
    ohc = fields.unpack("tlp_dw0", t.hdr[:4])["ohc"]
    if t.tlp_type not in (0x03, 0x20) or not ohc & 4:
        return 0, 0
    c = fields.unpack("ohc_c", t.ohc[4 * (ohc & 1):][:4])
    return c["rsv"], c["req_seg"]


def _poison(b: bytes, e: dict) -> tuple[bytes, dict]:
    b = bytearray(b)
    b[6] |= 0x80                                           # EP is byte 6 bit 7 in every header (Figures 2-41 to 2-76)
    e = dict(e, kind=e["kind"] + "_ep", poison=1, err=(12, int(e.get("cls") == "CPL")))
    if e["kind"] == "cfgwr_ep":                            # not written, UR completion (§2.7.2.1)
        e.update(route="ic", ic=dict(e["ic"], status=1))
        del e["cfg"]
    elif e["kind"] == "reg_wr_ep":                         # a control structure: not written
        del e["reg"]
    else:
        e["h"] = dict(e["h"], ep=1)
    return bytes(b), e


HDR = {0x03: "tlp_mem32", 0x40: "tlp_mem32", 0x20: "tlp_mem64", 0x60: "tlp_mem64", 0x04: "tlp_cfg", 0x44: "tlp_cfg",
       0x0A: "tlp_cpl", 0x4A: "tlp_cpl"}
OHC_A = {"tlp_mem32": "ohc_a1", "tlp_mem64": "ohc_a1", "tlp_cfg": "ohc_a3", "tlp_cpl": "ohc_a5"}
RSV = random.Random(8)


def _reserved(t: tlpmod.Tlp) -> None:
    """Reserved bits of the header and of OHC-A at random: a Receiver ignores them (§2.2, §2.3)."""
    def fill(b: bytes, struct: str) -> bytes:
        rsv = RSV.getrandbits(8 * len(b)) & fields.reserved_mask(struct)
        return (int.from_bytes(b, "big") | rsv).to_bytes(len(b), "big")
    st = HDR.get(t.hdr[0])
    if st is None and t.hdr[0] & 0xB8 == 0x30:
        st = "tlp_msg"
    if st is None or RSV.random() < 0.5:
        return
    has_a = fields.unpack("tlp_dw0", t.hdr[:4])["ohc"] & 1
    t.hdr = fill(t.hdr, st)
    if has_a and st in OHC_A:
        t.ohc = fill(t.ohc[:4], OHC_A[st]) + t.ohc[4:]


def _with_pre(t: tlpmod.Tlp, pre: bool) -> bytes:
    _reserved(t)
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
                h = getattr(self._dut, n)
            except AttributeError:
                continue
            setattr(self, name, h)           # looking up a name that does not exist costs memory every time
            return h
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
    d.bar4_base.value = BAR4
    d.reg_rdata.value = 0
    d.cfg_go.value = 0
    d.app_ready.value = 0
    d.app_np_ok.value = 0
    d.cfg_ack.value = 0
    d.cfg_rdata.value = 0
    d.ic_ready.value = 0
    d.cpl_ok.value = 1
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1


def _in_d3(b: bytes, e: dict) -> dict:
    """D3Hot: memory requests are Unsupported Requests, whatever they hit (§5.3.1.4.1); the rest is unchanged."""
    core = b[4:] if e["prefix"] else b
    ty = core[0]
    if e.get("mal") or e.get("ur") or ty not in (0x03, 0x20, 0x40, 0x60):
        return e
    e = {k: v for k, v in e.items() if k not in ("reg", "h", "data", "err")}
    e["ur"] = 1
    if ty in (0x40, 0x60):
        return dict(e, route="drop")
    d0, w1 = fields.unpack("tlp_dw0", core[:4]), int.from_bytes(core[4:8], "big")
    n = d0["length"] or 1024
    k = fields.tlp_type_info(ty)["hdr_dw"]
    a = int.from_bytes(core[8:4 * k], "big") & ~3
    fbe, lbe = 0xF, 0 if n == 1 else 0xF
    if d0["ohc"] & 1:
        a1 = fields.unpack("ohc_a1", core[4 * k:4 * k + 4])
        fbe, lbe = a1["first_be"], a1["last_be"]
    first, total = read_span(a, n, fbe, lbe)
    return dict(e, route="ic", ic=dict(kind=K_CPL, status=1, tag=w1 & 0x3FFF, req_id=w1 >> 16, bc=total, la=first & 0x7F))


async def run_stream(dut, rng: random.Random, n_tlps: int, tasks: list, d3: bool = False) -> None:
    """Send n_tlps random TLPs and check everything that comes out (see the module docstring)."""
    d = _Ports(dut)

    tlps = [_gen(rng, i) for i in range(n_tlps)]
    for b, _ in tlps:
        func.tlp("rx", b, mps=MPS // 4)
    d.d3.value = int(d3)
    if d3:
        tlps = [(b, _in_d3(b, e)) for b, e in tlps]
    # PM_Active_State_Nak and PME_Turn_Off, for p6_pm
    pm_exp = {c: sum(b[4 * e["prefix"] + 7] == c for b, e in tlps if e["kind"] == "msg" and e.get("msg"))
              for c in (0x14, 0x19)}
    pm_got = {0x14: 0, 0x19: 0}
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
    exp_err = {"P": deque(), "NP": deque(), "CPL": deque()}
    exp_st = dict(poison_rx=0, poison_cpl=0, cpl_ur=0, cpl_ca=0)
    got_err, got_st, spl, exp_spl = [], dict.fromkeys(exp_st, 0), [], []
    unexp = []                           # completions that can match no request, by their Type
    cpls, cpl_ok = [], []                # completions sent: (index, header DW, expectation); answers given to the DUT
    got = {"P": [], "NP": [], "CPL": []}
    got_cfg, got_ic, got_reg = [], [], []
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
                if e.get("mal") or e.get("ur") or e.get("poison"):
                    d0 = fields.unpack("tlp_dw0", core[:4])
                    n = fields.tlp_type_info(d0["tlp_type"])["hdr_dw"] + tlpmod.ohc_dw(d0["ohc"])
                    bit, adv = (18, 0) if e.get("mal") else (20, int(k == "NP")) if e.get("ur") else e["err"]
                    if k != "CPL":
                        exp_err[k].append((bit, adv, [int.from_bytes(core[4 * x:4 * x + 4], "big") for x in range(n)]))
                exp_st["poison_rx"] += e.get("poison", 0)
                if k == "CPL":
                    d0 = fields.unpack("tlp_dw0", core[:4])
                    n = fields.tlp_type_info(d0["tlp_type"])["hdr_dw"] + tlpmod.ohc_dw(d0["ohc"])
                    hdw = [int.from_bytes(core[4 * x:4 * x + 4], "big") for x in range(n)]
                    if e.get("unexp"):              # never offered to the tracker
                        unexp.append(hdw)
                    else:
                        cpls.append((i, hdw, e))
                exp_st["poison_cpl"] += e.get("poison", 0) and k == "CPL"
                if "spl" in e:
                    exp_spl.append(e["spl"])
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
            d.cpl_ok.value = int(rng.random() < 0.8)
            # cfg_go: the Function is not always ready; nothing is offered to the config space then
            d.cfg_go.value = int(rng.random() < 0.8)
            await ReadWrite()
            assert int(d.cfg_go.value) or not int(d.cfg_valid.value), "Configuration Request before the Function is ready"
            ack = int(d.cfg_valid.value) and cfg_wait == 0
            d.cfg_ack.value = ack
            d.cfg_rdata.value = 0xC0DE0000 | int(d.cfg_reg.value) if ack else 0
            d.reg_rdata.value = REG_DATA
            await ReadOnly()
            if int(d.reg_valid.value):
                n = 1 + (int(d.reg_dw.value) >> 1)
                wr = int(d.reg_wr.value)
                got_reg.append((wr, int(d.reg_addr.value), n, int(d.reg_be.value),
                                int(d.reg_wdata.value).to_bytes(8, "little")[:4 * n] if wr else b""))
            pm_got[0x14] += int(d.pm_nak.value)
            pm_got[0x19] += int(d.turn_off.value)
            for k in ev:
                ev[k] += int(getattr(d, "ev_" + k).value)
            if int(d.cpl_chk.value):
                cpl_ok.append(int(d.cpl_ok.value))
            for k in got_st:
                got_st[k] += int(getattr(d, k).value)
            if int(d.spl_valid.value):
                spl.append(int(d.spl.value))
            if int(d.err_valid.value):          # tlp_err_t: err_bit, advisory, hdr_dw, 14 header DW
                v = int(d.err.value)
                n = v >> 448 & 0xF
                dws = [v >> 32 * x & 0xFFFFFFFF for x in range(14)]
                assert not any(dws[n:]), "Header Log DW after the header are not 0"
                got_err.append((v >> 453, v >> 452 & 1, dws[:n]))
            if int(d.cfg_valid.value) and int(d.cfg_ack.value):
                got_cfg.append(dict(wr=int(d.cfg_wr.value), reg=int(d.cfg_reg.value), be=int(d.cfg_be.value),
                                    wdata=int(d.cfg_wdata.value).to_bytes(4, "little"),
                                    dest=int(d.cfg_dest.value), seg=int(d.cfg_seg.value), p_out=p_app_out))
            if int(d.ic_valid.value) and int(d.ic_ready.value):
                h = hdr_unpack(int(d.ic_hdr.value))
                got_ic.append(dict(kind=h["kind"], status=h["cpl_status"], tag=h["tag"], req_id=h["req_id"],
                                   lock=int(h["tlp_type"] == 0x0B), bc=h["byte_count"], la=h["lower_addr"], n=h["len"],
                                   seg=(h["seg_v"], h["seg"]), data=int(d.ic_data.value), p_out=p_app_out))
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
        if all(len(got[k]) + (k == "CPL") * cpl_ok.count(0) == len(order[k]) for k in order) and len(got_ic) == len(exp_ic):
            break
    await ClockCycles(dut.clk, 50)
    # completions: the ones the tracker refused are dropped and reported
    assert len(cpl_ok) == len(cpls) and cpl_ok.count(0) > 0, (len(cpl_ok), len(cpls))
    for ok, (i, h, e) in zip(cpl_ok, cpls):
        if not ok:
            order["CPL"].remove(i)
            exp_err["CPL"].append((16, 1, h))
        else:
            if e.get("poison"):
                exp_err["CPL"].append((*e["err"], h))
            exp_st["cpl_ur"] += e.get("cpl_ur", 0)
            exp_st["cpl_ca"] += e.get("cpl_ca", 0)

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
        assert g["seg"] == c.get("seg", 0), (idx, g, c)
        if g["p_out"] < e["p_before"]:
            viol.append((idx, g["p_out"], e["p_before"]))
    assert len(got_ic) == len(exp_ic), (len(got_ic), len(exp_ic))
    for g, (idx, e) in zip(got_ic, exp_ic):
        c = e["ic"]
        assert (g["kind"], g["status"], g["tag"], g["req_id"]) == (c["kind"], c["status"], c["tag"], c["req_id"]), \
            (idx, e["kind"], g, c)
        assert g["lock"] == c.get("lock", 0), (idx, e["kind"], "CplLk only for MRdLk")
        assert g["seg"] == _segment(tlps[idx][0]), (idx, e["kind"], "Requester Segment", g["seg"])
        if "bc" in c:
            assert (g["bc"], g["la"]) == (c["bc"], c["la"]), (idx, g, c)
            if c["kind"] == K_CPLD:
                assert g["n"] == c["n"] and g["data"] == REG_DATA, (idx, g, c)
        elif c["kind"] == K_CPLD:
            assert g["data"] == 0xC0DE0000 | e["cfg"]["reg"], (idx, hex(g["data"]))
    assert not viol, f"ordering: NP/Cpl before an older Posted TLP: {viol[:5]}"
    # ---- events
    assert ev["overflow"] == 0
    for k in ("malformed", "ur", "msg"):
        assert ev[k] == exp_ev[k], (k, ev, exp_ev)
    assert ev["prefix"] == exp_ev["prefix"] and ev["prefix"] > 0, (ev, exp_ev)
    assert pm_got == pm_exp and (d3 or n_tlps < 1000 or all(pm_exp.values())), (pm_got, pm_exp)
    # ---- BAR4 accesses, writes and reads each in order
    for wr in (0, 1):
        exp = [e["reg"] for _, e in tlps if e.get("reg") and e["reg"][0] == wr]
        assert (exp or d3) and [g for g in got_reg if g[0] == wr] == exp, ("write" if wr else "read", len(exp), len(got_reg))
    # ---- one error record per bad TLP, in order within each class
    assert unexp
    exp_err["unexp"] = deque((16, 1, h) for h in unexp)
    for g in got_err:
        c = next((c for c in exp_err.values() if c and c[0] == g), None)
        assert c is not None, f"error record {g[:2]} {[hex(x) for x in g[2]]} not expected: {[c and c[0] for c in exp_err.values()]}"
        c.popleft()
    assert not any(exp_err.values()), f"errors not reported: {[len(c) for c in exp_err.values()]}"
    assert got_st == exp_st and spl == exp_spl, (got_st, exp_st, spl, exp_spl)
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
    global BAR0, BAR2, BAR4, OWN
    _seed.n += 1
    rng = random.Random(seed * 100 + _seed.n)
    while True:                          # nothing right behind BAR2, and nothing at the addresses that must miss
        BAR0 = rng.getrandbits(64) >> rng.choice([0, 12, 24]) & ~((1 << BAR0_BITS) - 1) | 1 << 40
        BAR2, BAR4 = (rng.getrandbits(20) << 12 for _ in range(2))
        if min(BAR2, BAR4) > 0x1000 and abs(BAR2 - BAR4) > 0x2000 and max(BAR2, BAR4) < 0xFFFF_0000 and BAR0 >> 32 != 0x55:
            break
    OWN = rng.getrandbits(16)
    return rng


_seed.n = 0


@cocotb.test(timeout_time=2, timeout_unit="ms")       # a lost credit or TLP must not hang the test
async def tl_rx_random(dut):
    rng = _seed(dut)
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    await _reset(dut, _Ports(dut))
    await run_stream(dut, rng, int(os.environ.get("N_TLPS", "1500")), [])


@cocotb.test(timeout_time=2, timeout_unit="ms")
async def tl_rx_d3hot(dut):
    """The same stream with the Function in D3Hot."""
    rng = _seed(dut)
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    await _reset(dut, _Ports(dut))
    await run_stream(dut, rng, 600, [], d3=True)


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


@pytest.mark.parametrize("k", [0, 1])
def test_tl_rx(k):
    params = {"P_HDR": ADV["P"][0], "P_DATA": ADV["P"][1], "NP_HDR": ADV["NP"][0], "NP_DATA": ADV["NP"][1],
              "CPL_HDR": ADV["CPL"][0], "CPL_DATA": ADV["CPL"][1], "BAR0_BITS": BAR0_BITS, "BAR2_BITS": BAR2_BITS}
    run_cocotb(filelist="rtl/ctrl/tl/tl.f", toplevel="p6_tl_rx", test_module="dv.test.tl.test_tl_rx",
               parameters=params, build_name="p6_tl_rx", expect_tests=3, defines={"P6_CHECKS": 1},
               build_args=["--assert"], extra_env={"RX_SEED": str(int(os.environ.get("SEED", "3")) + 1000 * k)})
