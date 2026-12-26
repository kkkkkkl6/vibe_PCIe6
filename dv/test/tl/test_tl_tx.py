"""p6_tl_tx on its own: random application TLPs (MRd / MWr 32- and 64-bit, Cpl / CplD) and core
completions go in; the TLP areas of the flits that come out are checked with the Python model:

  bytes      each TLP is exactly what refmodel.tlp builds for the same header (Header Base + OHC)
  packing    NOP rule (once a NOP is sent, NOPs to the next 4-DW boundary) and at most 8 TLPs per
             flit half (§4.2.3.4.1)
  ordering   per queue in order; a Non-Posted request or a completion never passes an older Posted
             request (§2.4.1)
  credits    a receiver model (refmodel.fc.SharedRx) never sees more than it advertised; it frees
             space at random and sends UpdateFC back (scale 01b); infinite credits work too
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
from dv.cov import func
from dv.test.core.app_agent import BEAT_DW, K_CPL, K_CPLD, K_MRD, K_MSG, K_MWR, hdr_pack, hdr_unpack
from dv.vip.tl.tl import fc_class, tlp_credits
from refmodel import fields
from refmodel import flit as flitmodel
from refmodel import tlp as tlpmod
from refmodel.fc import SharedRx
from refmodel.tlp import size_dw

OWN = 0x0100               # Requester / Completer ID and Segment are drawn again in each run
G = dict(cap=True)         # Segment Captured in this run
SEG = 0xA7                 # our Segment: in every completion with OHC-A5 (§2.2.9.2)


class _Ports:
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


def _small_tlp(rng: random.Random, i: int) -> tuple[dict, bytes, bytes]:
    """The smallest TLPs (3 DW): MRd32 of 1 DW with implied byte enables, Cpl with Successful status
    and Lower Address[1:0] = 0. Back to back they fill a flit half with more than 8 TLPs, so the
    8-TLPs-per-half rule (§4.2.3.4.1) must act."""
    tag = rng.randrange(1 << 14)
    if rng.random() < 0.5:
        addr = rng.randrange(0, 1 << 32, 4)
        h = dict(kind=K_MRD, len=1, addr=addr, first_be=0xF, last_be=0, tag=tag)
        return h, b"", tlpmod.mem_read(addr, 1, OWN, tag).to_bytes()
    rid, bc, la = rng.randrange(1 << 16), rng.randint(1, 4096), rng.randrange(0, 128, 4)
    h = dict(kind=K_CPL, len=0, tag=tag, req_id=rid, byte_count=bc, lower_addr=la, cpl_status=0)
    sh, exp = _cseg(rng)
    return dict(h, **sh), b"", tlpmod.completion(OWN, rid, tag, bc, la, **exp).to_bytes()


def _cseg(rng: random.Random) -> tuple[dict, dict]:
    """Requester Segment of the request, for the header and for the expected completion (§2.2.9.2)."""
    s = rng.choice([None, None, SEG, 0, 0x3C])
    exp = dict(cpl_seg=SEG if G["cap"] else 0, captured=G["cap"], dest_seg=s)
    return ({} if s is None else dict(seg_v=1, seg=s)), exp


def _app_tlp(rng: random.Random, i: int) -> tuple[dict, bytes, bytes]:
    """(header fields for the app interface, payload, expected TLP bytes)."""
    k = rng.choice(["mrd", "mwr", "mwr", "cpld", "cpl"])
    tag = rng.choice([i & 0xFF, rng.randrange(1 << 14), 0x3FFF])        # 8-, 10- and 14-bit Tags
    if k in ("mrd", "mwr"):
        addr = rng.choice([rng.randrange(0, 1 << 32, 4), rng.randrange(1 << 32, 1 << 40, 4)])
        n = rng.choice([1, 2, 4, rng.randint(1, 128)])
        if k == "mrd" and rng.random() < 0.1:
            n = 1024                                    # 4 KB read: Length field 0 (writes stay <= MPS)
        fbe, lbe = 0xF, (0 if n == 1 else 0xF)
        if rng.random() < 0.3:
            fbe = rng.randint(1, 15)
            lbe = 0 if n == 1 else rng.randint(1, 15)
        tc, attr = rng.randrange(8), rng.randrange(8)
        if k == "mrd":
            h = dict(kind=K_MRD, tc=tc, attr=attr, len=n & 0x3FF, addr=addr, first_be=fbe, last_be=lbe, tag=tag)
            return h, b"", tlpmod.mem_read(addr, n, OWN, tag, tc, attr, fbe, lbe).to_bytes()
        data = rng.randbytes(4 * n)
        h = dict(kind=K_MWR, tc=tc, attr=attr, len=n & 0x3FF, addr=addr, first_be=fbe, last_be=lbe, tag=tag)
        return h, data, tlpmod.mem_write(addr, data, OWN, tag, tc, attr, fbe, lbe).to_bytes()
    n = rng.randint(1, 128) if k == "cpld" else 0
    data = rng.randbytes(4 * n)
    st = 0 if n else rng.choice([0, 1, 4])
    la, bc, rid = rng.randrange(128), rng.randint(1, 4096), rng.randrange(1 << 16)
    tc, attr = rng.randrange(8), rng.randrange(8)
    h = dict(kind=K_CPLD if n else K_CPL, tc=tc, attr=attr, len=n, tag=tag, req_id=rid, byte_count=bc,
             lower_addr=la, cpl_status=st)
    sh, exp = _cseg(rng)
    return dict(h, **sh), data, tlpmod.completion(OWN, rid, tag, bc, la, data, st, tc, attr, **exp).to_bytes()


def _check_packing(area: bytes, rem: int, errs: list) -> int:
    """NOP rule and 8 TLPs per half over one TLP area; `rem` = DW of a TLP still to come from the
    previous flit. Returns the new `rem`."""
    dws = [area[4 * k:4 * k + 4] for k in range(59)]
    counts = [0, 0]
    k = 0
    if rem:
        counts[0] += 1                 # the TLP continuing from the previous flit
    while k < 59:
        if rem:
            take = min(rem, 59 - k)
            if k < 32 < k + take:
                counts[1] += 1         # ... and it runs on into the second half
            k += take
            rem -= take
            continue
        if dws[k] == bytes(4):
            # a NOP: NOPs to the next 4-DW boundary (or the end)
            end = min((k // 4 + 1) * 4, 59)
            if any(dws[j] != bytes(4) for j in range(k, end)):
                errs.append(f"NOP rule broken at DW {k}")
            k = end
            continue
        counts[0 if k < 32 else 1] += 1
        rem = size_dw(dws[k])
    if counts[0] > 8 or counts[1] > 8:
        errs.append(f"more than 8 TLPs in a flit half: {counts}")
    return rem


@cocotb.test(timeout_time=2, timeout_unit="ms")       # a TLP that never goes must not hang the test
async def tl_tx_random(dut):
    d = _Ports(dut)
    seed = int(os.environ.get("TX_SEED", "5"))
    global OWN, SEG
    G["cap"] = os.environ.get("TX_CAP", "1") == "1"
    OWN, SEG = random.Random(seed + 77).getrandbits(16), random.Random(seed + 78).getrandbits(8)
    dut._log.info("seed %d (rerun with SEED=n)", seed)
    rng = random.Random(seed)
    n_app = int(os.environ.get("N_TLPS", "800"))
    cpl = os.environ.get("TX_CPL", "inf")      # Completion credits: infinite, few headers, or few data credits
    adv = {"P": (rng.choice([4, 8, 32]), rng.choice([32, 64, 128])), "NP": (rng.choice([4, 8]), 4),
           "CPL": {"inf": (0, 0), "hdr": (8, 64), "data": (32, 36)}[cpl]}
    if os.environ.get("TX_SMALL") == "1":
        adv.update(NP=(0, 0), CPL=(0, 0))    # infinite (Table 3-2 row 3): no credit stall leaves gaps
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    dut.rst_n.value = 0
    for s in ("app_valid", "app_sop", "app_eop", "app_hdr", "app_data", "ic_valid", "ic_hdr", "ic_data", "cp_valid", "cp_hdr", "cp_data", "fc_init",
              "fc_init_val", "fc_upd_valid", "fc_upd", "fc_opt_valid", "fc_opt", "tx_tlp_ready", "bme"):
        getattr(d, s).value = 0
    d.dl_up.value = 1
    d.own_id.value = OWN
    d.own_seg.value = 0x100 | SEG if G["cap"] else 0
    d.bme.value = 1
    d.rd_free.value = 1
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    # InitFC (shared, scale 01b): P, NP, Cpl
    iv = 0
    for c, k in enumerate(("P", "NP", "CPL")):
        h, dd = adv[k]
        # Table 3-2 row 3: infinite = scale 00b / value 0, otherwise scale 01b
        b = fields.pack("dllp_fc", fc_kind=0xC + c, shared=1, vc=0, hdr_scale=1 if h else 0, hdr_fc=h,
                        data_scale=1 if dd else 0, data_fc=dd)
        iv |= b << (32 * c)
    d.fc_init_val.value = iv
    d.fc_init.value = 1

    if os.environ.get("TX_RESET") == "1":
        # reset in the middle of traffic: TLPs queued, a flit half full, credits taken. Afterwards
        # nothing old may come out (the checks below would see any stale TLP) and credits start again.
        junk = [t for t in (_app_tlp(rng, 10_000 + i) for i in range(200)) if len(t[1]) <= 64][:40]  # one beat each
        stop = rng.randint(50, 400)
        for h, data, _ in junk:
            d.app_hdr.value = hdr_pack(**h)
            d.app_data.value = int.from_bytes(data[:64].ljust(64, b"\0"), "little")
            d.app_sop.value = 1
            d.app_eop.value = 1
            d.app_valid.value = 1
            d.tx_tlp_ready.value = int(rng.random() < 0.5)
            await RisingEdge(dut.clk)
            stop -= 1
            if stop <= 0:
                break
        d.app_valid.value = 0
        d.tx_tlp_ready.value = 0
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 3)
        assert int(d.tx_tlp_valid.value) == 0 and int(d.pending.value) == 0, "state left after reset"
        dut.rst_n.value = 1
        for _ in range(20):
            await RisingEdge(dut.clk)
            assert int(d.tx_tlp_valid.value) == 0, "a flit came out after reset with nothing queued"

    gen = _small_tlp if os.environ.get("TX_SMALL") == "1" else _app_tlp
    take_p = 0.15 if os.environ.get("TX_SMALL") == "1" else 0.5   # slow taker: flits fill up
    app = [gen(rng, i) for i in range(n_app)]
    ics = []
    for i in range(n_app // 4):
        st = rng.choice([0, 0, 1])
        ndw = rng.choice([1, 1, 2])
        data = rng.getrandbits(32 * ndw) if st == 0 and rng.random() < 0.6 else None
        la = rng.randrange(128) if data is not None and ndw == 2 else 0
        rid, tag = rng.randrange(1 << 16), rng.randrange(1 << 14)
        h = dict(kind=K_CPLD if data is not None else K_CPL, len=ndw if data is not None else 0, tag=tag, req_id=rid,
                 byte_count=4, cpl_status=st, lower_addr=la)
        sh, seg = _cseg(rng)
        h.update(sh)
        exp = tlpmod.completion(OWN, rid, tag, 4, la, (data or 0).to_bytes(4 * ndw, "little") if data is not None else b"",
                                status=st, **seg).to_bytes()
        if data is None and rng.random() < 0.3:             # the completion of a MRdLk is a CplLk (§6.5.2)
            h["tlp_type"] = 0x0B
            exp = b"\x0b" + exp[1:]
        ics.append((h, data or 0, exp))
    # core Posted TLPs: messages without data and 1-DW writes (MSI), in order among themselves
    cps = []
    for i in range(n_app // 4):
        if rng.random() < 0.6:
            code = rng.choice([0x30, 0x31, 0x33, 0x20])
            route = 4 if code == 0x20 else 0
            cps.append((dict(kind=K_MSG, tlp_type=0x30 | route, tag=code), 0,
                        tlpmod.message(code, route=route, requester_id=OWN, req_seg=SEG if G["cap"] else None).to_bytes()))
        else:
            a, v = rng.choice([rng.getrandbits(32), rng.getrandbits(64) | 1 << 40]) & ~3, rng.getrandbits(32)
            cps.append((dict(kind=K_MWR, addr=a, len=1, first_be=0xF, last_be=0), v,
                        tlpmod.mem_write(a, v.to_bytes(4, "little"), requester_id=OWN).to_bytes()))
    rx = {}
    for k in ("P", "NP", "CPL"):
        rx[(k, "H")], rx[(k, "D")] = SharedRx(8), SharedRx(12)
        rx[(k, "H")].init(adv[k][0])
        rx[(k, "D")].init(adv[k][1])
    errs: list[str] = []
    got: list[bytes] = []
    buffered: deque = deque()          # received TLPs not yet freed (receiver buffer)
    sent_order: list[tuple[str, int]] = []
    done = {"app": False, "ic": False, "cp": False}

    rd_log: list[tuple[str, int]] = []       # reads taken and sent, by Tag

    async def reads():
        """p6_tl_cpl_track's side: a read waits while its Tag is in use; each one taken is reported once when it goes."""
        while True:
            d.rd_free.value = int(rng.random() < 0.7)
            await ReadOnly()
            h = hdr_unpack(int(d.app_hdr.value))
            rd = int(d.app_valid.value) and int(d.app_sop.value) and h["kind"] == K_MRD
            if rd and not int(d.rd_free.value) and int(d.app_ready.value):
                errs.append("a read was taken while its Tag is in use")
            if int(d.rd_take.value) != int(rd and int(d.app_ready.value)):
                errs.append("rd_take is wrong")
            if int(d.rd_take.value):
                rd_log.append(("take", h["tag"]))
            if int(d.rd_sent.value):
                rd_log.append(("sent", int(d.rd_sent_tag.value)))
            await RisingEdge(dut.clk)

    async def drive_app():
        for i, (h, data, _) in enumerate(app):
            nb = max(1, -(-len(data) // (4 * BEAT_DW)))
            for b in range(nb):
                d.app_hdr.value = hdr_pack(**h)
                d.app_data.value = int.from_bytes(data[64 * b:64 * (b + 1)].ljust(64, b"\0"), "little")
                d.app_sop.value = int(b == 0)
                d.app_eop.value = int(b == nb - 1)
                d.app_valid.value = 1
                while True:
                    await ReadOnly()
                    ok = int(d.app_ready.value)
                    await RisingEdge(dut.clk)
                    if ok:
                        break
                d.app_valid.value = 0
                if rng.random() < 0.3:
                    await ClockCycles(dut.clk, rng.randint(1, 5))
        done["app"] = True

    async def drive_ic():
        for h, data, _ in ics:
            await ClockCycles(dut.clk, rng.randint(0, 20))
            d.ic_hdr.value = hdr_pack(**h)
            d.ic_data.value = data
            d.ic_valid.value = 1
            while True:
                await ReadOnly()
                ok = int(d.ic_ready.value)
                await RisingEdge(dut.clk)
                if ok:
                    break
            d.ic_valid.value = 0
        done["ic"] = True

    async def drive_cp():
        for h, data, _ in cps:
            await ClockCycles(dut.clk, rng.randint(0, 20))
            d.cp_hdr.value = hdr_pack(**h)
            d.cp_data.value = data
            d.cp_valid.value = 1
            while True:
                await ReadOnly()
                ok = int(d.cp_ready.value)
                await RisingEdge(dut.clk)
                if ok:
                    break
            d.cp_valid.value = 0
        done["cp"] = True

    async def take_flits():
        ext = flitmodel.TlpExtractor()
        rem = 0
        upd_rr = 0
        while True:
            d.tx_tlp_ready.value = 0
            d.fc_upd_valid.value = 0
            # the receiver frees some buffered TLPs and sends an UpdateFC now and then
            if buffered and rng.random() < 0.3:
                t = buffered.popleft()
                k = fc_class(t)
                h, dd = tlp_credits(t)
                if adv[k][0]:
                    rx[(k, "H")].free(h)
                if adv[k][1]:
                    rx[(k, "D")].free(dd)
            if rng.random() < 0.3:
                c = upd_rr % 3
                upd_rr += 1
                k = ("P", "NP", "CPL")[c]
                if adv[k][0]:
                    v = fields.pack("dllp_fc", fc_kind=0x8 + c, shared=1, vc=0, hdr_scale=1,
                                    hdr_fc=rx[(k, "H")].allocated, data_scale=1, data_fc=rx[(k, "D")].allocated)
                    d.fc_upd.value = v
                    d.fc_upd_valid.value = 1
            await ReadOnly()
            take = int(d.tx_tlp_valid.value) and rng.random() < take_p
            area = int(d.tx_tlp.value).to_bytes(236, "little") if take else None
            await RisingEdge(dut.clk)
            if take:
                d.tx_tlp_ready.value = 1
                rem = _check_packing(area, rem, errs)
                assert len(errs) < 20, errs[:5]          # the stream makes no sense any more: stop here
                for t in ext.feed(area):
                    got.append(t)
                    func.tlp("tx", t)
                    k = fc_class(t)
                    h, dd = tlp_credits(t)
                    okh = rx[(k, "H")].receive(h) if adv[k][0] else True
                    okd = rx[(k, "D")].receive(dd) if adv[k][1] else True
                    if not (okh and okd):
                        errs.append(f"credit overflow on {k} at TLP {len(got)}")
                    buffered.append(t)
                await RisingEdge(dut.clk)

    cocotb.start_soon(take_flits())
    cocotb.start_soon(drive_ic())
    cocotb.start_soon(drive_cp())
    cocotb.start_soon(reads())
    await drive_app()
    for _ in range(400):
        await ClockCycles(dut.clk, 100)
        if done["ic"] and done["cp"] and len(got) == len(app) + len(ics) + len(cps):
            break
    assert not errs, errs[:5]
    assert len(got) == len(app) + len(ics) + len(cps), (len(got), len(app) + len(ics) + len(cps))
    # every application TLP, byte for byte, in order within its class; core completions likewise
    exp_by = {"P": deque(), "NP": deque(), "CPL": deque()}
    for _, _, e in app:
        exp_by[fc_class(e)].append(e)
    exp_ic = deque(e for _, _, e in ics)
    tags = [h["tag"] for h, _, _ in app if h["kind"] == K_MRD]
    assert [t for k, t in rd_log if k == "take"] == tags == [t for k, t in rd_log if k == "sent"], "reads taken / sent"
    exp_cp = deque(e for _, _, e in cps)
    app_cpl = exp_by["CPL"]
    p_seen = 0
    p_total_before = {}
    # posted TLPs queued before each NP / Cpl application TLP
    cnt = 0
    for i, (_, _, e) in enumerate(app):
        if fc_class(e) == "P":
            cnt += 1
        else:
            p_total_before[e] = cnt
    for t in got:
        k = fc_class(t)
        if k == "P":
            if exp_by["P"] and t == exp_by["P"][0]:
                exp_by["P"].popleft()
                p_seen += 1
            else:
                assert exp_cp and t == exp_cp.popleft(), "Posted TLP differs or out of order"
        elif k == "NP":
            e = exp_by["NP"].popleft()
            assert t == e, "Non-Posted TLP differs or out of order"
            assert p_seen >= p_total_before[e], "a Non-Posted request passed an older Posted request"
        else:
            if app_cpl and t == app_cpl[0]:
                app_cpl.popleft()
                assert p_seen >= p_total_before[t], "a completion passed an older Posted request"
            else:
                assert exp_ic and t == exp_ic.popleft(), "completion differs or out of order"
    dut._log.info("adv %s, %d TLPs checked", adv, len(got))


@pytest.mark.parametrize("k", [1, 2, 3, 4, 5])
def test_tl_tx(k):
    """Three random runs, one with a reset in the middle of traffic first (k = 4), and one with only
    3-DW TLPs back to back (k = 5, the 8-TLPs-per-half rule)."""
    seed = int(os.environ.get("SEED", "0")) * 10 + k
    run_cocotb(filelist="rtl/ctrl/tl/tl.f", toplevel="p6_tl_tx", test_module="dv.test.tl.test_tl_tx",
               build_name="p6_tl_tx", expect_tests=1, defines={"P6_CHECKS": 1}, build_args=["--assert"],
               extra_env={"TX_SEED": str(seed), "TX_CAP": str(int(k != 2)), "TX_RESET": str(int(k == 4)), "TX_CPL": ["data", "hdr", "data", "inf", "inf"][k - 1],
                                                 "TX_SMALL": str(int(k == 5))})
