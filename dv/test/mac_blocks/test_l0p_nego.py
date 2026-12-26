"""Requests and answers of L0p (p6_l0p alone) against the rules of §4.2.6.7 and §4.2.6.7.1.

Each trial starts on an x4 Link (sometimes already narrower) and plays the other Port DLLP by DLLP:
  race      both Ports ask at the same time, all pairs of widths and priorities: who wins, the loser answers with an Ack,
            and which width is taken. L0p Enable cleared meanwhile: a Nak, and the own request is over
  asked     the other Port asks: Ack, Nak (L0p Enable = 0; fewer Lanes without priority while refused) or no answer (the
            Link goes to L1), within 1 us; for more Lanes the DUT waits until they leave Electrical Idle
  asking    the DUT asks: Ack, Nak, an EIOS instead of the Ack, answers for another width; no answer: again after 2 us,
            three times at most, or given up when the Link goes to L1. Not before 1 us after the last change
  repeated  the same or another request while a change is in progress
  ignored   Link Management DLLPs with reserved values, and a width above the configured one
"""

from __future__ import annotations

import os
import random

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge

from dv.common.runner import run_cocotb
from refmodel import fields
from refmodel.fields_gen import DllpType

REQ, ACK, NAK = 0b0100, 0b0110, 0b0111                          # Table 4-44
CODE = {0: 0b0001, 1: 0b0010, 2: 0b0100, 3: 0b1000, 4: 0b0000}  # log2 of the width
US = 1000 / 16                                                  # clocks: one 16 ns tick per clock


def dllp(cmd: int, wl: int = 0, prio: int = 0, lm_type: int = 0, code: int | None = None) -> int:
    c = CODE[wl] if code is None else code
    return int.from_bytes(fields.to_bytes("dllp_link_mgmt", fields.pack(
        "dllp_link_mgmt", dllp_type=DllpType.LINK_MGMT, lm_type=lm_type, l0p_priority=prio, l0p_cmd=cmd,
        response_payload=0 if cmd == REQ else c, link_width=c if cmd == REQ else 0)), "big")


class Tb:
    def __init__(self, dut, rng) -> None:
        self.d, self.rng = dut, rng
        self.t = 0
        self.out: list[tuple[int, int, int, int]] = []   # DLLPs of the DUT: (time, command, log2 width, priority)
        self.acks: list[tuple[int, int]] = []            # (time, ok)

    async def start(self) -> None:
        d = self.d
        cocotb.start_soon(Clock(d.clk, 2, unit="ns").start())
        for s in ("in_l0_i", "hold_i", "nak_dn_i", "req_i", "req_wl_i", "req_prio_i", "rx_dllp_valid_i", "rx_dllp_i",
                  "dllp_take_i", "ts_valid_i", "ts_i", "side_ts2_sent_i", "link_i", "rx_idle_i"):
            getattr(d, s).value = 0
        d.tb_i.value = d.hs_i.value = d.capable_i.value = d.en_i.value = 1
        d.mask_i.value, d.logical_i.value = 0xF, 0x3210
        d.cfg_wl_i.value = d.tx_wl_i.value = d.rx_wl_i.value = 2
        d.rst_n.value = 0
        for _ in range(3):
            await FallingEdge(d.clk)
        d.rst_n.value = 1

    async def step(self, n: int = 1) -> None:
        """Clocks; a flit leaves every 8 clocks, and with it a DLLP."""
        d = self.d
        for _ in range(n):
            take = self.t % 8 == 0
            d.dllp_take_i.value = int(take)
            if take and int(d.dllp_ov_o.value):
                f = fields.unpack("dllp_link_mgmt", int(d.dllp_o.value).to_bytes(4, "big"))
                assert f["dllp_type"] == DllpType.LINK_MGMT and f["lm_type"] == 0
                code = f["link_width"] if f["l0p_cmd"] == REQ else f["response_payload"]
                assert (f["response_payload"] if f["l0p_cmd"] == REQ else f["link_width"]) == 0, "Reserved field"
                self.out.append((self.t, f["l0p_cmd"], {v: k for k, v in CODE.items()}[code], f["l0p_priority"]))
            await FallingEdge(d.clk)
            self.t += 1
            d.rx_dllp_valid_i.value = 0
            if int(d.ack_o.value):
                self.acks.append((self.t, int(d.ok_o.value)))
                d.req_i.value = 0

    def rx(self, v: int) -> None:
        self.d.rx_dllp_valid_i.value, self.d.rx_dllp_i.value = 1, v

    def ask(self, wl: int, prio: int = 0) -> None:
        self.d.req_wl_i.value, self.d.req_prio_i.value, self.d.req_i.value = wl, prio, 1

    async def fresh(self, cur: int, cool: bool = True) -> None:
        """Back to no negotiation, at the width cur."""
        d = self.d
        d.in_l0_i.value = d.req_i.value = d.hold_i.value = d.nak_dn_i.value = 0
        await self.step(4)
        d.tx_wl_i.value = d.rx_wl_i.value = cur
        d.rx_idle_i.value = 0xF << (1 << cur) & 0xF
        d.in_l0_i.value = d.en_i.value = 1
        await self.step(70 if cool else 1)               # more than 1 us
        self.out.clear()
        self.acks.clear()

    def change(self) -> tuple:
        """What the DUT does now: ("down" | "up" | "", log2 width)."""
        d = self.d
        if int(d.tx_dn_o.value):
            assert int(d.rx_dn_o.value)
            return "down", int(d.tx_wl_o.value)
        if int(d.rx_up_o.value):
            return "up", int(d.rx_up_wl_o.value)
        return "", None

    async def expect_change(self, cur: int, wl: int, mine: bool, what: str) -> None:
        await self.step(4)
        want = ("", None) if wl == cur else ("down" if wl < cur else "up", wl)
        assert self.change() == want, f"{what}: {self.change()}, expected {want}"
        if wl > cur:                                     # training: started by the Port that asked
            assert int(self.d.tx_side_o.value) == int(mine), f"{what}: training started {not mine}"
            if not mine:
                await self.step(self.rng.randint(1, 100))
                assert not int(self.d.tx_side_o.value), f"{what}: training before Electrical Idle exit"
                lane = self.rng.randrange(1 << cur, 1 << wl)
                self.d.rx_idle_i.value = int(self.d.rx_idle_i.value) & ~(1 << lane)
                await self.step(3)
                assert int(self.d.tx_side_o.value), f"{what}: no training after Electrical Idle exit"
        # both directions are done
        await self.step(self.rng.randint(1, 60))
        self.d.tx_wl_i.value = self.d.rx_wl_i.value = wl
        await self.step(3)
        assert self.change() == ("", None) and not int(self.d.busy_o.value)
        self.t_done = self.t


@cocotb.test()
async def l0p_race(dut):
    t = Tb(dut, random.Random(int(os.environ["L0P_SEED"])))
    dsp = int(os.environ["L0P_DSP"])
    await t.start()
    for cur in (0, 1, 2):
        for w1 in range(3):
            for w2 in range(3):
                for p in range(4):
                    if cur in (w1, w2):
                        continue
                    p1, p2 = p & 1, p >> 1
                    what = f"x{1 << cur}: own x{1 << w1} priority {p1}, other x{1 << w2} priority {p2}"
                    await t.fresh(cur)
                    t.ask(w1, p1)
                    while not t.out:
                        await t.step()
                    assert t.out == [(t.out[0][0], REQ, w1, p1)], f"{what}: {t.out}"
                    await t.step(t.rng.randint(0, 20))
                    off = t.rng.random() < 0.25          # L0p Enable is cleared now
                    dut.en_i.value = int(not off)
                    t.rx(dllp(REQ, w2, p2))
                    await t.step(20)
                    if p1 and p2:
                        win = w1 < w2 or (w1 == w2 and dsp)
                    elif p1 != p2:
                        win = bool(p1)
                    else:
                        win = w1 > w2 or (w1 == w2 and dsp)
                    if win:
                        assert len(t.out) == 1 and not t.acks and t.change() == ("", None), f"{what}: wins, {t.out}"
                        t.rx(dllp(ACK, w1))
                        await t.expect_change(cur, w1, True, what)
                        assert [ok for _, ok in t.acks] == [1], what
                    elif off:
                        assert [o[1:3] for o in t.out[1:]] == [(NAK, w2)] and [ok for _, ok in t.acks] == [0] and \
                            t.change() == ("", None) and not int(dut.busy_o.value), f"{what}, disabled: {t.out} {t.acks}"
                    else:
                        assert [o[1:3] for o in t.out[1:]] == [(ACK, w2)], f"{what}: loses, {t.out}"
                        await t.expect_change(cur, w2, False, what)


@cocotb.test()
async def l0p_asked(dut):
    t = Tb(dut, random.Random(int(os.environ["L0P_SEED"]) + 1))
    await t.start()
    for k in range(400):
        cur, w = t.rng.randrange(3), t.rng.randrange(3)
        en, nak, prio, hold = int(t.rng.random() < 0.8), t.rng.getrandbits(1), t.rng.getrandbits(1), t.rng.random() < 0.15
        what = f"trial {k}: x{1 << cur} to x{1 << w}, enable {en}, refuse {nak}, priority {prio}, L1 {hold}"
        await t.fresh(cur, cool=t.rng.random() < 0.5)      # an answer is due at any time
        dut.en_i.value, dut.nak_dn_i.value, dut.hold_i.value = en, nak, int(hold)
        await t.step(t.rng.randint(1, 8))
        t0 = t.t
        t.rx(dllp(REQ, w, prio))
        await t.step(int(US))
        if hold:
            assert not t.out and t.change() == ("", None), f"{what}: {t.out}"
            continue
        ok = en and not (w < cur and nak and not prio)
        assert [o[1:3] for o in t.out] == [(ACK if ok else NAK, w)] and t.out[0][0] - t0 < US, f"{what}: {t.out}"
        if not ok:
            assert t.change() == ("", None), what
            continue
        if w == cur:
            assert t.change() == ("", None) and not int(dut.busy_o.value), what
            continue
        # the Ack was lost: the same request again is answered again; another one is not answered now
        for _ in range(t.rng.randrange(3)):
            n, w2 = len(t.out), t.rng.randrange(3)
            t.rx(dllp(REQ, w2, t.rng.getrandbits(1)))
            await t.step(20)
            assert [o[1:3] for o in t.out[n:]] == ([(ACK, w)] if w2 == w else []), f"{what}, then x{1 << w2}: {t.out}"
        await t.expect_change(cur, w, False, what)
        assert not t.acks


@cocotb.test()
async def l0p_asking(dut):
    t = Tb(dut, random.Random(int(os.environ["L0P_SEED"]) + 2))
    await t.start()
    seen: dict[str, int] = {}
    for k in range(400):
        cur, w, prio = t.rng.randrange(3), t.rng.randrange(3), t.rng.getrandbits(1)
        how = t.rng.choice(["ack", "nak", "other", "late", "eios", "never", "low", "off", "repeat"])
        what = f"trial {k}: x{1 << cur} to x{1 << w}, {how}"
        await t.fresh(cur)
        if cur == w or how == "off":
            dut.en_i.value = int(cur == w)
            t.ask(w, prio)
            await t.step(30)
            assert not t.out and [ok for _, ok in t.acks] == [int(cur == w)], f"{what}: {t.out} {t.acks}"
            continue
        if how == "eios" and w > cur:
            how = "ack"
        seen[how] = seen.get(how, 0) + 1
        t.ask(w, prio)
        while not t.out:
            await t.step()
        assert t.out[0][1:] == (REQ, w, prio), f"{what}: {t.out}"
        if how == "other":                               # answers that belong to nothing: no change, no end
            for _ in range(3):
                t.rx(dllp(t.rng.choice([ACK, NAK]), t.rng.choice([v for v in (0, 1, 2, 3) if v != w])))
                await t.step(8)
            assert not t.acks and t.change() == ("", None), f"{what}: {t.acks} {t.change()}"
        if how in ("late", "never", "low"):
            tries = 3 if how == "never" else t.rng.choice([2, 3]) if how == "late" else t.rng.choice([1, 2])
            while len(t.out) < tries:
                await t.step()
                assert t.t - t.out[-1][0] < 2.5 * US and not t.acks, f"{what}: not asked again, {t.out} {t.acks}"
            assert all(b[0] - a[0] >= 2 * US - 9 and b[1:] == a[1:] for a, b in zip(t.out, t.out[1:])), f"{what}: {t.out}"
            if how != "late":
                dut.hold_i.value = int(how == "low")     # the Link goes to L1: no further request
                await t.step(int(4.5 * US))
                assert len(t.out) == tries and [ok for _, ok in t.acks] == [0], f"{what}: {t.out} {t.acks}"
                assert not int(dut.busy_o.value) and t.change() == ("", None), what
                continue
        await t.step(t.rng.randint(1, 30))
        if how == "nak":
            t.rx(dllp(NAK, w))
            await t.step(4)
            assert [ok for _, ok in t.acks] == [0] and t.change() == ("", None) and not int(dut.busy_o.value), what
            continue
        if how == "eios":                                # the Ack was lost, but the other Port turned the Lanes off
            assert int(dut.rx_dn_o.value) and int(dut.rx_dn_wl_o.value) == w, what
            dut.rx_wl_i.value = w
            await t.step(3)
            assert int(dut.tx_dn_o.value) and int(dut.tx_wl_o.value) == w, f"{what}: an EIOS is an Ack"
            dut.tx_wl_i.value = w
            await t.step(3)
            assert [ok for _, ok in t.acks] == [1], what
            continue
        t.rx(dllp(ACK, w))
        if how == "repeat":                              # the other Port asks during our change: no answer
            await t.step(2)
            n = len(t.out)
            t.rx(dllp(REQ, t.rng.randrange(3), t.rng.getrandbits(1)))
            await t.step(20)
            assert len(t.out) == n, f"{what}: {t.out}"
        await t.expect_change(cur, w, True, what)
        assert [ok for _, ok in t.acks] == [1], what
        # and the next one: not before 1 us is over
        n = len(t.out)
        dut.rx_idle_i.value = 0xF << (1 << w) & 0xF
        t.ask(cur)
        await t.step(int(1.5 * US))
        assert [o[1:3] for o in t.out[n:]] == [(REQ, cur)] and t.out[n][0] - t.t_done >= US - 5, \
            f"{what}, the next request after {t.out[n:]}, change at {t.t_done}"
    assert min(seen.values()) >= 10 and len(seen) == 8, seen


@cocotb.test()
async def l0p_ignored(dut):
    t = Tb(dut, random.Random(int(os.environ["L0P_SEED"]) + 3))
    await t.start()
    bad = [c for c in range(16) if c not in CODE.values()]
    for k in range(200):
        cur = t.rng.randrange(3)
        w = t.rng.choice([v for v in range(3) if v != cur])
        await t.fresh(cur)
        waiting = t.rng.random() < 0.5
        if waiting:
            t.ask(w)
            while not t.out:
                await t.step()
        n = len(t.out)
        v = t.rng.choice([
            dllp(t.rng.choice([REQ, ACK, NAK]), w, 1, lm_type=t.rng.randrange(1, 256)),
            dllp(t.rng.choice([c for c in range(16) if c not in (REQ, ACK, NAK)]), w, 1),
            dllp(t.rng.choice([REQ, ACK, NAK]), code=t.rng.choice(bad), prio=1),
            dllp(REQ, t.rng.choice([3, 4]), 1),          # wider than the configured Link
            dllp(REQ, w, 1) ^ DllpType.LINK_MGMT << 24])                     # another DLLP
        t.rx(v)
        await t.step(24)
        assert len(t.out) == n and not t.acks and t.change() == ("", None) and int(dut.busy_o.value) == waiting, \
            f"trial {k}: DLLP {v:08x} was not ignored: {t.out} {t.acks} {t.change()}"


@pytest.mark.parametrize("dsp", [0, 1])
def test_l0p_nego(dsp):
    run_cocotb(filelist="dv/test/mac_blocks/l0p.f", toplevel="p6_l0p", test_module="dv.test.mac_blocks.test_l0p_nego",
               parameters={"NL": 4, "IS_DSP": dsp, "FAST_SIM": 1}, build_name=f"p6_l0p_dsp{dsp}", expect_tests=4,
               extra_env={"L0P_SEED": os.environ.get("SEED", "1"), "L0P_DSP": str(dsp)})
