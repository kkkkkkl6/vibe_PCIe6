"""M6: the RTL link core (p6_link = MAC + flit retry + DLL) against the VIP over PIPE.

    p6_link (DUT) ──PIPE──▶ PIPE PHY agent ── link channel ── VIP link partner + VIP FlitLink

Checks: DL_Active on both ends (Feature Exchange and FC init done), Feature and InitFC values each
side recorded match what the other advertised, and every Payload Flit sent by one side arrives at
the other exactly once and in order, also when flits are corrupted on purpose (the error
injection is on flit bytes before scrambling, so framing is not disturbed):
  * 1 bad byte per flit: the FEC corrects it, no replay needed
  * several bad bytes: CRC fails, the receiver Naks, the sender replays
  * nothing valid in either direction for a while: no Ack or Nak comes back, the replay timeout
    fires
M8 adds Recovery while Payload Flits flow:
  * directed on either end (VIP retrain(), DUT retrain_req), with or without flit errors
  * nothing valid in one direction: the sender replays until FLIT_REPLAY_NUM rolls over, which must
    put that Port into Recovery (§4.2.3.4.2.1.7); the far end follows on the TS1 it receives
M8 also runs the Link at 32 and 64 GT/s (gt):
  * without equalization (No Equalization Needed): DL_Active and traffic at 2.5 GT/s, then the speed change with
    traffic flowing, then the rest of the traffic at the new rate
  * with equalization at 32 and 64 GT/s, then DL_Active and all traffic at the final rate
  * errors as above, or on the wires (fber: first bit error rate, burst: DFE error propagation), so that Ordered
    Sets and the Data Stream framing are hit too
  * Selective Naks and Selective Replays in both directions
  * nothing valid from the partner while there is nothing to replay (silent): the Flow Control Update timeout, 200 us
    (-0%/+50%) without an Update FCP or any other DLLP, must put the Port into Recovery (§2.6.1.2, MUST@FLIT)
  * one flipped bit in a Symbol at 2.5 GT/s (flips), chosen by what it makes of it: COM, SKP, another K Symbol, an invalid
    code. "flit": inside a flit, where a K Symbol is an error like any other and goes to the FEC (§4.2.1.1.3): it costs at
    most this flit, no Recovery. "skp": in a SKP Ordered Set: the Link may need a Recovery, but no flit is lost for good
  * the same at 32 and 64 GT/s (os_errors), on one Lane at a time: Sync Headers, SKP Ordered Sets and their ends damaged,
    data that looks like the start of an EIEOS, EIOS or SKP. A Recovery is right there; losing, doubling or changing a Payload
    Flit is not
  * the partner starts its TS1 in the middle of a flit (cuts), on an idle and on a busy Link, with and without a bit error
    just before: one Recovery each, no Nak that stays, nothing lost
  * L0p with Recovery at any moment of a width change (storm)
  * line rate (slot): with retry buffers longer than the round trip, a Payload Flit in nearly every flit slot
After Recovery both ends pass the IDLE Flit and Sequence Number Handshake phases again
(§4.2.3.4.2.1.1) and every Payload Flit still arrives exactly once and in order.
"""

from __future__ import annotations

import json
import os
import random
from collections import Counter

import cocotb
import pytest
import pyuvm
from cocotb.utils import get_sim_time
from cocotb.triggers import ClockCycles, RisingEdge, Timer
from pyuvm import ConfigDB, uvm_env, uvm_test

from dv.common.runner import run_cocotb
from dv.vip.link.channel import ChannelConfig, LinkChannel
from dv.vip.link.config import LinkConfig, Role
from dv.vip.link.l0p import L0p
from dv.vip.link.lane import DEC_TX, ENC, LaneTx
from dv.vip.link.flitlink import DL_ACTIVE, FC_TYPES, FlitLink, FlitLinkConfig
from dv.vip.link.rates import R2G5, R32G, R64G
from dv.vip.pipe.agents import LinkPartnerComp, PipePhyAgent
from dv.vip.pipe.pclk import start_pclk
from dv.vip.pipe.pipe_if import PipeIf
from refmodel import fields, pam4
from refmodel.fields_gen import LinkSpeeds

MAX_CYCLES = 120_000
RATE = {0: R2G5, 32: R32G, 64: R64G}
DUT_SHARED_FC = {"P": (32, 256), "NP": (32, 4), "CPL": (32, 256)}   # p6_dll defaults
DUT_FEATURES = 0x000041            # Scaled Flow Control; L0p Exit Latency [7:5] = 010b (Table 3-1)


class LinkEnv(uvm_env):
    def build_phase(self):
        c = ConfigDB().get(self, "", "test_cfg")
        rng = random.Random(c["seed"])
        self.channel = LinkChannel(ChannelConfig.random(c["lanes"], c["lanes"], rng, reversal=c["reversal"],
                                                        polarity=True, max_skew_ui=12 if c["gt"] else 50))
        self.pif = PipeIf(cocotb.top, c["lanes"])
        ConfigDB().set(self, "*", "pipe_if", self.pif)
        ConfigDB().set(self, "*", "channel", self.channel)
        role = Role.UPSTREAM if c["dut_dsp"] else Role.DOWNSTREAM
        ConfigDB().set(self, "vip", "link_cfg", LinkConfig(
            role, c["lanes"], name="vip", enh_link=1 if c["eq"] else 2, eq_seed=rng.getrandbits(32),
            link_speeds=LinkSpeeds.UPTO_32G if c["gt"] == 32 else LinkSpeeds.UPTO_64G))
        self.phy_agent = PipePhyAgent("phy_agent", self)
        self.vip = LinkPartnerComp("vip", self)


@pyuvm.test()
class LinkDll(uvm_test):
    def build_phase(self):
        self.cfg = json.loads(os.environ["LINK_TEST_CFG"])
        self.logger.info("test config (seed included; rerun with SEED=n): %s", self.cfg)
        ConfigDB().set(None, "*", "test_cfg", self.cfg)
        self.env = LinkEnv("env", self)
        self.rng = random.Random(self.cfg["seed"] + 1)

    def connect_phase(self):
        c = self.cfg
        self.fl = FlitLink(FlitLinkConfig(
            sel_nak=0.6, seed=c["seed"], shared_fc={k: (0, 0) if c.get("silent") == "infinite" else
                                                 (self.rng.randint(1, 127), self.rng.randint(1, 2047)) for k in FC_TYPES},
            # the Reserved bits of the Feature Supported field are recorded as they come (Table 3-1)
            feature_support=1 | self.rng.getrandbits(12) << 11), name="vip")
        self.env.vip.partner.flit_link = self.fl
        self.l0p = L0p(self.env.vip.partner, seed=c["seed"])
        self.l0p_done = not c.get("l0p")
        self.l0p_rec = 0
        n = c["flits"]
        self.dut_tx = [self.rng.randbytes(236) for _ in range(n)]
        self.vip_tx = [self.rng.randbytes(236) for _ in range(n)]
        # without equalization a quarter of the flits may go before the speed change, the rest after it
        self.first = 0 if c["eq"] else n // 4 if c["gt"] else n
        self.fl.tlp_source.extend(self.vip_tx[:self.first])
        self.at_rate = not c["gt"]
        self.limit = n // 2 if c.get("storm") else n             # the rest comes in small portions during the storm
        self.dut_rx: list[bytes] = []
        self.ev = dict(replay=0, timeout=0, nak_tx=0, rx_invalid=0, protocol_err=0, rollover=0, seq_tmo=0,
                       flit_cut=0, sel_nak=0, sel_replay=0)
        self.blackout = False
        self.oneway = None          # "to_dut" / "from_dut": every flit that way is corrupted
        self.dut_recoveries = 0
        self.early_rollover: list[int] = []
        self.speed_recoveries = self.early_tmo = 0
        self.min_replays = {0: 3, 32: 3, 64: 7}[c["gt"]]
        mode = c["errors"]
        p = c.get("rate", 0.05)

        def corrupt(f: bytes, nbytes: int) -> bytes:
            b = bytearray(f)
            for k in self.rng.sample(range(242), nbytes):
                b[k] ^= self.rng.randrange(1, 256)
            return bytes(b)

        def to_dut(f, info):           # VIP -> DUT: the DUT must Nak, the VIP replays
            if self.blackout or self.oneway == "to_dut":
                return corrupt(f, 8)
            if mode == "fec" and self.rng.random() < 0.5:
                return _one_byte(f, self.rng)
            if mode in ("crc", "both") and self.rng.random() < p:
                return corrupt(f, 4)
            return None

        def from_dut(f):               # DUT -> VIP: the VIP Naks, the DUT replays
            if self.blackout or self.oneway == "from_dut":
                return corrupt(f, 8)
            if mode == "fec" and self.rng.random() < 0.5:
                return _one_byte(f, self.rng)
            if mode == "both" and self.rng.random() < p:
                return corrupt(f, 4)
            return None

        self.flips = dict(com=0, skp=0, k=0, bad=0, d=0)
        self.flip_wait = self.flip_more = 0
        self.burst_left = self.burst_lane = self.burst_syms = self.pair_in = self.pairs = 0
        self.wrong = 0
        self.plan: dict = {}
        self.plan_t = self.plans = self.plan_done = 0
        self.plan_lane = random.Random(c["seed"]).randrange(c["lanes"])       # not from self.rng: other cases keep theirs
        self.since_ts = 1 << 30
        self.after = self.unit_was = ""
        if c.get("flips"):
            self.env.vip.partner.sym_error = self._flip
        self.hurt: dict[str, int] = {}
        self.rec_due, self.no_rec = None, []
        self.fl.tx_corrupt = to_dut
        self.fl.rx_corrupt = from_dut

    async def _feed(self):
        dut = cocotb.top
        i = 0
        dut.tx_tlp_valid.value = 0
        held = lambda: i >= (self.limit if self.at_rate else self.first)          # noqa: E731
        while i < len(self.dut_tx):
            if held():
                await RisingEdge(dut.pclk)
                continue
            dut.tx_tlp.value = int.from_bytes(self.dut_tx[i], "little")
            dut.tx_tlp_valid.value = 1
            await RisingEdge(dut.pclk)
            if int(dut.tx_tlp_ready.value):
                i += 1
            if held():
                dut.tx_tlp_valid.value = 0
        dut.tx_tlp_valid.value = 0

    async def _watch(self):
        dut = cocotb.top
        prev = 0
        acked, replays = None, 0     # DUT replays since the VIP last accepted a new Payload Flit
        while True:
            await RisingEdge(dut.pclk)
            st = int(dut.ltssm_state.value)
            if prev == 10 and st == 11:          # L0 -> Recovery.RcvrLock
                self.dut_recoveries += 1
                self.oneway = None               # the one-way error burst ends when Recovery starts
            if st != prev or int(dut.ev_seq_tmo.value):
                self.logger.info("DUT LTSSM %d -> %d, rate %d, flit phase %d, handshake timeout %d; VIP %s, tx %s rx %s",
                                 prev, st, int(dut.rate.value), int(dut.flit_phase.value), int(dut.ev_seq_tmo.value),
                                 self.env.vip.partner.state, self.fl.tx_phase, self.fl.rx_phase)
            prev = st
            if self.fl.TX_ACKNAK_FLIT_SEQ_NUM != acked:
                acked, replays = self.fl.TX_ACKNAK_FLIT_SEQ_NUM, 0
            replays += int(dut.ev_replay.value)
            if int(dut.ev_rollover.value):       # FLIT_REPLAY_NUM +2 per replay, rollover at 110b (§4.2.3.4.2.1.7)
                if replays < self.min_replays:
                    self.early_rollover.append(replays)
                replays = 0
            if int(dut.rx_tlp_valid.value):
                self.dut_rx.append(int(dut.rx_tlp.value).to_bytes(236, "little"))
                k = len(self.dut_rx) - 1
                sent = self.fl.sent_tlp_areas
                if k < len(sent) and self.dut_rx[k] != sent[k]:
                    self.wrong += 1
                    if self.wrong <= 2:
                        self.logger.warning("WRONG DATA: delivery %d is not flit %d but %s; NEXT_EXPECTED %d", k, k,
                                            [j for j, x in enumerate(sent) if x == self.dut_rx[k]][:2],
                                            int(dut.u_flit.NEXT_EXP_q.value))
            for k in self.ev:
                self.ev[k] += int(getattr(dut, "ev_" + k).value)

    async def _dut_l0p(self, width: int, prio: int = 0, limit: int = 60_000) -> int:
        """The DUT asks for a width; returns l0p_ok."""
        dut = cocotb.top
        dut.l0p_req_wl.value, dut.l0p_req_prio.value, dut.l0p_req.value = width.bit_length() - 1, prio, 1
        for _ in range(limit):
            await RisingEdge(dut.pclk)
            if int(dut.l0p_ack.value):
                dut.l0p_req.value = 0
                return int(dut.l0p_ok.value)
        raise AssertionError(f"no answer to the L0p request for x{width}; VIP {self.l0p.state} {self.l0p.stats}")

    async def _l0p_until(self, cond, what: str, limit: int = 60_000) -> None:
        dut = cocotb.top
        for _ in range(limit // 10):
            if cond():
                return
            await ClockCycles(dut.pclk, 10)
        raise AssertionError(f"{what}: DUT x{int(dut.link_width.value)} busy {int(dut.l0p_busy.value)}, VIP {self.l0p.state} "
                             f"x{self.l0p.width} {self.l0p.stats} {self.l0p.errors[:3]} {self.env.vip.partner.warnings[-3:]}")

    async def _l0p_run(self, n: int) -> None:
        """n width changes, asked for by either end or by both at once, while Payload Flits flow both ways."""
        dut, rng, vip, l0p = cocotb.top, self.rng, self.env.vip.partner, self.l0p
        lanes = self.cfg["lanes"]
        widths = [w for w in (1, 2, 4, 8, 16) if w <= lanes]
        self.l0p_log = []
        settled = lambda w: (l0p.state == "IDLE" and not int(dut.l0p_busy.value) and  # noqa: E731
                             l0p.width == int(dut.link_width.value) == (w or l0p.width))
        assert int(dut.l0p_capable.value) and vip.l0p_capable
        for k in range(n):
            cur = l0p.width
            w = rng.choice([v for v in widths if v != cur])
            who = rng.choice(["dut", "vip", "both"])
            rx0, tx0 = len(self.dut_rx), len(self.fl.delivered)
            prio = rng.random() < 0.3
            if who == "vip":
                await self._l0p_until(lambda: l0p.request(w, int(prio)), "VIP request")
                await self._l0p_until(lambda: settled(w), f"x{cur} to x{w} asked for by the VIP")
            elif who == "dut":
                ok = await self._dut_l0p(w, int(prio))
                assert ok, f"x{cur} to x{w} was refused"
                await self._l0p_until(lambda: settled(w), f"x{cur} to x{w} asked for by the DUT")
            else:                                          # the race: one of the two widths, then the other one is asked again
                w2 = rng.choice([v for v in widths if v != cur])
                await self._l0p_until(lambda: l0p.now - l0p.t_done > 1_200, "cool-down")
                task = cocotb.start_soon(self._dut_l0p(w, int(prio)))
                await ClockCycles(dut.pclk, rng.randint(1, 150))
                l0p.request(w2)
                await task
                await self._l0p_until(lambda: settled(0) and not int(dut.l0p_req.value), "both asked at once")
            await ClockCycles(dut.pclk, rng.randint(500, 2500))
            w = l0p.width
            self.l0p_log.append((who, cur, w))
            assert len(self.dut_rx) > rx0 and len(self.fl.delivered) > tx0, f"no traffic at x{w}"
            on = [i for i in range(lanes) if not int(dut.tx_elec_idle.value) >> 4 * i & 1]
            assert len(on) == w, f"DUT sends on lanes {on} at x{w}"
        # refused by the DUT, refused by the VIP
        if l0p.width == 1:
            await self._l0p_until(lambda: l0p.request(2), "VIP request")
            await self._l0p_until(lambda: settled(2), "x2")
        cur = l0p.width
        dut.l0p_nak_dn.value = 1
        n0 = l0p.stats["naks_rx"]
        await self._l0p_until(lambda: l0p.request(1), "VIP request")
        await self._l0p_until(lambda: l0p.state == "IDLE" and l0p.stats["naks_rx"] == n0 + 1, "Nak of the DUT")
        l0p.nak_prob = 1.0
        assert await self._dut_l0p(1) == 0 and settled(cur)
        l0p.nak_prob = 0.0
        self.logger.info("L0p: %s; VIP %s", self.l0p_log, l0p.stats)
        if self.cfg.get("l0p_faults"):
            await self._l0p_faults(settled)
        self.l0p_done = True

    async def _l0p_faults(self, settled) -> None:
        """Lost DLLPs, priority, reserved values, a partner that does not train, wrong Lanes, Recovery at a smaller width."""
        dut, vip, l0p = cocotb.top, self.env.vip.partner, self.l0p
        full = self.cfg["lanes"]
        self.l0p_rec = 0

        async def to(w: int) -> None:
            if l0p.width != w:
                assert await self._dut_l0p(w)
                await self._l0p_until(lambda: settled(w), f"x{w}")

        async def recovered(n: int, what: str) -> None:
            await self._l0p_until(lambda: self.dut_recoveries > n and int(dut.ltssm_state.value) == 10 and vip.state == "L0" and
                                  self.fl.tx_phase == "NORMAL" and settled(full), what, 400_000)
            self.l0p_rec += 1
        dut.l0p_nak_dn.value = 1
        await to(full)
        # priority may not be refused
        await self._l0p_until(lambda: l0p.request(2, 1), "VIP request")
        await self._l0p_until(lambda: settled(2), "x2 with priority")
        dut.l0p_nak_dn.value = 0
        # the VIP's Ack is lost: its EIOS counts as one
        n = l0p.stats["requests_rx"]
        l0p.drop_tx = 1
        assert await self._dut_l0p(1)
        await self._l0p_until(lambda: settled(1), "x1, Ack lost")
        assert l0p.stats["requests_rx"] == n + 1, "asked again although the EIOS was there"
        # Request lost, Ack lost: asked again after 2 us; given up after three
        l0p.drop_rx = 1
        assert await self._dut_l0p(2)
        await self._l0p_until(lambda: settled(2), "x2, Request lost")
        l0p.drop_rx = 3
        assert await self._dut_l0p(4) == 0 and l0p.drop_rx == 0
        assert settled(2)
        # the DUT's Ack is lost: the VIP asks again and gets another one
        await self._l0p_until(lambda: l0p.request(full), "VIP request")
        n = l0p.stats["retries"]
        l0p.drop_rx = 1
        await self._l0p_until(lambda: settled(full), "full width, Ack lost")
        assert l0p.stats["retries"] == n + 1, l0p.stats
        # Link Management DLLPs with Reserved values are ignored (§4.2.6.7.1)
        for v in (0x28010404, 0x28000504, 0x28000403, 0x28000605):
            l0p.out.append(v)
        await ClockCycles(dut.pclk, 3_000)
        assert settled(full)
        # Recovery at a smaller width: the configured width afterwards
        for who in ("vip", "dut"):
            await to(1)
            n = self.dut_recoveries
            if who == "vip":
                vip.retrain()
            else:
                dut.retrain_req.value = 1
                await RisingEdge(dut.pclk)
                dut.retrain_req.value = 0
            await recovered(n, f"Recovery at x1 by the {who}")
        # the partner agrees to more width but does not train: Recovery after 24 ms (here 200 us; slow at 64 GT/s)
        if self.cfg["gt"] == 32:
            await to(1)
            l0p.no_train = True
            n = self.dut_recoveries
            t0 = get_sim_time("us")
            await self._dut_l0p(full, limit=300_000)
            await recovered(n, "Recovery after the training time")
            assert 195 < get_sim_time("us") - t0 < 230, get_sim_time("us") - t0
            l0p.no_train = False
        # Lanes 1-3 go idle although x2 was agreed: the DUT must enter Recovery
        await self._l0p_until(lambda: l0p.request(2), "VIP request")
        await self._l0p_until(lambda: l0p.state == "DOWN", "agreement")
        vip.hs_tx.down = 1
        n = self.dut_recoveries
        await recovered(n, "Recovery after an EIOS on the wrong Lanes")
        l0p.errors.clear()
        # L0p Enable = 0: everything is refused, nothing is asked for
        dut.l0p_en.value = 0
        n = l0p.stats["naks_rx"]
        await self._l0p_until(lambda: l0p.request(2, 1), "VIP request")
        await self._l0p_until(lambda: l0p.state == "IDLE", "Nak")
        assert l0p.stats["naks_rx"] == n + 1 and await self._dut_l0p(2) == 0 and settled(full)

    async def _trickle(self) -> None:
        """A few Payload Flits both ways all the time. On an idle Link the Nak for a lost NOP Flit stays (only a new Payload
        Flit ends it, §4.2.3.4.2.1.5), and after a Recovery the Sequence Number Handshake cannot end without Ack Flits: by the
        rules of the specification the Link goes from Recovery to Recovery until the next Payload Flit."""
        end = len(self.dut_tx)
        while self.limit < end:
            await ClockCycles(cocotb.top.pclk, 1000)
            k = min(end, self.limit + (end if self.storm_over else 5))
            self.fl.tlp_source.extend(self.vip_tx[self.limit:k])
            self.limit = k
        assert self.storm_over, "no Payload Flits left before the end of the storm"

    async def _l0p_storm(self, n: int) -> None:
        """n requests of either end or both, and Recovery at any moment of them: directed by either end, or by bit errors on
        one Lane (Framing Error, wrong Ordered Sets). Afterwards both ends are back in L0 with the same width, no request is
        left open, and the next change works."""
        dut, rng, vip, l0p = cocotb.top, self.rng, self.env.vip.partner, self.l0p
        full = self.cfg["lanes"]
        widths = [w for w in (1, 2, 4, 8, 16) if w <= full]
        wires = self.env.channel.wire_ab + self.env.channel.wire_ba
        quiet = lambda: (int(dut.ltssm_state.value) == 10 and vip.state == "L0" and self.fl.tx_phase == "NORMAL" and   # noqa: E731
                         int(dut.flit_phase.value) == 2 and l0p.state == "IDLE" and not int(dut.l0p_busy.value) and
                         not int(dut.l0p_req.value) and l0p.width == int(dut.link_width.value))
        no_replay = lambda: not (self.fl.NAK_SCHEDULED or self.fl.REPLAY_SCHEDULED or self.fl.REPLAY_IN_PROGRESS or      # noqa: E731
                                 self.fl.FLIT_REPLAY_NUM or int(dut.u_flit.NAK_SCHED_q.value) or int(dut.u_flit.RS_q.value) or
                                 int(dut.u_flit.RIP_q.value) or int(dut.u_flit.REPLAY_NUM_q.value))
        self.storm_over = False
        self.storm_roll = [0, 0]
        rolls = lambda: [self.ev["rollover"], self.fl.stats["rollovers"]]               # noqa: E731
        trickle = cocotb.start_soon(self._trickle())
        self.storm = dict(none=0, vip=0, dut=0, noise=0, state={})
        n0, mid = self.dut_recoveries, 0
        self.l0p_log = []
        for k in range(n):
            cur = l0p.width
            who, cause = rng.choice(["dut", "vip", "both"]), rng.choice(["none", "vip", "dut", "noise", "noise"])
            w, w2 = (rng.choice([v for v in widths if v != cur]) for _ in range(2))
            self.logger.info("storm %d: x%d, x%d asked for by %s (x%d), Recovery by %s", k, cur, w, who, w2, cause)
            task = None
            if who != "vip":
                task = cocotb.start_soon(self._dut_l0p(w, int(rng.random() < 0.3), 400_000))
                await ClockCycles(dut.pclk, rng.randint(1, 100))
            if who != "dut":
                for _ in range(300):
                    if l0p.request(w2, int(rng.random() < 0.3)) or who == "both":
                        break
                    await ClockCycles(dut.pclk, 10)
            r0, roll0 = self.dut_recoveries, rolls()
            await ClockCycles(dut.pclk, rng.choice([rng.randint(1, 400), rng.randint(1, 6000)]))
            busy = (l0p.state, int(dut.l0p_busy.value))
            if cause == "vip":
                vip.retrain()
            elif cause == "dut":
                dut.retrain_req.value = 1
                await RisingEdge(dut.pclk)
                dut.retrain_req.value = 0
            elif cause == "noise":
                wire = rng.choice(wires)
                wire.set_fber(0.05, 0.5)
                await ClockCycles(dut.pclk, rng.choice([20, 100, 600]) * self.cfg["gt"] // 32)      # up to 1.2 us, one slot
                wire.set_fber(0.0)
            if cause != "none":
                # What it does belongs to this step: the VIP starts its Recovery, and a wrong Ordered Set shows up, at the next
                # Ordered Set slot (Table 4-21), and FLIT_REPLAY_NUM counts on through a Recovery until an Ack for a new flit
                # (§4.2.3.4.2.1.3)
                await Timer(2, "us")
                await self._l0p_until(lambda: quiet() and no_replay(), f"storm {k}: x{cur}, x{w} asked for by {who}, after the "
                                      f"Recovery by {cause} in {busy}", 600_000)
            await self._l0p_until(quiet, f"storm {k}: x{cur}, x{w} asked for by {who}, Recovery by {cause} in {busy}", 600_000)
            if task is not None:
                await task
            await self._l0p_until(quiet, f"storm {k}, after the answer", 600_000)
            self.storm[cause] += 1
            # a rollover needs several lost flits in a row (bit errors), and each one is a reason for a Recovery
            d = [a - b for a, b in zip(rolls(), roll0)]
            assert max(d) <= (self.dut_recoveries - r0 if cause == "noise" else 0), f"storm {k}, {cause}: rollovers {d}"
            self.storm_roll = [a + b for a, b in zip(self.storm_roll, d)]
            if self.dut_recoveries > r0:
                key = f"{busy[0]}/{busy[1]}"
                self.storm["state"][key] = self.storm["state"].get(key, 0) + 1
            self.l0p_log.append((who, cur, l0p.width))
        self.storm_over = True
        await trickle
        self.l0p_rec += self.dut_recoveries - n0
        self.logger.info("L0p with Recovery: %s, %d Recoveries, %s, VIP %s", self.storm, self.l0p_rec, self.l0p_log, l0p.stats)
        w = 2 if l0p.width != 2 else full                              # and the next change works
        await self._l0p_until(lambda: l0p.now - l0p.t_done > 1_200, "cool-down")
        assert await self._dut_l0p(w)
        await self._l0p_until(lambda: quiet() and l0p.width == w, f"x{w} at the end")
        assert self.l0p_rec >= n // 3 and len(self.storm["state"]) >= 3, self.storm
        self.l0p_done = True

    def _flip(self, kind: str, pos: int, lane: int, code: int, rd: int) -> int:
        """One bit of one Symbol towards the DUT, then a pause of several flits. What it becomes is what a decoder finds in
        either disparity column: SKP is one bit away from data only in the column for the other disparity."""
        self.flip_wait -= self.flip_wait > 0
        c = self.cfg
        if pos == 0 and lane == min(self.env.vip.partner.cfg_lanes, default=0):     # a new unit: what was before it
            self.after, self.unit_was = self.unit_was, kind
            self.since_ts = 0 if kind == "TS" else self.since_ts + (kind == "DATA")
        if self.burst_left and lane == self.burst_lane:      # a burst on one Lane: some Symbols one after the other
            self.burst_left -= 1
            self.burst_syms += 1
            return self.rng.randrange(1, 1024)
        if c.get("plan"):
            return self._planned(kind, lane, code, rd)
        if self.pair_in and lane == self.burst_lane and kind == "DATA":
            self.pair_in -= 1
            if not self.pair_in:                             # the second invalid code, in the next word of the receiver
                bad = [k for k in range(10) if not DEC_TX.get((code ^ 1 << k, 1)) and not DEC_TX.get((code ^ 1 << k, -1))]
                self.pairs += bool(bad)
                return 1 << self.rng.choice(bad) if bad else 0
        if self.flip_more:                                   # the same time on other Lanes
            self.flip_more -= 1
            return 1 << self.rng.randrange(10)
        if c.get("at") and pos not in c["at"] or c.get("first") and self.after != c["first"] or \
                c.get("ts") and not 1 <= self.since_ts <= c["ts"]:
            return 0
        if self.flip_wait or int(cocotb.top.dl_state.value) != 4 or len(self.dut_rx) < 5 or sum(self.flips.values()) >= 60 or \
                kind != ("SKP" if c["flips"] == "skp" else "DATA"):
            return 0
        if (c.get("first") or c.get("ts")) and c["flips"] != "place" and self.rng.random() < 0.9:
            return 0                                         # not always the first place that fits
        for want in sorted(c.get("only") or (self.flips if kind == "DATA" else ["any"]), key=lambda k: self.flips.get(k, 0)):
            for k in self.rng.sample(range(10), 10):
                byte, is_k = DEC_TX.get((code ^ 1 << k, rd)) or DEC_TX.get((code ^ 1 << k, -rd), (None, False))
                what = "bad" if byte is None else "d" if not is_k else {0xBC: "com", 0x1C: "skp"}.get(byte, "k")
                if what == "skp" and pos == 0 and self.after == "SKP" and c["flips"] == "flit":
                    continue                # looks like a SKP Ordered Set with one SKP more (1 to 5 are legal, §4.2.8.1)
                if want in (what, "any"):
                    # spread them over the positions in the flit; not where the place is given already
                    if not (c.get("at") or c.get("first") or c.get("ts")) and (want == "any" and self.rng.random() < (0.9 if kind == "SKP" else 0.5) or want == "bad" and self.rng.random() < 0.99):
                        return 0
                    self.flips[what] += 1
                    self.flip_more = c.get("multi", 1) - 1
                    if c.get("pair"):
                        self.pair_in, self.burst_lane = c["pair"], lane
                    if c.get("run"):
                        self.burst_left, self.burst_lane = self.rng.randint(1, c["run"]), lane
                    self.flip_wait = self.rng.randint(200, 3000) if c.get("ts") else (1 if c.get("first") else 5) * 4 * 256
                    self.logger.info("flip in %s, Symbol %d: %s", kind, pos, what)
                    return 1 << k
        return 0

    def _planned(self, kind: str, lane: int, code: int, rd: int) -> int:
        """Damage planned Symbol by Symbol on one Lane (plan), for two ways to lose the count of the flits at 2.5 GT/s:
          "eios"  a false EIOS while the DUT is in Recovery.Idle, and two invalid codes in neighbouring words after the
                  handshake in L0: the false EIOS must not hide that the Lane lost its lock
          "com"   two invalid codes in neighbouring words and a COM 1 to 4 words later: lock is lost and found at once"""
        dut, rng = cocotb.top, self.rng
        if kind != "DATA" or lane != self.plan_lane:
            return 0
        if self.plan:
            self.plan_t += 1
            what = self.plan.pop(self.plan_t, None)
            if not self.plan:
                self.flip_wait = 40 * 256 // self.cfg["lanes"]
            if what == "bad":
                bad = [k for k in range(10) if not DEC_TX.get((code ^ 1 << k, 1)) and not DEC_TX.get((code ^ 1 << k, -1))]
                return 1 << rng.choice(bad) if bad else 0x3FF
            return code ^ what if what is not None else 0
        self.flip_wait -= self.flip_wait > 0
        st = int(dut.ltssm_state.value)
        if self.plans >= 60 or len(self.dut_rx) >= self.cfg["flits"] - 60:       # the Link is quiet again at the end
            return 0
        if self.cfg["plan"] == "com":
            if self.flip_wait or st != 10 or int(dut.flit_phase.value) != 2 or len(self.dut_rx) < 5 or rng.random() < 0.98:
                return 0
            com = rng.randint(9, 40)
            self.plan = {1: "bad", 9: "bad"}
            self.plan[com + (com == 9)] = ENC[(0x1BC, rng.choice((-1, 1)))][0]
        else:
            if st != 13 or self.plan_done == self.dut_recoveries:
                return 0
            tx = LaneTx()                                    # COM and three IDL, as an EIOS has them
            self.plan = {k + 1: tx.encode(s) for k, s in enumerate((0x1BC, 0x17C, 0x17C, 0x17C))}
            w = 256 // self.cfg["lanes"]
            t = rng.randint(24 * w, 32 * w)                  # in L0, after the Sequence Number Handshake
            self.plan |= {t: "bad", t + 8: "bad"}
            self.plan_done = self.dut_recoveries
        self.plan_t, self.plans = 0, self.plans + 1
        return 0

    def _os_error(self, kind: str, lane: int, out: list, start: int) -> None:
        """Damage in one unit of one Lane towards the DUT; the next one after 60 flits at least."""
        dut, rng = cocotb.top, self.rng
        self.flip_wait -= self.flip_wait > 0
        if self.rec_due and not self.flip_wait:              # at 64 GT/s these are Framing Errors (§4.2.3.2): 60 flits later
            what, n = self.rec_due                           # the Recovery must have begun
            if self.dut_recoveries == n:
                self.no_rec.append(what)
            self.rec_due = None
        if self.flip_wait or not self.at_rate or int(dut.ltssm_state.value) != 10 or int(dut.flit_phase.value) != 2 or \
                self.env.vip.partner.state != "L0" or sum(self.hurt.values()) >= 90 or len(self.dut_rx) >= self.cfg["flits"] - 40:
            return
        r32 = self.cfg["gt"] == 32
        if self.cfg["os_errors"] == "burst":                 # 2 to 40 Symbols in a row, also over the end of the unit
            if self.burst_left and lane == self.burst_lane or not self.burst_left and rng.random() < 0.3 and len(out) > start:
                unit = 8 if r32 else 4                       # list entries for each Symbol (32 GT/s: without Sync Headers)
                if not self.burst_left:
                    self.burst_left, self.burst_lane = rng.randint(2, 40), lane
                    a = start + unit * rng.randrange(max(1, (len(out) - start) // unit))
                    self.hurt["burst"] = self.hurt.get("burst", 0) + 1
                else:
                    a = start
                b = min(len(out), a + unit * self.burst_left)
                for k in range(a, b):
                    out[k] = rng.randrange(2 if r32 else 4)
                self.burst_left -= max(1, (b - a) // unit) if b < len(out) else (b - a) // unit
                self.burst_left = 0 if b < len(out) else max(0, self.burst_left)
                if not self.burst_left:
                    self.flip_wait = 60 * self.cfg["lanes"]
            return
        flit_kinds = ("sync1", "sync2", "as_os") if r32 else ("as_os",)
        kinds = flit_kinds if kind == "FLIT" else (("skp_sync",) if r32 else ()) + ("skp_symbol", "skp_end", "skp_bits")
        # SKP Ordered Sets are rare: every flit would win otherwise
        if kind == "FLIT" and sum(self.hurt.get(k, 0) for k in flit_kinds) > \
                sum(v for k, v in self.hurt.items() if k.startswith("skp")):
            return
        what = min(kinds, key=lambda k: self.hurt.get(k, 0) + rng.random())
        n = len(out) - start
        if n < (66 if r32 else 64):
            return
        if r32:                                              # bits; every Block: 2 of Sync Header, then the symbols
            blk = start
            if (out[blk], out[blk + 1]) not in ((0, 1), (1, 0)):
                return                                       # this flit does not start at a Block boundary
            if what in ("skp_sync", "sync1"):
                out[blk + rng.randrange(2)] ^= 1
            elif what == "sync2":
                out[blk] ^= 1
                out[blk + 1] ^= 1
            elif what == "as_os":                            # a Data Block with the Sync Header and symbol 0 of an Ordered Set
                out[blk], out[blk + 1] = 1, 0
                v = rng.choice([0x00, 0x66, 0xAA, 0xE1, 0x1E, 0x2D])
                out[blk + 2:blk + 10] = [v >> k & 1 for k in range(8)]
            elif what == "skp_bits":
                for k in rng.sample(range(blk + 2, len(out)), 3):
                    out[k] ^= 1
            else:                                            # one of the SKP symbols, or SKP_END / SKP_END_CTL
                k = blk + 2 + 8 * (rng.randrange(3) if what == "skp_symbol" else (n - 2) // 8 - 4)
                out[k + rng.randrange(8)] ^= 1
        else:                                                # PAM4 levels, 4 for each byte
            if what == "as_os":                              # 8 bytes of an EIEOS, SKP or EIOS at a 16-byte boundary
                p = rng.choice([[0x00] * 4 + [0xFF] * 4, [0xF0, 0x0F] * 4, [0x0F, 0xF0] * 4])
                blk = start + 64 * rng.randrange(n // 64)
                out[blk:blk + 32] = list(pam4.bytes_to_levels(bytes(p)))
            else:
                a, b = {"skp_symbol": (start, start + 32), "skp_end": (len(out) - 64, len(out) - 32),
                        "skp_bits": (start, len(out))}[what]
                for k in rng.sample(range(a, b), 6 if what == "skp_bits" else 14):
                    out[k] ^= 1 + rng.randrange(3)
        self.hurt[what] = self.hurt.get(what, 0) + 1
        if not r32 and what in ("skp_symbol", "skp_end"):
            self.rec_due = (what, self.dut_recoveries)
        self.flip_wait = 60 * self.cfg["lanes"]

    async def _cuts(self, n: int) -> None:
        dut, vip, rng = cocotb.top, self.env.vip.partner, self.rng
        normal = lambda: (int(dut.ltssm_state.value) == 10 and vip.state == "L0" and self.fl.tx_phase == "NORMAL" and   # noqa: E731
                          int(dut.flit_phase.value) == 2)
        await ClockCycles(dut.pclk, 2000)
        vip.cut_flit = True
        armed = [False]

        def flip(kind, pos, lane, code, rd):
            if not armed[0] or kind != "DATA" or rng.random() < 0.5:
                return 0
            armed[0] = False
            return 1 << rng.randrange(10)
        vip.sym_error = flip
        ev0, base, self.cut_log = dict(self.ev), len(self.dut_rx), []
        first = len(self.fl.sent_tlp_areas)
        for k in range(n):
            busy, bad = bool(k & 1), bool(k & 2) and self.cfg.get("cut_bits", True)
            if busy:
                self.fl.tlp_source.extend(rng.randbytes(236) for _ in range(rng.randint(4, 12)))
            await ClockCycles(dut.pclk, rng.randint(20, 200))
            r0, nak0 = self.dut_recoveries, self.ev["nak_tx"]
            armed[0] = bad
            if bad:
                await ClockCycles(dut.pclk, rng.randint(1, 6))
            vip.retrain()
            await ClockCycles(dut.pclk, 60)
            for _ in range(400):
                await ClockCycles(dut.pclk, 10)
                if normal() and self.dut_recoveries > r0:
                    break
            ok = normal()
            await ClockCycles(dut.pclk, 1500)             # 24 us: a Nak that stays would show as further Recoveries
            self.cut_log.append((("busy" if busy else "idle") + ("+bit" if bad else ""), ok and normal(),
                                 self.dut_recoveries - r0, self.ev["nak_tx"] - nak0))
            if not (ok and normal()):                     # get the Link going again, to see the other cases
                self.fl.tlp_source.append(rng.randbytes(236))
                await ClockCycles(dut.pclk, 6000)
        self.fl.tlp_source.extend(rng.randbytes(236) for _ in range(5))
        await ClockCycles(dut.pclk, 4000)
        self.logger.info("cuts (Link, normal again, Recoveries, Naks): %s; events %s", self.cut_log, self.ev)
        assert self.dut_rx[base:] == self.fl.sent_tlp_areas[first:], "data after the cuts"
        bad_ones = [x for x in self.cut_log if not x[1] or x[2] != 1]
        assert not bad_ones, f"not one Recovery and then normal operation: {bad_ones}"
        assert all(self.ev[k] == ev0[k] for k in ("protocol_err", "rollover", "seq_tmo", "timeout")), (ev0, self.ev)
        del self.dut_rx[base:]
        vip.cut_flit, vip.sym_error = False, None

    async def _silent(self) -> None:
        dut = cocotb.top
        await ClockCycles(dut.pclk, 2000)                       # the last Acks
        n, t0 = self.dut_recoveries, get_sim_time("us")
        assert not int(dut.ev_replay.value)
        self.oneway = "to_dut"                                  # ends when the DUT leaves L0
        while self.dut_recoveries == n and get_sim_time("us") - t0 < 310:
            await ClockCycles(dut.pclk, 50)
        self.silent_us = get_sim_time("us") - t0 if self.dut_recoveries > n else None
        self.oneway = None
        self.logger.info("Recovery %s us after the last valid DLLP; events %s", self.silent_us, self.ev)
        # The lost NOP Flits left a Nak that only a new Payload Flit ends (Ack Schedule 1, §4.2.3.4.2.1.5), and the
        # Sequence Number Handshake needs Ack Flits (§4.2.3.4.2.1.1): one flit, and the Link must work again
        got = len(self.dut_rx)
        for _ in range(100 if self.silent_us is not None else 0):
            await ClockCycles(dut.pclk, 100)
            if int(dut.ltssm_state.value) == 10 and self.env.vip.partner.state == "L0":
                break
        last = self.rng.randbytes(236)
        self.fl.tlp_source.append(last)
        await ClockCycles(dut.pclk, 3000)
        assert self.dut_rx[got:] == [last], f"{len(self.dut_rx) - got} flits after the silence"
        self.dut_rx.pop()

    async def run_phase(self):
        self.raise_objection()
        dut = cocotb.top
        start_pclk(dut)
        dut.speed_req.value = 0
        dut.rst_n.value = 0
        dut.tx_tlp_valid.value = 0
        dut.rx_tlp_ready.value = 1
        dut.tx_tlp.value = 0
        dut.retrain_req.value = 0
        dut.hot_reset_req.value = 0
        for s in ("l0p_nak_dn", "l0p_req", "l0p_req_wl", "l0p_req_prio", "pm_block", "pm_dllp_ov", "pm_low", "pm_wake",
                  "eq_byp_dis", "eq_noeq_dis", "ext_synch"):
            getattr(dut, s).value = 0
        dut.l0p_en.value = 1
        await ClockCycles(dut.pclk, 5)
        dut.rst_n.value = 1
        cocotb.start_soon(self._watch())
        cocotb.start_soon(self._feed())
        n = self.cfg["flits"]
        c_l0p = self.cfg.get("l0p", 0)
        blackout_done = not self.cfg.get("blackout")
        actions_left = list(self.cfg["actions"])
        vip = self.env.vip.partner
        # the DUT as Downstream Port asks for the speed; as Upstream Port only without equalization
        want_speed = bool(self.cfg["gt"]) and (self.cfg["dut_dsp"] or not self.cfg["eq"])
        if self.cfg["eq"]:
            dut.speed_req.value = int(want_speed)
        marks = {"to DUT": [], "from DUT": []}    # clock at 3/8 and 7/8 of the flits
        for step in range(self.cfg.get("time", 8 if self.cfg["gt"] else 1) * MAX_CYCLES // 100):
            await ClockCycles(dut.pclk, 100)
            for k, got in (("to DUT", self.dut_rx), ("from DUT", self.fl.delivered)):
                if len(marks[k]) < 2 and len(got) >= n * (3 + 4 * len(marks[k])) // 8:
                    marks[k].append((step * 100, len(got)))
            if not self.at_rate:
                if want_speed and int(dut.dl_state.value) == 4 and len(self.fl.delivered) >= self.first // 2:
                    dut.speed_req.value = 1
                if int(dut.rate.value) == RATE[self.cfg["gt"]] == vip.rate and int(dut.ltssm_state.value) == 10 and \
                        vip.state == "L0":
                    dut.speed_req.value = 0
                    self.speed_recoveries = self.dut_recoveries
                    self.at_rate = True
                    self.early_tmo = self.ev["seq_tmo"]
                    self.fl.tlp_source.extend(self.vip_tx[self.first:self.limit])
                    if self.cfg.get("os_errors"):
                        vip.hs_tx.damage = self._os_error
                    if c_l0p:
                        self.l0p_task = cocotb.start_soon(self._l0p_storm(c_l0p) if self.cfg.get("storm") else
                                                          self._l0p_run(c_l0p))
                    for w in self.env.channel.wire_ab + self.env.channel.wire_ba:
                        w.set_fber(self.cfg["fber"], self.cfg["burst"])
                else:
                    continue
            if not blackout_done and int(dut.dl_state.value) == 4 and len(self.fl.delivered) > n // 4:
                self.blackout = True              # nothing valid gets through, either way
                await ClockCycles(dut.pclk, self.cfg["blackout"])
                self.blackout = False
                blackout_done = True
            # M8: Recovery while traffic flows (at 1/4, 2/4, ... of the flits)
            k = len(actions_left)
            if k and len(self.fl.delivered) > n * (len(self.cfg["actions"]) - k + 1) // (len(self.cfg["actions"]) + 1) \
                    and int(dut.ltssm_state.value) == 10 and self.fl.tx_phase == "NORMAL":
                act = actions_left.pop(0)
                self.logger.info("action %s at %d VIP-delivered flits", act, len(self.fl.delivered))
                if act == "vip_retrain":
                    self.env.vip.partner.retrain()
                elif act == "dut_retrain":
                    dut.retrain_req.value = 1
                    await RisingEdge(dut.pclk)
                    dut.retrain_req.value = 0
                else:                             # "to_dut" / "from_dut": REPLAY_NUM rollover
                    self.oneway = act
            if len(self.dut_rx) >= n and len(self.fl.delivered) >= n and self.l0p_done:
                break
        else:
            raise AssertionError(f"not all flits in time: DUT received {len(self.dut_rx)}, VIP {len(self.fl.delivered)} of {n}; "
                                 f"L0p done {self.l0p_done}, flips {self.flips}, {self.dut_recoveries} Recoveries, {self.ev}")
        if self.cfg.get("silent"):
            await self._silent()
        if self.cfg.get("cuts"):
            await self._cuts(self.cfg["cuts"])
        self.clk_per_flit = {k: (b[0] - a[0]) / max(1, b[1] - a[1]) for k, (a, b) in marks.items()
                             if len(marks[k]) == 2}
        self.logger.info("PCLKs per Payload Flit: %s", self.clk_per_flit)
        for w in self.env.channel.wire_ab + self.env.channel.wire_ba:
            w.set_fber(0.0)
        await ClockCycles(dut.pclk, 1500 if self.cfg["fber"] else 200)
        self.logger.info("DUT DL %d phase %d, VIP %s; DUT events %s; VIP stats %s", int(dut.dl_state.value),
                         int(dut.flit_phase.value), self.fl.dl, self.ev, self.fl.stats)
        self.drop_objection()

    def check_phase(self):
        c = self.cfg
        dut = cocotb.top
        fl = self.fl
        mon = self.env.phy_agent.monitor.mon
        assert not mon.errors, mon.errors[:5]
        assert int(dut.ltssm_state.value) == 10 and fl.dl == DL_ACTIVE
        assert int(dut.dl_state.value) == 4 and int(dut.dl_up.value) == 1, "DUT not DL_Active"
        assert int(dut.flit_phase.value) == 2 and fl.tx_phase == "NORMAL"
        # Feature Exchange: each side recorded the other's Local Data Link Feature Supported
        assert int(dut.remote_feature_valid.value) and int(dut.remote_feature.value) == fl.cfg.feature_support
        assert fl.remote_feature == DUT_FEATURES
        # FC init: values recorded = values advertised (dedicated Zero, shared as configured)
        rfc = int(dut.remote_fc.value)
        for i in range(6):
            kind, shared = FC_TYPES[i % 3], i >= 3
            v = fields.unpack("dllp_fc", (rfc >> (32 * i)) & 0xFFFFFFFF)
            exp = fl.cfg.init_fc(kind, shared)
            assert (v["hdr_scale"], v["hdr_fc"], v["data_scale"], v["data_fc"]) == \
                (exp.hdr_scale, exp.hdr_fc, exp.data_scale, exp.data_fc), f"DUT recorded {kind} shared={shared}: {v}"
            assert v["shared"] == int(shared) and v["fc_kind"] in (4 + i % 3, 0xC + i % 3)
            got = fl.remote_fc[(kind, shared)]
            hdr, data = DUT_SHARED_FC[kind] if shared else (0, 0)   # scale 01b on all of them
            want = (1, hdr, 1, data)
            assert (got.hdr_scale, got.hdr_fc, got.data_scale, got.data_fc) == want, f"VIP recorded {kind} {got}"
        # every Payload Flit exactly once, in order, both ways
        n = c["flits"]
        assert self.dut_rx == fl.sent_tlp_areas[:len(self.dut_rx)] and len(self.dut_rx) == n, \
            f"DUT received {len(self.dut_rx)} of {n} (or out of order)"
        assert fl.delivered == self.dut_tx, f"VIP received {len(fl.delivered)} of {n} (or out of order)"
        assert not fl.errors, fl.errors
        assert not self.l0p.errors and self.l0p_done, self.l0p.errors[:5]
        if c.get("l0p"):
            assert len({b for _, _, b in self.l0p_log}) >= 2 and self.l0p.stats["up"] and self.l0p.stats["down"], self.l0p_log
        if c.get("flips") == "flit":
            self.logger.info("flips %s: %s", self.flips, self.ev)
            assert min(self.flips[k] for k in c.get("only") or ("com", "skp", "k", "bad")) >= 3, self.flips
            assert self.ev["rx_invalid"] <= sum(self.flips.values()) and self.ev["flit_cut"] == 0 and \
                self.dut_recoveries == 0, f"one flipped bit costs more than its flit: {self.flips} {self.ev}"
            return
        if c.get("os_errors") == "burst":
            self.logger.info("damage %s: %s, %d Recoveries", self.hurt, self.ev, self.dut_recoveries)
            assert self.hurt["burst"] >= 20 and self.ev["rx_invalid"] + self.dut_recoveries >= 10, (self.hurt, self.ev)
            return
        if c.get("os_errors"):
            self.logger.info("damage %s: %s, %d Recoveries", self.hurt, self.ev, self.dut_recoveries)
            assert len(self.hurt) == {32: 7, 64: 4}[c["gt"]] and min(self.hurt.values()) >= 3, self.hurt
            assert not self.no_rec, f"Framing Errors without a Recovery (§4.2.3.2): {Counter(self.no_rec)} of {self.hurt}"
            return
        if c.get("plan"):
            self.logger.info("%d times %s: %s, %d Recoveries", self.plans, c["plan"], self.ev, self.dut_recoveries)
            assert self.plans >= (8 if c["plan"] == "eios" else 20), self.plans
            return
        if c.get("flips"):                       # Recovery is allowed; the data was compared above
            self.logger.info("flips %s (%d more Symbols in bursts): %s, %d Recoveries", self.flips, self.burst_syms, self.ev,
                             self.dut_recoveries)
            assert sum(self.flips.values()) >= c.get("least", 10), self.flips
            return
        if c.get("cuts"):
            return
        if c.get("silent"):
            if c["silent"] == "infinite":         # all three classes infinite: the timeout must be disabled
                assert self.silent_us is None and self.dut_recoveries == self.speed_recoveries, self.silent_us
                return
            assert self.silent_us is not None, "no Recovery 300 us after the last DLLP: no Flow Control Update timeout"
            assert 199 <= self.silent_us <= 301, self.silent_us
            assert self.env.vip.partner.stats["recoveries"] == self.dut_recoveries == 1 + self.speed_recoveries and \
                self.ev["rollover"] == 0, (self.ev, self.dut_recoveries)
            return
        # Recovery: each one cuts at most one flit on each side (TS1 arrive in the middle of a flit)
        acts = c["actions"]
        vip = self.env.vip.partner
        noisy = c["errors"] in ("crc", "both") or c["fber"]
        assert self.at_rate and int(dut.rate.value) == RATE[c["gt"]] == vip.rate, (int(dut.rate.value), vip.rate)
        if c["gt"]:
            assert vip.stats["eq_runs"] == (0 if not c["eq"] else {32: 1, 64: 2}[c["gt"]]), vip.stats
        # Random CRC errors can also hit three replays in a row: a REPLAY_NUM rollover, and the Port must enter
        # Recovery (§4.2.3.4.2.1.7). Never without that, and never without random errors.
        more = [self.ev["rollover"] - acts.count("from_dut"), fl.stats["rollovers"] - acts.count("to_dut")]
        assert not self.early_rollover, f"DUT rollover after {self.early_rollover} replays without progress"
        if c.get("storm"):                       # those with bit errors, checked one by one in _l0p_storm
            more = [a - b for a, b in zip(more, self.storm_roll)]
        assert min(more) >= 0 and (more == [0, 0] or noisy), (self.ev, fl.stats)
        n_rec = self.dut_recoveries
        assert self.speed_recoveries == (0 if not c["gt"] else 2 if c["eq"] and c["gt"] == 64 else 1)
        n_after = n_rec - self.speed_recoveries - self.l0p_rec
        # errors on the wires may also start Recovery by themselves (Framing Errors)
        assert len(acts) + max(more) <= n_after <= len(acts) + sum(more) + (3 if c["fber"] else 0), (n_rec, more, acts)
        assert vip.stats["recoveries"] == n_rec, (n_rec, vip.stats)
        assert self.ev["flit_cut"] <= n_rec and vip.stats["flit_cut"] <= n_rec, (self.ev, vip.stats)
        assert fl.stats["idle_handshakes"] == 1 + n_rec, fl.stats
        assert self.ev["protocol_err"] == 0 and self.ev["seq_tmo"] == self.early_tmo, self.ev
        # Between equalization at 32 and at 64 GT/s the VIP leaves L0 at once, but its Data Stream runs on until the
        # next Ordered Set slot, at x16 up to 748 flits (Table 4-21): the DUT may reach the limit of 256 flits first
        assert self.early_tmo <= int(c["eq"] and c["gt"] == 64 and c["lanes"] == 16), self.early_tmo
        # the error paths were really used
        e = c["errors"]
        # no injected errors and no Recovery: nothing may be replayed (a Recovery cuts a flit in flight,
        # which the receiver Naks, so replays are expected there)
        if e == "none" and not c.get("blackout") and not acts and not c["gt"]:
            assert self.ev["replay"] == 0 and fl.stats["replays"] == 0 and self.ev["rx_invalid"] == 0
        if e == "fec":
            assert self.ev["rx_invalid"] == 0 and fl.stats["rx_invalid"] == 0 and self.ev["replay"] == 0
        if e in ("crc", "both"):
            assert self.ev["rx_invalid"] > 0 and self.ev["nak_tx"] > 0 and fl.stats["replays"] > 0
        if e == "both":
            assert fl.stats["rx_invalid"] > 0 and fl.stats["tx_naks"] > 0 and self.ev["replay"] > 0
            # Selective Naks and Selective Replays in both directions
            assert self.ev["sel_nak"] > 0 and self.ev["sel_replay"] > 0, self.ev
            assert fl.stats["sel_done"] > 0 and fl.stats["sel_replays"] > 0, fl.stats
        if c["fber"]:
            ch = self.env.channel
            n_err = sum(w.bursts for w in ch.wire_ab + ch.wire_ba)
            self.logger.info("%d error bursts, %d bit errors on the wires", n_err, ch.bit_errors)
            assert n_err > n // 20, "hardly any errors on the wires"
            # most are corrected by the FEC; some flits must be lost, in both directions
            assert self.ev["rx_invalid"] > 0 and fl.stats["rx_invalid"] > 0 and self.ev["replay"] > 0, (self.ev, fl.stats)
        if c.get("slot"):
            assert len(self.clk_per_flit) == 2 and max(self.clk_per_flit.values()) <= 1.1 * c["slot"], self.clk_per_flit
        if c.get("blackout"):
            assert self.ev["timeout"] > 0, "DUT replay timeout did not fire"


def _one_byte(f: bytes, rng: random.Random) -> bytes:
    """One bad byte in flit bytes 0..249 (data or CRC): the FEC corrects it."""
    b = bytearray(f)
    k = rng.randrange(250)
    b[k] ^= rng.randrange(1, 256)
    return bytes(b)


# ---------------------------------------------------------------------------- pytest
def _case(lanes, dut_dsp=False, reversal=True, errors="none", flits=150, actions=(), gt=0, eq=False, fber=0.0,
          burst=0.0, **kw):
    return dict(lanes=lanes, dut_dsp=dut_dsp, reversal=reversal, errors=errors, flits=flits, actions=list(actions),
                gt=gt, eq=eq, fber=fber, burst=burst, **kw)


CASES = {
    "x1_clean": _case(1, errors="none", flits=60),
    "x4_clean": _case(4, errors="none"),
    "x16_clean": _case(16, errors="none", flits=300),
    "x4_fec": _case(4, errors="fec"),
    "x4_crc_to_dut": _case(4, errors="crc", rate=0.1),
    "x16_crc_both": _case(16, errors="both", rate=0.08, flits=300),
    "x4_dsp_both": _case(4, dut_dsp=True, errors="both", rate=0.08),
    "x4_timeout": _case(4, errors="none", blackout=2500, timeout=128),
    "x4_flip_flit": _case(4, flips="flit", flits=1200),
    "x1_flip_flit": _case(1, flips="flit", flits=600),
    "x4_flip_com": _case(4, flips="flit", only=["com"], flits=2500),
    "x4_flip_skpsym": _case(4, flips="flit", only=["skp"], flits=2500),
    "x4_flip_k": _case(4, flips="flit", only=["k"], flits=600),
    # the ends of a flit, the first flit after a SKP Ordered Set and after TS (L0), several Lanes at the same time
    "x4_flip_ends": _case(4, flips="flit", at=[0, 1, 62, 63], only=["k", "bad", "d"], flits=1200),
    "x4_flip_after_skp": _case(4, flips="flit", first="SKP", at=[0, 1, 2, 3, 7, 8], only=["k", "bad"], flits=1200),
    "x4_flip_skp_longer": _case(4, flips="place", first="SKP", at=[0], only=["skp"], flits=3000, least=3),
    "x4_flip_multi": _case(4, flips="multi", multi=3, only=["any"], flits=1500),
    "x4_flip_burst": _case(4, flips="burst", run=20, only=["any"], flits=2000, time=3),
    # the IDLE Flits, the handshake and the first Payload Flits after TS: 12 flits after each entry to L0
    "x4_flip_after_ts": _case(4, flips="after_ts", ts=12, only=["k", "com", "bad"], flits=1500, actions=["vip_retrain", "dut_retrain"] * 5),
    "x8_flip_flit": _case(8, flips="flit", flits=2000),
    "x16_flip_flit": _case(16, flips="flit", flits=3500),
    # two invalid codes in neighbouring words or a burst: the Lane drops Symbol lock until the next SKP Ordered Set, and the
    # flits until then never come. Receiver with Selective Naks and without
    "x1_flip_pair": _case(1, flips="burst", pair=8, only=["bad"], flits=1300, time=4),
    "x1_flip_pair_std": _case(1, flips="burst", pair=8, only=["bad"], flits=1300, time=4, dut_sel=0),
    "x1_flip_burst": _case(1, flips="burst", run=16, only=["any"], flits=1300, time=4),
    "x1_flip_pair_com": _case(1, flips="burst", plan="com", flits=1300, time=4),
    "x1_false_eios": _case(1, flips="burst", plan="eios", flits=900, time=4, actions=["vip_retrain", "dut_retrain"] * 5),
    "x2_flip_flit": _case(2, flips="flit", flits=900),
    "x4_dsp_flip_flit": _case(4, dut_dsp=True, flips="flit", flits=1200),
    "x4_flip_skp": _case(4, flips="skp", flits=1200),
    "x4_32g_os_errors": _case(4, gt=32, flits=4000, os_errors=1),
    "x4_64g_os_errors": _case(4, gt=64, flits=6000, os_errors=1),
    "x1_32g_hs_burst": _case(1, gt=32, flits=2500, os_errors="burst"),
    "x4_32g_hs_burst": _case(4, gt=32, flits=4000, os_errors="burst"),
    "x1_64g_hs_burst": _case(1, gt=64, flits=2500, os_errors="burst"),
    "x4_64g_hs_burst": _case(4, gt=64, flits=4000, os_errors="burst"),
    "x1_64g_os_errors": _case(1, gt=64, flits=2000, os_errors=1),
    "x1_cut": _case(1, flits=60, cuts=24),
    "x4_cut": _case(4, flits=60, cuts=24),
    # x16 without bit errors: a flit is shorter than a TS1 there, and the bit error can be in the flit before the one that is
    # cut. Two invalid NOP Flits in a row are the known limit of link_arch.md. One cut flit alone is one invalid flit
    "x16_cut": _case(16, flits=100, cuts=24, cut_bits=False),
    "x4_fc_timeout": _case(4, silent=1),
    "x1_64g_fc_timeout": _case(1, gt=64, flits=60, silent=1),
    "x1_32g_fc_timeout": _case(1, gt=32, flits=60, silent=1),
    "x4_fc_infinite": _case(4, silent="infinite"),
    # M8: Recovery while Payload Flits flow
    "x4_rcv_vip": _case(4, actions=["vip_retrain"]),
    "x4_rcv_dut": _case(4, actions=["dut_retrain"]),
    "x4_dsp_rcv_dut": _case(4, dut_dsp=True, actions=["dut_retrain"]),
    "x16_rcv_errors": _case(16, errors="both", rate=0.08, flits=300, actions=["vip_retrain", "dut_retrain"]),
    "x4_rollover_dut": _case(4, actions=["from_dut"]),
    "x4_rollover_vip": _case(4, actions=["to_dut"]),
    # M8: traffic at 32 and 64 GT/s
    "x4_64g": _case(4, gt=64, flits=400),
    "x4_dsp_64g": _case(4, dut_dsp=True, gt=64, flits=400),
    "x16_64g": _case(16, gt=64, flits=1200),
    "x16_64g_line_rate": _case(16, gt=64, flits=4000, depth=256, slot=2),
    "x4_32g_both": _case(4, gt=32, flits=400, errors="both", rate=0.05),
    "x4_64g_both": _case(4, gt=64, flits=400, errors="both", rate=0.05),
    "x16_64g_both": _case(16, gt=64, flits=1200, errors="both", rate=0.02),
    "x4_64g_rcv": _case(4, gt=64, flits=1000, errors="both", rate=0.03, actions=["vip_retrain", "dut_retrain"]),
    "x4_eq_64g": _case(4, gt=64, eq=True, flits=400, errors="both", rate=0.03),
    "x4_dsp_eq_64g": _case(4, dut_dsp=True, gt=64, eq=True, flits=400, errors="both", rate=0.03),
    "x1_eq_32g": _case(1, gt=32, eq=True, flits=200, errors="both", rate=0.05),
    # M10: L0p, width changes under traffic
    "x4_64g_l0p": _case(4, gt=64, flits=5000, l0p=14, l0p_faults=1),
    "x4_32g_l0p": _case(4, gt=32, flits=3000, l0p=12, l0p_faults=1),
    "x4_dsp_64g_l0p": _case(4, dut_dsp=True, gt=64, flits=5000, l0p=14),
    "x4_64g_l0p_storm": _case(4, gt=64, flits=9000, l0p=40, storm=1),
    "x4_32g_l0p_storm": _case(4, gt=32, flits=5000, l0p=40, storm=1),
    "x4_dsp_64g_l0p_storm": _case(4, dut_dsp=True, gt=64, flits=9000, l0p=40, storm=1),
    "x16_64g_l0p": _case(16, gt=64, flits=8000, l0p=10),
    "x4_64g_fber": _case(4, gt=64, flits=1500, fber=1e-4, burst=0.4),
    "x16_eq_64g_fber": _case(16, gt=64, eq=True, flits=2000, fber=1e-4, burst=0.4),
}


@pytest.mark.parametrize("name", list(CASES))
def test_link_dll(name):
    c = dict(CASES[name], seed=int(os.environ.get("SEED", "5")) * 1000 + len(name))
    rto = c.get("timeout", 1500)
    params = {"NUM_LANES": c["lanes"], "IS_DSP": int(c["dut_dsp"]), "FAST_SIM": 1, "REPLAY_TIMEOUT": rto,
              "EQ_CTRL": 1 if c["eq"] else 2}
    if "dut_sel" in c:
        params["SEL_NAK"] = c["dut_sel"]
    if "depth" in c:                         # retry buffers for the round trip
        params |= {"RETRY_DEPTH": c["depth"], "RX_RETRY_DEPTH": 64}
    build = "p6_link_x{}_{}_rto{}{}".format(c["lanes"], "dsp" if c["dut_dsp"] else "usp", rto, "_eq" if c["eq"] else "") + ("_deep" if "depth" in c else "") + (f"_sel{c['dut_sel']}" if "dut_sel" in c else "")
    run_cocotb(filelist="rtl/ctrl/top/p6_link.f", toplevel="p6_link", test_module="dv.test.link.test_link_dll",
               parameters=params, build_name=build, testcase="LinkDll", extra_env={"LINK_TEST_CFG": json.dumps(c)},
               expect_tests=1, defines={"P6_CHECKS": 1}, build_args=["--assert"])
