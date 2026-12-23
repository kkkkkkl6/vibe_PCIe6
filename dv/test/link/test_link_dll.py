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
  * line rate (slot): with retry buffers longer than the round trip, a Payload Flit in nearly every flit slot
After Recovery both ends pass the IDLE Flit and Sequence Number Handshake phases again
(§4.2.3.4.2.1.1) and every Payload Flit still arrives exactly once and in order.
"""

from __future__ import annotations

import json
import os
import random

import cocotb
import pytest
import pyuvm
from cocotb.utils import get_sim_time
from cocotb.triggers import ClockCycles, RisingEdge
from pyuvm import ConfigDB, uvm_env, uvm_test

from dv.common.runner import run_cocotb
from dv.vip.link.channel import ChannelConfig, LinkChannel
from dv.vip.link.config import LinkConfig, Role
from dv.vip.link.l0p import L0p
from dv.vip.link.flitlink import DL_ACTIVE, FC_TYPES, FlitLink, FlitLinkConfig
from dv.vip.link.rates import R2G5, R32G, R64G
from dv.vip.pipe.agents import LinkPartnerComp, PipePhyAgent
from dv.vip.pipe.pclk import start_pclk
from dv.vip.pipe.pipe_if import PipeIf
from refmodel import fields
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
            sel_nak=0.6, seed=c["seed"], shared_fc={k: (self.rng.randint(1, 127), self.rng.randint(1, 2047)) for k in FC_TYPES},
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

        self.fl.tx_corrupt = to_dut
        self.fl.rx_corrupt = from_dut

    async def _feed(self):
        dut = cocotb.top
        i = 0
        dut.tx_tlp_valid.value = 0
        while i < len(self.dut_tx):
            if i >= self.first and not self.at_rate:
                await RisingEdge(dut.pclk)
                continue
            dut.tx_tlp.value = int.from_bytes(self.dut_tx[i], "little")
            dut.tx_tlp_valid.value = 1
            await RisingEdge(dut.pclk)
            if int(dut.tx_tlp_ready.value):
                i += 1
            if i >= self.first and not self.at_rate:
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
        for step in range((8 if self.cfg["gt"] else 1) * MAX_CYCLES // 100):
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
                    self.fl.tlp_source.extend(self.vip_tx[self.first:])
                    if c_l0p:
                        cocotb.start_soon(self._l0p_run(c_l0p))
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
    if "depth" in c:                         # retry buffers for the round trip
        params |= {"RETRY_DEPTH": c["depth"], "RX_RETRY_DEPTH": 64}
    build = "p6_link_x{}_{}_rto{}{}".format(c["lanes"], "dsp" if c["dut_dsp"] else "usp", rto, "_eq" if c["eq"] else "") + ("_deep" if "depth" in c else "")
    run_cocotb(filelist="rtl/ctrl/top/p6_link.f", toplevel="p6_link", test_module="dv.test.link.test_link_dll",
               parameters=params, build_name=build, testcase="LinkDll", extra_env={"LINK_TEST_CFG": json.dumps(c)},
               expect_tests=1, defines={"P6_CHECKS": 1}, build_args=["--assert"])
