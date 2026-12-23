"""M7 first light: the Endpoint core (p6_core) against the VIP Root Complex over PIPE.

    VIP Root Complex + TL + FlitLink + link partner ── link channel ── PIPE PHY agent ──PIPE── p6_core ── app agent

Cases:
  enum_rw    enumeration (IDs, capability walk, BAR sizing and assignment, MSE/BME), then random reads
             and writes to both BARs, checked against the Root Complex's shadow memory
  errors     UR completions (read outside the BARs, Cfg to Function 1, MSE Clear), a malformed TLP
             (MWr longer than Max_Payload_Size) dropped and flagged, and traffic still fine after
  backpressure  the application is slow and often refuses Non-Posted requests; small VIP credits
  recovery   (M8) Recovery entered by the VIP and by the DUT while random reads and writes run: no TLP
             lost or repeated, no credit error, all requests complete (§4.2.7.4, §4.2.3.4.2.1.1)
  err_matrix (M9) every error the VIP can make on the link, with five settings of enables, masks and severity:
             AER registers, logged header and message (err_matrix.py)
  interrupts (M9) INTx, MSI and MSI-X with the Root Complex as system software (intr_case.py)
  err_fatal  (M9) at 64 GT/s: Receiver Error (Framing Error in L0) and Receiver Overflow; the AER registers keep
             their values through a Hot Reset (err_matrix.py)
  pm         (M10) L1 by ASPM and by D3Hot, PME, PME_Turn_Off and L2 (pm_case.py)
  hot_reset  (M8) the Root Port directs a Hot Reset after traffic: the Endpoint passes Hot Reset, its
             configuration registers return to their defaults (DL_Down of an Upstream Port, §2.9.1),
             the Link trains again, the Root Complex enumerates again and traffic is checked again
"""

from __future__ import annotations

import json
import os
import random

import cocotb
import pytest
import pyuvm
from cocotb.triggers import ClockCycles, RisingEdge, with_timeout
from pyuvm import ConfigDB, uvm_env, uvm_test

from dv.common.runner import run_cocotb
from dv.test.core.app_agent import AppMemory
from dv.test.core.caps_case import EXT_CAPS, CapsCase
from dv.test.core.pm_case import PmCase
from dv.test.core.err_matrix import ErrMatrix, FatalCase
from dv.test.core.intr_case import IntrCase
from dv.vip.link.channel import ChannelConfig, LinkChannel
from dv.vip.link.config import LinkConfig, Role
from dv.vip.link.flitlink import DL_ACTIVE, FlitLink, FlitLinkConfig
from dv.vip.pipe.agents import LinkPartnerComp, PipePhyAgent
from dv.vip.pipe.pclk import start_pclk
from dv.vip.pipe.pipe_if import PipeIf
from dv.vip.tl.completer import Memory
from dv.vip.tl.rc import Request, RcConfig, RootComplex
from dv.vip.tl.tl import TlConfig, TransactionLayer
from refmodel import tlp as tlpmod
from refmodel.fields_gen import LinkSpeeds

VENDOR_ID, DEVICE_ID = 0x1234, 0x0006
BAR_BITS = {0: 20, 2: 12}


class CoreEnv(uvm_env):
    def build_phase(self):
        c = ConfigDB().get(self, "", "test_cfg")
        rng = random.Random(c["seed"])
        self.channel = LinkChannel(ChannelConfig.random(c["lanes"], c["lanes"], rng, reversal=True,
                                                        polarity=True, max_skew_ui=12 if c.get("gt") else 50))
        self.pif = PipeIf(cocotb.top, c["lanes"])
        ConfigDB().set(self, "*", "pipe_if", self.pif)
        ConfigDB().set(self, "*", "channel", self.channel)
        ConfigDB().set(self, "vip", "link_cfg", LinkConfig(
            Role.DOWNSTREAM, c["lanes"], name="vip", enh_link=1 if c.get("gt") else 2, eq_seed=rng.getrandbits(32),
            link_speeds=LinkSpeeds.UPTO_32G if c.get("gt") == 32 else LinkSpeeds.UPTO_64G))
        self.phy_agent = PipePhyAgent("phy_agent", self)
        self.vip = LinkPartnerComp("vip", self)


@pyuvm.test()
class CoreTest(uvm_test):
    def build_phase(self):
        self.cfg = json.loads(os.environ["CORE_TEST_CFG"])
        self.dut = cocotb.top
        ConfigDB().set(None, "*", "test_cfg", self.cfg)
        self.env = CoreEnv("env", self)
        self.rng = random.Random(self.cfg["seed"] + 1)

    def connect_phase(self):
        c = self.cfg
        frng = random.Random(c["seed"] + 6)            # Root Port: infinite Cpl; the others at least one TLP of each size
        adv = c.get("rc_adv") or {"P": [frng.randint(16, 127), frng.randint(64, 2047)],
                                  "NP": [frng.randint(16, 127), frng.randint(4, 2047)], "CPL": [0, 0]}
        adv = {k: tuple(v) for k, v in adv.items()}
        self.fl = FlitLink(FlitLinkConfig(shared_fc=adv, sel_nak=0.6, seed=self.cfg["seed"]), name="vip")
        self.env.vip.partner.flit_link = self.fl
        self.tl = TransactionLayer(self.fl, TlConfig(adv=adv, idle_prob=c.get("idle_prob", 0.2),
                                                     seed=c["seed"]), "rc")
        arng = random.Random(c["seed"] + 5)            # IDs, Segment and addresses that software gives out
        self.rc = RootComplex(self.tl, RcConfig(
            timeout=200_000, rid=arng.getrandbits(8) << 3, ep_bus=arng.randint(1, 255), segment=arng.getrandbits(8),
            mem64_base=arng.getrandbits(22) << 41 | arng.getrandbits(20) << 20, mem32_base=arng.randint(1, 0xDF) << 24 | arng.getrandbits(4) << 20))
        self.rc.ep_init = lambda i: Memory()
        self.rc.need_drs = self.rc.flit_ep = True
        self.app = AppMemory(cocotb.top, random.Random(c["seed"] + 2), BAR_BITS,
                             ready_prob=c.get("ready_prob", 1.0), np_ok_prob=c.get("np_ok_prob", 1.0))
        self.ev = dict(malformed=0, ur=0, msg=0, rx_overflow=0, prefix=0, fc_err=0, protocol_err=0, rollover=0,
                       replay=0, rx_invalid=0, seq_tmo=0)
        self.dut_recoveries = 0
        self.hot_reset_seen = False
        self.logger.info("test config (seed included; rerun with SEED=n): %s", c)
        if c.get("crc"):
            # flits with 4 bad bytes in both directions: CRC fails, Nak, replay (§4.2.3.4.2) under the TLPs
            erng = random.Random(c["seed"] + 3)

            def corrupt(f: bytes) -> bytes | None:
                if erng.random() >= c["crc"]:
                    return None
                b = bytearray(f)
                for k in erng.sample(range(242), 4):
                    b[k] ^= erng.randrange(1, 256)
                return bytes(b)
            self.fl.tx_corrupt = lambda f, info: corrupt(f)
            self.fl.rx_corrupt = corrupt

    async def _ticker(self):
        dut = cocotb.top
        while True:
            await ClockCycles(dut.pclk, 4)
            self.rc.tick()

    async def _watch(self):
        dut = cocotb.top
        prev = 0
        while True:
            await RisingEdge(dut.pclk)
            st = int(dut.ltssm_state.value)
            if prev == 10 and st == 11:          # L0 -> Recovery.RcvrLock
                self.dut_recoveries += 1
            prev = st
            if int(dut.hot_reset.value) and not self.hot_reset_seen:
                self.hot_reset_seen = True
                await ClockCycles(dut.pclk, 10)  # LinkUp register + reset synchronizer; Hot Reset lasts >= 2 ms
                # §2.9.1: DL_Down of an Upstream Port resets the PCI Express registers
                self.cfg_in_reset = (int(dut.cfg_mse.value), int(dut.cfg_bme.value), int(dut.cfg_own_id.value),
                                     int(dut.link_up.value), int(dut.dl_up.value))
            for k in self.ev:
                self.ev[k] += int(getattr(dut, "ev_" + k).value)

    async def _run_seq(self, gen, limit: int) -> None:
        dut = cocotb.top
        self.rc.start(gen)
        for _ in range(limit // 100):
            await ClockCycles(dut.pclk, 100)
            if not self.rc.busy:
                return
        dut = cocotb.top
        raise AssertionError(f"sequence did not finish in time: outstanding {list(self.rc.outstanding)} "
                             f"tl {self.tl.stats} q {[len(q) for q in self.tl.q.values()]} app {self.app.stats} "
                             f"ev {self.ev} dut tx count {int(dut.tx_tlp_count.value)}")

    async def _retrains(self):
        """Recovery while the random reads / writes run: VIP, DUT, VIP."""
        dut = cocotb.top
        vip = self.env.vip.partner
        self.rcv_busy = []
        for k, who in enumerate(("vip", "dut", "vip")):
            await ClockCycles(dut.pclk, 1_500)
            while not (int(dut.ltssm_state.value) == 10 and vip.in_l0 and self.fl.tx_phase == "NORMAL"):
                await ClockCycles(dut.pclk, 10)
            self.logger.info("Recovery %d started by the %s", k + 1, who)
            self.rcv_busy.append(self.rc.busy)       # requests still running
            if who == "vip":
                vip.retrain()
            else:
                dut.retrain_req.value = 1
                await RisingEdge(dut.pclk)
                dut.retrain_req.value = 0

    async def _wait_dl_active(self):
        dut = cocotb.top
        for _ in range(12_000 if self.cfg.get("gt") else 2000):
            await ClockCycles(dut.pclk, 100)
            if self.fl.dl == DL_ACTIVE and int(dut.dl_state.value) == 4:
                return
        raise AssertionError("no DL_Active")

    async def run_phase(self):
        self.raise_objection()
        dut = cocotb.top
        c = self.cfg
        start_pclk(dut)
        dut.speed_req.value = 0
        dut.retrain_req.value = 0
        dut.app_irq.value = 0
        dut.app_pme.value = 0
        for s in ("app_l0p_req", "app_l0p_wl", "app_l0p_prio", "app_l0p_nak"):
            getattr(dut, s).value = 0
        dut.rst_n.value = 0
        await ClockCycles(dut.pclk, 5)
        dut.rst_n.value = 1
        cocotb.start_soon(self._watch())
        cocotb.start_soon(self._ticker())
        cocotb.start_soon(self.app.rx())
        cocotb.start_soon(self.app.tx())
        for _ in range(12_000 if self.cfg.get("gt") else 2000):
            await ClockCycles(dut.pclk, 100)
            if self.fl.dl == DL_ACTIVE and int(dut.dl_state.value) == 4:
                break
        assert self.fl.dl == DL_ACTIVE and int(dut.dl_state.value) == 4, "no DL_Active"
        wires = self.env.channel.wire_ab + self.env.channel.wire_ba
        for w in wires:                          # errors on the wires, as a receiver with a DFE makes them
            w.set_fber(c.get("fber", 0.0), c.get("burst", 0.0))
        await self._run_seq(self.rc.enumerate_ep(), 400_000)
        self.res = {}
        if c["case"] in ("enum_rw", "backpressure"):
            self.caps = CapsCase(self)
            await self.caps.after_enum()
        if c["case"] == "errors":
            await self._run_seq(self._errors(), 400_000)
        if c["case"] == "err_fatal":
            await FatalCase(self).run()
            self.fatal_ev = dict(self.ev)
            self.ev.update(dict.fromkeys(self.ev, 0))
        if c["case"] == "pm":
            self.pm = PmCase(self)
            await self.pm.run(c["bursts"])
            self.ev.update(ur=0, msg=0)
        if c["case"] == "interrupts":
            self.intr = IntrCase(self)
            await self.intr.run()
            self.intr_ev = dict(self.ev)
            self.ev.update(ur=0)
        if c["case"] == "err_matrix":
            self.matrix = ErrMatrix(self)
            await self.matrix.run(c["part"])
            self.logger.info("error matrix: %s", self.matrix.results)
            self.matrix_ev = dict(self.ev)
            self.ev.update(dict.fromkeys(self.ev, 0))
        rcv_task = cocotb.start_soon(self._retrains()) if c["case"] == "recovery" else None
        dma = cocotb.start_soon(self.app.dma(c["n"] // 2))             # the application reads and writes host memory
        await self._run_seq(self.rc.random_rw(c["n"], self.rng, max_reads=c.get("max_reads", 16),
                                              results=self.res), c.get("cycles", 3_000_000))
        await with_timeout(dma, 5, "ms")
        if rcv_task is not None:
            await rcv_task
        if hasattr(self, "caps"):
            await self.caps.after_traffic()
        if c["case"] == "hot_reset":
            await self._hot_reset()
            self.res = {}
            await self._run_seq(self.rc.random_rw(c["n"], self.rng, max_reads=c.get("max_reads", 16),
                                                  results=self.res), c.get("cycles", 3_000_000))
        for w in wires:
            w.set_fber(0.0)
        await ClockCycles(dut.pclk, 500)
        self.logger.info("enum %s", {k: v for k, v in self.rc.enum.items() if k != "bars"})
        self.logger.info("bars %s", self.rc.enum.get("bars"))
        self.logger.info("results %s rc %s tl %s app %s ev %s", self.res, self.rc.stats, self.tl.stats,
                         self.app.stats, self.ev)
        self.drop_objection()

    async def _hot_reset(self):
        """Hot Reset directed by the Root Port, training, DL_Active and a new enumeration."""
        dut = cocotb.top
        # the Root Port (VIP) is directed to Hot Reset and lets go once it is there (§4.2.7.11)
        vip = self.env.vip.partner
        self.enum1 = dict(self.rc.enum)
        vip.set_hot_reset(True)
        for _ in range(20_000):
            await ClockCycles(dut.pclk, 10)
            if vip.state == "Hot Reset":
                break
        vip.set_hot_reset(False)
        for _ in range(20_000):
            await ClockCycles(dut.pclk, 10)
            if self.hot_reset_seen and int(dut.hot_reset.value) == 0:
                break
        await self._wait_dl_active()
        assert not self.rc.outstanding, self.rc.outstanding
        # the application behind the BARs resets with the link: its memory starts empty again, as the
        # Root Complex expects after a new enumeration
        self.app.mem = {b: Memory() for b in BAR_BITS}
        await self._run_seq(self.rc.enumerate_ep(), 400_000)

    async def _pending_bit(self) -> int:
        """Transactions Pending (§7.5.3.5), read over the link."""
        got = []

        def seq():
            got.append((yield self.rc.cfg_rd(0x58)).dw >> 21 & 1)
        await self._run_seq(seq(), 100_000)
        return got[0]

    def _errors(self):
        rc = self.rc
        bar2 = rc.enum["bars"][1]
        last = rc.enum["bars"][2]                                            # BAR4 follows BAR2
        self.err = {}
        r = yield Request("mrd", last["base"] + last["size"], 1)            # just past the last BAR
        self.err["mrd_outside"] = r.status
        r = yield rc.cfg_rd(0x00, fn=1)                                     # Function 1: not there
        self.err["cfg_fn1"] = r.status
        cmd = (yield rc.cfg_rd(0x04)).dw & 0xFFFF
        yield rc.cfg_wr(0x04, cmd & ~0x2, be=0x3)                          # Memory Space Enable off
        r = yield Request("mrd", bar2["base"], 1)
        self.err["mrd_mse_off"] = r.status
        yield rc.cfg_wr(0x04, cmd, be=0x3)
        # malformed: a MWr with more payload than Max_Payload_Size (512 B): dropped, no completion
        mps = rc.enum["mps"]
        rc.tl.send(tlpmod.mem_write(bar2["base"], bytes(mps + 64)))
        # a posted write outside the BARs: UR, dropped silently (no completion)
        rc.tl.send(tlpmod.mem_write(last["base"] + last["size"], bytes(8)))
        # the link still works: a read after them must complete
        r = yield Request("mrd", bar2["base"], 2, last_be=0xF)
        self.err["mrd_after"] = r.status

    def check_phase(self):
        dut = cocotb.top
        c = self.cfg
        mon = self.env.phy_agent.monitor.mon
        assert not mon.errors, mon.errors[:5]
        errs = self.rc.errors + self.tl.errors + self.fl.errors + self.app.errors
        assert not errs, errs[:10]
        e = self.rc.enum
        assert e.get("done"), e
        assert e["vid"] == VENDOR_ID and e["did"] == DEVICE_ID and e["class"] == 0xFF0000 and e["rev"] == 1
        assert e["hdr_type"] == 0 and not e["multi_fn"]
        assert e["cap_order"] == [0x01, 0x10, 0x05, 0x11] and e["msix_bars"] == {4}, e
        assert e["ext_caps"] == EXT_CAPS
        # one DRS Message after every DL_Up (§6.22.1)
        assert self.rc.drs == 1 + (c["case"] in ("hot_reset", "err_fatal") or bool(c.get("bursts"))), self.rc.drs
        assert not self.rc.messages, self.rc.messages       # error reporting is off after enumeration
        assert e["pcie_ver"] == 2 and e["port_type"] == 0 and e["flit_mode_supported"]
        assert e["devcap"] & 0x7 == 2 and e["devcap"] >> 15 & 1, hex(e["devcap"])      # MPS 512, RBER
        assert (e["linksts"] >> 4) & 0x3F == c["lanes"] and e["linksts"] & 0xF == {0: 1, 32: 5, 64: 6}[c.get("gt", 0)], \
            hex(e["linksts"])
        assert e["linksts2"] >> 10 & 1, "Flit Mode Status"
        assert [(b["index"], b["size"], b["is64"], b["pref"]) for b in e["bars"]] == \
            [(0, 1 << 20, True, True), (2, 1 << 12, False, False), (4, 1 << 12, False, False)], e["bars"]
        assert int(dut.cfg_own_id.value) == self.rc.cfg.ep_bus << 8 and int(dut.cfg_mse.value) and int(dut.cfg_bme.value)
        assert int(dut.cfg_mps.value) == 2 and int(dut.cfg_mrrs.value) == 2
        assert self.app.stats["dma_rd"] >= c["n"] // 8 and self.app.stats["dma_wr"] > c["n"] // 8, self.app.stats
        assert not self.app.reads and len(self.app.timeouts) == (3 if c.get("part") == "cpl" else 0), self.app.timeouts
        r = self.res
        assert r["reads"] + r["writes"] == c["n"] and r["reads"] > c["n"] // 4 and r["writes"] > c["n"] // 4, r
        assert self.app.stats["mrd"] >= r["reads"] and self.app.stats["mwr"] >= r["writes"], self.app.stats
        ev = self.ev
        assert ev["rx_overflow"] == 0 and ev["fc_err"] == 0 and ev["protocol_err"] == 0 and ev["rollover"] == 0, ev
        # at x16 between the two equalizations: see test_link_dll.py
        assert ev["seq_tmo"] <= int(c.get("gt") == 64 and c["lanes"] == 16), ev
        vip = self.env.vip.partner
        if c["case"] == "interrupts":
            assert self.intr.checks == 24 and self.intr_ev["ur"] == 9, (self.intr.checks, self.intr_ev)
        if c["case"] == "err_matrix":
            r = self.matrix.results
            want = {"tlp": (11, 11 * 5), "link": (4, 2 * 5 + 2 * 2), "cpl": (4, 3 * 5 + 3)}[c["part"]]
            assert (len(r), sum(map(len, r.values()))) == want, r
            assert {x for v in r.values() for x in v} == {None, "COR", "NONFATAL", "FATAL"}, r
            assert self.app.stats["poisoned"] == (5 if c["part"] == "tlp" else 0), self.app.stats
        elif c["case"] == "pm":
            s = self.pm.pm.stats
            assert s["l1"] == self.pm.l1 > 0 and (not c["bursts"] or s["l2"] == s["l23"] == 1 and s["pm"] >= 3), s
        elif c["case"] == "err_fatal":
            assert self.fatal_ev["rx_overflow"] > 0 and vip.stats["hot_resets"] == 1, self.fatal_ev
        elif c["case"] == "recovery":
            assert self.rcv_busy == [True] * 3, f"Recovery not during traffic: {self.rcv_busy}"
            assert self.dut_recoveries == 3 == vip.stats["recoveries"], (self.dut_recoveries, vip.stats)
            assert self.fl.stats["idle_handshakes"] == 4, self.fl.stats
        else:
            # speed changes go through Recovery; errors on the wires may start it too (Framing Errors)
            n = {0: 0, 32: 1, 64: 2}[c.get("gt", 0)] + (c["case"] == "hot_reset")
            assert n <= self.dut_recoveries <= n + (3 if c.get("fber") else 0), self.dut_recoveries
            assert vip.stats["eq_runs"] == {0: 0, 32: 1, 64: 2}[c.get("gt", 0)], vip.stats
        if c["case"] == "hot_reset":
            assert self.hot_reset_seen and vip.stats["hot_resets"] == 1, vip.stats
            assert self.cfg_in_reset == (0, 0, 0, 0, 0), \
                f"in Hot Reset: MSE, BME, Bus/Device, LinkUp, DL_Up = {self.cfg_in_reset}"
            bars = lambda en: [(b["index"], b["base"], b["size"]) for b in en["bars"]]  # noqa: E731
            assert self.enum1.get("done") and bars(self.enum1) == bars(e), (bars(self.enum1), bars(e))
        assert self.tl.stats["rx_overflow"] == 0
        if c["case"] == "errors":
            assert self.err == dict(mrd_outside=1, cfg_fn1=1, mrd_mse_off=1, mrd_after=0), self.err
            assert ev["ur"] == 4 and ev["malformed"] == 1, ev
        else:
            assert ev["ur"] == 0 and ev["malformed"] == 0, ev
        if c["case"] == "backpressure":
            assert self.tl.stats["credit_stalls"] > 0, self.tl.stats
        if c.get("crc") or c.get("fber"):
            s = self.fl.stats
            assert ev["rx_invalid"] > 0 and ev["replay"] > 0 and s["rx_invalid"] > 0 and s["replays"] > 0, (ev, s)


# ---------------------------------------------------------------------------- pytest
CASES = {
    "x4_enum_rw": dict(lanes=4, case="enum_rw", n=1000),
    "x1_enum_rw": dict(lanes=1, case="enum_rw", n=300),
    "x16_enum_rw": dict(lanes=16, case="enum_rw", n=1000),
    "x4_errors": dict(lanes=4, case="errors", n=200),
    "x4_err_tlp": dict(lanes=4, case="err_matrix", part="tlp", n=200),
    "x4_64g_err_fatal": dict(lanes=4, case="err_fatal", n=200, gt=64),
    "x4_pm": dict(lanes=4, case="pm", bursts=40, n=200),
    "x4_32g_pm": dict(lanes=4, case="pm", bursts=12, n=100, gt=32),
    "x4_64g_pm": dict(lanes=4, case="pm", bursts=12, n=100, gt=64),
    "x4_64g_l0p": dict(lanes=4, case="pm", bursts=0, n=200, gt=64),
    "x4_interrupts": dict(lanes=4, case="interrupts", n=200),
    "x4_err_cpl": dict(lanes=4, case="err_matrix", part="cpl", n=200),
    "x4_err_link": dict(lanes=4, case="err_matrix", part="link", n=200),
    "x4_crc_errors": dict(lanes=4, case="enum_rw", n=400, crc=0.04),
    "x4_recovery": dict(lanes=4, case="recovery", n=1000),
    "x4_hot_reset": dict(lanes=4, case="hot_reset", n=200),
    "x4_backpressure": dict(lanes=4, case="backpressure", n=400, ready_prob=0.4, np_ok_prob=0.5,
                            idle_prob=0.5, rc_adv={"P": [8, 40], "NP": [4, 4], "CPL": [8, 40]},
                            dut_fc=dict(P_HDR=8, P_DATA=40, NP_HDR=4, NP_DATA=4, CPL_HDR=8, CPL_DATA=40)),
    # M8: the same after training to 32 / 64 GT/s with equalization
    "x4_32g_crc": dict(lanes=4, case="enum_rw", n=400, gt=32, crc=0.04),
    "x4_64g_crc": dict(lanes=4, case="enum_rw", n=1000, gt=64, crc=0.04),
    "x4_64g_fber": dict(lanes=4, case="enum_rw", n=1500, gt=64, fber=1e-4, burst=0.4),
    "x16_64g_fber": dict(lanes=16, case="enum_rw", n=2000, gt=64, fber=1e-4, burst=0.4),
}


@pytest.mark.parametrize("name", list(CASES))
def test_core(name):
    c = dict(CASES[name], seed=int(os.environ.get("SEED", "7")) * 1000 + len(name))
    # EQ_CTRL = 2, No Equalization Needed: the Link stays at 2.5 GT/s (gt: 1, equalized at 32 and 64 GT/s)
    params = {"NUM_LANES": c["lanes"], "FAST_SIM": 1, "EQ_CTRL": 1 if c.get("gt") else 2, **c.get("dut_fc", {})}
    build = f"p6_core_x{c['lanes']}" + ("_smallfc" if "dut_fc" in c else "") + ("_eq" if c.get("gt") else "")
    run_cocotb(filelist="rtl/ctrl/top/p6_core.f", toplevel="p6_core", test_module="dv.test.core.test_core",
               parameters=params, build_name=build, testcase="CoreTest", expect_tests=1,
               defines={"P6_CHECKS": 1}, build_args=["--assert"], extra_env={"CORE_TEST_CFG": json.dumps(c)})
