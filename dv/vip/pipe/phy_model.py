"""VIP PIPE PHY model: plays the PHY on a PIPE interface (SerDes architecture; 2.5, 32 and 64 GT/s).

This is what the RTL controller (the MAC) talks to from M5 on. It
  * answers the PIPE handshakes: reset (PhyStatus), PowerDown changes, receiver detection
    (PIPE §8.2, §8.3, §8.7);
  * serializes TxData (80 bits per lane every TxDataValid) onto its side of the link channel,
    with TxElecIdle turning symbol pairs into Electrical Idle;
  * deserializes the channel into RxData with a per-lane RxCLK (PCLK / 2 at 2.5 GT/s),
    RxElecIdle and RxValid. Symbol alignment, polarity and the elastic buffer are the MAC's job in
    the SerDes architecture (phy_arch.md §2), so RxData is raw, unaligned bits.

Line time is kept by this model: every 2 PCLKs at 2.5 GT/s it sends 80 bits per lane (TxData or idle) and calls
channel.advance(), which lets the partner at the far end run for the same time. At 32 and 64 GT/s this is 64 bits
every PCLK, and RxCLK runs at the rate of PCLK.

Rate change (PIPE §8.4.1): Rate and PCLK Rate change in Electrical Idle, with RxStandby in P0; PclkChangeOk after
OK_CYCLES; the clock generator moves PCLK; PclkChangeAck; RATE_CYCLES later PhyStatus for one PCLK, and PclkChangeOk
drops. The lines are idle and RxValid is 0 during the change. FS and LF of the new rate go over the message bus
(msgbus.py) before PhyStatus.
"""

from __future__ import annotations

import random

from cocotb.triggers import FallingEdge, RisingEdge
from cocotb.utils import get_sim_time

from ..link.channel import LinkChannel
from ..link.rates import BIT_UNITS, STEP_BITS, STEP_TICKS, TICK_UNITS
from .msgbus import PhyEq
from .pclk import PCLK_PS
from .pipe_if import (DATA_BITS, M80, PCLK_RATE, PD_CODE, RATE_2G5, RXSTATUS_DETECTED, WIDTH_80, PipeIf, SliceMap,
                      all_idle, ei_to_valid)

RESET_CYCLES = 8      # PCLKs from Reset# deassert to PhyStatus deassert (PLL lock, calibration)
POWER_CYCLES = 4      # PCLKs to finish a PowerDown change
DETECT_CYCLES = 6     # PCLKs for a receiver detection
OK_CYCLES = 5         # PCLKs from a new Rate to PclkChangeOk
RATE_CYCLES = 20      # PCLKs from PclkChangeAck to PhyStatus


class PipePhyModel:
    def __init__(self, pif: PipeIf, channel: LinkChannel, side: str = "a") -> None:
        self.pif, self.ch, self.side = pif, channel, side
        self.n = pif.num_lanes
        self.errors: list[str] = []
        self.pd = PD_CODE["P1"]
        self.rate = RATE_2G5
        self.slices = SliceMap(self.n)
        self.rate_changes = 0
        self.words = 0
        self.eq = [PhyEq(channel, side, i, self._err, random.Random(channel.cfg.seed * 64 + i))
                   for i in range(self.n)]

    def _err(self, msg: str) -> None:
        if msg not in self.errors:
            self.errors.append(msg)

    def _drive_idle(self) -> None:
        d = self.pif
        d.phy_status.value = 1
        d.rx_data.value = 0
        d.rx_clk.value = 0
        d.rx_valid.value = 0
        d.rx_elec_idle.value = (1 << self.n) - 1
        d.rx_status.value = 0
        d.pclk_change_ok.value = 0
        d.p2m_message_bus.value = 0
        self.p2m = 0

    def _bus(self) -> None:
        """One PCLK of the message bus of every Lane."""
        m = int(self.pif.m2p_message_bus.value)
        p2m = 0
        for i, e in enumerate(self.eq):
            b = m >> 8 * i & 0xFF
            if b or e.bus.active or e.timers:
                p2m |= e.step(b) << 8 * i
        if p2m != self.p2m:
            self.pif.p2m_message_bus.value = self.p2m = p2m

    async def run(self) -> None:
        d, n, ch, side = self.pif, self.n, self.ch, self.side
        self._drive_idle()
        in_reset, rst_cnt = True, 0
        pd_target, pd_cnt = None, 0
        det_cnt, det_wait_release = None, False
        since_push = 0
        all_lanes = (1 << n) - 1
        rch, rch_cnt, new_rate = "", 0, RATE_2G5        # Rate change in progress: "req", "ok", "ack", "end"
        owed = 0                                        # line time of the change not sent yet, in units
        t_last = round(get_sim_time("ps"))
        while True:
            await RisingEdge(d.pclk)
            t_now = round(get_sim_time("ps"))
            period, t_last = t_now - t_last, t_now
            reset_n = int(d.reset_n.value)
            power_down = int(d.power_down.value)
            detect = int(d.tx_detect_rx.value)
            tx_valid = int(d.tx_data_valid.value)
            phy_status, rx_status = 0, 0
            if not reset_n:
                in_reset, rst_cnt = True, 0
                self.pd, pd_target, det_cnt, det_wait_release = PD_CODE["P1"], None, None, False
                self.rate, rch = RATE_2G5, ""
                phy_status = 1
                for e in self.eq:
                    e.reset()
                if self.p2m:
                    d.p2m_message_bus.value = self.p2m = 0
            elif in_reset:
                rst_cnt += 1
                in_reset = rst_cnt < RESET_CYCLES
                phy_status = int(in_reset)
            else:
                rate = int(d.rate.value)
                self._bus()
                if PCLK_RATE.get(rate) != int(d.pclk_rate.value) or int(d.width.value) != WIDTH_80:
                    self._err(f"Rate {rate}, PCLK Rate {int(d.pclk_rate.value)}, Width {int(d.width.value)}: not a "
                              "combination of phy_arch.md §4")
                # Rate change (PIPE §8.4.1)
                if not rch and rate != self.rate:
                    if not all_idle(int(d.tx_elec_idle.value), n, self.rate):
                        self._err("Rate changed while a transmitter was not in Electrical Idle")
                    if self.pd == PD_CODE["P0"] and int(d.rx_standby.value) != all_lanes:
                        self._err("Rate changed in P0 without RxStandby")
                    if not all(e.bus.idle for e in self.eq):
                        self._err("Rate changed while the message bus was in use")
                    for e in self.eq:
                        e.bus.quiet = True
                    rch, rch_cnt, new_rate, owed = "req", OK_CYCLES, rate, 0
                elif rch and rate != new_rate:
                    self._err("Rate changed again before the last change was done")
                if rch in ("req", "ack"):
                    rch_cnt -= 1
                if rch == "req" and rch_cnt == 0:
                    d.pclk_change_ok.value = 1
                    rch = "ok"
                elif rch == "ok" and int(d.pclk_change_ack.value):
                    if period != PCLK_PS[PCLK_RATE[new_rate]]:
                        self._err(f"PclkChangeAck with a PCLK period of {period} ps at Rate {new_rate}")
                    rch, rch_cnt = "ack", RATE_CYCLES
                    for e in self.eq:
                        e.new_rate(new_rate)
                elif rch == "ack" and rch_cnt <= 0 and all(e.bus.idle for e in self.eq):
                    for e in self.eq:
                        e.bus.quiet = False
                    d.pclk_change_ok.value = 0
                    phy_status = 1
                    rch, self.rate = "end", new_rate
                    self.rate_changes += 1
                elif rch == "end" and not int(d.pclk_change_ack.value):
                    rch, since_push = "", 0
                # PowerDown change: finish after POWER_CYCLES, then one PhyStatus pulse (PIPE §8.3)
                if pd_target is None and power_down != self.pd:
                    if power_down not in PD_CODE.values():
                        self._err(f"PowerDown {power_down} not supported")
                    pd_target, pd_cnt = power_down, POWER_CYCLES
                if pd_target is not None:
                    pd_cnt -= 1
                    if pd_cnt == 0:
                        self.pd, pd_target = pd_target, None
                        phy_status = 1
                # Receiver detection in P1: PhyStatus pulse with RxStatus = 3 per lane (PIPE §8.7)
                if detect and self.pd != PD_CODE["P1"]:
                    self._err("TxDetectRx asserted outside P1 (loopback is not supported)")
                if detect and self.pd == PD_CODE["P1"] and det_cnt is None and not det_wait_release:
                    det_cnt = DETECT_CYCLES
                if det_cnt is not None:
                    det_cnt -= 1
                    if det_cnt == 0:
                        det_cnt, det_wait_release = None, True
                        phy_status = 1
                        for i in range(n):
                            if ch.receiver_present(side, i):
                                rx_status |= RXSTATUS_DETECTED << (3 * i)
                if det_wait_release and not detect:
                    det_wait_release = False
            # ---- serial data: TxData out, RxData in, one 80-bit word per lane every 2 PCLKs
            p0 = not in_reset and self.pd == PD_CODE["P0"]
            pushed = False
            hs = self.rate != RATE_2G5
            if rch:                          # idle lines for the time since the last PCLK
                owed += period * 8 // 25     # 3.125 ps units
                u = BIT_UNITS[RATE_2G5]
                k = owed // u
                owed -= k * u
                for i in range(n):
                    ch.push(side, i, 0, 0, k)
                ch.advance(k * u / TICK_UNITS)
                for i in range(n):
                    ch.pop(side, i, k)
                d.rx_elec_idle.value = all_lanes
                d.rx_valid.value = 0
                since_push ^= 1
                # each Lane's recovered clock comes and goes on its own until PhyStatus (RxValid = 0)
                run = all_lanes if rch == "end" else ch.rng.getrandbits(n)
                d.rx_clk.value = run if since_push else 0
            elif hs:
                self._word_hs(p0, tx_valid)
            elif p0 and tx_valid & 1:
                tx_data = int(d.tx_data.value)
                tx_ei = int(d.tx_elec_idle.value)
                for i in range(n):
                    ch.push(side, i, (tx_data >> (DATA_BITS * i)) & M80, ei_to_valid((tx_ei >> (4 * i)) & 0xF, RATE_2G5),
                            DATA_BITS)
                pushed = True
            elif since_push >= 1:
                for i in range(n):
                    ch.push(side, i, 0, 0, DATA_BITS)
                pushed = True
            if pushed:
                since_push = 0
                ch.advance(DATA_BITS / 10)
                rx_data = rx_ei = 0
                for i in range(n):
                    bits, valid = ch.pop(side, i, DATA_BITS)
                    rx_data |= bits << (DATA_BITS * i)
                    if not valid:              # squelch: the whole word is Electrical Idle
                        rx_ei |= 1 << i
                d.rx_data.value = rx_data
                d.rx_elec_idle.value = rx_ei
                d.rx_valid.value = all_lanes if p0 else 0
                d.rx_clk.value = all_lanes
            elif not rch and not hs:
                since_push += 1
                d.rx_clk.value = 0
            d.phy_status.value = phy_status
            d.rx_status.value = rx_status
            if hs and not rch:               # one RxCLK per PCLK
                await FallingEdge(d.pclk)
                d.rx_clk.value = 0

    def _word_hs(self, p0: bool, tx_valid: int) -> None:
        """One word of 64 bits per lane in each direction (32 and 64 GT/s)."""
        d, n, ch, side, rate = self.pif, self.n, self.ch, self.side, self.rate
        k = STEP_BITS[rate]
        m = (1 << k) - 1
        data = self.slices.pack(int(d.tx_data.value)) if p0 else 0
        ei = int(d.tx_elec_idle.value)
        self.words += 1
        look = not self.words & 15 or any(e.at_open is None for e in self.eq)
        rx_open = p0 and not int(d.rx_standby.value) if look else False
        for i in range(n):
            valid = ei_to_valid(ei >> 4 * i & 0xF, rate) if p0 and tx_valid >> i & 1 else 0
            if look or self.eq[i].need_tx:
                self.eq[i].check_wire(bool(valid), rx_open)
            ch.push(side, i, data >> DATA_BITS * i & m, valid, k, rate)
        ch.advance(STEP_TICKS[rate])
        rx = rx_ei = 0
        for i in range(n):
            bits, valid = ch.pop(side, i, k, rate)
            rx |= bits << DATA_BITS * i
            if not valid:
                rx_ei |= 1 << i
        d.rx_data.value = self.slices.unpack(rx)
        d.rx_elec_idle.value = rx_ei
        d.rx_valid.value = (1 << n) - 1 if p0 else 0
        d.rx_clk.value = (1 << n) - 1
