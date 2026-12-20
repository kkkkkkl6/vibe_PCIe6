"""VIP PIPE PHY model: plays the PHY on a PIPE interface (SerDes architecture, 2.5 GT/s).

This is what the RTL controller (the MAC) talks to from M5 on. It
  * answers the PIPE handshakes: reset (PhyStatus), PowerDown changes, receiver detection
    (PIPE §8.2, §8.3, §8.7);
  * serializes TxData (80 bits per lane every TxDataValid) onto its side of the link channel,
    with TxElecIdle turning symbol pairs into Electrical Idle;
  * deserializes the channel into RxData with a per-lane RxCLK (PCLK / 2 at 2.5 GT/s),
    RxElecIdle and RxValid. Symbol alignment, polarity and the elastic buffer are the MAC's job in
    the SerDes architecture (phy_arch.md §2), so RxData is raw, unaligned bits.

Line time is kept by this model: every 2 PCLKs it sends 80 bits per lane (TxData or idle) and
calls channel.advance(80), which lets the partner at the far end run 8 Symbol times.
"""

from __future__ import annotations

from cocotb.triggers import RisingEdge

from ..link.channel import LinkChannel
from .pipe_if import (DATA_BITS, EI_TO_VALID, M80, PCLK_RATE_62M5, PD_CODE, RATE_2G5, RXSTATUS_DETECTED,
                      WIDTH_80, PipeIf)

RESET_CYCLES = 8      # PCLKs from Reset# deassert to PhyStatus deassert (PLL lock, calibration)
POWER_CYCLES = 4      # PCLKs to finish a PowerDown change
DETECT_CYCLES = 6     # PCLKs for a receiver detection


class PipePhyModel:
    def __init__(self, pif: PipeIf, channel: LinkChannel, side: str = "a") -> None:
        self.pif, self.ch, self.side = pif, channel, side
        self.n = pif.num_lanes
        self.errors: list[str] = []
        self.pd = PD_CODE["P1"]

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

    async def run(self) -> None:
        d, n, ch, side = self.pif, self.n, self.ch, self.side
        self._drive_idle()
        in_reset, rst_cnt = True, 0
        pd_target, pd_cnt = None, 0
        det_cnt, det_wait_release = None, False
        since_push = 0
        all_lanes = (1 << n) - 1
        while True:
            await RisingEdge(d.pclk)
            reset_n = int(d.reset_n.value)
            power_down = int(d.power_down.value)
            detect = int(d.tx_detect_rx.value)
            tx_valid = int(d.tx_data_valid.value)
            phy_status, rx_status = 0, 0
            if not reset_n:
                in_reset, rst_cnt = True, 0
                self.pd, pd_target, det_cnt, det_wait_release = PD_CODE["P1"], None, None, False
                phy_status = 1
            elif in_reset:
                rst_cnt += 1
                in_reset = rst_cnt < RESET_CYCLES
                phy_status = int(in_reset)
            else:
                if (int(d.rate.value), int(d.width.value), int(d.pclk_rate.value)) != (RATE_2G5, WIDTH_80,
                                                                                       PCLK_RATE_62M5):
                    self._err("Rate / Width / PCLK Rate other than 2.5 GT/s, 80 bits, 62.5 MHz (M4 PHY model)")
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
            if p0 and tx_valid & 1:
                tx_data = int(d.tx_data.value)
                tx_ei = int(d.tx_elec_idle.value)
                for i in range(n):
                    ch.push(side, i, (tx_data >> (DATA_BITS * i)) & M80, EI_TO_VALID[(tx_ei >> (4 * i)) & 0xF],
                            DATA_BITS)
                pushed = True
            elif since_push >= 1:
                for i in range(n):
                    ch.push(side, i, 0, 0, DATA_BITS)
                pushed = True
            if pushed:
                since_push = 0
                ch.advance(DATA_BITS)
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
            else:
                since_push += 1
                d.rx_clk.value = 0
            d.phy_status.value = phy_status
            d.rx_status.value = rx_status
