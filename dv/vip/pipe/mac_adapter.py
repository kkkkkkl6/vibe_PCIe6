"""Drives the MAC side of a PIPE interface with a VIP link partner.

Used to test the VIP against itself over a real PIPE interface (M4) before the RTL controller
exists, and later by the PHY testbench (PH4) as its PIPE MAC agent. The partner sees a Port
(the same interface as DirectPort); this adapter turns it into PIPE signals and handshakes.
"""

from __future__ import annotations

from cocotb.triggers import ClockCycles, RisingEdge

from ..link.partner import LinkPartner
from .pipe_if import (DATA_BITS, M80, PCLK_RATE_62M5, PD_CODE, RATE_2G5, RXSTATUS_DETECTED, SYMS_PER_WORD,
                      WIDTH_80, PipeIf, valid_to_ei)


class PipeMacPort:
    """Port for a LinkPartner whose bits go through PIPE (filled / drained by PipeMacAdapter)."""

    def __init__(self, num_lanes: int) -> None:
        self.n = num_lanes
        self.rx = [[0, 0, 0] for _ in range(num_lanes)]     # per lane: bits, valid, count
        self.tx = [[0, 0, 0] for _ in range(num_lanes)]
        self.rx_underflows = 0
        self.want_power = "P1"
        self.cur_power: str | None = None
        self.detect_req = False
        self.detect_res: list[bool] | None = None

    # ---- Port interface (called by LinkPartner)
    def set_rate(self, rate: int) -> None:
        assert rate == RATE_2G5, "the VIP does not drive PIPE Rate changes as a MAC"

    def rx_chunk(self, n: int) -> list[tuple[int, int]]:
        out = []
        m = (1 << n) - 1
        for q in self.rx:
            if q[2] < n:
                self.rx_underflows += 1
                q[2] = n
            out.append((q[0] & m, q[1] & m))
            q[0] >>= n
            q[1] >>= n
            q[2] -= n
        return out

    def tx_chunk(self, chunks: list[tuple[int, int]], n: int) -> None:
        for q, (bits, valid) in zip(self.tx, chunks):
            q[0] |= bits << q[2]
            q[1] |= valid << q[2]
            q[2] += n

    def start_detect(self) -> None:
        self.detect_req, self.detect_res = True, None

    def detect_result(self) -> list[bool] | None:
        res, self.detect_res = self.detect_res, None
        return res

    def set_power(self, p: str) -> None:
        self.want_power = p

    def power_ready(self) -> bool:
        return self.cur_power == self.want_power

    # ---- used by the adapter
    def rx_push(self, lane: int, bits: int, valid: int, n: int) -> None:
        q = self.rx[lane]
        q[0] |= bits << q[2]
        q[1] |= valid << q[2]
        q[2] += n

    def tx_pop(self, lane: int, n: int) -> tuple[int, int]:
        q = self.tx[lane]
        m = (1 << n) - 1
        out = (q[0] & m, q[1] & m)
        q[0] >>= n
        q[1] >>= n
        q[2] = max(q[2] - n, 0)
        return out


class PipeMacAdapter:
    def __init__(self, pif: PipeIf, partner: LinkPartner, port: PipeMacPort) -> None:
        self.pif, self.partner, self.port = pif, partner, port
        self.n = pif.num_lanes

    async def run(self) -> None:
        d, n, port = self.pif, self.n, self.port
        all_lanes = (1 << n) - 1
        d.reset_n.value = 0
        d.power_down.value = PD_CODE["P1"]
        d.rate.value = RATE_2G5
        d.width.value = WIDTH_80
        d.pclk_rate.value = PCLK_RATE_62M5
        d.tx_detect_rx.value = 0
        d.tx_elec_idle.value = (1 << (4 * n)) - 1
        d.tx_data.value = 0
        d.tx_data_valid.value = 0
        d.rx_standby.value = 0
        d.pclk_change_ack.value = 0
        d.m2p_message_bus.value = 0                   # 2.5 GT/s only: no register is needed
        await ClockCycles(d.pclk, 4)
        d.reset_n.value = 1
        while True:                                   # PIPE §8.2: wait for PhyStatus to drop
            await RisingEdge(d.pclk)
            if not int(d.phy_status.value):
                break
        port.cur_power = "P1"
        pd_pending: str | None = None
        det_active = False
        prev_rx_clk = 0
        cycle = 0
        while True:
            await RisingEdge(d.pclk)
            phy_status = int(d.phy_status.value)
            rx_clk = int(d.rx_clk.value) & 1
            if rx_clk and not prev_rx_clk:
                rx_data = int(d.rx_data.value)
                ei = int(d.rx_elec_idle.value)
                ok = int(d.rx_valid.value)
                for i in range(n):
                    valid = M80 if (ok >> i & 1) and not (ei >> i & 1) else 0
                    port.rx_push(i, (rx_data >> (DATA_BITS * i)) & M80, valid, DATA_BITS)
            prev_rx_clk = rx_clk
            # PowerDown handshake (PIPE §8.3): change, then wait for one PhyStatus pulse
            if pd_pending is not None:
                if phy_status:
                    port.cur_power, pd_pending = pd_pending, None
            elif port.want_power != port.cur_power and not det_active:
                pd_pending = port.want_power
                d.power_down.value = PD_CODE[pd_pending]
            # Receiver detection (PIPE §8.7): in P1, TxDetectRx until PhyStatus, read RxStatus
            if det_active:
                if phy_status:
                    rs = int(d.rx_status.value)
                    port.detect_res = [(rs >> (3 * i) & 7) == RXSTATUS_DETECTED for i in range(n)]
                    d.tx_detect_rx.value = 0
                    det_active = False
            elif port.detect_req and port.cur_power == "P1" and pd_pending is None:
                port.detect_req = False
                d.tx_detect_rx.value = 1
                det_active = True
            # Data: 8 Symbol times per lane every other PCLK (TxDataValid strobe at 2.5 GT/s)
            if cycle % 2 == 0:
                for _ in range(SYMS_PER_WORD):
                    self.partner.tick()
                tx_data = tx_ei = 0
                for i in range(n):
                    bits, valid = port.tx_pop(i, DATA_BITS)
                    tx_data |= bits << (DATA_BITS * i)
                    tx_ei |= valid_to_ei(valid) << (4 * i)
                d.tx_data.value = tx_data
                d.tx_elec_idle.value = tx_ei
                d.tx_data_valid.value = all_lanes
            else:
                d.tx_data_valid.value = 0
            cycle += 1
