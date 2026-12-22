"""Passive PIPE monitor: watches both directions of the PIPE interface, reports handshake
events as transactions and checks the PIPE rules the controller and PHY must follow.

Checks (each has a test in dv/test/vip/test_pipe_monitor.py that breaks it on purpose):
  PIPE-RST   PhyStatus must deassert within RESET_TIMEOUT PCLKs after Reset# deasserts   (PIPE §8.2)
  PIPE-PD    PowerDown must not change again before the PhyStatus of the last change     (PIPE §8.3)
  PIPE-EI    P0 is left only with TxElecIdle = 1 on every lane                      (PIPE Table 6-5)
  PIPE-DET   TxDetectRx only in P1, held until PhyStatus                                (PIPE §8.7)
  PIPE-RXST  RxStatus = "receiver detected" only together with PhyStatus                (PIPE §8.7)
  PIPE-TXV   TxDataValid every other PCLK in P0 at 2.5 GT/s (80-bit width)              (PIPE Table 3-1)
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable

from cocotb.triggers import RisingEdge

from .pipe_if import PD_CODE, PD_NAME, RXSTATUS_DETECTED, PipeIf

RESET_TIMEOUT = 1000


@dataclass
class PipeEvent:
    cycle: int
    kind: str          # "phy_ready", "power_req", "power_done", "detect_req", "detect_done", "error"
    info: object = None


class PipeMonitor:
    def __init__(self, pif: PipeIf) -> None:
        self.pif = pif
        self.n = pif.num_lanes
        self.events: list[PipeEvent] = []
        self.errors: list[str] = []
        self.listeners: list[Callable[[PipeEvent], None]] = []
        self.tx_words = 0
        self.cycle = 0

    def _emit(self, kind: str, info: object = None) -> None:
        ev = PipeEvent(self.cycle, kind, info)
        self.events.append(ev)
        if kind == "error":
            self.errors.append(f"cycle {self.cycle}: {info}")
        for fn in self.listeners:
            fn(ev)

    async def run(self) -> None:
        d = self.pif
        prev_rst = 0
        rst_released_at: int | None = None
        ready = False
        pd = None
        pd_pending = False
        det = 0
        det_wait = False
        last_txv = None
        while True:
            await RisingEdge(d.pclk)
            self.cycle += 1
            rst = int(d.reset_n.value)
            phy_status = int(d.phy_status.value)
            power_down = int(d.power_down.value)
            tx_det = int(d.tx_detect_rx.value)
            rx_status = int(d.rx_status.value)
            txv = int(d.tx_data_valid.value) & 1
            if not rst:
                ready, pd, pd_pending, det_wait, last_txv = False, power_down, False, False, None
                rst_released_at = None
                prev_rst = 0
                continue
            if not prev_rst:
                rst_released_at = self.cycle
            prev_rst = 1
            if not ready:
                if not phy_status:
                    ready, pd = True, power_down
                    self._emit("phy_ready", PD_NAME.get(power_down, power_down))
                elif rst_released_at is not None and self.cycle - rst_released_at > RESET_TIMEOUT:
                    self._emit("error", "PIPE-RST: PhyStatus still high long after Reset# deasserted")
                    rst_released_at = None
                continue
            # rx_status check before the handshakes consume phy_status
            detected = any((rx_status >> (3 * i) & 7) == RXSTATUS_DETECTED for i in range(self.n))
            if detected and not phy_status:
                self._emit("error", "PIPE-RXST: RxStatus = receiver detected without PhyStatus")
            # PowerDown
            if power_down != pd:
                if pd_pending:
                    self._emit("error", f"PIPE-PD: PowerDown changed to {power_down} before PhyStatus of the "
                                        "previous change")
                ei_all = (1 << (4 * self.n)) - 1
                if pd == PD_CODE["P0"] and int(d.tx_elec_idle.value) != ei_all:
                    self._emit("error", "PIPE-EI: PowerDown left P0 while a transmitter was not in Electrical Idle")
                pd_pending = True
                self._emit("power_req", PD_NAME.get(power_down, power_down))
                pd = power_down
            elif pd_pending and phy_status:
                pd_pending = False
                self._emit("power_done", PD_NAME.get(pd, pd))
                phy_status = 0          # consumed
            # Receiver detection
            if tx_det and not det:
                if pd != PD_CODE["P1"] or pd_pending:
                    self._emit("error", "PIPE-DET: TxDetectRx asserted outside P1")
                det_wait = True
                self._emit("detect_req")
            if det_wait and phy_status:
                det_wait = False
                res = [(rx_status >> (3 * i) & 7) == RXSTATUS_DETECTED for i in range(self.n)]
                self._emit("detect_done", res)
            elif det and not tx_det and det_wait:
                self._emit("error", "PIPE-DET: TxDetectRx dropped before PhyStatus")
                det_wait = False
            det = tx_det
            # TxDataValid cadence in P0
            if pd == PD_CODE["P0"] and not pd_pending:
                if txv:
                    self.tx_words += 1
                if last_txv is not None and txv == last_txv:
                    self._emit("error", "PIPE-TXV: TxDataValid must toggle every PCLK at 2.5 GT/s, 80-bit width")
                last_txv = txv
            else:
                last_txv = None
