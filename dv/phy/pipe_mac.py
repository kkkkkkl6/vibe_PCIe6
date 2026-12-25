"""PIPE MAC agent for the two-PHY bench (tb_phy_pair): the commands a controller gives to one PHY, in PCLK.

Each method is one PIPE sequence and checks the answers of the PHY on the way (PIPE 7.1 §8.2, §8.3.1, §8.4.1, §8.7,
§8.21). The data on TxData comes from the pattern generator of the bench; idle, two_levels and check control it.
"""

from __future__ import annotations

import random

from cocotb.triggers import FallingEdge
from cocotb.utils import get_sim_time

from dv.phy.msgbus_mac import Mac
from refmodel.phy import tx

P0, P1, P2 = 0, 2, 3
PCLK_CODE = {0: 0, 4: 3, 5: 4}
FAR = (24, 8)


class Pins:
    """Inputs of the bench that are one packed bit per end: keeps the other end's bit."""

    def __init__(self, dut):
        self.dut, self.now = dut, {}

    def bit(self, name: str, end: int, value: int) -> None:
        v = self.now.get(name, 0) & ~(1 << end) | (int(value) << end)
        self.now[name] = v
        getattr(self.dut, name).value = v


class PipeMac:
    def __init__(self, dut, pins: Pins, end: int, seed: int):
        self.dut, self.pins, self.end = dut, pins, end
        self.pin = dut.g_end[end].u_end                       # outputs of this end
        self.clk = self.pin.pclk_o
        self.rate, self.power_down = 0, P1
        self.m2p_i, self.p2m_o, self.err_o = dut.m2p_i[end], self.pin.p2m_o, self.pin.err_o      # for Mac
        self.bus = Mac(self, random.Random(seed))
        for name, v in (("reset_n_i", 0), ("tx_detect_rx_i", 0), ("pclk_change_ack_i", 0), ("rx_standby_i", 0),
                        ("tx_idle_i", 1), ("levels03_i", 0), ("chk_en_i", 0)):
            pins.bit(name, end, v)
        for name, v in (("power_down_i", P1), ("rate_i", 0), ("pclk_rate_i", 0), ("pclk_sel_i", 0), ("m2p_i", 0)):
            getattr(dut, name)[end].value = v

    def bit(self, name: str, value: int) -> None:
        self.pins.bit(name, self.end, value)

    async def clocks(self, n: int = 1) -> None:
        for _ in range(n):
            await FallingEdge(self.clk)

    async def until(self, cond, what: str, ns: float = 20_000) -> None:
        t0 = get_sim_time("ns")
        while not cond():
            await FallingEdge(self.clk)
            assert get_sim_time("ns") - t0 < ns, f"end {self.end}: no {what} within {ns} ns"

    def status(self) -> int:
        return int(self.pin.phy_status_o.value)

    async def _done(self, what: str, ns: float = 20_000) -> None:
        """PhyStatus: one PCLK long."""
        await self.until(lambda: self.status() == 1, f"PhyStatus after {what}", ns)

    # ------------------------------------------------------------------ commands
    async def reset(self) -> None:
        await self.clocks(5)
        assert self.status() == 1
        self.bit("reset_n_i", 1)
        await self.until(lambda: self.status() == 0, "end of reset")
        self.bus_task = __import__("cocotb").start_soon(self.bus.run())
        await self.clocks(2)

    async def power(self, pd: int) -> None:
        self.dut.power_down_i[self.end].value = pd
        await self._done("PowerDown")
        await self.clocks()
        assert self.status() == 0
        self.power_down = pd

    async def detect(self) -> bool:
        assert self.power_down == P1
        self.bit("tx_detect_rx_i", 1)
        await self._done("TxDetectRx")
        found = int(self.pin.rx_status_o.value) == 3
        self.bit("tx_detect_rx_i", 0)
        await self.clocks(2)
        assert self.status() == 0 and int(self.pin.rx_status_o.value) == 0
        return found

    async def change_rate(self, rate: int) -> None:
        """RxStandby and Electrical Idle first; leaves both set (the settings of the new rate come next)."""
        self.bit("tx_idle_i", 1)
        self.bit("chk_en_i", 0)
        await self.clocks(8)
        self.bit("rx_standby_i", 1)
        await self.clocks(2)
        self.bus.got.clear()
        self.dut.rate_i[self.end].value, self.dut.pclk_rate_i[self.end].value = rate, PCLK_CODE[rate]
        await self.until(lambda: int(self.pin.pclk_change_ok_o.value), "PclkChangeOk")
        self.dut.pclk_sel_i[self.end].value = PCLK_CODE[rate]
        await self.until(lambda: int(self.pin.pclk_cur_o.value) == PCLK_CODE[rate], "new PCLK")
        await self.clocks(2)
        self.bit("pclk_change_ack_i", 1)
        await self._done("Rate")
        assert int(self.pin.pclk_change_ok_o.value) == 1
        await self.clocks()
        assert self.status() == 0 and int(self.pin.pclk_change_ok_o.value) == 0
        self.bit("pclk_change_ack_i", 0)
        await self.clocks(2)
        want = {0: [], 4: [[(0x00C, FAR[0]), (0x00D, FAR[1])]], 5: [[(0x408, FAR[0]), (0x409, FAR[1])]]}[rate]
        assert [g for _, g in self.bus.got] == want
        self.bus.got.clear()
        self.rate = rate

    async def settings(self, c: tx.Coeffs, two_levels: bool = False) -> None:
        """TxDeemph, and at 64 GT/s PAM4RestrictedLevels, before RxStandby drops (PIPE Table 7-6)."""
        await self.coeffs(c, *([(0x004, 4 * two_levels)] if self.rate == 5 else []))
        await self.bus.write((0x406, FAR[0]), (0x407, FAR[1]))

    async def coeffs(self, c: tx.Coeffs, *more: tuple[int, int]) -> None:
        if self.rate == 0:
            await self.bus.write((0x402, 1), *more)
        else:
            await self.bus.write((0x402, -c.cm1), (0x403, c.c0), (0x404, -c.cp1), (0x409, c.cm2), *more)

    async def listen(self) -> None:
        self.bit("rx_standby_i", 0)
        await self.clocks(2)

    async def restricted(self, on: bool) -> None:
        await self.bus.write((0x004, 4 * on))

    async def evaluate(self, ns: float = 2_000_000) -> int:
        """RxEqEval, the figure of merit, RxEqEval cleared (PIPE §8.21). The limit is 2 ms (PCIe 6.0 §4.2.7.4.2)."""
        await self.bus.write((0x006, 3))
        t0 = get_sim_time("ns")
        await self.until(lambda: self.bus.got, "figure of merit", ns)
        self.eval_ns = get_sim_time("ns") - t0
        (_, g), = self.bus.got
        self.bus.got.clear()
        assert len(g) == 1 and g[0][0] == 0x00A
        await self.bus.write((0x006, 2))
        return g[0][1]

    # ------------------------------------------------------------------ data
    def send(self, two_levels: bool = False) -> None:
        self.bit("levels03_i", two_levels)
        self.bit("tx_idle_i", 0)

    def idle(self) -> None:
        self.bit("tx_idle_i", 1)

    async def wait_lock(self, ns: float) -> None:
        self.bit("chk_en_i", 1)
        await self.until(lambda: int(self.pin.locked_o.value), "data on RxData", ns)

    async def count(self, bits: int) -> tuple[int, int]:
        """Wrong bits and bits on RxData from now on."""
        p = self.pin
        e0, b0, l0 = int(p.errors_o.value), int(p.bits_o.value), int(p.lost_o.value)
        while int(p.bits_o.value) - b0 < bits:
            await self.clocks(16)
            assert int(p.locked_o.value) == 1 and int(p.lost_o.value) == l0, "the data is lost"
        return int(p.errors_o.value) - e0, int(p.bits_o.value) - b0
