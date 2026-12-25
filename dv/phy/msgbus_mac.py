"""MAC end of the PIPE message bus of one Lane for tests, written from PIPE 7.1 §6.1.4. One step per PCLK."""

from __future__ import annotations

import random

from cocotb.triggers import FallingEdge

WR_UNC, WR_COM, RD_CPL, WR_ACK = 1, 2, 4, 5


class Mac:
    """MAC end: sends groups of writes, takes groups of writes and acknowledges them. One step per clock."""

    def __init__(self, dut, rng: random.Random):
        self.dut, self.rng = dut, rng
        self.out: list[int] = []                      # bytes to send
        self.acks = 0
        self.wait_ack = False
        self.rx: list[int] = []
        self.group: list[tuple[int, int]] = []
        self.got: list[tuple[int, list[tuple[int, int]]]] = []     # (clock, group)
        self.t = 0
        self.errors = 0
        self.last_sent = 0                            # clock of the last byte sent

    async def run(self) -> None:
        d = self.dut
        while True:
            await FallingEdge(d.clk)
            self.t += 1
            self._take(int(d.p2m_o.value))
            self.errors += int(d.err_o.value)
            if self.acks and not self._inside() and self.rng.random() < 0.5:
                d.m2p_i.value = WR_ACK << 4
                self.acks -= 1
            elif self.out:
                d.m2p_i.value = self.out.pop(0)
                self.left = (self.left - 1) if self._inside() else 2
                self.last_sent = self.t
            else:
                d.m2p_i.value = 0

    left = 0

    def _inside(self) -> bool:
        return self.left > 0

    def _take(self, b: int) -> None:
        if not self.rx and b == 0:
            return
        self.rx.append(b)
        cmd = self.rx[0] >> 4
        assert cmd in (WR_UNC, WR_COM, WR_ACK), f"command {cmd} on P2M"
        if cmd == WR_ACK:
            assert self.rx[0] == WR_ACK << 4 and self.wait_ack, "write_ack without a write"
            self.wait_ack, self.rx = False, []
        elif len(self.rx) == 3:
            assert not self.acks, "a write before our write_ack"
            self.group.append(((self.rx[0] & 15) << 8 | self.rx[1], self.rx[2]))
            assert len(self.group) <= 5
            if cmd == WR_COM:
                self.got.append((self.t, self.group))
                self.group = []
                self.acks += 1
            self.rx = []

    async def write(self, *regs: tuple[int, int]) -> int:
        """One group; returns the clock of its last byte. Waits for the write_ack."""
        while self.wait_ack or self.out:
            await FallingEdge(self.dut.clk)
        self.wait_ack = True
        for k, (a, v) in enumerate(regs):
            self.out += [(WR_COM if k == len(regs) - 1 else WR_UNC) << 4 | a >> 8, a & 0xFF, v]
        while self.out:
            await FallingEdge(self.dut.clk)
        t = self.last_sent
        for _ in range(200):
            if not self.wait_ack:
                return t
            await FallingEdge(self.dut.clk)
        raise AssertionError("no write_ack")

    async def answer(self, limit: int = 300) -> tuple[int, list[tuple[int, int]]]:
        for _ in range(limit):
            if self.got:
                return self.got.pop(0)
            await FallingEdge(self.dut.clk)
        raise AssertionError("no answer")

    async def clocks(self, n: int) -> None:
        for _ in range(n):
            await FallingEdge(self.dut.clk)
