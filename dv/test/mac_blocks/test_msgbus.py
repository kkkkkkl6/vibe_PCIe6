"""Block test of p6_msgbus, the MAC end of the PIPE message bus (PIPE 7.1 §6.1.4, §8.29.1).

A PHY-end model, written from Tables 6-10 to 6-14, decodes M2P cycle by cycle, acknowledges after a random
time, writes MAC registers in groups of 1 to 6 (5 uncommitted + the committed one) and reads them.

  msgbus_random  every write arrives once, in order, grouped as the client asked; no write between
                 write_committed and write_ack; a group of PHY writes appears in one cycle; read data
  msgbus_hold    with hold_i no new group starts, an open one is finished
  msgbus_errors  every broken bus rule gives err_o, and the bus works afterwards"""

from __future__ import annotations

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, Timer

from dv.common.runner import run_cocotb

NOP, WR_UNC, WR_COM, READ, RD_CPL, WR_ACK = range(6)
LENGTH = {WR_UNC: 3, WR_COM: 3, READ: 2, RD_CPL: 2, WR_ACK: 1}


class PhyEnd:
    """The PHY end. step() is called once per PCLK at the falling edge: reads M2P, drives P2M."""

    def __init__(self, dut, rng: random.Random):
        self.dut, self.rng = dut, rng
        self.rx: list[int] = []         # bytes of the open M2P transaction
        self.group: list[tuple] = []    # uncommitted writes
        self.groups: list[list] = []    # committed groups
        self.cpl: list[int] = []        # read completion data
        self.tx: list[int] = []         # bytes to drive
        self.left = 0                   # bytes of the current one after the last cycle
        self.ack_in: int | None = None  # cycles until write_ack
        self.acked = 0                  # write_ack received for our writes
        self.unacked = False            # the MAC's write_committed is not acknowledged yet
        self.max_ack = 12

    def step(self) -> None:
        b = int(self.dut.m2p_o.value)
        if self.rx or b:
            self.rx.append(b)
            cmd = self.rx[0] >> 4
            assert cmd in (WR_UNC, WR_COM, RD_CPL, WR_ACK), f"command {cmd:X} on M2P"
            if len(self.rx) == 1 and cmd in (WR_UNC, WR_COM):
                assert not self.unacked, "write before the write_ack"
            if len(self.rx) == LENGTH[cmd]:
                self._done(cmd, self.rx)
                self.rx = []
        if self.ack_in is not None and self.ack_in > 0:
            self.ack_in -= 1
        if self.ack_in == 0 and not self.mid():
            self.tx = [WR_ACK << 4] + self.tx
            self.ack_in, self.unacked = None, False
        self.dut.p2m_i.value = self._pop()

    # ---- transmit queue: whole transactions; `left` bytes of the current one remain
    def mid(self) -> bool:
        return self.left > 0

    def _pop(self) -> int:
        if not self.tx:
            return 0
        b = self.tx.pop(0)
        self.left = self.left - 1 if self.left else LENGTH[b >> 4] - 1
        return b

    def write(self, regs: list[tuple[int, int]]) -> None:
        for i, (a, d) in enumerate(regs):
            cmd = WR_COM if i == len(regs) - 1 else WR_UNC
            self.tx += [cmd << 4 | a >> 8, a & 0xFF, d]

    def read(self, a: int) -> None:
        self.tx += [READ << 4 | a >> 8, a & 0xFF]

    def _done(self, cmd: int, r: list[int]) -> None:
        if cmd in (WR_UNC, WR_COM):
            self.group.append(((r[0] & 15) << 8 | r[1], r[2]))
            assert len(self.group) <= 5, "more writes than the smallest legal buffer"
            if cmd == WR_COM:
                self.groups.append(self.group)
                self.group = []
                self.unacked = True
                self.ack_in = self.rng.randrange(1, self.max_ack)
        elif cmd == RD_CPL:
            assert r[0] & 15 == 0
            self.cpl.append(r[1])
        else:
            assert r[0] & 15 == 0
            self.acked += 1


def read_value(addr: int) -> int:
    return (addr * 7 + (addr >> 8) + 3) & 0xFF


async def _start(dut):
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    for s in ("hold_i", "p2m_i", "wr_valid_i", "wr_commit_i", "wr_addr_i", "wr_data_i", "rd_data_i"):
        getattr(dut, s).value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    await FallingEdge(dut.clk)


def _updates(dut) -> list[tuple[int, int]]:
    v, a, d = int(dut.upd_valid_o.value), int(dut.upd_addr_o.value), int(dut.upd_data_o.value)
    return [((a >> 12 * i) & 0xFFF, (d >> 8 * i) & 0xFF) for i in range(6) if v >> i & 1]


class Client:
    """Drives wr_*: groups of writes, held until wr_ready_o."""

    def __init__(self, dut, rng, gap: float):
        self.dut, self.rng, self.gap = dut, rng, gap
        self.queue: list[tuple[int, int, int]] = []
        self.valid = False

    def group(self, regs) -> None:
        self.queue += [(a, d, int(i == len(regs) - 1)) for i, (a, d) in enumerate(regs)]

    def step(self, accepted: bool) -> None:
        if self.valid and accepted:
            self.queue.pop(0)
            self.valid = False
        if not self.valid and self.queue and self.rng.random() >= self.gap:
            self.valid = True
            a, d, c = self.queue[0]
            self.dut.wr_addr_i.value, self.dut.wr_data_i.value, self.dut.wr_commit_i.value = a, d, c
        self.dut.wr_valid_i.value = int(self.valid)


def _regs(rng, n):
    return [(rng.randrange(4096), rng.randrange(256)) for _ in range(n)]


@cocotb.test()
async def msgbus_random(dut):
    rng = random.Random(cocotb.RANDOM_SEED)
    await _start(dut)
    phy, cl = PhyEnd(dut, rng), Client(dut, rng, 0.3)
    sent = [_regs(rng, rng.randrange(1, 6)) for _ in range(300)]
    for g in sent:
        cl.group(g)
    want_upd: list[list] = []
    got_upd: list[list] = []
    want_cpl: list[int] = []
    n_phy = 0
    for _ in range(40_000):
        accepted = int(dut.wr_ready_o.value)      # sampled before the edge that takes the write
        await FallingEdge(dut.clk)
        assert int(dut.err_o.value) == 0
        if u := _updates(dut):
            got_upd.append(u)
        dut.rd_data_i.value = read_value(int(dut.rd_addr_o.value))
        # one PHY request at a time (§8.29.1)
        if n_phy < 300 and not phy.tx and len(phy.cpl) == len(want_cpl) and phy.acked == len(want_upd) \
                and rng.random() < 0.2:
            n_phy += 1
            if rng.random() < 0.6:
                g = _regs(rng, rng.randrange(1, 7))
                phy.write(g)
                want_upd.append(g)
            else:
                a = rng.randrange(4096)
                phy.read(a)
                want_cpl.append(read_value(a))
        phy.step()
        cl.step(bool(accepted))
        if len(phy.groups) == len(sent) and n_phy == 300 and phy.acked == len(want_upd) \
                and len(phy.cpl) == len(want_cpl) and not int(dut.busy_o.value):
            break
    assert phy.groups == sent
    assert got_upd == want_upd and phy.acked == len(want_upd)
    assert phy.cpl == want_cpl
    assert max(map(len, want_upd)) == 6 and max(map(len, sent)) == 5 and want_cpl


@cocotb.test()
async def msgbus_hold(dut):
    rng = random.Random(cocotb.RANDOM_SEED)
    await _start(dut)
    phy, cl = PhyEnd(dut, rng), Client(dut, rng, 0.0)
    inside = 0
    for k in range(60):
        cl.group(_regs(rng, 5))
        cl.group(_regs(rng, 1))
        hold_at = rng.randrange(0, 20)
        n0 = len(phy.groups)
        for t in range(80):
            if t == hold_at:
                left = len(cl.queue)             # writes not accepted yet (5 + 1 were queued)
                expect = 0 if left == 6 else 1 if left else 2   # groups that are open or done
                dut.hold_i.value = 1
                await Timer(100, "ps")
            accepted = int(dut.wr_ready_o.value)
            await FallingEdge(dut.clk)
            phy.step()
            cl.step(bool(accepted))
        done = len(phy.groups) - n0
        assert not phy.group and not int(dut.busy_o.value), "a group is left open during hold"
        assert done == expect, f"{done} groups sent, {expect} were started before hold"
        inside += 1 <= left <= 5
        dut.hold_i.value = 0
        await Timer(100, "ps")
        for _ in range(120):
            accepted = int(dut.wr_ready_o.value)
            await FallingEdge(dut.clk)
            phy.step()
            cl.step(bool(accepted))
        assert len(phy.groups) == n0 + 2
    assert inside


@cocotb.test()
async def msgbus_errors(dut):
    rng = random.Random(cocotb.RANDOM_SEED)
    await _start(dut)
    unc = [WR_UNC << 4, 0x10, 0x55]
    for name, seq, errs in (
        ("write_ack without a write", [0x50], 1),
        ("read completion without a read", [0x40], 1),
        ("reserved command", [0xF0], 1),
        ("six uncommitted writes", unc * 6, 1),
    ):
        n = 0
        for b in [*seq, 0, 0, 0]:
            dut.p2m_i.value = b
            await FallingEdge(dut.clk)
            n += int(dut.err_o.value)
        assert n == errs, f"{name}: {n} errors"
        # the bus still works: a committed write arrives and is acknowledged
        a, d = rng.randrange(4096), rng.randrange(256)
        upd, acks = [], 0
        for b in [WR_COM << 4 | a >> 8, a & 0xFF, d, 0, 0, 0, 0]:
            dut.p2m_i.value = b
            await FallingEdge(dut.clk)
            upd += _updates(dut)
            acks += int(dut.m2p_o.value) == 0x50
        assert upd[-1] == (a, d) and acks == 1, name
        assert len(upd) == (6 if "uncommitted" in name else 1)


def test_msgbus():
    run_cocotb(filelist="dv/test/mac_blocks/msgbus.f", toplevel="p6_msgbus",
               test_module="dv.test.mac_blocks.test_msgbus", expect_tests=3)
