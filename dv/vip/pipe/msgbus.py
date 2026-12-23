"""PHY end of the PIPE message bus (PIPE 7.1 §6.1.4) and the PHY registers of phy_arch.md §6, one Lane.

PhyBus moves the bytes: step(m2p) -> p2m once per PCLK. PhyEq gives the registers their meaning: preset table, FS / LF,
TxDeemph, RxEqEval with the figure of merit, PAM4RestrictedLevels. Rules checked here (each problem goes to `err`):

  framing      only write_uncommitted, write_committed, read_completion, write_ack from the MAC; no write while a
               write_committed is not acknowledged; at most 5 writes per group; no gap inside a transaction
  TxDeemph     coefficients that meet §4.2.4.1; written after a change to 32 or 64 GT/s before the Lane transmits
  RxEqEval     only at 32 and 64 GT/s, with RxEqInProgress, after FS / LF of the partner were written, not before the
               partner's new setting has arrived, not while its transmitter changes; cleared only after the figure of
               merit came (or to abort)
  Restricted   PAM4RestrictedLevels = 1 when RxStandby drops after a change to 64 GT/s if the partner sends TS0, and
               while it sends them; 0 for an evaluation at 64 GT/s"""

from __future__ import annotations

import random
from typing import Callable

from ..link.eqtab import PRESET_24, coef_legal
from ..link.rates import R2G5, R32G, R64G

NOP, WR_UNC, WR_COM, READ, RD_CPL, WR_ACK = range(6)
LENGTH = {WR_UNC: 3, WR_COM: 3, RD_CPL: 2, WR_ACK: 1}

# registers (phy_arch.md §6.1, §6.2)
RX_CTL1, RX_CTL3, TX_CM1, TX_C0, TX_CP1, TX_PRESET, TX_FS, TX_LF, TX_CM2 = (
    0x004, 0x006, 0x402, 0x403, 0x404, 0x405, 0x406, 0x407, 0x409)
M_FOM, M_FS32, M_LF32, M_CM1, M_C0, M_CP1, M_CM2, M_FS64, M_LF64 = (
    0x00A, 0x00C, 0x00D, 0x400, 0x401, 0x402, 0x407, 0x408, 0x409)
FS = 24
# LocalPresetIndex -> preset (PIPE Table 7-17; 100010b is not used, phy_arch.md §6.2 note)
PRESET_INDEX = {22 + k: PRESET_24[R32G][k] for k in range(11)}
PRESET_INDEX |= {33: PRESET_24[R64G][0], **{34 + k: PRESET_24[R64G][k] for k in range(1, 11)}}
DEEMPH_NS = 128                 # a new TxDeemph is on the wire


class PhyBus:
    """Bytes of one Lane's message bus, PHY end."""

    def __init__(self, on_write: Callable[[list[tuple[int, int]]], None], err: Callable[[str], None],
                 rng: random.Random) -> None:
        self.on_write, self.err, self.rng = on_write, err, rng
        self.reset()

    def reset(self) -> None:
        self.rx: list[int] = []
        self.group: list[tuple[int, int]] = []
        self.tx: list[int] = []            # bytes of the transaction being sent
        self.queue: list[list[tuple[int, int]]] = []        # write groups to send
        self.burst: list[list[int]] = []   # transactions of the group being sent
        self.wait_ack = False              # our write_committed is not acknowledged yet
        self.ack_in: int | None = None     # PCLKs until our write_ack
        self.quiet = False                 # rate change: the MAC may only acknowledge
        self.active = False                # anything to do in the next PCLK

    @property
    def idle(self) -> bool:
        return not (self.rx or self.group or self.tx or self.queue or self.burst or self.wait_ack or
                    self.ack_in is not None)

    def write(self, regs: list[tuple[int, int]]) -> None:
        """Registers that change together."""
        self.queue.append(regs)
        self.active = True

    def step(self, b: int) -> int:
        if self.rx or b:
            self.rx.append(b)
            cmd = self.rx[0] >> 4
            if cmd not in LENGTH:
                self.err(f"command {cmd:X}h on M2P")
                self.rx = []
            else:
                if len(self.rx) == 1 and cmd in (WR_UNC, WR_COM):
                    if self.ack_in is not None:
                        self.err("a write before the write_ack of the last write_committed")
                    if self.quiet:
                        self.err("a write during a rate change")
                if len(self.rx) == LENGTH[cmd]:
                    r, self.rx = self.rx, []
                    self._done(cmd, r)
        if self.ack_in is not None:
            self.ack_in -= 1
        out = 0
        if self.tx:
            out = self.tx.pop(0)
        elif self.ack_in is not None and self.ack_in <= 0:
            out, self.ack_in = WR_ACK << 4, None
        elif self.burst or (self.queue and not self.wait_ack):
            if not self.burst:
                g = self.queue.pop(0)
                self.burst = [[(WR_COM if k == len(g) - 1 else WR_UNC) << 4 | a >> 8, a & 0xFF, d]
                              for k, (a, d) in enumerate(g)]
            t = self.burst.pop(0)
            self.wait_ack = not self.burst
            out, self.tx = t[0], t[1:]
        self.active = not self.idle
        return out

    def _done(self, cmd: int, r: list[int]) -> None:
        if cmd in (WR_UNC, WR_COM):
            self.group.append(((r[0] & 15) << 8 | r[1], r[2]))
            if len(self.group) > 5:
                self.err("more writes in a group than the buffer holds")
            if cmd == WR_COM:
                g, self.group = self.group, []
                self.ack_in = self.rng.randrange(1, 9)
                self.on_write(g)
        elif cmd == WR_ACK:
            if not self.wait_ack:
                self.err("write_ack without a write")
            self.wait_ack = False
        else:
            self.err("read completion without a read")


class PhyEq:
    """Equalization registers of one Lane. `ch` / `side` / `lane`: the link channel, which holds the settings of every
    transmitter and computes the figure of merit. Time is ch.now (ticks of 4 ns)."""

    def __init__(self, ch, side: str, lane: int, err: Callable[[str], None], rng: random.Random,
                 eval_ns: tuple[int, int] = (200, 1500)) -> None:
        self.ch, self.side, self.lane, self.rng, self.eval_ns = ch, side, lane, rng, eval_ns
        self.err = lambda m: err(f"message bus lane {lane}: {m}")
        self.bus = PhyBus(self._written, self.err, rng)
        self.evals: list[tuple[int, tuple, int, bool]] = []     # (rate, partner's coefficients, FOM, InvalidRequest)
        self.aborted = 0
        self.started = 0
        self.hang: set[int] = set()         # evaluations (by number, from 1) that never finish by themselves
        self.connected = ch.receiver_present(side, lane)
        self.fs = FS * (1 + ch.cfg.seed % 2)    # 24 or 48, the same on all Lanes; LF = FS / 3, presets in the same ratio
        self.lf = self.fs // 3
        self.reset()

    def reset(self) -> None:
        self.bus.reset()
        self.reg: dict[int, int] = {}
        self.rate = R2G5
        self.t_clear = -1e9            # when PAM4RestrictedLevels was cleared
        self.saw_ts0 = False           # the partner has sent TS0 since the rate changed
        self.at_open: bool | None = False   # PAM4RestrictedLevels when RxStandby dropped after the change to 64 GT/s
        self.need_tx = False           # no TxDeemph yet since the rate changed
        self.fslf_ok = False           # the partner's FS and LF were written since the rate changed
        self.timers: list[tuple[float, Callable[[], None]]] = []
        self.eval: tuple | None = None      # (partner's setting at the start)
        self.eval_done = False

    def new_rate(self, rate: int) -> None:
        """A rate change is finished but for PhyStatus: FS / LF of the new rate (phy_arch.md §6.2)."""
        self.rate = rate
        self.reg[RX_CTL1] = self.reg.get(RX_CTL1, 0) & ~4       # cleared by the PHY (PIPE Table 7-6)
        self.fslf_ok = self.saw_ts0 = False
        self.t_clear = -1e9
        self.need_tx = rate != R2G5
        self.at_open = None if rate == R64G else False
        if self.eval is not None:
            self.err("rate change during an evaluation")
        if rate == R32G:
            self.bus.write([(M_FS32, self.fs), (M_LF32, self.lf)])
        elif rate == R64G:
            self.bus.write([(M_FS64, self.fs), (M_LF64, self.lf)])
        if rate != R2G5:
            self.ch.fs_lf[self.side][rate] = (self.fs, self.lf)

    @property
    def restricted(self) -> bool:
        return bool(self.reg.get(RX_CTL1, 0) & 4)

    def step(self, m2p: int) -> int:
        if self.timers:
            due = [t for t in self.timers if t[0] <= self.ch.now]
            if due:
                self.timers = [t for t in self.timers if t[0] > self.ch.now]
                for _, fn in due:
                    fn()
        return self.bus.step(m2p) if m2p or self.bus.active else 0

    def _later(self, ns: float, fn: Callable[[], None]) -> None:
        self.timers.append((self.ch.now + ns / 4, fn))

    def coef(self) -> tuple[int, int, int, int]:
        return tuple(self.reg.get(a, 0) & 0x3F for a in (TX_CM2, TX_CM1, TX_C0, TX_CP1))

    def _written(self, regs: list[tuple[int, int]]) -> None:
        old = dict(self.reg)
        if old.get(RX_CTL1, 0) & 4 and dict(regs).get(RX_CTL1, 4) & 4 == 0:
            self.t_clear = self.ch.now
        self.reg.update(regs)
        addrs = {a for a, _ in regs}
        for a in addrs - {RX_CTL1, RX_CTL3, TX_CM1, TX_C0, TX_CP1, TX_PRESET, TX_FS, TX_LF, TX_CM2}:
            self.err(f"write to register {a:03X}h, which phy_arch.md §6.1 does not have")
        if addrs & {TX_CM1, TX_C0, TX_CP1, TX_CM2} and self.rate != R2G5:
            c = self.coef()
            if not coef_legal(c, self.fs, self.lf) or (self.rate == R32G and c[0]):
                self.err(f"TxDeemph {c} is not legal")
            self.need_tx = False
            ns = self.rng.uniform(20, DEEMPH_NS - 10)
            self._later(ns, lambda: self.connected and self.ch.set_tx_eq(self.side, self.lane, c))
        if TX_PRESET in addrs and self.reg[TX_PRESET] & 0x80:
            c = PRESET_INDEX.get(self.reg[TX_PRESET] & 0x3F)
            if c is None:
                self.err(f"LocalPresetIndex {self.reg[TX_PRESET] & 0x3F}")
            else:
                c = tuple(x * self.fs // FS for x in c)
                # no 128 ns check: the MAC reads the table ahead of time (PIPE §9.9)
                self.bus.write([(M_CM1, c[1]), (M_C0, c[2]), (M_CP1, c[3]), (M_CM2, c[0])])
        if TX_FS in addrs or TX_LF in addrs:
            want = self.ch.peer_fs_lf(self.side, self.rate) if self.connected else None
            got = (self.reg.get(TX_FS, 0), self.reg.get(TX_LF, 0))
            if {TX_FS, TX_LF} <= addrs and got == want:
                self.fslf_ok = True
            else:
                self.err(f"FS / LF {got} written, the partner has {want}")
        if RX_CTL3 in addrs:
            self._eval_ctl(old.get(RX_CTL3, 0), self.reg[RX_CTL3])

    def _eval_ctl(self, old: int, new: int) -> None:
        if new & 1 and not old & 1:
            if self.rate == R2G5 or not self.fslf_ok or not new & 2:
                self.err(f"RxEqEval at Rate {self.rate}, FS/LF known: {self.fslf_ok}, RxEqInProgress: {new >> 1 & 1}")
            if self.eval is not None:
                self.err("RxEqEval before the last evaluation was finished")
            if self.rate == R64G and self.restricted:
                self.err("RxEqEval with PAM4RestrictedLevels = 1")
            self.eval = (self.ch.peer_eq(self.side, self.lane), bool(new & 4 or old & 4))
            if self.connected and self.eval[0][0] + self.ch.delay(self.side, self.lane) > self.ch.now:
                self.err("RxEqEval before the setting asked for is in effect (500 ns + round trip, §4.2.7.4.2.1.3)")
            self.eval_done = False
            self.started += 1
            if self.started in self.hang:
                return
            self._later(self.rng.uniform(*self.eval_ns), self._eval_end)
        elif old & 1 and not new & 1 and self.eval is not None:
            if not self.eval_done:                        # abort: finish at once (PIPE §8.21)
                self.aborted += 1
                self.timers = [t for t in self.timers if t[1] != self._eval_end]
                self.bus.write([(M_FOM, 0)])
            self.eval = None

    def _eval_end(self) -> None:
        start, inv = self.eval
        now = self.ch.peer_eq(self.side, self.lane)
        if now != start:
            self.err(f"the partner's transmitter changed during RxEqEval: {start} -> {now}")
        fom = self.ch.fom(self.side, self.lane, self.rate)
        self.evals.append((self.rate, now[1], fom, inv))
        self.eval_done = True
        self.bus.write([(M_FOM, fom)])

    def check_wire(self, tx_on: bool, rx_open: bool) -> None:
        """Every so often at 32 and 64 GT/s: tx_on = the Lane transmits, rx_open = RxStandby is 0."""
        if tx_on and self.need_tx:
            self.err(f"transmits at Rate {self.rate} without TxDeemph")
            self.need_tx = False
        far = "b" if self.side == "a" else "a"
        t = self.ch.sends_ts0[far]
        self.saw_ts0 |= t is not None
        if self.rate == R64G and rx_open and self.connected:
            # set after PhyStatus and before RxStandby drops, if equalization follows (PIPE Table 7-6)
            if self.at_open is None:
                self.at_open = self.restricted
            if self.saw_ts0 and not self.at_open:
                self.err("PAM4RestrictedLevels was 0 when RxStandby dropped, and the partner sends TS0")
                self.at_open = True            # reported once
            # the MAC clears the bit when it asks the partner to go on to TS1 (PIPE Table 7-6): the partner needs a
            # round trip to do so
            if t is not None and not self.restricted and self.ch.now - max(t, self.t_clear) > 250:
                self.err("the partner sends TS0 and PAM4RestrictedLevels is 0")
            if t is None and self.saw_ts0 and self.restricted and self.ch.now - self.ch.ts0_end[far] > 500:
                self.err("PAM4RestrictedLevels is 1 and no TS0 come")
