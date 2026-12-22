"""Run two link partners against each other through a channel, without a simulator.
Used by the VIP self-tests and handy for debugging the LTSSM on its own."""

from __future__ import annotations

from dataclasses import dataclass

from .channel import ChannelConfig, DirectPort, LinkChannel
from .config import LinkConfig
from .partner import L0, LinkPartner


@dataclass
class LinkPair:
    a: LinkPartner
    b: LinkPartner
    channel: LinkChannel

    @staticmethod
    def build(cfg_a: LinkConfig, cfg_b: LinkConfig, ch_cfg: ChannelConfig) -> "LinkPair":
        ch = LinkChannel(ch_cfg)
        a = LinkPartner(cfg_a, DirectPort(ch, "a", cfg_a.num_lanes))
        b = LinkPartner(cfg_b, DirectPort(ch, "b", cfg_b.num_lanes))
        return LinkPair(a, b, ch)

    def tick(self) -> None:
        self.channel.now += 1
        self.a.advance(1)
        self.b.advance(1)

    def run_to_l0(self, max_ticks: int = 400_000) -> int:
        """Tick until both ends are in L0. Returns the tick count; raises on timeout."""
        for _ in range(max_ticks):
            self.tick()
            if self.a.state == L0 and self.b.state == L0:
                return int(self.a.t)
        raise TimeoutError(f"no L0 after {max_ticks} ticks: a={self.a.state} b={self.b.state}\n"
                           f"a warnings: {self.a.warnings[-5:]}\nb warnings: {self.b.warnings[-5:]}")

    def run(self, ticks: int) -> None:
        for _ in range(ticks):
            self.tick()

    def check_lane_maps(self) -> None:
        """Each wire must carry the same logical lane number at both ends."""
        assert self.a.width == self.b.width, (self.a.width, self.b.width)
        for pa, lg in self.a.logical.items():
            pb = self.channel.b_lane(pa)
            assert pb is not None and self.b.logical.get(pb) == lg, \
                f"a lane {pa} (logical {lg}) <-> b lane {pb} (logical {self.b.logical.get(pb)})"
