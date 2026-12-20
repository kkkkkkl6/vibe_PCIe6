"""pyuvm components of the VIP (same structure as a UVM VIP; see docs/design/vip_arch.md).

ConfigDB keys (set by the env for its children):
  "pipe_if"     PipeIf            the PIPE signal bundle
  "channel"     LinkChannel       the link channel
  "link_cfg"    LinkConfig        configuration of a link partner component
  "is_active"   bool              PipePhyAgent: drive the PHY side (True) or only monitor (False)
"""

from __future__ import annotations

from pyuvm import ConfigDB, UVMConfigItemNotFound, uvm_agent, uvm_analysis_port, uvm_component, uvm_monitor

from ..link.channel import DirectPort
from ..link.partner import LinkPartner
from .mac_adapter import PipeMacAdapter, PipeMacPort
from .monitor import PipeMonitor
from .phy_model import PipePhyModel


class PipeMonitorComp(uvm_monitor):
    """Wraps PipeMonitor; every PipeEvent goes out on the analysis port `ap`."""

    def build_phase(self):
        self.ap = uvm_analysis_port("ap", self)
        self.mon = PipeMonitor(ConfigDB().get(self, "", "pipe_if"))
        self.mon.listeners.append(self.ap.write)

    async def run_phase(self):
        await self.mon.run()


class PipePhyDriverComp(uvm_component):
    """Active part of the PHY agent: the PIPE PHY model."""

    def build_phase(self):
        self.model = PipePhyModel(ConfigDB().get(self, "", "pipe_if"), ConfigDB().get(self, "", "channel"), "a")

    async def run_phase(self):
        await self.model.run()


class PipePhyAgent(uvm_agent):
    """PIPE agent on the PHY side. Active: plays the PHY for the MAC (the DUT from M5 on).
    Passive: monitor only."""

    def build_phase(self):
        try:
            self.active = ConfigDB().get(self, "", "is_active")
        except UVMConfigItemNotFound:
            self.active = True
        self.monitor = PipeMonitorComp("monitor", self)
        self.driver = PipePhyDriverComp("driver", self) if self.active else None


class LinkPartnerComp(uvm_component):
    """VIP link partner at the far end of the channel (side b). It runs whenever the PHY side
    moves line time forward (channel.advance)."""

    def build_phase(self):
        cfg = ConfigDB().get(self, "", "link_cfg")
        ch = ConfigDB().get(self, "", "channel")
        self.partner = LinkPartner(cfg, DirectPort(ch, "b", cfg.num_lanes))
        ch.add_listener(self._advance)

    def _advance(self, nbits: int) -> None:
        for _ in range(nbits // 10):
            self.partner.tick()


class PipeMacComp(uvm_component):
    """VIP link partner driving the MAC side of PIPE (stand-in for the controller in M4)."""

    def build_phase(self):
        cfg = ConfigDB().get(self, "", "link_cfg")
        pif = ConfigDB().get(self, "", "pipe_if")
        self.port = PipeMacPort(pif.num_lanes)
        self.partner = LinkPartner(cfg, self.port)
        self.adapter = PipeMacAdapter(pif, self.partner, self.port)

    async def run_phase(self):
        await self.adapter.run()
