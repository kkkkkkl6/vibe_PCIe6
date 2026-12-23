"""Configuration of a VIP link partner."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum

from refmodel.fields_gen import LinkSpeeds

TICKS_PER_US = 250  # one tick = one Symbol time = 4 ns at 2.5 GT/s

# LTSSM timeouts in microseconds: spec values (§4.2.7) and short ones for simulation ("fast sim",
# the same idea as the fast-sim timer mode of commercial PCIe VIPs and controllers).
SPEC_TIMEOUTS_US = {
    "detect_quiet": 12_000,    # Detect.Quiet → Detect.Active
    "detect_retry": 12_000,    # Detect.Active: wait before the second receiver detection
    "polling_active": 24_000,
    "polling_config": 48_000,
    "cfg_lw_start": 24_000,    # Configuration.Linkwidth.Start
    "cfg_2ms": 2_000,          # other Configuration substates, Recovery.Idle, Hot Reset
    "rcv_lock": 24_000,        # Recovery.RcvrLock
    "rcv_cfg": 48_000,         # Recovery.RcvrCfg
    "rcv_speed": 48_000,       # Recovery.Speed
    "ei_infer": 128,           # L0: Electrical Idle inferred (§4.2.5.4)
    "rcv_eq_ts2": 1_000,       # Recovery.RcvrCfg: EQ TS2 on some Lanes only (§4.2.7.4.4 iii)
    "eq_12": 12_000,           # Recovery.Equalization, phase limits (§4.2.7.4.2)
    "eq_24": 24_000,
    "eq_32": 32_000,
    "eq_48": 48_000,
    "eq_64": 64_000,
}
FAST_TIMEOUTS_US = {
    "detect_quiet": 2,
    "detect_retry": 2,
    "polling_active": 200,     # must stay longer than 1024 TS1 (66 µs) + SKPs
    "polling_config": 400,
    "cfg_lw_start": 200,
    "cfg_2ms": 40,
    "rcv_lock": 200,
    "rcv_cfg": 400,
    "rcv_speed": 400,
    "ei_infer": 16,
    "rcv_eq_ts2": 20,
    "eq_12": 100,
    "eq_24": 200,
    "eq_32": 268,
    "eq_48": 400,
    "eq_64": 536,
}


class Role(str, Enum):
    DOWNSTREAM = "DSP"   # Downstream Port: Root Port / Switch DSP; picks Link and Lane numbers
    UPSTREAM = "USP"     # Upstream Port: Endpoint / Switch USP


@dataclass
class LinkConfig:
    role: Role
    num_lanes: int = 1
    name: str = ""
    flit_mode: bool = True                   # advertise Flit Mode Supported (TS symbol 4 bit 0)
    link_speeds: int = LinkSpeeds.UPTO_64G   # advertised Supported Link Speeds
    enh_link: int = 0b10                     # Enhanced Link Behavior Control sent when 32 GT/s or more is
                                             # advertised (Table 4-25): 10b No Equalization Needed, 01b Equalization
                                             # Bypass to Highest NRZ Rate, 00b full EQ
    eq_auto: bool = True                     # Downstream Port: start the speed changes for equalization (§4.2.4)
    eq_fs: int = 48                          # FS of the transmitters, a multiple of 24; LF = FS / 3
    eq_precode: tuple[bool, bool] = (False, False)       # ask the partner for precoding at (32, 64) GT/s
    eq_usp_ts2: bool = True                  # Upstream Port: EQ TS2 with a preset for the Downstream Port
    eq_partner_preset: int | None = None     # preset given in EQ TS2; None: random on each Lane
    eq_requests: int = 4                     # presets tried on each Lane
    eq_special: bool = True                  # ... and coefficients, and requests that must be rejected
    eq_reject: tuple[int, ...] = ()          # presets this transmitter does not support
    eq_mute: bool = False                    # its answers fit no request: the other side runs into its time limit
    eq_answer_ticks: int = 2_000             # longest wait for the answer to a request
    eq_seed: int = 1
    l0p: bool = True                         # advertise the L0p Capability (TS2 of Configuration.Complete)
    link_number: int = 0                     # Downstream Port only
    lane_reversal: bool = True               # optional lane reversal supported (§4.2.5.11)
    fast_sim: bool = True
    ts1_polling: int = 1024                  # TS1 to send in Polling.Active (spec: 1024)
    skp_interval: int = 1180                 # Symbol times between SKP Ordered Sets (1180-1538)
    settle_ticks: int = 64                   # wait for late lanes before a width decision (§4.2.7.3.1)
    max_deskew: int = 8                      # Symbol times the receiver can deskew (spec: 20 ns = 5)
    widths: tuple[int, ...] = (1, 2, 4, 8, 16)
    timeouts_us: dict[str, int] = field(default_factory=dict)  # overrides

    def __post_init__(self) -> None:
        if not self.name:
            self.name = self.role.value
        base = FAST_TIMEOUTS_US if self.fast_sim else SPEC_TIMEOUTS_US
        self.timeouts_us = {**base, **self.timeouts_us}

    def ticks(self, timer: str) -> int:
        return self.timeouts_us[timer] * TICKS_PER_US

    @property
    def valid_widths(self) -> list[int]:
        return sorted((w for w in self.widths if w <= self.num_lanes), reverse=True)
