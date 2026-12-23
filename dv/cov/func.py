"""Functional coverage: the protocol cases that the tests must make happen (docs/FLOW.md, coverage).

POINTS is the list. The VIP and the tests report a case with hit(point, bin); a case that is not in the list is an error,
so nothing is counted under a wrong name. Counting is on only inside a simulation started with COV=1 (run_cocotb sets
P6_FUNC_COV); each run writes one JSON file, and scripts/coverage.py adds them up.

rx = towards the DUT, tx = sent by the DUT."""

from __future__ import annotations

import json
import os
import uuid
from itertools import product
from pathlib import Path

from refmodel import fields
from refmodel import tlp as tlpmod

RATE = {0: "2.5", 4: "32", 5: "64"}
ERR = {4: "data_link_protocol", 12: "poisoned", 13: "flow_control_protocol", 14: "completion_timeout",
       16: "unexpected_completion", 17: "receiver_overflow", 18: "malformed", 20: "unsupported_request"}
COR = {0: "receiver_error", 8: "replay_num_rollover", 12: "replay_timer_timeout"}
RX_MSG = {0x00: "unlock", 0x14: "pm_active_state_nak", 0x19: "pme_turn_off", 0x50: "slot_power", 0x7E: "vendor_type0",
          0x7F: "vendor_type1"}
IGNORED = (0x40, 0x41, 0x43, 0x44, 0x45, 0x47, 0x48)            # Ignored Messages (§2.2.8.7)
TX_MSG = {0x18: "pm_pme", 0x1B: "pme_to_ack", 0x20: "assert_inta", 0x24: "deassert_inta", 0x30: "err_cor",
          0x31: "err_nonfatal", 0x33: "err_fatal", 0x7F: "drs"}
CAPS = [(0x000, "header"), (0x040, "pm"), (0x050, "pcie"), (0x090, "msi"), (0x0B0, "msix"), (0x100, "aer"),
        (0x160, "secondary"), (0x190, "phy32"), (0x1C0, "phy64"), (0x1E0, "flit_log"), (0x220, "device3"),
        (0x230, "margining")]


def _x(*lists) -> list[str]:
    return ["/".join(t) for t in product(*lists)]


SIZES = ["1", "2-16", "17-127", "max"]
POINTS: dict[str, tuple[str, list[str]]] = {
    "rx_type": ("TLP types received (Table 2-5)", ["MRD32", "MRD64", "MWR32", "MWR64", "CFGRD0", "CFGWR0", "CPL", "CPLD", "MSG",
                                                   "MSGD", "IO", "CFG1", "ATOMIC", "DMWR", "MRDLK", "CPLLK", "RESERVED"]),
    "tx_type": ("TLP types sent", ["MRD32", "MRD64", "MWR32", "MWR64", "CPL", "CPLD", "MSG"]),
    "rx_write_dw": ("Payload of received writes; max = Max_Payload_Size", SIZES),
    "tx_write_dw": ("Payload of sent writes", SIZES),
    "rx_read_dw": ("Length of received reads; 1024 DW = 4 KB", ["0 bytes", "1", "2-16", "17-127", "128-1023", "1024"]),
    "tx_read_dw": ("Length of sent reads; max = Max_Read_Request_Size", SIZES),
    "rx_be": ("Byte enables of received memory requests", ["all", "first", "last", "both", "with gaps"]),
    "tx_be": ("Byte enables of sent memory requests", ["all", "first", "last", "both"]),
    "tx_tag": ("Tags of sent reads", ["0-31", "32-255", "256-1023", "1024 and up"]),
    "rx_tag": ("Tags of received reads", ["0-31", "32-255", "256-1023", "1024 and up"]),
    "rx_cpl": ("Completions of the application's reads", ["one", "first of several", "middle", "last", "UR", "CA", "poisoned"]),
    "tx_cpl": ("Completions sent", ["one", "first of several", "middle", "last", "UR"]),
    "rx_segment": ("Requester Segment of received reads (§2.2.1.2)", ["none", "same", "other"]),
    "rx_poison": ("Poisoned TLPs received (§2.7.2.1)", ["MWR", "CFGWR0", "CPLD"]),
    "rx_msg": ("Messages received (Table F-1)", list(RX_MSG.values()) + ["ignored", "other"]),
    "tx_msg": ("Messages sent", list(TX_MSG.values())),
    "cfg_access": ("Configuration space over the link", _x([n for _, n in CAPS], ["read", "write"])),
    "error": ("Errors and what is reported (Figure 6-2); none: masked or not enabled",
              _x(ERR.values(), ["none", "ERR_NONFATAL", "ERR_FATAL"]) + _x(COR.values(), ["none", "ERR_COR"])
              + _x([ERR[b] for b in (12, 14, 16, 18, 20)], ["ERR_COR (advisory)"])),
    "width": ("L0 at each rate and width", _x(RATE.values(), ["x1", "x2", "x4", "x8", "x16"])),
    "flit": ("Flit retry (§4.2.3.4.2), seen by the link partner",
             ["replays", "sel_replays", "tx_naks", "tx_sel_naks", "rx_naks", "rx_sel_naks", "duplicates", "stored",
              "replay_timeouts", "rollovers", "dut_seq_timeout", "idle_handshakes", "sel_to_std"]),
    "ltssm": ("Link events", ["recoveries", "hot_resets", "speed_changes", "eq_runs", "framing_errors", "polarity_flips",
                              "deskews"]),
    "l0p": ("Width changes inside L0 (§4.2.6.7)",
            _x(["32", "64"], ["x1", "x2", "x4"], ["down", "up"], ["dut asks", "partner asks"])),
    "l0p_event": ("L0p negotiation", ["naks_tx", "naks_rx", "retries", "abandoned", "lost_races", "won_races",
                                      "implied_acks", "train_timeouts"]),
    "pm": ("Low power, at each rate (§5.3.2.1, §5.4.1.3.1)", _x(RATE.values(), ["aspm", "pm", "l23", "l1", "l2"])),
    "pm_event": ("Power management", ["naks", "wakes"]),
    "interrupt": ("Interrupts (§6.1.4, §2.2.8.1)", ["inta_assert", "inta_deassert", "msi", "msix", "masked", "dropped",
                                                    "waits for bme"]),
}
# x4 goes up from nothing narrower than x1 and x2: "x4/up" is a change that ends at x4, "x4/down" cannot end there on x4
POINTS["l0p"][1][:] = [b for b in POINTS["l0p"][1] if not (b.split("/")[1:3] in (["x4", "down"], ["x1", "up"]))]

_ON = os.environ.get("P6_FUNC_COV")
_BINS = {p: set(b) for p, (_, b) in POINTS.items()}
_hits: dict[str, int] = {}
_file = Path(_ON or ".") / f"func.{uuid.uuid4().hex[:10]}.json"


def hit(point: str, b: str) -> None:
    if not _ON:
        return
    if b not in _BINS[point]:
        raise KeyError(f"functional coverage: {b!r} is not a case of {point}")
    k = f"{point}|{b}"
    if k not in _hits:                       # written at each new case: a simulation may end without a clean exit
        _hits[k] = 1
        _file.write_text(json.dumps(_hits), encoding="utf-8")


class Stats(dict):
    """A dictionary of counters of the VIP. An increment of a counter that is a case of `point` is reported."""

    def __init__(self, point: str, values: dict, prefix=None) -> None:
        super().__init__(values)
        self._point, self._prefix = point, prefix

    def __setitem__(self, k, v) -> None:
        if _ON and v > self.get(k, 0):
            b = f"{self._prefix()}/{k}" if self._prefix and f"{self._prefix()}/{k}" in _BINS[self._point] else k
            if b in _BINS[self._point]:
                hit(self._point, b)
        super().__setitem__(k, v)


def error(bit: int, message: str | None, correctable: bool = False, advisory: bool = False) -> None:
    """One error, and the message that the model expects for it."""
    if correctable:
        if bit in COR:
            hit("error", f"{COR[bit]}/{'ERR_COR' if message else 'none'}")
    elif message == "COR":
        hit("error", f"{ERR[bit]}/ERR_COR (advisory)")
    else:
        hit("error", f"{ERR[bit]}/{'ERR_' + message if message else 'none'}")


def _size(n: int, top: int) -> str:
    return "1" if n == 1 else "max" if n >= top else "2-16" if n <= 16 else "17-127"


def tlp(d: str, b: bytes, *, mps: int = 128, mrrs: int = 128, segment: int | None = None) -> None:
    """One TLP; d = "rx" or "tx". mps and mrrs in DW."""
    if not _ON:
        return
    while tlpmod.is_prefix_type(b[0]):
        b = b[4:]
    info, d0 = fields.tlp_type_info(b[0]), fields.unpack("tlp_dw0", b[:4])
    name, n = info["name"], d0["length"] or 1024
    kind = ("RESERVED" if not info["defined"] else "MSGD" if name.startswith("MSGD") else "MSG" if name.startswith("MSG")
            else "IO" if name.startswith("IO") else "CFG1" if name.endswith("1") and name.startswith("CFG")
            else "DMWR" if name.startswith("DMWR") else "MRDLK" if name.startswith("MRDLK")
            else "CPLLK" if name in ("CPLLK", "CPLDLK") else "ATOMIC" if name[:4] in ("CAS3", "CAS6", "SWAP", "FETC") else name)
    if d == "tx" and kind == "CPLLK":
        return                                # the answer to a MRDLK: counted there
    hit(f"{d}_type", kind)
    if kind == "RESERVED":
        return
    ep = b[6] >> 7
    if d == "rx" and ep and kind in ("MWR32", "MWR64", "CFGWR0", "CPLD"):
        hit("rx_poison", kind.rstrip("3264"))
    if kind in ("MRD32", "MRD64", "MWR32", "MWR64"):
        hw = 4 * info["hdr_dw"]
        fbe, lbe = 0xF, 0xF if n > 1 else 0
        if d0["ohc"] & 1:
            a1 = fields.unpack("ohc_a1", b[hw:hw + 4])
            fbe, lbe = a1["first_be"], a1["last_be"]
        if kind.startswith("MWR"):
            if n <= mps:
                hit(f"{d}_write_dw", _size(n, mps))
        elif d == "tx":
            hit("tx_read_dw", _size(n, mrrs))
        else:
            hit("rx_read_dw", "0 bytes" if n == 1 and not fbe else "1" if n == 1 else "2-16" if n <= 16 else "17-127"
                if n < 128 else "1024" if n == 1024 else "128-1023")
        gaps = any("01" in f"{x:04b}".strip("0") for x in (fbe, lbe)) and "0" in f"{fbe:04b}".strip("0") + f"{lbe:04b}".strip("0")
        be = "with gaps" if gaps and d == "rx" else "both" if fbe != 0xF and n > 1 and lbe != 0xF else \
            "first" if fbe != 0xF else "last" if n > 1 and lbe != 0xF else "all"
        hit(f"{d}_be", be)
        if kind.startswith("MRD"):
            tag = fields.unpack("tlp_mem64" if kind.endswith("64") else "tlp_mem32", b[:hw])["tag"]
            hit(f"{d}_tag", "0-31" if tag < 32 else "32-255" if tag < 256 else "256-1023" if tag < 1024 else "1024 and up")
            if d == "rx":
                seg = b[hw + 4 * (d0["ohc"] & 1)] if d0["ohc"] & 4 else None
                hit("rx_segment", "none" if seg is None else "same" if seg == segment else "other")
    elif kind in ("CPL", "CPLD"):
        h = fields.unpack("tlp_cpl", b[:4 * info["hdr_dw"]])
        st, lo = 0, 0
        if d0["ohc"] & 1:
            a5 = fields.unpack("ohc_a5", b[4 * info["hdr_dw"]:][:4])
            st, lo = a5["cpl_status"], a5["lower_addr_lo"]
        if d == "rx" and ep:
            hit("rx_cpl", "poisoned")
        if st:
            c = {1: "UR", 4: "CA"}.get(st)
            if c and not (d == "tx" and c == "CA"):
                hit(f"{d}_cpl", c)
        elif kind == "CPLD":
            left, here = h["byte_count"] or 4096, 4 * n - lo
            if left <= here:
                hit(f"{d}_cpl", "last" if h["tag"] in _parts[d] else "one")
                _parts[d].discard(h["tag"])
            else:
                hit(f"{d}_cpl", "middle" if h["tag"] in _parts[d] else "first of several")
                _parts[d].add(h["tag"])
    elif kind in ("MSG", "MSGD"):
        code = fields.unpack("tlp_msg", b[:4 * info["hdr_dw"]])["msg_code"]
        if d == "tx":
            hit("tx_msg", TX_MSG[code])
        else:
            hit("rx_msg", RX_MSG.get(code) or ("ignored" if code in IGNORED else "other"))


_parts: dict[str, set] = {"rx": set(), "tx": set()}


def cfg(offset: int, write: bool) -> None:
    name = [n for o, n in CAPS if o <= offset][-1]
    hit("cfg_access", f"{name}/{'write' if write else 'read'}")


def write_empty(out: Path) -> None:
    """The list of all cases with no hits, so that scripts/coverage.py knows them."""
    (out / "func.all.json").write_text(json.dumps({f"{p}|{b}": 0 for p, (_, bins) in POINTS.items() for b in bins}),
                                       encoding="utf-8")
