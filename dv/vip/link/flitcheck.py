"""VIP flit checker: checks every flit a port sends (the DUT, in block tests) against the Flit Mode
rules, flit by flit. Independent of the RTL; it does not run the retry state machine, it checks what
must be true of each transmitted flit.

Rules checked (section of the PCIe 6.0 spec):
  FC-CRC   the flit passes FEC + CRC (valid flit)                                  §4.2.3.4.2.1, §4.2.3.4.3-4
  FC-RSV   Flit Usage 00b/01b, DLLP Payload Type 0 (this port sends no Optimized_Update_FC)  Table 4-17
  FC-IDLE  outside L0 (Configuration.Idle, Recovery.Idle) only IDLE Flits (all zero); in L0 no
           IDLE Flit                                                               §4.2.3.4.2.1.1, Table 4-16
  FC-SEQ   Sequence Number Handshake: 3 Explicit flits then 1 Ack/Nak, repeated     §4.2.3.4.2.1.2
  FC-EXPL  at most 6 Explicit flits in a row                                        §4.2.3.4.2.1.3
  FC-NAK   Normal Flit Exchange: no Explicit flit after only one or two Nak Flits, unless a replay
           timeout occurred (short_nak_ok)                                         §4.2.3.4.2.1.3
  FC-START (dut_rules) a replay does not start on the third Explicit flit of a group: if that flit is lost,
           the receiver cannot see the jump back. Our design rule (docs/design/link_arch.md §3)
  FC-PRIOR "Prior Flit was Payload" matches the previous flit                       Table 4-17
  FC-NUM   Payload Flit numbers: new flits 1, 2, 3 ... 1023, 1, ... in order; a replayed flit
           repeats an earlier number; NOP Flits with an explicit number carry NEXT_TX - 1  §4.2.3.4.2.1
  FC-DATA  a Payload Flit carries the TLP bytes given for its number (new or replayed)
  FC-ACK   Ack / Nak numbers are 1..1023 and never move backwards                   §4.2.3.4.2.1.4-5
  FC-DLLP  the DLLP matches the Data Link state: Feature DLLP; InitFC1 / InitFC2 in the order P, NP,
           Cpl dedicated then shared; UpdateFC or NOP2 in DL_Active                 §3.3, §3.4.1, Table 3-4
"""

from __future__ import annotations

from refmodel import flit as flitmodel
from refmodel.fields_gen import DllpType, FlitUsage, ReplayCmd

from .flitlink import seq_add, seq_sub

DL_STATES = ("DL_Inactive", "DL_Feature", "FC_INIT1", "FC_INIT2", "DL_Active")


class FlitChecker:
    def __init__(self, name: str = "dut", dut_rules: bool = True) -> None:
        self.name, self.dut_rules = name, dut_rules
        self.errors: list[str] = []
        self.short_nak_ok = False          # set by the test after a replay timeout (Replay Schedule Rule 0)
        self.counts = dict(flits=0, idle=0, payload_new=0, payload_replayed=0, nop=0, acks=0, naks=0,
                           sel_naks=0)
        self.reset()

    def reset(self) -> None:
        """Physical LinkUp went to 0: the port starts over (§3.2.1)."""
        self.tlps: list[bytes] = []        # TLP areas given to the port, in the order it took them
        self.next_new = 1                  # NEXT_TX_FLIT_SEQ_NUM as seen from outside
        self.new_count = 0                 # new Payload Flits since the last reset
        self.last_seq = 1023               # number of the last Payload Flit on the wire
        self.prior_payload = False
        self.consec_expl = 0
        self.nak_run = 0
        self.seq_phase_pos = 0
        self.last_acknak: int | None = None
        self.prev_dllp_kind: int | None = None
        self.prev_dl = ""
        self.in_seq_phase = True

    def _err(self, rule: str, msg: str) -> None:
        if len(self.errors) < 50:
            self.errors.append(f"{self.name} flit {self.counts['flits']}: {rule}: {msg}")

    def took_tlp(self, tlp: bytes) -> None:
        """The port accepted this TLP area for its next new Payload Flit."""
        self.tlps.append(bytes(tlp))

    def check(self, f: bytes, *, in_l0: bool, dl_state: int, normal_phase: bool) -> None:
        """One transmitted flit. dl_state: the sender's DL state (0..4) when it built the flit;
        normal_phase: the sender is in the Normal Flit Exchange Phase."""
        self.counts["flits"] += 1
        chk = flitmodel.check(f)
        d = chk.dlp
        idle = not any(chk.tlp_bytes) and not any(d.values())
        if not chk.valid:
            self._err("FC-CRC", "flit fails FEC / CRC")
            return
        if not in_l0:
            if not idle:
                self._err("FC-IDLE", "non-IDLE Flit before L0")
            self.counts["idle"] += 1
            # an IDLE Flit (Configuration.Idle, Recovery.Idle) is not a Payload Flit and not an Explicit
            # flit; the Sequence Number Handshake starts over after it (§4.2.3.4.2.1.1-2)
            self.prior_payload = False
            self.consec_expl = 0
            self.nak_run = 0
            self.seq_phase_pos = 0
            return
        if idle:
            self._err("FC-IDLE", "IDLE Flit in L0")
            return
        usage, cmd, n = d["flit_usage"], d["replay_cmd"], d["seq_num"]
        if usage not in (FlitUsage.IDLE_OR_NOP, FlitUsage.PAYLOAD) or d["dllp_payload_type"] != 0:
            self._err("FC-RSV", f"usage {usage}, DLLP payload type {d['dllp_payload_type']}, cmd {cmd}")
        if bool(d["prior_flit_payload"]) != self.prior_payload:
            self._err("FC-PRIOR", f"Prior Flit was Payload = {d['prior_flit_payload']}, previous flit "
                                  f"{'was' if self.prior_payload else 'was not'} a Payload Flit")
        payload = usage == FlitUsage.PAYLOAD
        self.prior_payload = payload
        explicit = cmd == ReplayCmd.EXPLICIT_SEQ
        # --- Replay Command pattern
        if not normal_phase:
            want_expl = self.seq_phase_pos < 3
            if explicit != want_expl:
                self._err("FC-SEQ", f"Sequence Number Handshake: flit {self.seq_phase_pos} of the group is "
                                    f"{'Explicit' if explicit else 'Ack/Nak'}")
            self.seq_phase_pos = 0 if self.seq_phase_pos == 3 else self.seq_phase_pos + 1
        self.consec_expl = self.consec_expl + 1 if explicit else 0
        if self.consec_expl > 6:
            self._err("FC-EXPL", f"{self.consec_expl} Explicit flits in a row")
        if explicit and normal_phase and self.nak_run in (1, 2) and not self.short_nak_ok:
            self._err("FC-NAK", f"Explicit flit after {self.nak_run} Nak Flits")
        self.nak_run = self.nak_run + 1 if normal_phase and cmd in (ReplayCmd.STD_NAK, ReplayCmd.SEL_NAK) else 0
        # --- numbers and data
        if payload:
            own = n if explicit else seq_add(self.last_seq, 1)
            if self.dut_rules and explicit and self.consec_expl == 3 and not self.short_nak_ok and \
                    seq_sub(self.last_seq, own) < 511:
                self._err("FC-START", f"replay from {own} starts on the third Explicit flit")
            if own == self.next_new:
                k = self.new_count
                if k >= len(self.tlps):
                    self._err("FC-NUM", f"new Payload Flit {own} but only {len(self.tlps)} TLP areas were taken")
                elif chk.tlp_bytes != self.tlps[k]:
                    self._err("FC-DATA", f"new Payload Flit {own}: TLP bytes differ from area {k}")
                self.counts["payload_new"] += 1
                self.new_count += 1
                self.next_new = seq_add(self.next_new, 1)
            else:
                back = seq_sub(seq_add(self.next_new, -1), own)
                k = self.new_count - 1 - back
                if back > 511 or k < 0:
                    self._err("FC-NUM", f"Payload Flit numbered {own}, next new would be {self.next_new}")
                elif chk.tlp_bytes != self.tlps[k]:
                    self._err("FC-DATA", f"replayed Payload Flit {own}: TLP bytes differ from what was sent")
                self.counts["payload_replayed"] += 1
            self.last_seq = own
        else:
            self.counts["nop"] += 1
            if explicit:
                if n != seq_add(self.next_new, -1):
                    self._err("FC-NUM", f"NOP Flit numbered {n}, expected NEXT_TX - 1 = {seq_add(self.next_new, -1)}")
                self.last_seq = n
        if not explicit:
            self.counts["acks" if cmd == ReplayCmd.ACK else "naks"] += 1
            self.counts["sel_naks"] += int(cmd == ReplayCmd.SEL_NAK)
            if n == 0:
                self._err("FC-ACK", "Ack/Nak with number 0")
            elif self.last_acknak is not None and seq_sub(n, self.last_acknak) > 511:
                self._err("FC-ACK", f"Ack/Nak number went back from {self.last_acknak} to {n}")
            self.last_acknak = n
        # --- DLLP
        self._check_dllp(d["dllp_payload"].to_bytes(4, "big"), dl_state)

    def _check_dllp(self, b: bytes, dl_state: int) -> None:
        st = DL_STATES[dl_state] if dl_state < 5 else str(dl_state)
        if st != self.prev_dl:
            self.prev_dllp_kind = None
            self.prev_dl = st
        kind = b[0] >> 4
        if st == "DL_Feature":
            if b[0] != DllpType.DL_FEATURE:
                self._err("FC-DLLP", f"DL_Feature sends DLLP type {b[0]:02X}h")
        elif st in ("FC_INIT1", "FC_INIT2"):
            base = 0x4 if st == "FC_INIT1" else 0xC
            idx = (kind - base) + (3 if b[0] & 0x08 else 0)
            if not (base <= kind <= base + 2):
                self._err("FC-DLLP", f"{st} sends DLLP type {b[0]:02X}h")
            elif self.prev_dllp_kind is not None and idx != (self.prev_dllp_kind + 1) % 6:
                self._err("FC-DLLP", f"{st}: InitFC {idx} after {self.prev_dllp_kind} (order P, NP, Cpl ded., shared)")
            self.prev_dllp_kind = idx
        elif st == "DL_Active":
            if b[0] != DllpType.NOP2 and not (0x8 <= kind <= 0xA):
                self._err("FC-DLLP", f"DL_Active sends DLLP type {b[0]:02X}h")
        elif st == "DL_Inactive":
            if b[0] != DllpType.NOP2:
                self._err("FC-DLLP", f"DL_Inactive sends DLLP type {b[0]:02X}h")
