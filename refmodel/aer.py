"""Device error signaling and logging, one Function with AER: Figure 6-2 of §6.2.5 as code.

  Aer.error(bit, ...)   an uncorrectable error: `bit` is its position in the Uncorrectable Error Status register
  Aer.correctable(bit)  a correctable error
Both return the message to send ("COR", "NONFATAL", "FATAL") or None and update the registers.
Written from the figure, §6.2.3.2.4 (advisory cases are decided by the caller), §6.2.4.2 (one header is
recorded; First Error Pointer) and Tables 7-135 to 7-140.
"""

from __future__ import annotations

from dataclasses import dataclass, field

UR = 20
ANFE = 13                              # Advisory Non-Fatal Error (Correctable Error Status)
FEP_NONE = 1                           # a reserved status bit
SEVERITY_DEFAULT = 1 << 4 | 1 << 13 | 1 << 17 | 1 << 18
COR_MASK_DEFAULT = 1 << 13


@dataclass
class Aer:
    unc_status: int = 0
    unc_mask: int = 0
    unc_severity: int = SEVERITY_DEFAULT
    cor_status: int = 0
    cor_mask: int = COR_MASK_DEFAULT
    fep: int = FEP_NONE
    header: list[int] = field(default_factory=list)     # DW as logged, [] if the recorded error has no header
    # Device Control and Command
    cere: bool = False
    nere: bool = False
    fere: bool = False
    urre: bool = False
    serr: bool = False
    # Device Status: correctable, non-fatal, fatal error detected, Unsupported Request detected
    dev_status: int = 0

    @property
    def fep_valid(self) -> bool:
        return bool(self.unc_status >> self.fep & 1)

    def clear(self, unc: int = 0, cor: int = 0, dev: int = 0) -> None:
        """Software writes 1 to status bits."""
        was = self.fep_valid
        self.unc_status &= ~unc
        self.cor_status &= ~cor
        self.dev_status &= ~dev
        if was and not self.fep_valid:
            self.fep = FEP_NONE

    def _record(self, bit: int, header: list[int] | None) -> None:
        if not self.fep_valid:
            self.fep = bit
            self.header = list(header or [])

    def correctable(self, bit: int) -> str | None:
        self.dev_status |= 1
        self.cor_status |= 1 << bit
        if self.cor_mask >> bit & 1:
            return None
        return "COR" if self.cere else None

    def error(self, bit: int, advisory: bool = False, header: list[int] | None = None) -> str | None:
        fatal = bool(self.unc_severity >> bit & 1)
        if advisory and not fatal:
            self.dev_status |= 1
            if bit == UR:
                self.dev_status |= 8
            self.cor_status |= 1 << ANFE
            if self.cor_mask >> ANFE & 1:
                return None
            if not self.unc_mask >> bit & 1:
                self._record(bit, header)
            self.unc_status |= 1 << bit
            if bit == UR and not self.urre:
                return None
            return "COR" if self.cere else None
        self.dev_status |= 4 if fatal else 2
        if bit == UR:
            self.dev_status |= 8
        if not self.unc_mask >> bit & 1:
            self._record(bit, header)
        self.unc_status |= 1 << bit
        if self.unc_mask >> bit & 1:
            return None
        if bit == UR and not self.urre and not self.serr:
            return None
        if fatal:
            return "FATAL" if self.serr or self.fere else None
        return "NONFATAL" if self.serr or self.nere else None
