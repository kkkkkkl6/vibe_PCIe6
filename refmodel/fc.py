"""Flow-control credit accounting for one credit type of one VC (PCIe 6.0 §2.6.1).

Counters wrap modulo 2^[Field Size] (Table 2-47: 8/10/12 bits for headers, 12/14/16 for data,
depending on the scale factor). The transmitter gate and the receiver overflow check are the
spec's modulo comparisons (Equations 2-11 and 2-14), so they keep working across wrap-around.

Shared Flow Control (Flit Mode shared pools, 4/8-credit granularity, Equations 2-2 to 2-9) is added
with the Data Link Layer work in M6.
"""

from __future__ import annotations

from dataclasses import dataclass

DATA_CREDIT_DW = 4  # one data credit = 4 DW (16 bytes)

FIELD_SIZE = {  # (header, data) field size by scale factor (Table 2-47)
    "none": (8, 12), 0: (8, 12), 1: (8, 12), 2: (10, 14), 3: (12, 16),
}


def credits_for(payload_dw: int) -> tuple[int, int]:
    """(header credits, data credits) consumed by one TLP."""
    return 1, -(-payload_dw // DATA_CREDIT_DW)


@dataclass
class TxCredits:
    """Transmitter side: CREDITS_CONSUMED and CREDIT_LIMIT for one credit type."""
    field_size: int
    infinite: bool = False
    consumed: int = 0
    limit: int = 0

    @property
    def _mod(self) -> int:
        return 1 << self.field_size

    def init_limit(self, advertised: int) -> None:
        """FC init: the advertised value 0 means infinite (§3.4)."""
        self.infinite = advertised == 0
        self.limit = advertised % self._mod
        self.consumed = 0

    def update_limit(self, value: int) -> None:
        """UpdateFC: the receiver reports its new CREDITS_ALLOCATED value."""
        if not self.infinite:
            self.limit = value % self._mod

    def can_send(self, needed: int) -> bool:
        """Transmitter gate (Equation 2-11), unsigned modulo arithmetic."""
        if self.infinite or needed == 0:
            return True
        cumulative = (self.consumed + needed) % self._mod
        return (self.limit - cumulative) % self._mod <= self._mod // 2

    def consume(self, needed: int) -> None:
        if not self.can_send(needed):
            raise RuntimeError("TLP sent without enough credits")
        self.consumed = (self.consumed + needed) % self._mod


@dataclass
class RxCredits:
    """Receiver side: CREDITS_ALLOCATED and CREDITS_RECEIVED for one credit type."""
    field_size: int
    allocated: int = 0
    received: int = 0

    @property
    def _mod(self) -> int:
        return 1 << self.field_size

    def init(self, buffer_credits: int) -> int:
        """Set the initial allocation; returns the value to advertise in InitFC."""
        self.allocated = buffer_credits % self._mod
        self.received = 0
        return self.allocated

    def receive(self, credits: int) -> bool:
        """Count a received TLP. Returns False on Receiver Overflow (Equation 2-14)."""
        self.received = (self.received + credits) % self._mod
        return (self.allocated - self.received) % self._mod < self._mod // 2

    def release(self, credits: int) -> int:
        """Buffer space freed: returns the new CREDITS_ALLOCATED to send in UpdateFC."""
        self.allocated = (self.allocated + credits) % self._mod
        return self.allocated
