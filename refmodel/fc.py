"""Flow-control credit accounting for one credit type of one VC (PCIe 6.0 §2.6.1).

Counters wrap modulo 2^[Field Size] (Table 2-47: 8/10/12 bits for headers, 12/14/16 for data,
depending on the scale factor). The transmitter gate and the receiver overflow check are the
spec's modulo comparisons (Equations 2-11 and 2-14), so they keep working across wrap-around.

Flit Mode shared credits (SharedTx / SharedRx) follow §2.6.1 for one VC, not merged: the
transmitter takes credits in blocks of 4, and the next TLP of the same type uses what is left of the
block. The receiver repeats the same block math on the TLPs it frees (in the order received) and
releases exactly the blocks the transmitter took for them, so released credits are always multiples
of 4 and both sides agree. A block can be released while the transmitter still holds its unused part,
so a receiver can briefly hold up to BLOCK - 1 credits more than it advertised: receive buffers get
that much extra room (RX_SLACK). Releasing only after 4 credits were freed can deadlock instead: the
transmitter may need a new block while the receiver waits for the rest of the old one.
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


# ----------------------------------------------------------------------------- Flit Mode shared credits

BLOCK = 4             # credit block in Flit Mode, shared credits not merged (§2.6.1)
RX_SLACK = BLOCK - 1  # extra receive buffer room per credit type


def block_charge(rem: int, need: int, block: int = BLOCK) -> tuple[int, int]:
    """Credits taken from the shared pool for a TLP that needs `need` credits of one type, when `rem`
    credits are left over from the last block. Returns (charged, new_rem)."""
    if need <= rem:
        return 0, rem - need
    short = need - rem
    charged = -(-short // block) * block
    return charged, charged - short


@dataclass
class SharedTx:
    """Transmitter side of one shared credit type: SHARED_CREDITS_CONSUMED, SHARED_CREDIT_LIMIT
    (one VC, so the SUM_ values of Equations 2-3 and 2-6 are these) and the unused part of the block."""
    field_size: int
    infinite: bool = False
    consumed: int = 0
    limit: int = 0
    rem: int = 0

    @property
    def _mod(self) -> int:
        return 1 << self.field_size

    def init_limit(self, advertised: int, infinite: bool | None = None) -> None:
        """FC init. A shared type is infinite when advertised as scale 00b / value 0 (Table 3-2 row 3);
        callers that know the scale pass `infinite`, otherwise value 0 means infinite."""
        self.infinite = advertised == 0 if infinite is None else infinite
        self.limit = advertised % self._mod
        self.consumed = 0
        self.rem = 0

    def update_limit(self, value: int) -> None:
        if not self.infinite:
            self.limit = value % self._mod

    def can_send(self, need: int) -> bool:
        """Shared Transmitter Gate (Equation 2-8) on the credits this TLP would take."""
        if self.infinite:
            return True
        charged, _ = block_charge(self.rem, need)
        if charged == 0:
            return True
        required = (self.consumed + charged) % self._mod                      # Equation 2-7
        return (self.limit - required) % self._mod <= self._mod // 2

    def consume(self, need: int) -> int:
        """Take the credits for one TLP; returns how many were charged to the pool."""
        if not self.can_send(need):
            raise RuntimeError("TLP sent without enough shared credits")
        if self.infinite:
            return 0
        charged, self.rem = block_charge(self.rem, need)
        self.consumed = (self.consumed + charged) % self._mod
        return charged


@dataclass
class SharedRx:
    """Receiver side of one shared credit type: CREDITS_ALLOCATED, CREDITS_RECEIVED, and the
    transmitter's block state repeated over the freed TLPs."""
    field_size: int
    allocated: int = 0
    received: int = 0
    rem: int = 0

    @property
    def _mod(self) -> int:
        return 1 << self.field_size

    def init(self, buffer_credits: int) -> int:
        self.allocated = buffer_credits % self._mod
        self.received = 0
        self.rem = 0
        return self.allocated

    def receive(self, credits: int) -> bool:
        """Count a received TLP. False = Receiver Overflow (Equation 2-14); the TLP is then dropped
        and not counted."""
        new = (self.received + credits) % self._mod
        if (self.allocated - new) % self._mod >= self._mod // 2:
            return False
        self.received = new
        return True

    def free(self, credits: int) -> int:
        """Buffer space of a TLP freed (TLPs are freed in the order received); returns the
        CREDITS_ALLOCATED value to advertise."""
        charged, self.rem = block_charge(self.rem, credits)
        self.allocated = (self.allocated + charged) % self._mod
        return self.allocated
