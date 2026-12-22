"""Line rates of the VIP. Codes are those of the PIPE Rate signal (PIPE 7.1).

Line time is counted in units of 3.125 ps, in which every bit time is a whole number, and in ticks of 4 ns (one
Symbol time at 2.5 GT/s), the time base of the link partner."""

from __future__ import annotations

R2G5, R32G, R64G = 0, 4, 5
BIT_UNITS = {R2G5: 128, R32G: 10, R64G: 5}          # 400 ps, 31.25 ps, 15.625 ps (half a PAM4 UI)
TICK_UNITS = 1280
STEP_BITS = {R2G5: 10, R32G: 64, R64G: 64}          # what the link partner handles per step and lane
STEP_TICKS = {r: STEP_BITS[r] * BIT_UNITS[r] / TICK_UNITS for r in BIT_UNITS}       # 1, 0.5, 0.25
NAME = {R2G5: "2.5 GT/s", R32G: "32 GT/s", R64G: "64 GT/s"}


def top_rate(link_speeds: int) -> int:
    """Highest rate of a Supported Link Speeds value (Table 4-25) that the VIP has: 8 and 16 GT/s are not modeled."""
    return {0b10111: R64G, 0b11111: R32G}.get(link_speeds, R2G5)
