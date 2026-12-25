# PIPE control interface, PHY side (PH4)

Handshakes and message bus of phy_arch.md §4 to §7. Data path: [phy_tx.md](phy_tx.md), [phy_rx.md](phy_rx.md).

## 1. Blocks

| Block | File | One per | Function | PIPE 7.1 |
|---|---|---|---|---|
| `p6_phy_ctrl` | `phy/rtl/ctrl/` | PHY | Reset, power states, receiver detection, rate change | §8.2, §8.3.1, §8.4.1, §8.7 |
| `p6_phy_pipe_regs` | `phy/rtl/pipe/` | Lane | Registers written by the MAC, answers to the MAC | §6.1.4, §7.1 |
| `p6_phy_preset_rom` | `phy/rtl/pipe/` | Lane | Preset index to coefficients | Table 7-17 |
| `p6_msgbus` | `rtl/ctrl/mac/` | Lane | Framing of the message bus; the same block as in the controller | §6.1.4 |

## 2. Rate change

| Step | PHY |
|---|---|
| New `Rate` and `PCLK Rate` | Data path to reset, wait 8 PCLKs and for the message bus |
| `PclkChangeOk` | The MAC moves PCLK and sets `PclkChangeAck` |
| `PclkChangeAck` | The new rate takes effect, `PAM4RestrictedLevels` is cleared, calibration starts |
| Calibration done | Data path out of reset; FS and LF of the new rate go to the MAC |
| MAC has acknowledged them | `PhyStatus` for one PCLK; `PclkChangeOk` drops with its end |
| `PclkChangeAck` drops | Ready for the next command |

| Rule | |
|---|---|
| Rate and PowerDown change together | Rate first, then the power state, one `PhyStatus` each |
| `cal_done_i` | A pulse, from the clock of `cal_go_o` on |
| `abort_o` | PowerDown or RxStandby changed: a running training or evaluation ends |

## 3. Message bus

| Request of the MAC | Answer |
|---|---|
| Transmitter coefficients | Take effect together, 2 PCLKs after the last byte |
| `GetLocalPresetCoefficients` | Table values, inside 128 ns at a PCLK of 1 GHz. At 62.5 MHz the bus itself needs longer; the MAC reads the table ahead of time (PIPE §9.9) |
| `RxEqEval` | `eval_o` until the figure of merit is given |
| `RxEqEval` cleared early | 0 is sent at once; a late result is ignored |
| `RxEqTraining` | `RxEqTrainDone` when the training has ended |

Limits for a new transmitter setting: 256 ns in PIPE §8.6, 128 ns in the equalization sequence of §9. The design meets the shorter one.

## 4. Tests

| Check | Where |
|---|---|
| Registers and answers against a MAC written from §6.1.4 | [`test_phy_pipe_regs.py`](../../dv/test/phy/test_phy_pipe_regs.py) |
| Handshakes with the controller's `p6_pipe_ctrl` and a PCLK that changes; sequences the controller never makes; commands that are not allowed | [`test_phy_ctrl.py`](../../dv/test/phy/test_phy_ctrl.py) |
| `PhyStatus` one clock long, rate changes only after `PclkChangeAck`, data path in reset while PCLK may move (k-induction) | `dv/formal/p6_phy_ctrl.sby` |

## 5. Not built yet

| Item | Where |
|---|---|
| P2 with PCLK removed: the handshake is built, stopping the clock is not tested | PH6 |
