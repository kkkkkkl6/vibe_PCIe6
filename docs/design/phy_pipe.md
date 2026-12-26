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
| `abort_o` | One per Lane. PowerDown, or RxStandby of the Lane, changed: a running training or evaluation ends, and the MAC gets its acknowledgment at once (PIPE 7.1 Table 6-5). For a new PowerDown it is sent before `PhyStatus`, because the MAC may stop PCLK in P2 after that |

## 3. Message bus

| Request of the MAC | Answer |
|---|---|
| Transmitter coefficients | Take effect together, 2 PCLKs after the last byte |
| `GetLocalPresetCoefficients` | Table values, inside 128 ns at a PCLK of 1 GHz. At 62.5 MHz the bus itself needs longer; the MAC reads the table ahead of time (PIPE §9.9) |
| `RxEqEval` | `eval_o` until the figure of merit is given |
| `RxEqEval` cleared early, or an abort | 0 is sent at once; a late result is ignored |
| `RxEqTraining` | `RxEqTrainDone` when the training has ended, also by an abort |

Limits for a new transmitter setting: 256 ns in PIPE §8.6, 128 ns in the equalization sequence of §9. The design meets the shorter one.

## 4. Tests

| Check | Where |
|---|---|
| Registers and answers against a MAC written from §6.1.4 | [`test_phy_pipe_regs.py`](../../dv/test/phy/test_phy_pipe_regs.py) |
| Handshakes with the controller's `p6_pipe_ctrl` and a PCLK that changes; sequences the controller never makes; commands that are not allowed | [`test_phy_ctrl.py`](../../dv/test/phy/test_phy_ctrl.py) |
| Whole digital PHY, two Lanes: PowerDown and RxStandby changes at any time during RxEqEval and RxEqTraining, with other bus traffic and late answers: one acknowledgment each, before `PhyStatus`; PCLK stopped in P2 after `PhyStatus` and started again; the calibration ends with the last Lane; RxElecIdle | [`test_phy_handshakes.py`](../../dv/test/phy/test_phy_handshakes.py) |
| `PhyStatus` one clock long, rate changes only after `PclkChangeAck`, data path in reset while PCLK may move; every step is taken when its condition holds; `RxStatus` of a detection (k-induction) | `dv/formal/p6_phy_ctrl.sby` |
| Every `RxEqTraining` and `RxEqEval` gets exactly one acknowledgment, also with an abort in any clock from the one after its last byte on; `PhyStatus` for a new PowerDown comes after it, and always comes if the MAC sends `write_ack` (k-induction; `POWER_WAIT` must be 2 or more) | `dv/formal/p6_phy_ack.sby` |
| Writes of a group take effect together; one `write_ack` for each committed write; one figure of merit for each evaluation, if the MAC waits for the answer to the one before (k-induction) | `dv/formal/p6_phy_pipe_regs.sby` |

## 5. Not built yet

| Item | Where |
|---|---|
| P2 with PCLK removed: the handshake is built and tested with a PCLK that stops (`random_aborts`); the clock generator that stops it, and the way back over the link, are not | Later ([full_link.md](full_link.md) §4) |
