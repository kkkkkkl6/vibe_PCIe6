# PHY registers (PH4)

One block of registers per Lane: settings and commands for the receiver, and its status. The firmware uses them (PH5); until then the testbench does. Definition: [`defs/regs/phy_csr.rdl`](../../defs/regs/phy_csr.rdl) (SystemRDL, the only source). `make gen` writes the RTL to `phy/rtl/csr/gen/`; [`dv/phy/csr.py`](../../dv/phy/csr.py) reads the same file for the tests.

## 1. Blocks

| Block | Function |
|---|---|
| `phy_csr` | Generated registers, in the register clock |
| `p6_phy_lane_csr` | Registers, commands, and the way to the receiver clock and back |
| `p6_phy_snapshot` | Copies a word between two clocks, always as a whole |

## 2. Registers

| Address | Register | Contents |
|---|---|---|
| 00h | `rx_ctrl` | Detector, PAM4 / two levels, run bits (FFE, DFE, gain loop), step size, loop gains, `beta`, `stable` (RxValid) |
| 04h | `rx_cmd` | Commands: `load`, `eye_start` |
| 08h – 10h | `rx_taps[3]` | FFE start values, used by `load` |
| 14h | `rx_start` | DFE and gain start values (used by `load`), CTLE setting (at once) |
| 18h, 1Ch | `agc_hi`, `agc_lo` | Limits of the gain loop |
| 20h | `eye_ctrl` | Length of a measurement, distance for `eye_near` |
| 24h | `rx_status` | `busy`, `eye_done`, `agc_settled` |
| 28h – 30h | `rx_taps_now[3]` | FFE taps |
| 34h | `rx_now` | DFE tap, gain, phase code |
| 38h, 3Ch | `agc_level`, `cdr_freq` | Signal level; frequency offset |
| 40h – 48h | `eye[3]` | Smallest distances above and below each threshold |
| 4Ch – 54h | `eye_mse_lo`, `eye_mse_hi`, `eye_near` | Sum of squared errors; samples near a threshold |
| 58h | `rx_freq` | Frequency start value (used by `load`) |
| 60h | `pipe_status` | Requests of the MAC (`eval`, `train`, `cal`), number of the evaluation, rate, P0, RxStandby, Electrical Idle, `restricted`, `eq` (RxEqInProgress) |
| 64h | `pipe_far` | FS and LF of the partner |
| 68h, 6Ch | `pipe_cmd`, `pipe_fom` | Answers: figure of merit with its number, `train_done`, `cal_done` |

## 3. Clock crossing

The receiver runs on the recovered clock, the registers on their own clock. There is no fixed relation between them.

| Rule | |
|---|---|
| Whole sets | All settings go over in one snapshot, all status comes back in one. A new setting never shows half |
| Commands | A command flips a bit in the snapshot. The receiver side makes one pulse from it, together with the settings of that moment, and sends the bit back |
| Two commands in a row | The second waits for the first. More of the same kind while one waits become one |
| `busy` | 1 from the clock after a write until the receiver has it and its status is back |
| `eye_done` | 0 while an `eye_start` is on its way: never the result of the measurement before |
| Receiver reset (rate change) | The first snapshot after it gives one `load`: the receiver starts with the start values of the registers |
| Requests of the MAC | Shown until answered; not shown while the answer is on its way, so the firmware never handles one twice |
| Figure of merit | Counts only if its number is that of the open evaluation: a late answer cannot be taken for the next one |
| Receiver clock stopped | Status keeps its last value, `busy` stays 1 |

Order for the firmware: write settings, write the command, wait for `busy` = 0, then read status.

## 4. Tests

| Check | Where |
|---|---|
| Every field; settings as whole sets, one pulse per command, status as whole sets, `busy` in the clock after a write; five clock ratios; receiver reset alone; PIPE requests and answers at three PCLK rates | [`test_phy_csr.py`](../../dv/test/phy/test_phy_csr.py) |
| The receiver tuned from reset with register accesses only, 20 and 32 dB channels, then no errors | [`test_phy_rx_lane.py`](../../dv/test/phy/test_phy_rx_lane.py) `tuned_by_registers` |
| Snapshot: the word does not change while it may be taken, and arrives unchanged, for any clock ratio (k-induction) | `dv/formal/p6_phy_snapshot.sby` |

## 5. Not built yet

| Item | Where |
|---|---|
| Interrupts | PH5 |
