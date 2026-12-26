# PHY registers (PH4)

One block of registers per Lane: settings and commands for the receiver, and its status. The firmware uses them (PH5); until then the testbench does. Definition: [`defs/regs/phy_csr.rdl`](../../defs/regs/phy_csr.rdl) (SystemRDL, the only source). `make gen` writes the RTL to `phy/rtl/csr/gen/`; [`dv/phy/csr.py`](../../dv/phy/csr.py) reads the same file for the tests.

## 1. Blocks

| Block | Function |
|---|---|
| `phy_csr` | Generated registers, in the register clock |
| `p6_phy_lane_csr` | Registers, commands, and the way to the receiver clock and back |
| `p6_phy_rx_link` | Settings and commands to the receiver clock, status back |
| `p6_phy_snapshot` | Copies a word between two clocks, always as a whole |

## 2. Registers

| Address | Register | Contents |
|---|---|---|
| 00h | `rx_ctrl` | Detector, PAM4 / two levels, run bits (FFE, DFE, gain loop), step size, loop gains, `beta`, `stable` (RxValid) |
| 04h | `rx_cmd` | Commands: `load`, `eye_start` |
| 08h – 10h | `rx_taps[3]` | FFE start values, used by `load` |
| 14h | `rx_start` | DFE and gain start values (used by `load`); CTLE setting and ADC offset correction in 1/16 step (at once) |
| 18h, 1Ch | `agc_hi`, `agc_lo` | Limits of the gain loop |
| 20h | `eye_ctrl` | Length of a measurement, distance for `eye_near` |
| 24h | `rx_status` | `busy`, `eye_done`, `agc_settled` |
| 28h – 30h | `rx_taps_now[3]` | FFE taps |
| 34h | `rx_now` | DFE tap, gain, phase code |
| 38h, 3Ch | `agc_level`, `cdr_freq` | Signal level; frequency offset |
| 40h – 48h | `eye[3]` | Smallest distances above and below each threshold |
| 4Ch – 54h | `eye_mse_lo`, `eye_mse_hi`, `eye_near` | Sum of squared errors; samples near a threshold |
| 58h | `rx_freq` | Frequency start value (used by `load`) |
| 5Ch | `eye_sum` | Sum of the slicer errors of the last eye measurement, signed |
| 60h | `pipe_status` | Requests of the MAC (`eval`, `train`, `cal`), number of the training, rate, P0, RxStandby, Electrical Idle, `restricted`, `eq` (RxEqInProgress) |
| 64h | `pipe_far` | FS and LF of the partner |
| 68h – 70h | `pipe_cmd`, `pipe_fom`, `pipe_train` | Answers: figure of merit with its number, `train_done` with the number in `pipe_train`, `cal_done` |
| 74h | `pipe_eval` | Number of the evaluation (12 bits). To be read after `pipe_status` |

## 3. Clock crossing

The receiver runs on the recovered clock, the registers on their own clock. There is no fixed relation between them.

| Rule | |
|---|---|
| Whole sets | All settings go over in one snapshot, all status comes back in one. A new setting never shows half |
| Commands | A command flips a bit in the snapshot. The receiver side makes one pulse from it, together with the settings of that moment, and sends the bit back |
| Two commands in a row | The second waits for the first. More of the same kind while one waits become one |
| `busy` | 1 from the clock after a write until the receiver has it and its status is back |
| `eye_done` | 0 while an `eye_start` is on its way: never the result of the measurement before |
| Receiver reset (rate change) | Nothing from before the reset is used: every setting is 0 until the first snapshot taken after it arrives. That one gives one `load`: the receiver starts with the start values of the registers. A command that is on its way when the reset starts, or is given during it, is given (again) after it: `busy` stays 1 until then |
| Requests of the MAC | Shown until answered; not shown while the answer is on its way, so the firmware never handles one twice |
| Figure of merit | Counts only if its number is that of the open evaluation: a late answer cannot be taken for the next one. 12 bits: two starts are at least 8 PCLKs apart, so a number comes back after 32 µs or more; an evaluation takes about 23 µs |
| `train_done` | The same: counts only if `pipe_train.seq` is the number of the open training. Otherwise the training stays open. If PowerDown or RxStandby changes, the hardware ends the training and acknowledges it (`RxEqTrainDone`); a late `train_done` does nothing. 12 bits: two starts are at least 4 PCLKs apart (one committed write each, and its write_ack), so a number comes back after 16 µs or more; a training takes about 4 µs |
| Receiver clock stopped | Status keeps its last value, `busy` stays 1 |

Order for the firmware: write settings, write the command, wait for `busy` = 0, then read status.

## 4. Tests

| Check | Where |
|---|---|
| Every field; settings as whole sets, one pulse per command, status as whole sets, `busy` in the clock after a write; five clock ratios; receiver reset alone, with settings and commands written at any time around it; PIPE requests and answers at three PCLK rates | [`test_phy_csr.py`](../../dv/test/phy/test_phy_csr.py) |
| The receiver tuned from reset with register accesses only, 20 and 32 dB channels, then no errors | [`test_phy_rx_lane.py`](../../dv/test/phy/test_phy_rx_lane.py) `tuned_by_registers` |
| Snapshot: the word does not change while it may be taken, and arrives unchanged, for any clock ratio (k-induction) | `dv/formal/p6_phy_snapshot.sby` |
| The same with a reset of one side alone (rate change), if it lasts 3 clocks or more of the other side (k-induction) | `dv/formal/p6_phy_snapshot.sby` |
| After a reset of the receiver alone the outputs stay at their reset value until a word comes that was taken after the reset (`SKIP_FIRST` = 1); a word always comes, at most 12 steps later, if both clocks run (k-induction) | `dv/formal/p6_phy_snapshot.sby`, `p6_phy_rx_cmd.sby` |
| Every command arrives once, before `busy` goes back to 0; a request is answered once and not shown again after its answer (k-induction) | `dv/formal/p6_phy_cmd_path.sby`, `p6_phy_rx_cmd.sby` |
| A figure of merit completes only its own evaluation, once, with its value, while fewer than 4096 evaluations start before it arrives (k-induction) | `dv/formal/p6_phy_fom_path.sby` |
| A training is completed only by its own answer; a stale answer leaves it open, while fewer than 4096 trainings start before it arrives (k-induction) | `dv/formal/p6_phy_cmd_path.sby`, `p6_phy_train_stale.sby` |
| Two starts of a training are 4 PCLKs or more apart, two starts of an evaluation 8 (k-induction) | `dv/formal/p6_phy_pipe_regs.sby` |
| Eye monitor: exactly 2^len blocks, always ends, no sum overflows, results stay (k-induction) | `dv/formal/p6_phy_eye_mon.sby` |
| With resets of the receiver alone at any time: no command to it is lost, and `busy` stays 1 until it has arrived; it arrives at most once more for each such reset, and never again after `busy` = 0 (k-induction) | `dv/formal/p6_phy_rx_cmd.sby`, `p6_phy_rx_busy.sby` |

## 5. Not built yet

| Item | Where |
|---|---|
| Interrupts | PH7 |
