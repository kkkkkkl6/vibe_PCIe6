# PHY sequences (PH4, PH5)

What the PHY firmware does, step by step, with register accesses only ([phy_csr.md](phy_csr.md)). [`dv/phy/firmware_model.py`](../../dv/phy/firmware_model.py) is the reference in Python; the C firmware (PH5) follows the same steps and constants. Times are in blocks of 32 symbols: 1 ns at 32 and 64 GT/s, 12.8 ns at 2.5 GT/s.

## 1. Main loop

The firmware polls `pipe_status` of each Lane and does the first of these that applies:

| # | Condition | Sequence |
|---|---|---|
| 1 | `cal` | `calibrate`, then `cal_done` |
| 2 | RxStandby, Electrical Idle or not P0 | If the signal is gone: RxValid = 0, receiver off |
| 3 | Receiver not trained | `train` |
| 4 | 64 GT/s, trained on two levels, `restricted` = 0 | `to_pam4` |
| 5 | `eval` | `evaluate`, answer with the number of the evaluation |
| 6 | `train` (RxEqTraining) | LMS for 3,500 blocks, then `train_done` |
| 7 | Equalization mode and it has ended | Normal integral gain again |

Every wait also looks at `pipe_status`. A new calibration, RxStandby, Electrical Idle, leaving P0, or the end of the evaluation stops the sequence.

## 2. Sequences

| Sequence | Steps |
|---|---|
| `calibrate` | Receiver off; start values of the rate into the registers. The receiver takes them when its reset ends. Nothing can be measured here: the partner does not send yet |
| `train`, 2.5 GT/s | Bang-bang detector, 200 blocks, RxValid |
| `train`, 32 and 64 GT/s | Gain loop; bang-bang lock (600); gain loop again; Mueller-Müller with LMS (2,500); CTLE sweep; equalization mode; RxValid |
| CTLE sweep | From the setting of the attempt (9, 5 or 1) up in steps of 2, then from it down: 700 blocks of LMS, then the rms error. A direction ends at 1.5 times the best error. The best setting is loaded with its taps. On a short channel the lock point then changes (§3), with 2,500 blocks of LMS |
| `to_pam4` | PAM4 slicer, LMS on, 2,500 blocks |
| `evaluate` | Twice: load the values of the training; gain loop and LMS (1,800); LMS (3,500); small steps (2,000); eye measurement over 2,048 blocks. The better result gives the figure of merit, and its taps stay |

## 3. Rules that come from the behavior of the loops

| Rule | Reason |
|---|---|
| Gain loop before and after the first lock | Before the lock the sampling point drifts over the UI, and the signal level changes by up to 30 % |
| Training checks itself: rms error above 20 before the sweep means no lock (levels are 64 apart). The next attempt starts with CTLE 5, then 1, then 9 again. No RxValid without lock | With much more boost than the channel needs, the Mueller-Müller detector has no stable point and the frequency runs to its limit. Python Lane, 8 presets on the 10 dB channel: error at most 9 with lock, at least 31 without |
| Lock point `beta` of the Mueller-Müller detector: 4 in the first attempt, −2 in the later ones; 0 when the first attempt ends at CTLE 5 or lower | The detector locks where h(+1) − h(−1) = beta/16 · h(0). The less a channel loses, the smaller h(+1) is; with the value of a long channel the receiver then samples too early, on the slope of the pulse. Preset 4 on the 10 dB channel: smallest distance to a threshold in 65,536 symbols 4 to 9 with 4, 14 to 17 with −2 (levels are 64 apart). Later attempts are reached only with far too much boost |
| The lock point stays during the CTLE sweep | It changes the error too: with a value per setting, the sweep on the 20 dB channel ends anywhere from 5 to 11 |
| One attempt per pass of the main loop | A Lane that cannot lock must not hold up the others |
| Two sets of gain limits and of loop gains | On two levels the signal is larger than PAM4 data at the same gain |
| CTLE sweep from the middle, with an end, and the taps loaded again for the second direction | With a setting far from the right one the eye closes, the LMS goes wrong and does not recover |
| LMS off between the training and `restricted` = 0 | The partner sends PAM4 before the MAC reports it; two-level errors on PAM4 data move the taps |
| Equalization mode: frequency held (`ki` = 1) from the end of the training until RxEqInProgress ends, and again from the start of any later evaluation | When the partner changes its preset, PAM4 decisions are wrong for a while. With the normal integral gain the frequency is lost |
| Values for the evaluations are saved at the end of the training | From then on the partner may change its preset at any time |
| Each evaluation starts from the saved taps, gain and frequency | Otherwise it starts from what the preset before has left, and one bad preset spoils the next ones |
| Two attempts per evaluation | The sign-sign LMS ends in a worse place now and then, never in a better one. Six presets, 16 runs each, 20 dB channel: pairs 6 or more apart ranked right 98 % with one attempt, 100 % with the better of two |
| Frequency saved as the mean of 16 readings | The register moves by up to 10 ppm |

[`test_phy_firmware.py`](../../dv/test/phy/test_phy_firmware.py) checks the rules for the evaluations on the register accesses.

Equalization mode ends after 2 ms without an evaluation if the MAC never sets RxEqInProgress.

## 4. Times

| Sequence | Time | Limit |
|---|---|---|
| Training at 64 GT/s, with the CTLE sweep | About 13 µs, 3 µs more on a short channel; about 5 µs more for each failed attempt | |
| Evaluation | About 23 µs | 2 ms (PCIe 6.0 §4.2.7.4.2) |

## 5. Known limits

| Limit | |
|---|---|
| Preset 10 on the 10 dB channel | It trains (18 of 18 runs, no errors in 1.6 million bits each), but with the smallest margin of all presets. Python Lane: errors with the 20 MHz tone of the Sj mask. The spec uses this preset to test the boost limit of the transmitter (notes of Tables 8-1 and 8-2), and the receiver calibration at 64 GT/s leaves it out (Q0 to Q9 only) |
| Sj mask on the 10 dB channel | Checked with the Python Lane only. The bench with two PHYs has random and dual Dirac jitter |
