# PHY architecture (PH0)

Status: **frozen for v1** (reviewed 2026-12-19). Changes to the PIPE interface in §4–§6 need a new review.

References:
- **PCIe**: PCI Express Base Specification 6.0. Section numbers without a prefix refer to it.
- **PIPE**: Intel PHY Interface for PCI Express, SATA, USB, DisplayPort and USB4 Architectures, Rev 7.1 (public). Section numbers prefixed "PIPE".

---

## 1. Scope of PHY v1

| Item | v1 | Later |
|---|---|---|
| Rates | 2.5 GT/s NRZ (needed for link training), 32 GT/s NRZ (128b/130b, needed because 64 GT/s equalization starts from 32 GT/s, §4.2.4), 64 GT/s PAM4 | 5 / 8 / 16 GT/s |
| Lanes | 1 to 16 (parameter). Detailed simulation runs x1–x4 | |
| PIPE style | SerDes architecture, PCLK as PHY input, PHY-owned PLL (PIPE 2.6, 8.1.1) | |
| Power states | P0, P1, P2 | P0s is not needed (Flit Mode has no L0s); L1 substates |
| Clocking | Common refclk, static frequency offset up to ±300 ppm | SRIS, spread spectrum (SSC) |
| Equalization | TX FFE (4 taps), RX CTLE + FFE + DFE, adaptation, figure of merit, 64 GT/s EQ phases | Lane Margining at the Receiver (4.2.18) |
| Firmware | Calibration, adaptation sequencing, EQ evaluation, rate change | Margining, health logging |

Not built: PLL, bias, ESD, termination circuits, and any real transistor-level design. These are covered only as far as the models in §9 need them.

---

## 2. MAC / PHY split

PIPE Figure 2-1 lists who does what in the SerDes architecture. Our split follows it exactly:

| Function | MAC (controller, `rtl/ctrl/mac`) | PHY (`phy/rtl`) |
|---|---|---|
| LTSSM, lane deskew, lane reversal | ✔ | |
| Scrambling / descrambling | ✔ | |
| 8b/10b, 1b/1b encode/decode, block / symbol alignment | ✔ | |
| **Gray coding and precoding (64 GT/s)** | ✔ (4.2.3.1.3, 4.2.3.1.4) | |
| **Elastic buffer, SKP add/remove, RxCLK → PCLK crossing** | ✔ | |
| **RX polarity inversion** | ✔ | |
| Loopback | ✔ | |
| Equalization *decisions* (which preset to ask for, when phases end) | ✔ | |
| Serializer / deserializer, PAM4 level mapping | | ✔ |
| TX FFE, driver | | ✔ |
| CTLE, VGA, ADC, RX DSP (FFE, DFE, slicer), CDR | | ✔ |
| RX adaptation, figure of merit, eye monitor | | ✔ |
| Receiver detection, electrical idle detection | | ✔ |
| PLL, clocks (Max PCLK, RxCLK) | | ✔ |
| Calibration and adaptation sequencing (firmware) | | ✔ |

**Why Gray coding and precoding are in the MAC:** they apply only to scrambled 2-bit pairs, and TS0 Ordered Sets bypass precoding (4.2.3.1.3–4.2.3.1.4). Only the MAC knows which bits are scrambled.

What the PHY sees at 64 GT/s: each 2-bit pair on PIPE is already a **level number** 0–3. The PHY maps it to a voltage (0 → −400 mV, 1 → −133 mV, 2 → +133 mV, 3 → +400 mV, Figure 4-24). On receive, the slicer returns the level number, and the MAC undoes precoding and Gray coding.

---

## 3. Clocks

```
              ┌──────────────────────── PHY ────────────────────────┐
 refclk ─────►│ PLL ──► Max PCLK (1 GHz) ───────────────────────────┼──► MAC: divides to PCLK
 100 MHz      │  │                                                  │
              │  ├──► TX symbol clock ──► TX path (in PCLK domain)  │◄── PCLK (from MAC)
              │  └──► phase interpolator (CDR code) ──► RX clock ───┼──► RxCLK (per lane)
              └─────────────────────────────────────────────────────┘
```

| Clock | Source | 2.5 GT/s | 64 GT/s | Notes |
|---|---|---|---|---|
| `CLK` (refclk) | Board | 100 MHz | 100 MHz | Each end may have its own ppm offset (model knob) |
| `Max PCLK` | PHY PLL → MAC | 1000 MHz | 1000 MHz | Fixed (PIPE 6.4, 8.1) |
| `PCLK` | MAC → PHY | 62.5 MHz | 1000 MHz | MAC divides Max PCLK. Same source as CLK (mesochronous) |
| `RxCLK` (per lane) | PHY CDR → MAC | 31.25 MHz | 1000 MHz | Recovered clock; tracks the far end's frequency |
| PHY DSP clock (internal) | PLL / PI | 78.125 MHz | 1000 MHz | 32 symbols per clock in both rates (§8) |

RX data arrives on `RxCLK`. The MAC moves it into the `PCLK` domain through its elastic buffer.

---

## 4. PIPE configuration

| Setting | 2.5 GT/s | 32 GT/s | 64 GT/s | PIPE reference |
|---|---|---|---|---|
| `Rate[3:0]` | 0 | 4 | 5 | Table 6-5 |
| `Width[2:0]` / `RxWidth[2:0]` | 3 (80 bits) | 3 (80 bits) | 3 (80 bits) | Tables 6-5, 6-16 |
| `PCLK Rate[4:0]` | 0 (62.5 MHz) | 3 (500 MHz) | 4 (1000 MHz) | Table 6-5 |
| `TxDataValid` strobe | 1 in 2 PCLKs | always 1 | always 1 | Table 3-1 |
| Bits used per 10-bit slice | all 10 (one 8b/10b symbol) | 8 (raw serial bits) | 8 (one byte; bits [9:8] reserved) | Table 6-1 |
| On the wire per 80-bit word | 80 NRZ bits | 64 NRZ bits of the 128b/130b stream (sync headers included; the MAC packs 130-bit Blocks with a gearbox, `TxStartBlock` / `TxSyncHeader` are not used in the SerDes architecture) | 32 PAM4 symbols | |

Width stays 80 bits at all rates; only PCLK changes. **Change log:** 32 GT/s added on 2026-12-21 with the project owner's approval (M8), because equalization at 64 GT/s must be started from 32 GT/s (PCIe 6.0 §4.2.4). A rate change therefore always uses the `PclkChangeOk` / `PclkChangeAck` handshake (PIPE Table 8-3).

**Bit order:** bit 0 is transmitted first (PIPE Table 6-1). At 64 GT/s, byte bits [2j+1:2j] form PAM4 symbol j of that byte, sent in order j = 0, 1, 2, 3, with level = 2·b[2j+1] + b[2j]. Checked against Figure 4-24 in PH1.

---

## 5. PIPE signal list (v1)

Direction is from the PHY's point of view (In = MAC → PHY). Use: **v1** = implemented and tested; **later** = in a later milestone; **no** = not used in the SerDes architecture or not needed.

### 5.1 Data and clocks

| Signal | Dir | Width | Clock | Use | Notes |
|---|---|---|---|---|---|
| `TxData` | In | 80 per lane | PCLK | v1 | |
| `TxDataValid` | In | 1 | PCLK | v1 | 1-in-2 strobe at 2.5 GT/s; qualifies `TxElecIdle` |
| `RxData` | Out | 80 per lane | RxCLK | v1 | |
| `RxCLK` | Out | 1 per lane | — | v1 | Keeps running ≥ 8 cycles after `RxValid` drops (PIPE 6.2.1) |
| `RxValid` | Out | 1 per lane | RxCLK | v1 | In SerDes arch: "RxCLK is stable" (PIPE Table 6-8) |
| `CLK` | In | 1 | — | v1 | Refclk |
| `PCLK` | In | 1 | — | v1 | |
| `Max PCLK` | Out | 1 | — | v1 | |
| `Tx+/-`, `Rx+/-` | — | — | — | model | Replaced by the link model (§9) |

### 5.2 Command (MAC → PHY)

| Signal | Width | Use | Notes |
|---|---|---|---|
| `Reset#` | 1 | v1 | Async |
| `PowerDown[3:0]` | 4 | v1 | P0 = 0, P1 = 2, P2 = 3. P0s and PHY-specific states unused |
| `Rate[3:0]` | 4 | v1 | 0, 4 or 5 |
| `Width[2:0]`, `RxWidth[2:0]` | 3 + 3 | v1 | Always 3 (80 bits) |
| `PCLK Rate[4:0]` | 5 | v1 | 0, 3 or 4 |
| `TxDetectRx/Loopback` | 1 | v1 | Receiver detection only (loopback is in the MAC) |
| `TxElecIdle[3:0]` | 4 | v1 | 2.5 and 32 GT/s: 1 bit per 2 symbols (4 bits). 64 GT/s: 1 bit per 4 symbols (2 bits) (PIPE Table 6-5) |
| `RxStandby` | 1 | v1 | Must be 1 during rate change |
| `SRISEnable` | 1 | later | Tied 0 in v1 |
| `PclkChangeAck` | 1 | v1 | Rate/PCLK change handshake |
| `M2P_MessageBus[7:0]` | 8 | v1 | §6 |
| `RxEIDetectDisable`, `TxCommonmodeDisable`, `AsyncPowerChangeAck`, `DeepPMReq#` | — | later | L1 substates / deep PM |
| `ShortChannelPowerControl`, `RXTermination`, `PHY mode`, `SerDesArch` | — | no | Single-mode PCIe SerDes PHY |

### 5.3 Status (PHY → MAC)

| Signal | Width | Use | Notes |
|---|---|---|---|
| `PhyStatus` | 1 | v1 | Reset done, power state change, rate change, receiver detect done |
| `RxElecIdle` | 1 per lane | v1 | Async |
| `RxStatus[2:0]` | 3 per lane | v1 | Only "receiver detected" (3) is used in SerDes arch |
| `RxStandbyStatus` | 1 per lane | v1 | |
| `PclkChangeOk` | 1 | v1 | |
| `P2M_MessageBus[7:0]` | 8 | v1 | §6 |
| `RefClkRequired#`, `DeepPMAck#` | — | later | |

---

## 6. Message bus registers

Transport follows PIPE 6.1.4: 4-bit commands (`write_uncommitted`, `write_committed`, `read`, `read completion`, `write_ack`), 12-bit address, 8-bit data, all zeros when idle, write buffer depth ≥ 5. This framing logic is RTL (`phy_pipe_if`). What the PHY *does* with a register write (for example, start an evaluation) is handled by firmware (§10).

### 6.1 PHY registers (MAC writes, PHY reads)

| Addr | Register | Fields used in v1 | Purpose |
|---|---|---|---|
| 4h | PHY Rx Control1 | `RxEqTraining` [0], `PAM4RestrictedLevels` [2] | Start RX training; tell the PHY that TS0 (levels 0 and 3 only) is coming at 64 GT/s |
| 6h | PHY Rx Control3 | `RxEqEval` [0], `RxEqInProgress` [1], `InvalidRequest` [2] | Ask the PHY to judge the link partner's current TX settings |
| 402h | PHY Tx Control2 | `TxDeemph_Cminus1` [5:0] | TX coefficients. At 2.5 GT/s these fields form `TxDeemph[17:0]` |
| 403h | PHY Tx Control3 | `TxDeemph_Czero` [5:0] | |
| 404h | PHY Tx Control4 | `TxDeemph_Cplus1` [5:0] | |
| 409h | PHY Tx Control9 | `TxDeemph_Cminus2` [5:0] | 64 GT/s only |
| 405h | PHY Tx Control5 | `LocalPresetIndex` [5:0], `GetLocalPresetCoefficients` [7] | Preset → coefficient lookup; PHY answers within 128 ns |
| 406h / 407h | PHY Tx Control6 / 7 | `FS` / `LF` [5:0] | Link partner's FS/LF (input to the figure of merit) |
| 0h / 1h | Rx Margin Control0/1 | — | later (margining) |

### 6.2 MAC registers (PHY writes, MAC reads)

| Addr | Register | Fields used in v1 | Purpose |
|---|---|---|---|
| Ah | Rx Link Evaluation Status0 | `LinkEvaluationFeedbackFigureMerit` [7:0] | Result of `RxEqEval` (0 = worst, 255 = best) |
| Eh / Fh | Rx Link Evaluation Status2 / 3 | `LinkEvalFeedbackDirectionChange_C*` | 64 GT/s direction-change feedback. **v1 reports figure of merit only**; direction change later |
| 7h | Rx Margin Status3 | `RxEqTrainDone` [0] | Answer to `RxEqTraining` |
| 400h–402h, 407h | Tx Status0–2, 7 | `LocalTxPresetCoefficients_C*` | Answer to `GetLocalPresetCoefficients` |
| 408h / 409h | Tx Status8 / 9 | `LocalG6FS` / `LocalG6LF` | Our FS/LF at 64 GT/s (§11) |
| Ch / Dh | Rx Status4 / 5 | `LocalG5FS` / `LocalG5LF` [5:0] | Our FS/LF at 32 GT/s (§11), written before the first `PhyStatus` after a change to 32 GT/s (PIPE Tables 7-38, 7-39) |
| 403h / 404h | Tx Status3 / 4 | `LocalFS` / `LocalLF` | Required by PIPE for 8 GT/s; reported but unused in v1 |

Note: PIPE Rev 7.1 Table 7-17 lists `LocalPresetIndex` 64 GT/s Q0 as 100001b and Q1 as 100011b, skipping 100010b. This looks like a typo in PIPE. v1 uses the listed codes and flags the point for review.

---

## 7. Main sequences

All handshakes follow PIPE chapter 8. Timing values are our targets, checked by the PHY testbench.

| Sequence | Steps (PIPE ref) |
|---|---|
| Reset | During `Reset#` the MAC holds `PowerDown` = P1, `Rate` = 2.5 GT/s, `TxElecIdle` = 1. After `Reset#` deasserts: PLL locks → `Max PCLK` runs → firmware runs power-up calibration → `PhyStatus` deasserts (PIPE 8.2) |
| P2 entry / exit | PCLK is removed in P2. Entry: one-cycle `PhyStatus` when PCLK may be removed. Exit: one-cycle `PhyStatus` once back in P0 (PIPE 8.3.1, PCLK as PHY input) |
| Receiver detect | In P1, MAC sets `TxDetectRx` → PHY probes (link model reports "connected") → `PhyStatus` pulse + `RxStatus` = 3 if detected (PIPE 8.7) |
| Power state change | MAC changes `PowerDown` → PHY finishes → one-cycle `PhyStatus` (PIPE 8.3.1) |
| Rate change 2.5 → 64 GT/s | In P0 with `TxElecIdle` = 1 and `RxStandby` = 1, MAC changes `Rate`, `PCLK Rate` → PHY raises `PclkChangeOk` → MAC switches PCLK, raises `PclkChangeAck` → PHY reloads 64 GT/s settings, firmware re-calibrates → `PhyStatus` pulse, `PclkChangeOk` drops (PIPE 8.4.1) |
| 64 GT/s EQ, start | After the rate change, MAC sets `PAM4RestrictedLevels` before dropping `RxStandby`. The RX trains on NRZ-like TS0 (levels 0 and 3) first. MAC clears it when the partner moves to TS1 (PIPE Table 7-6; PCIe 4.2.3.1.2) |
| EQ evaluation (Phase 2/3) | MAC writes new partner coefficients → partner applies them → MAC sets `RxEqEval` → firmware lets adaptation settle, reads the eye monitor, computes the figure of merit → PHY writes FOM to MAC register Ah → MAC clears `RxEqEval`. **Budget: < 2 ms per evaluation** (4.2.7.4.2). Abort: MAC clears `RxEqEval` early, PHY answers as fast as possible (PIPE 8.21) |
| TX coefficient change | MAC writes `TxDeemph_C*` → new setting on the wire within 256 ns (PIPE 8.6) |
| Electrical idle | `TxElecIdle` per symbol group; `RxElecIdle` from the squelch detector (PIPE 8.19) |

---

## 8. PHY internal architecture (one lane)

The DSP runs **32 symbols per clock** at both rates, the way real ADC-based receivers work in parallel. Gearboxes convert between 80-bit PIPE words and 32-symbol DSP blocks.

```
TX:  TxData(80b, PCLK) ─► tx_gearbox ─► pcs_tx ─► tx_ffe ─► [tx_drv model] ─► link model
                                      (level map) (4-tap FIR)  (DAC levels, swing,
                                                                RLM, TX noise/jitter)

RX:  link model ─► [rx_afe model] ─► rx_dsp ──────────► pcs_rx ─► rx_gearbox ─► RxData(80b, RxCLK)
                   (CTLE select,     (FFE, DFE,        (level →
                    VGA, ADC)         PAM4/NRZ slicer)   bits)
                        ▲                │
                        │   cdr ◄────────┤ (phase detector + loop filter → PI code)
                        └── PI code      │
                                adapt ◄──┤ (LMS for FFE/DFE taps, CTLE choice)
                              eye_mon ◄──┘ (error / eye counters → figure of merit)
```

| Block | Kind | Function | v1 parameters (checked in PH1, [phy_model.md](phy_model.md) §4 and §7) |
|---|---|---|---|
| `tx_gearbox` | RTL | 80-bit PIPE words → 32-symbol blocks; PCLK → TX DSP clock | 2.5 GT/s: 80 bits/31.25 MHz → 32 bits/78.125 MHz |
| `pcs_tx` | RTL | Bits → level numbers (2 bits/symbol at 64 GT/s, 1 bit at 2.5 GT/s), electrical idle | |
| `tx_ffe` | RTL | `y[n] = Σ c_k · s[n−k]`, k = −2..+1 | Coefficients 6-bit signed, FS = 24, output 8-bit DAC code |
| `tx_drv` | Model | DAC code → volts; level mismatch (RLM), swing, TX noise/jitter | ±400 mV full swing |
| `rx_afe` | Model | CTLE setting select, VGA gain, ADC sampling at the CDR phase (data sample, plus an edge sample half a UI earlier for the bang-bang detector) | CTLE: 16 settings (DC gain 0 to −15 dB in 1 dB steps; the spec range is −5 to −15 dB); ADC 6 bits |
| `rx_dsp` | RTL | RX FFE + DFE + slicer | FFE 12 taps (3 pre, main, 8 post), 8-bit taps; DFE 1 tap; slicer thresholds programmable |
| `cdr` | RTL | Two selectable phase detectors sharing one 2nd-order loop filter and phase interpolator: **bang-bang** (data + edge samples) for 2.5 GT/s and first lock at 64 GT/s; **Mueller-Müller** (baud-rate, linear or sign-sign by register) for 64 GT/s tracking. Firmware switches detectors | PI resolution 64 steps per UI |
| `adapt` | RTL | Sign-sign LMS for FFE/DFE taps, VGA gain loop; run/freeze controlled by firmware | Step size 2^−k, k set by firmware |
| `eye_mon` | RTL | Counts slicer errors vs. a reference slicer at a firmware-set offset; MSE accumulator | Inputs to the figure of merit |
| `pcs_rx` | RTL | Level numbers → bits | |
| `rx_gearbox` | RTL | 32-symbol blocks → 80-bit `RxData` words on `RxCLK` | |
| `rxdet`, `eidle_det` | Model + RTL | Receiver detect result, squelch → `RxElecIdle` | |

Shared per PHY: `pll` (model), `phy_pipe_if` (RTL, message bus + handshakes), `phy_ctrl` (RTL, fast sequencing), `phy_mcu` (Ibex + RAM + CSRs, §10).

---

## 9. How the analog part is simulated

**Approach: symbol superposition, not a sample-by-sample waveform.** Every analog block between the TX DAC and the ADC input is linear (driver bandwidth, channel loss, CTLE). So the voltage at the ADC at time *t* is

```
v(t) = Σ_k  (a_k − a_{k−1}) · s_ctle(t − t_k)  + crosstalk + noise(t)
```

- `a_k` is the TX amplitude of symbol k (after FFE, DAC and level mismatch).
- `t_k` is the time of the edge before symbol k, including TX jitter and ppm.
- `s_ctle` is the step response of driver + channel + the selected CTLE setting. Steps instead of pulses: jitter then moves only real edges ([phy_model.md](phy_model.md) §3).

The ADC only needs `v(t)` at its 32 sample times per DSP clock, so each sample is a sum over about 64 past symbols. That is about 2,000 multiply-adds per lane per clock, far cheaper than filtering a 16-samples-per-symbol waveform.

| Piece | Where | How |
|---|---|---|
| Step responses | Generated by Python (`refmodel/phy`) from a loss model (or an s-parameter file), driver bandwidth and the CTLE formula (Equations 8-14 and 8-15). One table per CTLE setting, 32 points per UI, 64 UI long | Loaded with `$readmemh` as scaled integers |
| Link model | `dv/phy/channel` (SystemVerilog `real`) | Keeps each lane's recent `(a_k, t_k)` history; returns `v(t)` on request; adds AWGN, jitter, crosstalk, burst errors and signal loss from the knobs |
| Clocks and time | Verilator `--timing` | Refclk, PLL and phase-interpolator models make real clock edges. The two link ends have their own ppm, so frequency offset happens naturally |
| CTLE | Inside the link model | It is linear, so it is part of `s_ctle`. The `rx_afe` model owns the setting and the ADC |

Checks for the model itself (PH1–PH2): with no channel loss and only noise, the measured PAM4 symbol error rate must match the textbook formula; pulse responses must match the Python model sample for sample.

**Default channel:** about 32 dB loss at 16 GHz (the Nyquist frequency) including the RX package, matching the 64 GT/s calibration channel target (8.4.1.2). Short (≈ 10 dB) and medium (≈ 20 dB) channels are also provided.

---

## 10. Firmware interface

| Item | Choice |
|---|---|
| CPU | Ibex RV32IMC, one per PHY (shared by all lanes). Built in PH7; until then the firmware runs on the host |
| Memory | 32 KB instruction RAM, 16 KB data RAM (starting values) |
| PHY registers | Generated from SystemRDL (`defs/regs/phy_csr.rdl`): per-lane DSP/adaptation/CDR/eye-monitor controls and status, PIPE register mirror, message bus engine |
| Interrupts | PIPE register write (e.g. `RxEqEval`, `RxEqTraining`, `GetLocalPresetCoefficients`), rate change request, power state change, timer |
| Message bus to MAC | RTL engine: firmware writes (address, data) to a CSR, the engine sends `write_committed` on `P2M_MessageBus` and waits for `write_ack` |
| Fast paths in hardware | PIPE handshakes (`PhyStatus`, `PclkChangeOk`) and `GetLocalPresetCoefficients` (128 ns limit) are answered by `phy_ctrl` / `phy_pipe_if` from tables, not by firmware |

| Firmware sequence | Trigger | Steps | Time budget |
|---|---|---|---|
| `calibrate` | Reset, rate change | ADC offset, VGA start gain, CTLE start setting, CDR lock | Before `PhyStatus` |
| `rx_train` | `RxEqTraining`, end of rate change | CTLE sweep → keep best, LMS run → freeze, report `RxEqTrainDone` | |
| `eq_eval` | `RxEqEval` | Re-adapt (short), read eye monitor, compute FOM, write MAC reg Ah | **< 2 ms** |
| `rate_change` | `Rate` / `PCLK Rate` change | Load rate settings, re-calibrate | Before `PhyStatus` |

**Figure of merit (v1 definition):** FOM = 255 × (1 − 4.75 × rms error ÷ distance from a level to its threshold), clamped to 0–255: the eye opening at an error rate of 1e-6 (the FBER limit; Q(4.75) = 1e-6) as a part of the ideal opening. `eye_mon` measures the sum of squared errors over a fixed number of symbols. It must rank TX presets in the same order as the Python model (PH4 done-when). The smallest eye opening seen stays available as a diagnostic.

**Change log:** changed on 2026-12-23 with the project owner's approval. The first definition, the smallest inner-eye height, depends on single samples. Ten presets, five runs each: pairs ranked right 86 % (old) and 99 % (new) on the 32 dB channel, 86 % and 95 % on the 20 dB channel.

---

## 11. TX equalization values

FS = 24 and LF = 8 at 64 GT/s. With FS = 24, every 64 GT/s preset in Table 8-2 is an exact integer, and all of them meet the rules in 4.2.4.1 (|C−1| ≤ FS/4, |C−2| ≤ FS/8, sum = FS, C0 − |C−1| + |C−2| − |C+1| ≥ LF).

| Preset | C−2 | C−1 | C0 | C+1 |
|---|---|---|---|---|
| Q0 | 0 | 0 | 24 | 0 |
| Q1 | 0 | −2 | 22 | 0 |
| Q2 | 0 | −4 | 20 | 0 |
| Q3 | 0 | 0 | 22 | −2 |
| Q4 | 0 | 0 | 20 | −4 |
| Q5 | +1 | −5 | 18 | 0 |
| Q6 | +1 | −3 | 17 | −3 |
| Q7 | +2 | −5 | 17 | 0 |
| Q8 | +2 | −6 | 16 | 0 |
| Q9 | +2 | −6 | 15 | −1 |
| Q10 | 0 | 0 | 16 | −8 (set by LF: C0 − \|C+1\| = LF) |

FS = 24 and LF = 8 at 32 GT/s as well. Presets of Table 8-1 as integers (C−2 = 0 at 32 GT/s); they meet the same rules, and the levels are within the tolerances of Table 8-1:

| Preset | C−1 | C0 | C+1 | Preshoot (dB) | De-emphasis (dB) |
|---|---|---|---|---|---|
| P0 | 0 | 18 | −6 | 0.0 | −6.0 |
| P1 | 0 | 20 | −4 | 0.0 | −3.5 |
| P2 | 0 | 19 | −5 | 0.0 | −4.7 |
| P3 | 0 | 21 | −3 | 0.0 | −2.5 |
| P4 | 0 | 24 | 0 | 0.0 | 0.0 |
| P5 | −2 | 22 | 0 | 1.6 | 0.0 |
| P6 | −3 | 21 | 0 | 2.5 | 0.0 |
| P7 | −2 | 17 | −5 | 2.9 | −6.0 |
| P8 | −3 | 18 | −3 | 3.5 | −3.5 |
| P9 | −4 | 20 | 0 | 3.5 | 0.0 |
| P10 | 0 | 16 | −8 | 0.0 | −9.5 (set by LF) |

**Change log:** `LocalG5FS` / `LocalG5LF` (§6.2) and the 32 GT/s values added on 2026-12-22 with the project owner's approval (M8, equalization at 32 GT/s).

2.5 GT/s uses −3.5 dB de-emphasis: C0 = 20, C+1 = −4 (same as Q4).

---

## 12. What this changes in the controller plan

Because the PHY follows the PIPE SerDes split, the controller's MAC (`rtl/ctrl/mac`) must also do the following (added to M5 / M8):

- Gray coding/decoding and precoding/decoding at 64 GT/s, with the TS0 and unscrambled-symbol exceptions.
- Elastic buffer with SKP add/remove, and the `RxCLK` → `PCLK` clock crossing per lane.
- RX polarity inversion, symbol lock (8b/10b) and block alignment (1b/1b).
- PCLK generation from `Max PCLK`, and the `PclkChangeOk` / `PclkChangeAck` handshake.
- Message bus master and slave, including setting `PAM4RestrictedLevels` and running `RxEqEval` during EQ.

---

## 13. Review decisions

| # | Point | Decision |
|---|---|---|
| 1 | Receiver type | ADC + DSP: 12-tap FFE (3 pre, main, 8 post) + 1-tap DFE |
| 2 | CDR | Bang-bang and Mueller-Müller phase detectors, shared loop (§8) |
| 3 | ADC resolution / PI resolution | 6 bits / 64 steps per UI (confirmed in PH1) |
| 4 | FS / LF at 32 and 64 GT/s | 24 / 8 |
| 5 | Figure of merit | Eye opening at an error rate of 1e-6, scaled 0–255 (§10) |
| 6 | Direction-change feedback | Not in v1 (FOM only) |
| 7 | 2.5 GT/s path | Same DSP path in NRZ mode at 2.5 GBaud, FFE/DFE bypassed (no EQ at 2.5 GT/s), bang-bang CDR |
| 8 | PIPE Q0/Q1 preset index codes | Use the codes as listed in PIPE Table 7-17 (possible PIPE typo) |
| 9 | Bit order of PAM4 symbols in a byte | §4; checked against Figure 4-24 (PH1) |
