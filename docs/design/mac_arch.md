# Logical PHY (MAC) architecture, 2.5 GT/s (M5)

The MAC trains the Link to L0 over a PIPE 7.1 SerDes-architecture interface ([phy_arch.md](phy_arch.md)). In Configuration.Idle and L0 it sends the flits the flit layer gives it and passes received flits up (see [link_arch.md](link_arch.md)); in Non-Flit Mode it sends Idle data. Rates above 2.5 GT/s come in M8.

## 1. Structure

```
 PIPE RX (RxCLK) ─▶ p6_rx_lane ×N ──words──▶ p6_rx_deskew ──▶ p6_rx_data ── IDLE Flit / Idle data seen
                       │ TS1/TS2                                     │
                       ▼                                             ▼
 PIPE status ─▶ p6_pipe_ctrl ◀──▶ p6_ltssm ◀────────────────────────┘
 PIPE command ◀─┘                   │ mode, Link / Lane numbers, configured lanes, logical lanes
                                    ▼
 PIPE TX ◀──────────────────── p6_tx
```

| Block | File | Job | Spec |
|---|---|---|---|
| `p6_mac` | `rtl/ctrl/mac/p6_mac.sv` | Top: PIPE ports, status outputs, word strobe (one word per lane every other PCLK) | — |
| `p6_pipe_ctrl` | `p6_pipe_ctrl.sv` | Reset# and PhyStatus, PowerDown changes (P1 in Detect, P0 after), receiver detection | PIPE §8.2, §8.3, §8.7 |
| `p6_rx_lane` | `p6_rx_lane.sv` | Per lane: elastic buffer, polarity, symbol lock, 8b/10b decode, Ordered Set alignment, SKP removal, TS parse | 4.2.1, 4.2.5.5, 4.2.8 |
| `p6_rx_align` | `p6_rx_align.sv` | Finds a comma in the raw 80-bit words and cuts the stream into symbols | 4.2.1.1 |
| `p6_rx_symalign` | `p6_rx_symalign.sv` | Puts every Ordered Set at symbol 0 of a word; removes SKP Ordered Sets (1–5 SKPs) | 4.2.8.1 |
| `p6_rx_ts_parse` | `p6_rx_ts_parse.sv` | TS1/TS2 fields; inverted identifiers request a polarity flip | 4.2.5.1, 4.2.5.5 |
| `p6_rx_deskew` | `p6_rx_deskew.sv` | Lines up the configured lanes | 4.2.5.12 |
| `p6_rx_data` | `p6_rx_data.sv` | Descrambles; assembles received flits in flit byte order and passes them up (`rx_flit`); recognizes IDLE Flits for the LTSSM (Flit Mode) or Idle data (Non-Flit Mode) | 4.2.1.3, 4.2.3, 4.2.7.3.6 |
| `p6_idle_flit` | `p6_idle_flit.sv` | CRC and ECC bytes of an IDLE Flit, computed by `p6_flit_crc` / `p6_fec_enc` from constant input (IDLE Flit check) | Table 4-16 |
| `p6_tx` | `p6_tx.sv` | TS1/TS2, SKP, the flits given by the flit layer (`tx_flit`), Idle data; scrambling; 8b/10b; TxElecIdle; TxDataValid | 4.2.1, 4.2.5.1, 4.2.8.4 |
| `p6_ltssm` | `p6_ltssm.sv` | Link training state machine | 4.2.6, 4.2.7 |

## 2. Data path at 2.5 GT/s

| Item | Value | Notes |
|---|---|---|
| PCLK | 62.5 MHz | PIPE PCLK Rate 0 |
| Word | 80 bits = 8 symbols per lane | PIPE width 3 |
| TX rate | one word per lane every other PCLK | TxDataValid toggles |
| RX | 80-bit RxData per RxCLK (PCLK / 2), raw and unaligned | The MAC aligns (SerDes architecture) |
| Elastic buffer | `p6_fifo_async`, 8 words per lane | Crosses RxCLK → PCLK. No clock offset is modeled yet, so no SKP add/remove is needed for rate; SKP Ordered Sets are removed in `p6_rx_symalign` |

**Word alignment.** After `p6_rx_symalign`, every Ordered Set starts at symbol 0 of a word. A TS is exactly 2 words. A flit is 256 / width symbols per lane (16 to 256), a multiple of 8, so flits stay word-aligned. SKP Ordered Sets are removed. The next word is flagged so the descrambler reloads its seed there (COM resets the LFSR; SKP does not advance it).

**SKP transmission.** Every 1180 symbol times at a unit boundary (§4.2.8.4), the transmitter sends one word holding two SKP Ordered Sets back to back. This keeps the transmit word boundary. Receivers accept back-to-back SKP Ordered Sets.

**Deskew.** Each lane's aligned words go into a FIFO, tagged with the symbol time at which the word's last symbol arrived (7 bits, mod 128). The time is built from the elastic-buffer read count (the same on all lanes) times 8, plus the symbol offset found by `p6_rx_align` and the symbol's place in the word. The reader drops words until every configured lane shows the first word of a TS at its head. If those heads arrived at most 7 symbol times apart, they are the same TS: from then on all lanes are read together. Later TS heads are checked again; a mismatch or a full FIFO restarts the search. The LTSSM leaves Configuration.Complete only after deskew is done.

| Heads compared | Arrival difference | Why |
|---|---|---|
| Same TS on two lanes | 0 to 5 symbol times | LRX-SKEW is 20 ns = 5 symbol times at 2.5 GT/s (Table 8-11) |
| Neighbouring TSs (a lane came up one TS later) | 11 or more symbol times | TS COMs are 16 symbol times apart on a lane |
| Limit used | 7 symbol times | Between the two ranges |

A stamp of whole words (the first design) could not tell these apart. A lane that comes up one TS late can show a stamp only one word away from the other lanes' first TS. The block test `test_deskew` has that case.

**One LFSR per direction.** All lanes of a Link are in step (TX by construction, RX after deskew), so one LFSR per direction serves all lanes (§4.2.1.3 allows this).

## 3. LTSSM

| State | Spec | Sends | Leaves when |
|---|---|---|---|
| Detect.Quiet | 4.2.7.1.1 | Electrical Idle (PowerDown = P1) | 12 ms, or a lane leaves Electrical Idle |
| Detect.Active | 4.2.7.1.2 | Receiver detection through PIPE | All lanes → Polling; none → Quiet; some → detect again after 12 ms, same lanes → Polling |
| Polling.Active | 4.2.7.2.1 | TS1 PAD/PAD (PowerDown = P0 first) | ≥ 1024 TS1 sent and 8 consecutive TS1/TS2 PAD on all lanes. 24 ms: lanes that trained → Polling.Configuration, else Detect |
| Polling.Configuration | 4.2.7.2.3 | TS2 PAD/PAD | 8 consecutive TS2 on any lane, 16 TS2 sent after the first received |
| Configuration.Linkwidth.Start | 4.2.7.3.1 | DSP: TS1 Link N. USP: PAD | DSP: 2 TS1 with its Link number. USP: 2 TS1 with a Link number (after late lanes settle) |
| Configuration.Linkwidth.Accept | 4.2.7.3.2 | DSP: Link N. USP: echoes N on the lanes that got it | Lane numbers chosen → Lanenum.Wait; Flit_Mode_Enabled set |
| Configuration.Lanenum.Wait | 4.2.7.3.4 | TS1 with Lane numbers; other lanes PAD/PAD | DSP: received numbers changed on all lanes. USP: numbers changed or TS2 |
| Configuration.Lanenum.Accept | 4.2.7.3.3 | TS1 | DSP: numbers match, or are reversed (lane reversal) → Complete; a smaller group matches → narrower Link. USP: matching TS2 → Complete |
| Configuration.Complete | 4.2.7.3.5 | TS2 with the agreed numbers; unused lanes idle | 8 TS2 with matching numbers on all lanes, 16 TS2 sent, deskew done |
| Configuration.Idle | 4.2.7.3.6 | IDLE Flits or Idle data | 2 IDLE Flits received and 4 sent after the first (Flit Mode); 8 Idle symbols received and 16 sent (Non-Flit) |
| L0 | 4.2.7.5 | IDLE Flits / Idle data with SKPs | — |

All Configuration substates also go to Detect on their timeout (24 ms / 2 ms) or when all lanes receive two TS1 with PAD Link and Lane numbers.

**Counting received TS.** For each lane, `cnt` counts consecutive identical TS (same type, Link, Lane and rate ID) that meet the current state's condition for that lane. It restarts at every state change. "Two consecutive" is `cnt ≥ 2`, "eight" is `cnt ≥ 8`.

**Lane numbering**

| Role | Rule | Spec |
|---|---|---|
| Downstream | Lane numbers 0..w-1 on the widest group (1, 2, 4, 8, 16) that includes lane 0, or with lane reversal the top lane | 4.2.7.3.2.1 |
| Upstream | Send back the received numbers 0..m-1 (reversed if needed); without lane reversal, send its own numbers and let the other side reverse | 4.2.7.3.2.2 |
| Both | Logical lane of a physical lane = the Lane number agreed in Configuration.Complete. Flit byte k goes on logical lane k mod width | 4.2.3 |

**Not built yet**

| Feature | Spec | Milestone |
|---|---|---|
| Recovery, speed change, equalization, 64 GT/s (1b/1b, PAM4, Gray coding, precoding) | 4.2.7.4, 4.2.3.1 | M8 |
| Hot Reset, Disabled, Loopback, Polling.Compliance | 4.2.7.2.2, 4.2.7.9–4.2.7.11 | M8 (Hot Reset), later for the others |
| L0s, L1, L2, L0p | 4.2.7.6–4.2.7.8, 4.2.6.7 | M10 |
| Clock offset (SRNS/SRIS ppm): SKP add/remove in the elastic buffer | 4.2.8 | When the channel model gets ppm |
| Crosslinks, upconfigure, Modified TS1/TS2 | 4.2.5.1, 4.2.7.3 | Not in v1.0 |

## 4. Parameters

| Parameter | Meaning | Default |
|---|---|---|
| `NUM_LANES` | 1, 2, 4, 8 or 16 | 4 |
| `IS_DSP` | 1 = Downstream Port (Root Port), 0 = Upstream Port (Endpoint) | 0 |
| `LINK_NUM` | Link number a Downstream Port sends | 0 |
| `LANE_REVERSAL` | Optional lane reversal supported | 1 |
| `FLIT_MODE` | Advertise Flit Mode | 1 |
| `FAST_SIM` | Short timeouts for simulation (12 ms → 2 µs, 2 ms → 40 µs, ...) | 0 |

## 5. Status outputs

| Output | Meaning |
|---|---|
| `ltssm_state` | Current state (`p6_mac_pkg::ltssm_t`) |
| `link_up`, `link_width`, `flit_mode` | Configured Link |
| `lanes_configured`, `lane_logical` | Which physical lanes are in the Link and their logical numbers |
| `rx_locked`, `rx_inverted`, `deskew_ok` | Per-lane symbol lock and polarity, lane deskew done |
| `to_detect`, `rx_code_err`, `rx_flit_cut`, `rx_misalign` | Pulses for counters and tests |

## 6. Verification

| Test | File | Shows |
|---|---|---|
| `test_mac_train` | `dv/test/mac/test_mac_train.py` | The RTL MAC trains with the VIP over PIPE: x1, x4, x16 as Endpoint; x4, x16 as Root Port; skew + polarity + lane reversal; x8 DUT with a x4 partner; Non-Flit Mode; reversal done by the DUT; a reversed board where neither side can reverse (no L0, back to Detect). Each passing case checks L0 on both ends, width and mode, Lane numbers across each wire, polarity per lane, error-free IDLE Flits both ways, no PIPE rule broken (VIP PIPE monitor), and every LTSSM state visited |
| `test_symalign` | `dv/test/symalign/test_symalign.py` | `p6_rx_symalign` vs. a Python model: random TS, data and SKP Ordered Sets with 1–5 SKPs |
| `test_rx_align`, `test_ts_parse` | `dv/test/mac_blocks/test_rx_front.py` | `p6_rx_align` vs. a bit-level model: random comma offsets, polarity, lock loss on Electrical Idle and `unlock_i`. `p6_rx_ts_parse` vs. a model that decides from word contents: TS0 detection, TS1/TS2 fields, PAD Link / Lane, inverted TS identifiers (D21.5 / D26.5) |
| `test_rx_lane_stamps` | `dv/test/mac_blocks/test_rx_front.py` | Two `p6_rx_lane`s (`tb_rx_lane2.sv`) get the same TS1 stream at different random bit positions; for every TS the difference of their stamps equals the real difference in arrival symbol time |
| `test_deskew` | `dv/test/mac_blocks/test_rx_back.py` | `p6_rx_deskew`: skews of 0–5 symbol times, a skew change mid-stream (detected, re-aligned), lane masks, lanes that come up one or more TSs late (including first heads exactly 11 symbol times apart), a lane that stops (FIFO full). Every output must hold the same word on all lanes, one word up each time |
| `test_rx_data` | `dv/test/mac_blocks/test_rx_back.py` | `p6_rx_data`: words built as a transmitter sends them (TS, removed SKP, flits striped over logical lanes, scrambled) at x1/x2/x4 with a random lane order. Every flit byte for byte; IDLE Flits flagged; flits cut by an Ordered Set reported; Non-Flit Idle data |
| `test_tx` | `dv/test/mac_blocks/test_mac_ctrl.py` | `p6_tx`: every output bit decoded per lane by the VIP receiver (comma lock, 8b/10b with disparity, Ordered Sets, descrambling). TS1/TS2 fields per lane, SKP every 1180–1538 symbol times, Electrical Idle on unused lanes, flits rebuilt from the lanes equal the flits taken (x4, x2, x1, random lane order), Idle data 00h |
| `test_pipe_ctrl` | `dv/test/mac_blocks/test_mac_ctrl.py` | `p6_pipe_ctrl` with a PHY responder with random delays: Reset# held 16 PCLKs, PowerDown changes only after PhyStatus, receiver detection only in P1, detected-lane mask equals RxStatus 011b per lane |
| `test_ltssm` | `dv/test/mac_blocks/test_mac_ctrl.py` | `p6_ltssm` with a scripted partner: full path to L0 with the transmitter settings of every state (TS type, PAD / Link / Lane numbers); every timeout (Polling.Active, Polling.Configuration, Linkwidth.Start, each Configuration substate) goes to Detect after exactly its FAST_SIM length; partial receiver detection (same lanes twice → Polling on those lanes, different lanes → Detect); all-PAD TS1 in Linkwidth.Accept → Detect |

**Formal proofs** (`make formal`, k-induction, all inputs):

| Job | Block | Proven |
|---|---|---|
| `p6_rx_symalign` | `p6_rx_symalign` | Buffer never over- or under-runs; words go out only with 8 symbols; no symbol lost or reordered between a COM and the next Ordered Set (tracked symbol reaches the output port at its place) |
| `p6_rx_deskew` | `p6_rx_deskew` (x2) | FIFO occupancy ≤ depth; pops only from non-empty configured lanes; aligned reads take one word from every configured lane; data integrity of a tracked word |
| `p6_mac_ctrl` | `p6_pipe_ctrl`, `p6_tx`, `p6_rx_data`, `p6_rx_align` | PIPE handshake rules (PowerDown only P0/P1, TxDetectRx only in P1 with nothing pending, no PowerDown change while one is pending); transmit unit lengths and SKP spacing counter, flit taken only at a flit unit start; flit word counter bounds; comma offset inside the window |
| `p6_ltssm` | `p6_ltssm` (x2) | Only the allowed state transitions; every timeout leads to a state change; LinkUp only in Configuration.Idle / L0; Electrical Idle in Detect; configured lanes non-empty and a subset of the detected lanes |

**Known gaps.** Recovery, Hot Reset, Disabled and Loopback are M8. The LTSSM block test does not cover Polling.Compliance entry from a received Compliance Receive bit.
