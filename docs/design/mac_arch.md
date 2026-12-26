# Logical PHY (MAC) architecture, 2.5, 32 and 64 GT/s (M5, M8)

The MAC trains the Link to L0 over a PIPE 7.1 SerDes-architecture interface ([phy_arch.md](phy_arch.md)). In Configuration.Idle, Recovery.Idle and L0 it sends the flits the flit layer gives it and passes received flits up (see [link_arch.md](link_arch.md)); in Non-Flit Mode it sends Idle data. Recovery, Hot Reset and 32 / 64 GT/s were added in M8. Sections 1 to 6 describe the 2.5 GT/s path and the LTSSM; sections 7 and 8 the lane coding at 64 and 32 GT/s; section 9 how the rates share the MAC; section 10 equalization.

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
| `p6_msgbus` | `p6_msgbus.sv` | One Lane's MAC end of the PIPE message bus: register writes to the PHY, PHY writes and reads of MAC registers | PIPE 6.1.4, 8.29.1 |
| `p6_eq` | `p6_eq.sv` | Equalization at 32 and 64 GT/s: phases, answers, requests, preset table, precoding (section 10) | 4.2.4, 4.2.7.4.2 |
| `p6_eq_bus` | `p6_eq_bus.sv` | One Lane: equalization jobs as groups of PHY register writes, registers the PHY writes back | phy_arch.md §6 |
| `p6_rx_lane` | `p6_rx_lane.sv` | Per lane: elastic buffer, polarity, symbol lock, 8b/10b decode, Ordered Set alignment, SKP removal, TS parse | 4.2.1, 4.2.5.5, 4.2.8 |
| `p6_rx_skp_drop` | `p6_rx_skp_drop.sv` | Clock tolerance at 32 and 64 GT/s: shortens SKP Ordered Sets before the elastic buffer | 4.2.8, 4.3.6.7 |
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
| Elastic buffer | `p6_fifo_async`, 8 words per lane | Crosses RxCLK → PCLK. PCLK can take a word every clock and gets one every other clock, so a partner that is faster (up to 600 ppm) is no problem; SKP Ordered Sets are removed in `p6_rx_symalign`. 32 and 64 GT/s: below |

**Word alignment.** After `p6_rx_symalign`, every Ordered Set starts at symbol 0 of a word. A TS is exactly 2 words. A flit is 256 / width symbols per lane (16 to 256), a multiple of 8, so flits stay word-aligned. SKP Ordered Sets are removed. The next word is flagged so the descrambler reloads its seed there (COM resets the LFSR; SKP does not advance it).

**K Symbols inside a flit at 2.5 GT/s.** One wrong bit can turn a data Symbol into a K Symbol. In a Data Stream in Flit Mode (L0) this is an error for the FEC, like any other wrong byte (§4.2.1.1.3):

| Case | What the receiver does |
|---|---|
| COM alone, inside the data | Stays where it is. A COM moves the stream of a Lane only with a second sign of an Ordered Set: SKP, IDL or PAD right behind it, or a COM 16 Symbols before it (second TS1 of a partner in Recovery) |
| Other K Symbol or invalid code | One wrong byte; the flit goes on |
| COM as Symbol 0 on every configured Lane at once (x1: with a K Symbol behind it) | An Ordered Set. The started flit is cut (`cut_o`): see the next row |
| Any Ordered Set in the middle of a flit | Symbols were lost, or it was a false one. The flit layer gets an invalid flit (`lost_o`), so its sequence number is counted and it is sent again (§4.2.3.4.2.1) |
| SKP with the wrong disparity, also right behind a SKP Ordered Set | One wrong byte, not a longer SKP Ordered Set: one wrong bit can make a SKP out of data only with the wrong disparity (Appendix B), and the COM in front has set it right |
| A word that looks like the start of a TS on one Lane | `p6_rx_deskew` stays aligned: it checks TS against each other only outside of this Data Stream |

Limits (but for the last row, the data stays right; it needs a replay or a Recovery):

| Damage | Result |
|---|---|
| Two damaged Symbols side by side that look like COM + SKP, not at the start of a flit; at x1 also COM + PAD, IDL or COM | An Ordered Set out of place: Recovery at once (see below), with any number of Lanes |
| COM + SKP exactly at the start of a flit | No signal at once: it looks like a SKP Ordered Set where one may be. The flits behind it are shifted and fail CRC. The next real SKP Ordered Set is out of place then and starts Recovery |
| Several of these between two real SKP Ordered Sets | Not seen if the Symbols taken away add up to a whole flit on every Lane: a flit could then be replaced without an error. One of them takes 8 Symbols at most (COM and 7 SKP), so it needs at least 2 on each Lane at x16 (16 Symbols of a flit per Lane) and 32 at x1 (256) |

**Data that never came, in L0 (all rates).** When a Lane loses its lock, whole flits can be missing, and nobody can count them. The next flit without an explicit number would get the number of a lost one. So `p6_mac` (`data_lost`) sends the LTSSM to Recovery at once, where the sequence numbers are exchanged again (§4.2.3.4.2.1). The deskew buffers are cleared in the clock in which L0 ends, before any word behind the gap. From the signal on no flit goes to the flit layer until that exchange, except the invalid one that `lost_o` reports.

| | |
|---|---|
| Lane without Symbol lock (2.5 GT/s) or Block alignment (32, 64 GT/s) | Recovery, as soon as the Lane is not in Electrical Idle. A loss in Configuration.Idle or Recovery.Idle counts too, once in L0 |
| Lanes out of step (`p6_rx_deskew` not aligned, also after a full buffer) | Recovery |
| 2.5 GT/s, Flit Mode: an Ordered Set that does not start at Symbol 0 of a word (`moved_o`) | Recovery. A flit is a multiple of 8 Symbols on each Lane, so in a stream in step this cannot happen, whatever the length of a SKP Ordered Set |
| 2.5 GT/s: one Lane is shifted because one of its SKP Ordered Sets was damaged | Every flit fails its check until the next SKP Ordered Set (6.2 µs at most), which does not start at Symbol 0 on that Lane then (`moved_o`). If exactly 8 Symbols are left in the data (two SKP Ordered Sets back to back, both damaged), the next one cuts a flit instead (`lost_o`) |
| 2.5 GT/s, Flit Mode: an Ordered Set cuts a flit (`lost_o`) | Recovery |
| 32 and 64 GT/s: a Lane in use shows neither flit data nor an EIOS (`stream_end_o` of `p6_rx_deskew`) | Recovery. An EIEOS has ended the Data Stream; after a real one TS come. One damaged Symbol can make a false one at 32 GT/s (symbol 0 of a SKP Ordered Set, 99h to 00h) |
| ... while other Lanes go on, or have an EIOS | Also a Framing Error (§4.2.3.2; at 32 GT/s a Receiver may check it, §4.2.2.3.4) |
| Lane that has received an EIOS in L0 (L1, L2, L0p) | Does not count, until it receives TS again |
| Lane that is off for L0p | Does not count |

**Known limit at 64 GT/s (DV-16).** If a Recovery comes in the middle of an L0p width increase, the FIFO of a Lane that was being added can fill up while `p6_rx_deskew` still searches; all FIFOs are cleared then, and the last common marker can be lost. The Link waits in Recovery.Idle until its timeout (2 ms; 40 µs with `FAST_SIM`) and trains again. No wrong data.

**Clock tolerance at 32 and 64 GT/s.** Without SRIS the partner may send up to 600 ppm faster than PCLK runs: one word too many every 1666 clocks (§4.2.8). The receive path takes one word per PCLK, so `p6_rx_skp_drop` takes a part out of every SKP Ordered Set in the RxCLK domain. A slower partner only leaves gaps.

| | 32 GT/s | 64 GT/s |
|---|---|---|
| Removed from each SKP | 4 SKP Symbols (32 bits) | 8 bytes (64 bits) |
| Rate gained with SKPs 375 / 750 Blocks apart | 656 ppm | 664 ppm |
| Found by | 2 equal half words of the pattern 99h | 5 equal half words of the pattern F0h 0Fh |
| EIOS, the same pattern at another position | Loses its last 4 symbols. `p6_rx32_lane` reports it from its first half (symbols 0–3 decide, §4.2.5.3). If Electrical Idle comes before that half is complete or has been taken, the Sync Header and symbols 0–3 in its buffer are enough | Shorter than 5 half words at any offset: stays whole |
| No RxValid or Electrical Idle | One idle word of four is left out; else the buffer would be full when the data starts | The same |

The words are not aligned yet at this point. A whole number of pattern periods is taken out of a run of them, so nothing else moves. The arrival times for the deskew at these rates come from a PCLK counter, not from a count of words: the recovered clocks of the Lanes start one by one and slip while the receivers train.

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
| Configuration.Complete | 4.2.7.3.5 | TS2 with the agreed numbers; unused lanes idle | 8 TS2 with matching numbers and, at 2.5 GT/s, identical Retimer Present bits on all lanes, 16 TS2 sent, deskew done. The Retimer bits of any lane go to Link Status 2 |
| Configuration.Idle | 4.2.7.3.6 | IDLE Flits or Idle data | 2 IDLE Flits received and 4 sent after the first (Flit Mode); 8 Idle symbols received and 16 sent (Non-Flit) |
| L0 | 4.2.7.5 | IDLE Flits / Idle data with SKPs | TS1 / TS2 on a configured lane, directed (`retrain`: REPLAY_NUM rollover, Sequence Number Handshake timeout, Flow Control Update timeout, Retrain Link; `hot_reset_req` on a Downstream Port), or Electrical Idle detected on all configured lanes for 128 µs (permitted by 4.2.7.5), or an EIOS that was not agreed → Recovery.RcvrLock. `low_req`: EIOS sent and received → L1 or L2 ([pm_arch.md](pm_arch.md)) |
| L1, L2 | 4.2.7.7, 4.2.7.8 | Electrical Idle (PowerDown = P1) | L1: `low_wake` or an exit from Electrical Idle → Recovery.RcvrLock. L2: an exit → Detect |
| Recovery.RcvrLock | 4.2.7.4.1 | TS1 with the configured Link and Lane numbers | 8 consecutive TS1/TS2 with our numbers and speed_change = 0 on all configured lanes → RcvrCfg (with Extended Synch set, not before 1024 TS1 were sent). 24 ms: Configuration (a TS with our numbers arrived) or Detect |
| Recovery.RcvrCfg | 4.2.7.4.4 | TS2, same numbers; Hot Reset bit set by a Downstream Port directed to Hot Reset (Flit Mode) | 8 consecutive TS2 with our numbers, same rate ID, speed_change = 0 on all configured lanes, 16 TS2 sent after one received, deskew done (2.5 GT/s only) → Recovery.Idle. 48 ms → Detect |
| Recovery.Idle | 4.2.7.4.5 | IDLE Flits / Idle data | Hot Reset if directed (Downstream Port), if the 8 TS2 of RcvrCfg had the Hot Reset bit (Upstream Port, Flit Mode), or on 2 TS1 with it (Upstream Port, Non-Flit Mode). 2 TS1 with Lane PAD → Configuration. Same L0 rule as Configuration.Idle. 2 ms → RcvrLock once, then Detect |
| Hot Reset | 4.2.7.11 | TS1 with the Hot Reset bit and the configured numbers; LinkUp = 0 | Directed (Downstream Port): 2 TS1 with the Hot Reset bit → Detect (unless still directed). Not directed: such TS1 restart the 2 ms timer; 2 ms without them → Detect |

All Configuration substates also go to Detect on their timeout (24 ms / 2 ms) or when all lanes receive two TS1 with PAD Link and Lane numbers. Configuration.Idle goes to Recovery.RcvrLock after 2 ms, once (idle_to_rlock_transitioned is set to FFh at 2.5 GT/s), then to Detect.

**Recovery details**

| Item | Rule | Spec |
|---|---|---|
| LinkUp | Stays 1 through Recovery and through Configuration entered from Recovery; 0 in Hot Reset | 4.2.7.3.6, 4.2.7.11 |
| Configuration from Recovery | The configured lanes become the active lanes; Flit_Mode_Enabled is not set again (only while LinkUp = 0) | 4.2.7.3.1, 4.2.7.3.2 |
| Deskew | Cleared on entry to Recovery.RcvrLock; must be done before leaving Recovery.RcvrCfg (8b/10b) | 4.2.7.4.4 |
| Symbol lock check (2.5 GT/s) | Two commas in a row at the same position off the symbol boundary, with none at a boundary between them, drop the lock. Without this a lock taken on a false comma can stay forever: an inverted TS1 read at a wrong bit position can decode with no code error | 4.2.1.1 (method is implementation specific) |
| Recovery.RcvrCfg exit | The eight TS2 count once seen, with their Hot Reset bit, also when TS1 follow: a Downstream Port on its way to Hot Reset sends TS1 right after its 16 TS2 | 4.2.7.4.4 |
| Recovery.Idle to Hot Reset | When Hot Reset is already decided, TS1 are sent in Recovery.Idle and no Data Stream is started | 4.2.7.4.4 (implementation note) |
| "Identical" TS | Same type, Link and Lane numbers, rate ID, Hot Reset bit and Enhanced Link Behavior Control (the bits the state rules compare) | 4.2.7.4, 4.2.7.11 |
| IDLE Flit Handshake | `idle_hs` pulses when Configuration.Idle or Recovery.Idle is entered; the flit layer restarts its handshake phases | 4.2.3.4.2.1.1 |
| Polling.Configuration exit | 8 consecutive TS2 "are received": once seen in the state it counts, even if the partner already sends the TS1 of Configuration. The M5 version required the last 8 to be TS2 at the moment the 16th TS2 was sent, which failed when the partner was ahead (found by the Hot Reset test) | 4.2.7.2.3 |
| Speed change | See section 8, "Speed change". `p6_mac` starts one (`speed_req`) if No Equalization Needed or Equalization Bypass was negotiated (section 10) | 4.2.7.4.3, 4.2.7.3.6 |
| Electrical Idle in Recovery.Speed after a failed negotiation | Inferred only while no configured Lane is out of Electrical Idle: after an equalization timeout the partner may send for a long time, because its phase timeouts differ | 4.2.7.4.3, Table 4-39 |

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
| Equalization redo, 8 and 16 GT/s equalization, Phases 2 and 3 skipped by a Downstream Port | 4.2.4, 4.2.7.4.2 | See section 10, gaps |
| Disabled, Loopback (every Port must be able to be a Loopback Follower, 4.2.6.11), Polling.Compliance; Recovery.RcvrCfg → Configuration (partner-initiated width change in Flit Mode); directed Configuration / Disabled / Loopback from Recovery.Idle | 4.2.7.2.2, 4.2.7.4.4, 4.2.7.9–4.2.7.10 | Later. A partner that starts a width change makes this side time out in Recovery.RcvrCfg (48 ms) and train again from Detect |
| L0s | 4.2.7.6 | Not planned (Flit Mode uses L0p) |
| SRIS (5600 ppm) | 4.2.8 | Not in v1.0. SRNS (600 ppm) is built |
| Crosslinks, upconfigure, Modified TS1/TS2 | 4.2.5.1, 4.2.7.3 | Not in v1.0 |

## 4. Parameters

| Parameter | Meaning | Default |
|---|---|---|
| `NUM_LANES` | 1, 2, 4, 8 or 16 | 4 |
| `IS_DSP` | 1 = Downstream Port (Root Port), 0 = Upstream Port (Endpoint) | 0 |
| `LINK_NUM` | Link number a Downstream Port sends | 0 |
| `LANE_REVERSAL` | Optional lane reversal supported | 1 |
| `FLIT_MODE` | Advertise Flit Mode | 1 |
| `FAST_SIM` | Short timeouts for simulation (12 ms → 2 µs, 2 ms → 40 µs, 24 ms → 200 µs, 48 ms → 400 µs, 128 µs → 16 µs, ...) | 0 |

## 5. Status outputs

| Output | Meaning |
|---|---|
| `ltssm_state` | Current state (`p6_mac_pkg::ltssm_t`) |
| `link_up`, `link_width`, `flit_mode` | Configured Link |
| `lanes_configured`, `lane_logical` | Which physical lanes are in the Link and their logical numbers |
| `rx_locked`, `rx_inverted`, `deskew_ok` | Per-lane symbol lock and polarity, lane deskew done |
| `to_detect`, `rx_code_err`, `rx_flit_cut`, `rx_misalign` | Pulses for counters and tests |
| `link_sts` | Equalization status, precoding and received presets for the 32.0 and 64.0 GT/s registers ([err_arch.md](err_arch.md) §8) |
| `rx_link_err` | Pulse: Framing Error in L0 (Receiver Error) |
| `hot_reset`, `idle_hs` | LTSSM in Hot Reset; pulse when Configuration.Idle or Recovery.Idle is entered (to the flit layer) |

L0p (`l0p_*`, `lanes_active`, `link_width` = present width) is described in [pm_arch.md](pm_arch.md) §6.

Inputs `retrain` (go to Recovery from L0), `speed_req` (level: go to the highest common rate) and `hot_reset_req` (Downstream Port: start and hold a Hot Reset) are the "directed" requests of §4.2.7.5 and §4.2.7.11. `eq_byp_dis` and `eq_noeq_dis` are the disable bits of the 32.0 GT/s Control Register (§7.7.6.3).

## 6. Verification

| Test | File | Shows |
|---|---|---|
| `test_mac_train` | `dv/test/mac/test_mac_train.py` | The RTL MAC trains with the VIP over PIPE: x1, x4, x16 as Endpoint; x4, x16 as Root Port; skew + polarity + lane reversal; x8 DUT with a x4 partner; Non-Flit Mode; reversal done by the DUT; a reversed board where neither side can reverse (no L0, back to Detect); Fundamental Reset of the DUT in L0, then a new training. Each passing case checks L0 on both ends, width and mode, Lane numbers across each wire, polarity per lane, error-free IDLE Flits both ways, no PIPE rule broken (VIP PIPE monitor), and every LTSSM state visited. M8 cases: Recovery started by the VIP (TS1 in L0) or by the DUT (`retrain`), as Endpoint and Root Port, Flit and Non-Flit Mode; Hot Reset directed by the VIP (DUT Endpoint, Flit and Non-Flit Mode) and by the DUT (Root Port). Both ends must take the Recovery / Hot Reset path and come back to L0 with the same checks |
| `test_mac_train`, data lost in L0 | `dv/test/mac/test_mac_train.py` | The DUT must leave L0 by itself at once and train back. 2.5 GT/s: a Lane loses Symbol lock (`unlock`), two damaged symbols look like an Ordered Set in the middle of a word (`moved`) or of a flit (`cut`). 32 and 64 GT/s: a false EIEOS in an Ordered Set slot (`eieos`). 64 GT/s: a SKP Ordered Set of 32 or 48 bytes on one Lane (`skp_short`, `skp_long`), with a Receiver Error |
| `test_symalign` | `dv/test/symalign/test_symalign.py` | `p6_rx_symalign` vs. a Python model: random TS, data and SKP Ordered Sets with 1–5 SKPs; in a Data Stream in L0: single K symbols in the data stay where they are, TS1 in the middle of a flit move the stream and give `moved_o` once |
| `test_rx_align`, `test_ts_parse` | `dv/test/mac_blocks/test_rx_front.py` | `p6_rx_align` vs. a bit-level model: random comma offsets, polarity, lock loss on Electrical Idle and `unlock_i`. `p6_rx_ts_parse` vs. a model that decides from word contents: TS0 detection, TS1/TS2 fields, PAD Link / Lane, inverted TS identifiers (D21.5 / D26.5) |
| `test_rx_lane_stamps` | `dv/test/mac_blocks/test_rx_front.py` | Two `p6_rx_lane`s (`tb_rx_lane2.sv`) get the same TS1 stream at different random bit positions; for every TS the difference of their stamps equals the real difference in arrival symbol time |
| `test_rx_lane_skp` | `dv/test/mac_blocks/test_rx_front.py` | L0: one wrong bit makes a SKP out of the data symbol behind a SKP Ordered Set of 1–5 SKPs: one wrong symbol, the others keep their place |
| `test_deskew` | `dv/test/mac_blocks/test_rx_back.py` | `p6_rx_deskew`: skews of 0–5 symbol times, a skew change mid-stream (detected, re-aligned), lane masks, lanes that come up one or more TSs late (including first heads exactly 11 symbol times apart), a lane that stops (FIFO full). Every output must hold the same word on all lanes, one word up each time. False markers on one lane in L0 at 2.5 GT/s do not end the alignment |
| `test_rx_data` | `dv/test/mac_blocks/test_rx_back.py` | `p6_rx_data`: words built as a transmitter sends them (TS, removed SKP, flits striped over logical lanes, scrambled) at x1/x2/x4 with a random lane order. Every flit byte for byte; IDLE Flits flagged; flits cut by an Ordered Set reported; Non-Flit Idle data |
| `test_rx_data_pair` | `dv/test/mac_blocks/test_rx_back.py` | x1 in L0 at 2.5 GT/s: COM with PAD, IDL or COM behind it in every word of a flit: never fewer reports (`flit_valid_o`, `lost_o`) than flits |
| `test_tx` | `dv/test/mac_blocks/test_mac_ctrl.py` | `p6_tx`: every output bit decoded per lane by the VIP receiver (comma lock, 8b/10b with disparity, Ordered Sets, descrambling). TS1/TS2 fields per lane, SKP every 1180–1538 symbol times, Electrical Idle on unused lanes, flits rebuilt from the lanes equal the flits taken (x4, x2, x1, random lane order), Idle data 00h |
| `test_pipe_ctrl` | `dv/test/mac_blocks/test_mac_ctrl.py` | `p6_pipe_ctrl` with a PHY responder with random delays: Reset# held 16 PCLKs, PowerDown changes only after PhyStatus, receiver detection only in P1, detected-lane mask equals RxStatus 011b per lane |
| `test_msgbus` | `dv/test/mac_blocks/test_msgbus.py` | `p6_msgbus` against a model of the PHY end: write groups in both directions, reads, no write before write_ack, `hold_i` only stops new groups, every broken bus rule is reported |
| `test_ltssm` | `dv/test/mac_blocks/test_mac_ctrl.py` | `p6_ltssm` with a scripted partner: full path to L0 with the transmitter settings of every state (TS type, PAD / Link / Lane numbers); every timeout (Polling.Active, Polling.Configuration, Linkwidth.Start, each Configuration substate) goes to Detect after exactly its FAST_SIM length; partial receiver detection (same lanes twice → Polling on those lanes, different lanes → Detect); all-PAD TS1 in Linkwidth.Accept → Detect |
| `test_ltssm_rare`, `test_ltssm_dsp_narrow` | `dv/test/mac_blocks/test_mac_ctrl.py` | `p6_ltssm`: ways out of the training states that a normal partner never causes: no Idle data twice, no receiver, PAD in the Lanenum states, Lane numbers that are not ours, one Lane that answers in Polling; a Downstream Port that narrows the Link in Lanenum.Accept |
| `test_ltssm_recovery` | `dv/test/mac_blocks/test_mac_ctrl.py` | `p6_ltssm`, M8: Recovery from L0 on a received TS1, when directed and on inferred Electrical Idle (after exactly 128 µs FAST_SIM length); transmitter settings and Training Control in each Recovery state and Hot Reset; one `idle_hs` pulse per Idle substate; Recovery.RcvrLock 24 ms timeout → Detect (silent partner) or Configuration (a TS with our numbers on one lane), then back to L0 with LinkUp held; Recovery.RcvrCfg 48 ms timeout; Configuration.Idle and Recovery.Idle 2 ms timeouts (first to RcvrLock, then Detect); Recovery.Idle → Configuration on Lane PAD; Hot Reset from the TS2 Hot Reset bit (Flit Mode, no IDLE Flit sent first) and from two TS1 with it (Non-Flit), held while the partner sends them, left 2 ms after the last |

**Formal proofs** (`make formal`, k-induction, all inputs):

| Job | Block | Proven |
|---|---|---|
| `p6_rx_symalign` | `p6_rx_symalign` | Buffer never over- or under-runs; words go out only with 8 symbols; no symbol lost or reordered between a COM and the next Ordered Set (tracked symbol reaches the output port at its place); only the symbols before a COM that starts an Ordered Set and whole SKP Ordered Sets are removed; the word after one is marked, no other. **Limit:** the symbol tracking ends at the first K symbol; what one inside a flit does is proven in `p6_rx_flit_pos` |
| `p6_rx_flit_pos` | `p6_rx_symalign` (one lane of x1, x4, x16), `p6_rx_data` (x1, x4, x16), L0 in Flit Mode at 2.5 GT/s | With one damaged symbol anywhere in a flit (§4.2.1.1.3): no symbol of a flit is ever removed, and each flit position gives exactly one flit. The expectation comes from labels that the source puts on the symbols, not from counters of the RTL. **Limits:** one damaged symbol in 17 symbol times; Ordered Sets not damaged; the first symbol behind a SKP Ordered Set not damaged into a SKP; lanes in step; lock, decoder and clock crossing not included |
| `p6_rx_skp_drop` | `p6_rx_skp_drop` | 32 and 64 GT/s: only repeated half words of the SKP pattern are left out, exactly 32 or 64 bits of each run; every other half word comes out once, unchanged, in order. 2.5 GT/s and Electrical Idle: words pass unchanged, at most one idle word of four is left out |
| `p6_rx_hs_lanes` | `p6_rx32_lane`, `p6_rx64_lane` | 32 GT/s: one EIOS gives one `eios_o`, none without its Sync Header and first four symbols at a Block boundary (search for the Block alignment and scrambler cut away; not covered: an EIOS more than a Block behind the head of the buffer). 64 GT/s: every aligned word is parsed once, unchanged; `word_i` has no effect without `valid_i`; a complete EIOS always gives `eios_o`; Framing Error exactly when a SKP Ordered Set in a Data Stream has no SKP_END up to its 5th chunk after the first. **Limit:** words are counted from the alignment of the RTL on; that it gives up its alignment only for a reason is not proven |
| `p6_fifo_async` | `p6_fifo_async` (elastic buffer) | Any clock ratio, resets ending in any order: no overflow or underflow, every word read once, unchanged, in order |
| `p6_rx_deskew` | `p6_rx_deskew` (x2) | FIFO occupancy ≤ depth; pops only from non-empty configured lanes; aligned reads take one word from every configured lane; data integrity of a tracked word of any lane; the lanes go out together only from marker words at most `LIMIT` symbol times apart, and the search ends as soon as they are there; an alignment ends only with a full FIFO, markers that do not fit (not in L0 at 2.5 GT/s) or an L0p error, always reported, else every word goes out. **Limit:** lanes that are out of step without a marker are not noticed here |
| `p6_mac_ctrl` | `p6_pipe_ctrl`, `p6_tx`, `p6_rx_data`, `p6_rx_align` | PIPE handshake rules (PowerDown only P0/P1, TxDetectRx only in P1 with nothing pending, no PowerDown change while one is pending); transmit unit lengths and SKP spacing counter, flit taken only at a flit unit start; flit word counter bounds; comma offset inside the window; every flit unit takes its flit; a detection asked for is made and its result is the RxStatus of the PHY; the aligned word is cut at the offset; a complete EIOS on a symbol boundary is found; every byte of a received flit is the descrambled one of its lane and symbol (x1, x2; task `rx_data4`: up to x4, any descrambling value); symbol lock ends only by Electrical Idle, `unlock_i` or two commas in a row at the same wrong place. **Limit:** the flit word counter of `p6_rx_data` is the RTL's own: that no flit is missed is proven in `p6_rx_flit_pos` only. `p6_rx_data` at x8 is not in `make formal` (`p6_rx_data8.sby`, no result yet) |
| `p6_msgbus` | `p6_msgbus` | Length and framing of every M2P transaction, no write between write_committed and write_ack, receive buffer bound; address and data of every write sent; one write_ack for each committed write received; the writes of a group are given with their address and data |
| `p6_ltssm` | `p6_ltssm` (x2) | Only the allowed state transitions (Figures 4-49 to 4-52, incl. Recovery and Hot Reset); every timeout leads to a state change; LinkUp never in Detect, Polling or Hot Reset, always in L0 and Recovery; an Idle substate goes to RcvrLock at most once before L0 (idle_to_rlock_transitioned); Hot Reset sends TS1 with the Hot Reset bit; Electrical Idle in Detect; configured lanes non-empty and a subset of the detected lanes; at least 1024 TS1 in Polling.Active before the regular exit; 16 TS2 after one was received before the regular exits of Polling.Configuration, Configuration.Complete and Recovery.RcvrCfg (not those by a timeout); TS type, Link and Lane numbers sent in each state; the pulses to the flit layer and the deskew |

**Known gaps.** Disabled and Loopback are not built (Hot Reset is). The LTSSM block test does not cover Polling.Compliance entry from a received Compliance Receive bit. The Recovery paths of a Downstream Port (DUT as Root Port) are tested over PIPE against the VIP, not by the scripted block test, which plays a Downstream Port partner.

## 7. 64 GT/s lane coding (M8, in progress)

The Python reference model `refmodel/pam4.py` is written first; the RTL transmit and receive paths follow and are checked against it.

| Item | Rule | Spec |
|---|---|---|
| UI order | A symbol is 4 UIs; UI j carries bits [2j+1:2j], bit 0 first. In a pair the odd bit is the MSB (G1) | 4.2.3.1.1, Figure 4-24 |
| Gray coding | Scrambled pairs only: P1 = G1, P0 = G1 ^ G0; unscrambled pairs are sent as they are | 4.2.3.1.3 |
| Precoding | Scrambled pairs only, when enabled, never TS0: T = (P − T_prev) mod 4, T_prev = 0 after an unscrambled UI; receive P' = (R + R_prev) mod 4 | 4.2.3.1.4, Tables 4-7, 4-8 |
| TS0 | Symbols 1–7 half scrambled: each UI is level 0 or 3 (the odd bit copied into the even bit); the receiver ignores the even bits | 4.2.3.1.2, Table 4-29 |
| Scrambler | Per-Lane LFSR of 8–32 GT/s; advances on every Ordered Set symbol except SKP; re-seeded after an EIEOS | 4.2.2.4 |
| TS1 / TS2 / TS0 | 8 symbols sent twice; Symbol 7/15 = XOR of symbols 0–6, or DC Balance 00h / FFh (unscrambled) when the running DC Balance at the start of the TS is > +47 / < −47 | 4.2.5.1, Tables 4-28, 4-29 |
| Other Ordered Sets | EIEOS 8×00h + 8×FFh; EIOS 0Fh/F0h; SDS B1h C6h C6h C6h ×4, sent twice; Control SKP 40 bytes: 24 bytes SKP, 8 bytes SKP_END, 8 bytes PHY payload: Payload Type 1b (LFSR: the Lane's scrambler LFSR twice with its parity), Data Parity ×4; the Margin payload is only for Lane Margining | Tables 4-33, 4-38, 4-43, 4-54, 4-55, Figures 4-57, 4-58, §4.2.8.4 |
| Data Parity | Even parity of each Lane's scrambled Data Stream bits since the last SDS / SKP | 4.2.8.3 |

Field tables for TS1/TS2 (`ts_1b1b`, `ts1_1b_eq`, `ts2_1b_eq`) and TS0 (`ts0`) are in `defs/fields/ordered_sets.yaml`, checked by hand-made golden vectors (`dv/test/fields/test_fields_golden.py`). The model is checked by `dv/test/refmodel/test_pam4.py`: Gray mapping, every entry of Tables 4-7 and 4-8, the Table 4-9 example (two bit errors after a DFE burst), Margin CRC = division by x⁵ + x² + 1, EIEOS and TS0 levels, SKP LFSR and Margin payload fields, random Lane streams decoded back (Lanes 0 and 5, precoding on and off) with DC Balance symbols and the Data Parity checked from the receive side, and the LFSR in each SKP equal to the receiver's own LFSR.

**Transmit RTL (`p6_tx64`, `p6_pam4_enc`, `p6_scrambler`).** One 8-symbol word per Lane per PCLK (1 GHz, 80-bit PIPE width, 8 bits used per 10-bit slice).

| Unit | Words | When |
|---|---|---|
| EI | 1 | Electrical Idle (TxElecIdle = 11), kept for at least 20 ns after an EIOS (TTX-IDLE-MIN, Table 8-7); resets the running DC Balance and the Data Parity and re-seeds the LFSR |
| EIOS | 2 | Before Electrical Idle (Table 4-33, §4.2.5.3); in a Data Stream only at an Ordered Set slot |
| TS1 / TS2 / TS0 | 2 | Symbol 0 = identifier, symbols 1–6 per Lane from the LTSSM, Symbol 7/15 = parity or DC Balance symbol, decided once at the start of the TS |
| EIEOS | 2 | Before the first TS after `eieos_req_i`, after every 32 TS (§4.2.5.3), and at the Ordered Set slot that ends a Data Stream; the LFSR is re-seeded after it |
| SDS ×2 | 4 | Start of a Data Stream (`mode = FLIT`) |
| Control SKP | 5 | Right after the SDS pair; every 745 Blocks outside a Data Stream (§4.2.8.4); in each Ordered Set slot of a Data Stream; right after the EIEOS that ends one (§4.2.3.4.5). LFSR payload with this Lane's LFSR and Data Parity; F0h payload while TS0 is sent |
| FLIT | 32 / width | Flit bytes striped over the logical Lanes; an Ordered Set slot after 748 / 374 / 187 / 93 / 46 flits for x16 / x8 / x4 / x2 / x1 (Table 4-21, common clock) |

| Test / proof | Shows |
|---|---|
| `test_tx64` (`dv/test/mac_blocks/test_tx64.py`) | Every word decoded per Lane by an independent receiver (`refmodel.pam4.LaneRx` and a unit parser). TS identifiers and symbols 1–6 as asked (TS0 on its odd bits), valid halves, DC Balance symbols exactly when the running balance (tracked from the levels) is past ±47, otherwise the parity decoded as a scrambled symbol; TS0 only on levels 0 / 3; EIEOS before the first TS after a request and at most 32 TS apart; SKP 740–750 Blocks apart outside a Data Stream; SKP payload = LFSR payload with the receiver's own LFSR and the Data Parity computed from the received data; Data Stream: two SDS, a SKP, every flit byte equal to the flits taken, an Ordered Set after exactly the Table 4-21 number of flits, the stream ended by EIEOS + SKP. x4 with a random logical Lane order (precoding off and on), x2 on Lanes 1–2 |
| `p6_tx64` proof (`dv/formal/p6_tx64.sby`, k-induction; scrambler and PAM4 coder black-boxed) | Unit lengths; at most 32 TS between EIEOS; the SKP spacing counter bounded; the Ordered Set slot after exactly the Table 4-21 number of flits; flits only inside a Data Stream that started with SDS + SKP; flits taken only at a FLIT unit start; Electrical Idle ends a Data Stream; every flit byte is at its place on its lane, before scrambling (x1; task `x4`: x1, x2, x4; task `x16`: x1 to x16 on Lane 0 with any logical number); contents of SDS and SKP Ordered Sets with Data Parity (Lane 0) |

**Receive RTL (`p6_rx64_lane`, `p6_pam4_dec`, `p6_scrambler`; deskew `p6_rx_deskew`).** One raw word of 32 levels per Lane per PCLK, after the elastic buffer.

| Step | Rule | Spec |
|---|---|---|
| Block alignment | Unaligned: an exact EIEOS (32 UIs of level 0 then 32 of level 3) at any 2-bit offset sets the alignment. Aligned: an exact EIEOS at another offset moves it only in Recovery.RcvrLock (`shift_ok_i`). Locked (Data Stream): never moves. Electrical Idle: back to Unaligned | 4.2.3.1.6 |
| Ordered Sets | Parsed one word late, so both halves of a Block are seen together. EIEOS, SKP, EIOS: 5 or more of the 8 bytes match, and symbol 0 or 8 matches; SDS: 5 of 8; anything else is a TS | 4.2.3.1.5 |
| SKP length | After its first chunk, a chunk of SKP_END or the chunk of bytes 40–47 means one more chunk (the payload): 24 to 56 bytes | 4.2.8.3 |
| SKP without SKP_END | In a Data Stream: the chunk of bytes 40–47 is not SKP_END either (5 of 8 bytes): Framing Error, the stream ends | 4.2.3.2 |
| SKP of unequal length across the Lanes in use | In a Data Stream: Framing Error (`p6_rx_deskew`, `l0p_err_o`). `p6_rx_skp_drop` takes 8 bytes out of a SKP of 40 bytes or more before the clock crossing and marks the word behind the cut in spare bit 8 of the Lane's word; `p6_rx64_lane` adds the 8 bytes again (`out_len_o`) | 4.2.3.2 |
| Data Stream | An SDS followed by a SKP starts it; after `os_flits` flits the Ordered Set slot: SKP continues, EIEOS / EIOS end it, anything else is a Framing Error | 4.2.3.2, 4.2.5.7 |
| Data Stream in Recovery.RcvrLock | Does not start (`shift_ok_i`): the partner has not seen our TS yet and may still finish an L0p width change on this Lane, with the slots of another width. Its SKP and EIEOS are found as outside of a stream | 4.2.3.1.6, 4.2.3.4.5 |
| TS | A half is valid with a TS identifier, a good parity (TS0: odd bits) and a Symbol 7 that is not 00h / FFh on the wire; reported from the valid half. After `recover_i`, TS are ignored until an EIEOS | 4.2.5.1, 4.2.3.1.6 |
| Deskew | `p6_rx_deskew` with D = 16, 11-bit stamps, window 96 symbol times, the first word of an EIEOS as marker (EIEOS are ≥ 528 symbol times apart; LRX-SKEW is 5 ns = 80 symbol times) | 4.2.5.12, Table 8-11 |

| Test | Shows |
|---|---|
| `test_rx64` (`dv/test/mac_blocks/test_rx64.py`) | A stream from the reference transmitter, shifted by a random number of UIs, decoded by `p6_rx64_lane`; every event compared in order with the reference receiver: TS kind and symbols (one half corrupted: reported from the other), EIEOS, SDS, SKP of 24–56 bytes with up to 3 wrong bytes in the first chunk (and a TS after each, decoded right only if the SKP was parsed right), every Data Stream word, the Ordered Set slot after exactly `os_flits` flits, EIEOS ending a stream, data in the slot as a Framing Error, TS ignored after `recover_i` until an EIEOS, realignment after the Lane slips. x4 / x16 widths with precoding, x1 without. The longest and the shortest SKP in a slot; one without SKP_END (a Framing Error there, none outside a Data Stream) |

The receive path finds and checks everything, but is not yet connected into `p6_mac`; the 64 GT/s receive flit assembly comes with that (speed change).

## 8. 32 GT/s lane coding (M8, in progress)

128b/130b, NRZ. The reference model is `refmodel/nrz32.py` (checked by `dv/test/refmodel/test_nrz32.py`); the RTL is checked against it. One word of 64 raw serial bits per Lane per PCLK (500 MHz, 80-bit PIPE width, 8 bits used per 10-bit slice); the MAC packs and unpacks the 130-bit Blocks.

**Transmit RTL (`p6_tx32`, `p6_scrambler`).** Every Block adds 2 Sync Header bits, so the gearbox makes the Block logic wait one clock in every 32 Blocks.

| Unit | Blocks | When |
|---|---|---|
| EI | - | Electrical Idle, entered only through an EIOS and kept for at least 20 ns (TTX-IDLE-MIN, Table 8-7), even if the mode changes meanwhile |
| TS1 / TS2 | 1 | Symbols 1–9 per Lane from the LTSSM; TS1 parity bit (Table 4-25); DC Balance in symbols 14 and 15 (§4.2.5.1) |
| EIEOSQ | 2 | Before the first TS after `eieos_req_i`, after every 32 TS (§4.2.5.3), and at the Ordered Set slot that ends a Data Stream |
| SDS | 1 | Start of a Data Stream (`mode = FLIT`) |
| SKP | 1 | Control SKP right after the SDS, then Standard and Control in turn at each slot; Standard every 370–375 Blocks outside a Data Stream (§4.2.8.4) and after the EIEOSQ that ends one |
| FLIT | 16 / width | An Ordered Set slot after 374 / 187 / 93 / 46 / 23 flits for x16 / x8 / x4 / x2 / x1 (Table 4-21, common clock) |
| EIOS | 1 | Before Electrical Idle; in a Data Stream only at a slot |

**Receive RTL (`p6_rx32_lane`, `p6_scrambler`).** After the elastic buffer.

| Step | Rule | Spec |
|---|---|---|
| Block alignment | An exact EIEOS Block is searched at every bit offset. Unaligned: it sets the alignment. Aligned: one off the Block grid moves it. Locked (Data Stream): never moves. Electrical Idle, an undefined Sync Header or a SKP without an end: Unaligned | 4.2.2.2.1 |
| SKP length | 8, 12, 16, 20 or 24 symbols, found from SKP_END / SKP_END_CTL | 4.2.8.2 |
| Data Stream | An SDS followed by a Control SKP starts it. After `os_flits` flits the slot: SKP continues, EIEOS / EIOS end it. Anything else, an Ordered Set outside a slot or an undefined Sync Header is a Framing Error | 4.2.3.4.5, 4.2.2.3.4 |
| TS | Valid with its identifier in symbols 10–13 and, for a TS1, good parity. After `recover_i`, TS are ignored until an EIEOS | Tables 4-25, 4-26, 4.2.2.2.1 |

| Test / proof | Shows |
|---|---|
| `test_tx32` (`dv/test/mac_blocks/test_tx32.py`) | The serial bits decoded by the reference receiver, Block by Block: every rule of the transmit table, DC Balance recomputed from the wire, SKP contents against the receiver's own LFSR and Data Parity, every flit byte, TxElecIdle per 2 symbols. x4 with a random logical Lane order (precoding off and on), x2 on Lanes 1–2, x1 on Lane 3. Also the restart of the TS count, and the minimum time in Electrical Idle |
| `p6_tx32` proof (`dv/formal/p6_tx32.sby`, k-induction; one Lane, scrambler black-boxed) | Gearbox never holds more than one word; unit lengths; at most 32 TS between EIEOSQ; SKP counter bounded; slot after the Table 4-21 number of flits; flits only inside a Data Stream; Electrical Idle only after an EIOS, and always after one; every flit byte is at its place on its lane, before scrambling (x1; task `x4`: x1, x2, x4; task `x16`: x1 to x16 on Lane 0 with any logical number); contents of SDS and SKP Ordered Sets with Data Parity (Lane 0); the gearbox sends every bit of a half Block once, in order (Lane 0) |
| `test_rx_ppm` (`dv/test/mac_blocks/test_rx_ppm.py`) | Reference streams at 32 and 64 GT/s through `p6_rx_lane` at −600, 0 and +600 ppm: every bit comes out in order but the part of each SKP; all bit positions, both polarities, EIOS, 20,000 words without RxValid before the data |
| `test_skp_drop` (`dv/test/mac_blocks/test_skp_drop.py`) | `p6_rx_skp_drop` alone: received SKPs of every legal length, at any bit position and distance; Electrical Idle of any length and resets between the streams; every other bit comes out once, in order. 64 GT/s: a marker for each shortened SKP, at the right word |
| `test_rx_eios` (`dv/test/mac_blocks/test_rx_eios.py`) | `p6_rx_lane` and `p6_rx_hs` at 32 and 64 GT/s: an EIOS that ends in Symbol 14 or 15, right before RxElecIdle, at every bit position; a rate change while words go on; every EIEOS and TS of a long training at −600, 0 and +600 ppm |
| `test_rx_l0p` (`dv/test/mac_blocks/test_rx_l0p.py`) | x4 through the same blocks with L0p width changes at −600, 0 and +600 ppm: Lanes go with an EIOS in a slot and come back with EIEOSQ, TS and an SDS; every flit in order, none cut |
| `test_rx32` (`dv/test/mac_blocks/test_rx32.py`) | A reference stream at bit offsets 0, 1, 37 and 63 with word gaps; every event compared in order: TS (wrong parity and wrong identifier dropped), SKPs of all lengths, Data Streams, each kind of Framing Error, slips of 2 to 63 bits, Electrical Idle, deskew marker and stamp. x16 and x4 settings with precoding, x1 without |

**Electrical Idle entry, all rates.** `p6_tx`, `p6_tx32` and `p6_tx64` send one EIOS (§4.2.5.3) on the Lanes that were sending, then stay in Electrical Idle for at least 20 ns, even when the mode or the Lane mask changes meanwhile. `p6_pipe_ctrl` leaves P0 only when TxElecIdle is 1 on every Lane (PIPE Table 6-5: Electrical Idle is required in P1; monitor check PIPE-EI). Checked by `test_tx_eios` (2.5 GT/s), `test_tx32` and `test_tx64`, and proven in `p6_mac_ctrl`, `p6_tx32` and `p6_tx64`. This includes the way to Detect: only Lanes on which no Receiver was detected may skip the EIOS (§4.2.7.1.2).

**Rate change (`p6_pipe_ctrl`, PIPE §8.4.1, PCLK as PHY input).** Used by `p6_mac` for every speed change (section 9).

| Step | Controller | Waits for |
|---|---|---|
| 1 | RxStandby = 1 (in P0) | TxElecIdle = 1 on every Lane |
| 2 | Rate and PCLK Rate change together | PclkChangeOk |
| 3 | `pclk_sel_o` = new PCLK Rate | Clock generator: `pclk_cur_i` equal |
| 4 | PclkChangeAck = 1 | PhyStatus, then PclkChangeOk = 0 |
| 5 | PclkChangeAck = 0, RxStandby = 0, `rate_ok_o` = 1 | - |

A Rate change goes before a PowerDown change, and no receiver detection runs during it. Checked by `pipe_ctrl_random` against a PHY and a clock generator with random delays (all three rates, in P0 and P1, requests changed or taken back at once), and by the `p6_mac_ctrl` proof (tasks `pipe_ctrl`, `pipe_ctrl_bmc`).

**Receive path of the Link (`p6_rx_hs`).** Used at 32 and 64 GT/s: `p6_rx32_lane` / `p6_rx64_lane` per Lane → `p6_rx_deskew` → `p6_rx_data` → flits.

| Item | Value |
|---|---|
| Deskew marker | First word of an EIEOS (§4.2.5.12), at least 512 symbol times apart |
| Skew handled | 5 ns (LRX-SKEW, Table 8-11): 20 symbol times at 32 GT/s, 40 at 64 GT/s. Heads up to 96 symbol times apart are taken as the same EIEOS |
| Deskew FIFO | 16 words of 8 symbols per Lane |
| Descrambling | Per Lane, in the Lane receivers; `p6_rx_data` gets `plain_i` = 1 |
| Lane loses its Data Stream | The started flit is dropped (`cut_o`), no flit comes out until all Lanes have a stream again |

Checked by `dv/test/mac_blocks/test_rx_hs.py`: x1 to x16 at both rates, random Lane order, 0 to 5 ns skew, a skew change between two streams, a Lane that breaks inside a flit (32 GT/s); Lanes that start one by one, with gaps between the words and up to 88 symbol times of skew.

**Speed change (`p6_ltssm`, §4.2.7.4).** Built and checked as a block (parameter `SPEED_CHANGE`).

| State | What was added |
|---|---|
| L0 | `speed_req_i` starts a change if the highest common rate is 32 or 64 GT/s and is not the present rate (Flit Mode only) |
| Recovery.RcvrLock | Eight TS1 with speed_change = 1 set directed_speed_change. 24 ms timeout: RcvrCfg if a Lane got eight TS with speed_change = 1; else Recovery.Speed if the rate is above 2.5 GT/s or was changed in this pass |
| Recovery.RcvrCfg | Recovery.Speed after eight TS2 with speed_change = 1 and 32 TS2 sent (128 above 2.5 GT/s); also when the partner goes idle before any TS2. 48 ms timeout above 2.5 GT/s: Recovery.Idle, which then may not go to L0 |
| Recovery.Speed | Electrical Idle; when the receive Lanes are idle (detected, EIOS, or inferred, Table 4-39) `want_rate_o` changes; then 800 ns (6 µs after a failure) of idle; RcvrLock. 48 ms timeout: Detect |

| New rate | When |
|---|---|
| Highest common rate | After a successful negotiation |
| Rate at which Recovery was entered | The new rate did not work |
| 32 GT/s from 64 GT/s, else 2.5 GT/s | The present rate stopped working |

| Rule | Implementation |
|---|---|
| Timers | Count 16 ns units, so they are right at every PCLK rate. The idle time is counted after `rate_ok_i` |
| Rates a Downstream Port advertises | Up to 32 GT/s until `eq32_done_i` is set and the Link runs at 32 GT/s or `eq64_done_i` is set (§4.2.4, Table 4-22) |

Checked by `test_ltssm_speed`, `test_ltssm_dsp_speed` and `test_ltssm_fixed_rate` (`dv/test/mac_blocks/test_mac_ctrl.py`), and by the `p6_ltssm` proof (Upstream Port, Downstream Port, `SPEED_CHANGE` = 0).

| Open item | State |
|---|---|
| 5, 8 and 16 GT/s | Not built, but the advertised Supported Link Speeds codes imply them (Table 4-25). With a partner limited to one of these, this port never starts a change; one started by the partner falls back to 2.5 GT/s |
| Lane Margining | Not built: a Control SKP always carries No Command, and received margin fields are not reported |
| Received Data Parity | Not checked by the receive Lane |

## 9. Rates in `p6_mac` (M8)

```
 PIPE RX ─▶ p6_rx_lane ─┬─ 2.5 GT/s: align, 8b/10b, parse ─▶ p6_rx_deskew ─▶ p6_rx_data ─┐
           (elastic     │                                                              ├─▶ flits, IDLE Flits, TS
            buffer,     └─ raw 64-bit words ─▶ p6_rx_hs (32 and 64 GT/s) ───────────────┘        │
            polarity)                              TS ─▶ p6_ts_map ─▶ p6_ltssm ◀─────────────────┘
 PIPE TX ◀─ mux by Rate ◀─ p6_tx / p6_tx32 / p6_tx64 ◀─ p6_ts_map ◀──┘
```

| Item | Rule |
|---|---|
| Path choice | The PIPE `Rate` selects the receive path and the transmitter. The transmitters not in use are held in Electrical Idle |
| PCLK | `pclk_sel` asks the clock generator outside for a PCLK Rate code, `pclk_cur` reports what runs. The LTSSM timers count 16 ns units, whatever PCLK is |
| Elastic buffer | No writes while a rate change is in progress; the reader drains it |
| Polarity | Found at 2.5 GT/s and kept. Applied to the raw words at 32 and 64 GT/s (an inverted wire turns PAM4 level L into 3 − L, which inverts both bits) |
| `TxElecIdle` at 64 GT/s | PIPE uses 2 bits per Lane; the MAC repeats them in the other 2, so a PHY still at the old rate sees 4 idle bits when `Rate` changes |
| Leaving a state during the SDS | Once an SDS is sent its Control SKP and a Data Stream follow, up to the first Ordered Set slot, also when the LTSSM has left Recovery.Idle by then (Hot Reset); IDLE Flits fill it (§4.2.3.4.5) |
| Framing Error | On a configured Lane in L0 → Recovery (§4.2.2.3.4, §4.2.3.2) |
| Lane deskew | Needed before leaving Configuration.Complete and Recovery.RcvrCfg with 8b/10b only (§4.2.7.4.4) |

**TS1 / TS2 at each rate (`p6_ts_map`).** The LTSSM uses one layout (`ts_t`).

| Field | 32 GT/s (Tables 4-25, 4-26) | 64 GT/s (Table 4-28) |
|---|---|---|
| Link, Lane number | Symbols 1, 2 | Symbols 1, 2 in Configuration and Hot Reset only. In Recovery the numbers count as matching; Recovery.Idle looks for PAD |
| Data rate, speed_change | Symbol 4 | Symbol 5 |
| Training Control | Symbol 5, one bit each | Symbol 6 bits 3:0, a code: 0001b Hot Reset, 0010b Disable Link |
| Recovery.RcvrCfg, symbol 1 | — | Table 4-28 names both the Link number and Equalization Byte 0. Sent as the equalization byte; not checked on receive |

**No Equalization Needed (§4.2.7.3.6).** With `EQ_CTRL` = 10b the port sends Enhanced Link Behavior Control = 10b in Polling and Configuration while LinkUp = 0. If all configured Lanes receive 10b in the eight TS2 of Configuration.Complete and both sides support 32 GT/s or more, all equalization_done variables are 1 and the Link may go from 2.5 GT/s straight to 64 GT/s. It is cleared in Detect.

**EIEOS sequences (§4.2.5.3).** 32 GT/s: two EIEOS. 64 GT/s: one; four on entry to Recovery.RcvrLock from Recovery.Speed, until all configured Lanes have left Electrical Idle or two consecutive TS1 arrived on any of them.

**Tests.** `test_mac_train` cases with `speed`: change started by the DUT or the VIP, as Endpoint and Root Port, x1 / x4 / x16, to 32 and 64 GT/s, with skew up to 5 ns, polarity and lane reversal. The path must be RcvrLock, RcvrCfg, Speed, RcvrLock, RcvrCfg, Idle, L0, once. Then Recovery, Hot Reset (back to 2.5 GT/s) or an error burst at the new rate. A partner without No Equalization Needed keeps the Link at 2.5 GT/s.

## 10. Equalization at 32 and 64 GT/s (M8)

`p6_ltssm` decides when Recovery.Equalization is entered and left. `p6_eq` runs the phases inside it and keeps every setting per Lane. `p6_eq_bus` (one per Lane) talks to the PHY over the message bus.

```
 p6_ltssm ── state, EQ TS2 agreed ──▶ p6_eq ──▶ EQ fields, TS0 / TS1 ──▶ p6_ts_map ──▶ p6_tx / p6_tx32 / p6_tx64
          ◀── done / fail ───────────   │ ▲ ◀── received TS ── p6_ts_map
                                        ▼ │
                                  p6_eq_bus ×N ◀──▶ PIPE message bus ◀──▶ PHY
```

**Negotiation (`EQ_CTRL`, Enhanced Link Behavior Control, Table 4-25)**

| We send | Partner sends | Result |
|---|---|---|
| 01b (default) | 01b or 10b | Equalization Bypass: 2.5 → 32 GT/s with equalization, → 64 GT/s with equalization. 8 and 16 GT/s are skipped |
| 10b | 10b | No Equalization Needed (section 9) |
| 10b | 01b | Equalization Bypass, as above |
| any | 00b, 11b | No speed change by this port |

**Order of events (§4.2.4)**

| Step | Rule |
|---|---|
| Start | The Downstream Port starts each speed change (`speed_req` is a level: it asks again in L0 while it is 1) |
| EQ TS2 | Sent in Recovery.RcvrCfg by both Ports before a change to a rate that is not equalized yet: starting preset of the partner (`PART_PRE32`, `PART_PRE64`) and Transmitter Precode Request (`PRECODE`). At 32 GT/s the 128b/130b EQ TS2 is used |
| Recovery.RcvrCfg exit | EQ TS2 on all configured Lanes; or on any Lane plus 1 ms; or standard TS2 on any Lane |
| Starting preset | From the EQ TS2; a Reserved value is rejected and `TX_PRE32` / `TX_PRE64` is used |
| DLLPs | A Downstream Port sends none before all common rates are equalized (`eq_block`); an Upstream Port sends none before it receives one. `p6_dll` stays in DL_Inactive |

**Phases (§4.2.7.4.2, Table 4-51)**

| Phase | Upstream Port sends | Downstream Port sends | Time limit 32 / 64 GT/s |
|---|---|---|---|
| 0 | Its starting preset; 64 GT/s: TS0 | — | 12 ms |
| 1 | FS, LF; 64 GT/s: TS0 | FS, LF; 64 GT/s: TS0, EC = 00b until TS0 arrive on all Lanes | 12 ms (USP), 24 ms (DSP) |
| 2 | Requests; 64 GT/s: TS0 | Answers; 64 GT/s: TS0, then TS1 | 24 / 48 ms (requests), 32 / 64 ms (answers) |
| 3 | Answers; 64 GT/s: TS0, then TS1 | Requests; TS1 | The same |

A time limit leads to Recovery.Speed and back to the rate before.

**Requests of this port**

| Item | Choice |
|---|---|
| What is asked for | Presets of `EQ_PRE_LIST` (default P0–P9 / Q0–Q9), one after the other, on all Lanes at the same time |
| Per request | Hold it 1.1 µs (at least 1 µs, §4.2.4), wait for the answer, `RxEqEval`, keep the best figure of merit |
| End | Every Lane asks for its best preset again; the phase is left when all Lanes confirm it. The search stops at 2/3 of the time limit |
| Rejected preset | The last accepted setting is asked for again and evaluated with `InvalidRequest` (PIPE Table 7-8) |
| Evaluation that does not end | Aborted after 1.8 ms (`RxEqEval` = 0), that preset is not used |

**Answers to the partner**

| Request | Accepted if |
|---|---|
| Preset | It is not Reserved. Coefficients come from the PHY's own preset table, read over the bus after reset |
| Coefficients | §4.2.4.1: C−1 ≤ FS/4, the magnitudes add up to FS, C0 + C−2 − C−1 − C+1 ≥ LF, C−2 ≤ FS/8 |

A rejected request is sent back with Reject Coefficient Values and the setting stays. The answer goes out after the PHY acknowledged the new setting.

**PHY registers**

| When | Write |
|---|---|
| After every rate change, before `RxStandby` drops | TxDeemph (402h–404h, 409h) and `PAM4RestrictedLevels` (1 at 64 GT/s when equalization follows) |
| A new setting is accepted | TxDeemph |
| Start of our request phase | FS and LF of the partner (406h, 407h), `PAM4RestrictedLevels` = 0 |
| Each request | Rx Control3 (6h): `RxEqEval`, `RxEqInProgress`, `InvalidRequest` |

**EIEOS during equalization (§4.2.5.3).** A partner that sets Reset EIEOS Interval Count restarts the count of 32 TS. After the 32nd TS the EIEOSQ is due and a restart does not cancel it. After 65,536 TS without one, an EIEOSQ is sent anyway.

**Precoding (§4.2.2.5).** `PRECODE` asks the partner to precode at 32 GT/s (bit 0) and 64 GT/s (bit 1). A request of the partner is stored per Lane and rate, applied from the rate change on, and shown in the Transmitter Precoding On bit.

| Test | File | Shows |
|---|---|---|
| `test_mac_train`, cases `eq` | `dv/test/mac/test_mac_train.py` | Whole path 2.5 → 32 → 64 GT/s with the VIP and the PHY model, as Endpoint and Root Port, x1 to x16, FS of 24 and 48, with precoding, rejected presets, a Reserved starting preset (sent back in Phases 0 and 1), a partner that hangs in Phase 1 or 2 or whose answers fit no request (back to 2.5 GT/s), an evaluation that never ends, Recovery and Hot Reset afterwards. Both directions must end with the best setting that was tried; the VIP compares each answer with the setting the PHY really has |
| `test_eq_bus` | `dv/test/mac_blocks/test_eq_bus.py` | Every job writes the right registers in one group; a job asked for again uses the new data; nothing starts during a rate change; all registers from the PHY |
| `test_ts_map` | `dv/test/mac_blocks/test_ts_map.py` | TS0, TS1 and EQ TS2 fields at 32 and 64 GT/s in both directions against the VIP codec |
| `p6_eq` proof | `dv/formal/p6_eq.sby` | Phases go up one at a time and end by their time limit; TS0 only at 64 GT/s; `RxEqEval` only on an accepted request; only presets of the list are asked for; no bus job lost, none started in a rate change; the final request is the preset with the best figure of merit; an evaluation is not left before its result, except by its time limit |

| Gap | Note |
|---|---|
| Coefficient requests | The port asks for presets only (it answers coefficient requests) |
| `RxEqTraining` | Not used: the PHY trains its receiver by itself after `RxStandby` drops |
| Preset table, FS, LF | Taken from Lane 0; all PHY Lanes must have the same values |
| Phases 2 and 3 | A Downstream Port always runs them |
| Equalization redo | Perform Equalization, and a received Request Equalization, are not acted on |
| 8 and 16 GT/s | Tier 2 |
