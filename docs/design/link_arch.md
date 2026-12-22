# Flit layer and Data Link Layer (M6)

`p6_link` joins the logical PHY (`p6_mac`, [mac_arch.md](mac_arch.md)), the flit layer with retry (`p6_flit_link`) and the Data Link Layer (`p6_dll`). PIPE is on one side. On the other side are the 236 TLP bytes of each Payload Flit and the flow-control signals; the Transaction Layer on top of it is in `p6_core` ([tl_arch.md](tl_arch.md)).

## 1. Structure

```
            tx_tlp (236 B) ──▶ ┌──────────────── p6_flit_link ─────────────────┐ ──tx_flit (256 B)──▶ ┌────────┐
                               │ Replay Command Rules, TX Retry Buffer,          │                      │        │
            rx_tlp (236 B) ◀── │ DLP + CRC + ECC build, FEC + CRC check,          │ ◀─rx_flit (256 B)─── │ p6_mac │ ◀─▶ PIPE
                               │ IMPLICIT / Ack / Nak / Discard rules            │                      │        │
                               └─────────────┬──────────────▲─────────────────┘                      └────────┘
                                   DLLP for the │              │ received DLLP
                                     next flit  ▼              │
                                            ┌───────── p6_dll ─────────┐
                                            │ DL_Inactive → DL_Feature │
                                            │ → FC_INIT1 → FC_INIT2    │
                                            │ → DL_Active              │
                                            └──────────────────────────┘
```

| Block | File | Job | Spec |
|---|---|---|---|
| `p6_link` | `rtl/ctrl/top/p6_link.sv` | Top: PIPE, TLP bytes in/out, status | — |
| `p6_flit_link` | `rtl/ctrl/flit/p6_flit_link.sv` | Flit build and check, Flit Sequence Numbers, Ack/Nak, TX Retry Buffer, replay | 4.2.3.4.2–4.2.3.4.4 |
| `p6_dll` | `rtl/ctrl/dll/p6_dll.sv` | DL state machine, Data Link Feature Exchange, Flow Control initialization | 3.2–3.4 |
| `p6_mac` changes | `rtl/ctrl/mac/p6_tx.sv`, `p6_rx_data.sv` | Send the flit given by the flit layer; assemble received flits and pass them up | 4.2.3 |

## 2. Interfaces

| Signal | Width | Meaning |
|---|---|---|
| `tx_tlp_valid`, `tx_tlp` | 1, 1888 | 236 TLP bytes for the next Payload Flit (byte k = bits [8k+7:8k]). Taken when `tx_tlp_ready` pulses |
| `tx_tlp_ready` | 1 | Pulse: `tx_tlp` went into a new Payload Flit (only in DL_Active, and when the TX Retry Buffer has room) |
| `rx_tlp_valid`, `rx_tlp_ready`, `rx_tlp` | 1, 1, 1888 | TLP bytes of a received Payload Flit, each exactly once and in Flit Sequence Number order; taken when valid and ready |
| `dl_state`, `dl_up` | 3, 1 | 0 DL_Inactive, 1 DL_Feature, 2 FC_INIT1, 3 FC_INIT2, 4 DL_Active; DL_Up in FC_INIT2 and DL_Active |
| `flit_phase` | 2 | 0 IDLE Flit Handshake, 1 Sequence Number Handshake, 2 Normal Flit Exchange |
| `remote_feature`, `remote_fc` | 23, 6×32 | Feature bits and the six InitFC DLLPs received from the partner |
| `fc_alloc_h`, `fc_alloc_d` | 3×8, 3×12 | From the TL: CREDITS_ALLOCATED for P, NP, Cpl, sent in UpdateFC |
| `rx_upd_valid`, `rx_upd` | 1, 32 | Received UpdateFC DLLP (in DL_Active) |
| `rx_ofc_valid`, `rx_ofc` | 1, 32 | Received Optimized_Update_FC |
| `ev_*` | 1 each | Pulses: replay started, replay timeout, Nak sent, invalid flit received, protocol error, REPLAY_NUM rollover, Sequence Number Handshake timeout, flit cut by an Ordered Set |
| `retrain_req`, `hot_reset_req` | 1, 1 | Directed: go to Recovery; Downstream Port: Hot Reset (M8) |
| `hot_reset` | 1 | LTSSM in Hot Reset (LinkUp = 0) |

MAC ↔ flit layer: the MAC takes `tx_flit` when a flit starts on the wire (`tx_flit_take`). The flit layer then decides and builds the next flit within 2 PCLKs; the next take is at least 4 PCLKs later (x16). Received flits come up whole (`rx_flit_valid`). Before L0 the flit layer offers IDLE Flits, which the LTSSM needs in Configuration.Idle.

## 3. Flit retry (§4.2.3.4.2.1)

| Item | Implementation |
|---|---|
| Phases | IDLE Flit Handshake until the LTSSM is in L0 (TX) / two IDLE Flits received (RX); Sequence Number Handshake (3 Explicit + 1 Ack); Normal Flit Exchange after ≥ 9 Explicit Flits sent and ≥ 3 Ack Flits sent after an Explicit Flit was received |
| Flags and counters | The spec's names: NEXT_TX_FLIT_SEQ_NUM, TX_ACKNAK_FLIT_SEQ_NUM, ACKD_FLIT_SEQ_NUM, IMPLICIT_RX_FLIT_SEQ_NUM, NEXT_EXPECTED_RX_FLIT_SEQ_NUM, NAK_SCHEDULED, NAK_WITHDRAWAL_ALLOWED, REPLAY_SCHEDULED, REPLAY_IN_PROGRESS, FLIT_REPLAY_NUM, REPLAY_TIMEOUT_FLIT_COUNT, NAK_IGNORE_FLIT_SEQ_NUM, CONSECUTIVE_TX_* |
| Order of evaluation | One clock: received flit first (IMPLICIT update, Ack/Nak processing, Ack/Nak/Discard rules), then the next transmitted flit (Replay Command Rules, replay start, contents) |
| TX Retry Buffer | Circular buffer of unacknowledged Payload Flits, TLP bytes only (DLP, CRC and ECC are rebuilt on replay). Their numbers are consecutive, so only the oldest is stored. MAX_UNACKNOWLEDGED_FLITS = `RETRY_DEPTH` (default 16) |
| Replay | Started on an Explicit flit. Standard Replay of all unacknowledged flits: on a Standard Nak (Replay Schedule Rule 1) or after `REPLAY_TIMEOUT` flits without an Ack (Rule 0, default 1500). Selective Replay of one flit: on a Selective Nak. A Standard Nak that comes before the Selective Replay starts turns it into a Standard Replay (Rule 2) |
| FLIT_REPLAY_NUM | +1 per replay at 64 GT/s, rollover at 111b. Up to 32 GT/s +2 per Standard and +1 per Selective Replay, rollover at 110b or more |
| Ack / Nak sent | Selective Nak if exactly one Payload Flit is missing, half of the RX Retry Buffer is free, and `SEL_NAK` = 1. Else Standard Nak |
| RX Retry Buffer | `p6_flit_rx_buf`, `RX_RETRY_DEPTH` flits (default 16): the delivery FIFO to the Transaction Layer (`rx_tlp_valid` / `rx_tlp_ready`). While a Selective Nak is outstanding, the slot of the missing flit is kept free and later flits are stored behind it; when it arrives, all of them are delivered in order |
| Nak Ignore Window | 300 ns, and at least `NAK_IGNORE` flits (default 4), after the replayed flit NAK_IGNORE_FLIT_SEQ_NUM + 1 is sent. The spec asks for the lesser of 300 ns and the measured latency ("should"); at x1 and 2.5 GT/s one flit alone takes 1 us, so the lower limit in flits avoids a second replay for the same loss |
| Flit check | FEC correction (`p6_fec_dec`), then CRC (`p6_flit_crc`); valid = CRC good, no uncorrectable ECC group, Flit Usage not Reserved |

**Recovery (M8).**

| Item | Implementation | Spec |
|---|---|---|
| Entering Recovery | The flit layer asks the LTSSM for Recovery (`retrain`, registered) on a REPLAY_NUM rollover and when it is still in the Sequence Number Handshake Phase after sending 256 flits (1b/1b: 512) | 4.2.3.4.2.1.7, 4.2.3.4.2.1.2 |
| During Recovery | No flits are sent or received; LinkUp stays 1, so the DLL stays in DL_Active and the retry state is kept | 4.2.7.4 |
| Recovery.Idle (and Configuration.Idle) | `idle_hs`: both directions go back to the IDLE Flit Handshake Phase. The counts that end the Sequence Number Handshake start over; "Prior Flit was Payload" and the runs of Explicit / Nak flits restart (IDLE Flits are none of these). Sequence numbers, the TX Retry Buffer and the receiver's numbers are kept | 4.2.3.4.2.1.1, Table 4-17 |
| The flit waiting in `tx_flit` | It was decided at the last take in L0 and never sent. It is replaced by an IDLE Flit; if it was a Payload Flit (new or replayed), it is sent first after the handshake from the TX Retry Buffer, marked as a replay in progress but without a FLIT_REPLAY_NUM change, so the receiver sees the numbers in order | Implementation choice |
| After Recovery | L0: Sequence Number Handshake (3 Explicit + 1 Ack/Nak), then Normal Flit Exchange; anything lost on the way is Nak'ed and replayed | 4.2.3.4.2.1.2 |
| Starting a replay | Normal Flit Exchange: Flit Replay Transmit Rules 0 / 1 (CONSECUTIVE_TX_NAK_FLITS 0 or > 2). Sequence Number Handshake: on the first Explicit flit of a group, as §4.2.3.4.2.1.2 asks, whatever the Nak count. That count is always 1 there while a Nak is scheduled (3 Explicit + 1 Nak), so with both conditions no replay could start, and with Naks pending on both sides neither could reach Normal Flit Exchange | 4.2.3.4.2.1.2, 4.2.3.4.2.1.7 |

**Implementation choice (not a spec rule).** An Ack can purge flits that were waiting to be replayed, so the next Payload Flit's number may not follow the last one sent. Such a flit is always sent with an explicit Flit Sequence Number, and NOP Flits are sent until an explicit flit is allowed. Without this, the receiver's IMPLICIT_RX_FLIT_SEQ_NUM lags: it drops the new flits as duplicates and later accepts one under the wrong number. The VIP self-test found this case; both the RTL and the VIP use the rule.

**Selective Nak: readings of the spec text.** Both the RTL and the VIP use them.

| Case | Text | Used here |
|---|---|---|
| NOP Flit while a Selective Nak is outstanding | The pseudo-code (4.2.3.4.2.1.5) calls every such NOP Flit a bad number, Nak Schedule 2, so a Standard Nak. The example (step 8, NOP Flit 14) discards it and keeps the Selective Nak | The example, if the NOP Flit's number is that of the last flit stored. Else a flit was lost: Standard Nak |
| Replay Schedule Rule 2 | "N equals TX_REPLAY_FLIT_SEQ_NUM", but Rule 1 sets TX_REPLAY_FLIT_SEQ_NUM to N + 1 | A Standard Nak with N + 1 = TX_REPLAY_FLIT_SEQ_NUM |
| Nak Schedule 1 (two invalid flits in a row) | The pseudo-code allows both types; example step 11 says a Selective Nak cannot be sent | Standard Nak |
| The replay waits, and an Ack for that flit arrives | Not covered | The Selective Replay is dropped, FLIT_REPLAY_NUM does not change |
| RX Retry Buffer full (Nak Schedule 4) | Keep the Selective Nak, or change to a Standard Nak | RTL: change. VIP: either, at random |
| The first flit of a replay is lost, and it was the third Explicit flit of a group | The Sequence Number Handshake starts a replay only on the first Explicit flit of a group; the rules for Normal Flit Exchange (4.2.3.4.2.1.7) name no position. The flits after the lost one carry no number, so the receiver takes them for new flits. Stored under a Selective Nak, they would be delivered in the wrong place | Receiver (RTL and VIP): Standard Nak when the two flits before the lost one were Explicit or invalid. Transmitter (RTL): a replay never starts on the third Explicit flit; it waits for the next group. The VIP does start there, as the text allows |
| RX Retry Buffer full, no Nak outstanding (the Transaction Layer is slow) | Not covered | The flit is treated as invalid, so it is Nak'ed and sent again |

**Not built yet**

| Feature | Spec | Milestone |
|---|---|---|
| Flit_Marker (nullified / poisoned TLPs), PTM bit | Table 4-19 | M7, M9 |
| Retry buffers for x16 at 64 GT/s: the full rate needs about 256 flits (`RETRY_DEPTH`; checked by `x16_64g_line_rate`). The default is 16 flits in flip-flops; with it the sender waits for Acks (correct, slower) | — | M11 (SRAM) |
| Data Link Protocol Error logging into AER | 6.2 | M9 (pulsed on `ev_protocol_err` now) |

## 4. Data Link Layer (§3.2–3.4)

| State | DLLP sent in each flit | Leaves when |
|---|---|---|
| DL_Inactive | — | Physical LinkUp = 1 |
| DL_Feature | Data Link Feature DLLP: Feature Supported = `FEATURE_SUPPORT` (bit 0 Scaled Flow Control), Feature Ack = remote value recorded | A Feature DLLP with Feature Ack set, or an InitFC1, is received |
| FC_INIT1 | InitFC1: P, NP, Cpl dedicated, then P, NP, Cpl shared, repeated | All six received values recorded (FI1) |
| FC_INIT2 | InitFC2, same order | Any InitFC2, UpdateFC, Optimized_Update_FC or TLP received (FI2) |
| DL_Active | UpdateFC (shared), rotating P, NP, Cpl, with the TL's CREDITS_ALLOCATED values (M7) | Physical LinkUp = 0 → DL_Inactive (all retry state back to defaults) |

**Credits advertised** (Table 3-2 rows 3 and 4: Flit Mode, Scaled Flow Control, one VC, not merged). `p6_link` parameters; `p6_core` sets them from its receive buffer sizes

| Type | Dedicated | Shared (parameters) |
|---|---|---|
| P | Zero (scale 01b, 0) | `SHARED_P_HDR` = 32, `SHARED_P_DATA` = 256 |
| NP | Zero | `SHARED_NP_HDR` = 32, `SHARED_NP_DATA` = 4 |
| Cpl | Zero | `SHARED_CPL_HDR` = 32, `SHARED_CPL_DATA` = 256 |

## 5. Verification

| Test | File | Shows |
|---|---|---|
| `test_link_dll` | `dv/test/link/test_link_dll.py` | `p6_link` against the VIP (link partner + `FlitLink`) over PIPE, x1/x4/x16, Endpoint and Root Port. Both sides reach DL_Active; each records the other's Feature bits and all six InitFC values; every Payload Flit arrives once and in order in both directions. Error cases: one bad byte per flit (FEC corrects, no replay); several bad bytes towards the DUT or both ways (CRC fails, Nak, replay); nothing valid either way for a while (replay timeout). M8: Recovery directed by either end while Payload Flits flow (also with CRC errors, twice in one run); nothing valid in one direction until the sender's REPLAY_NUM rolls over, which must start Recovery (both directions, so both the RTL and the VIP rollover are checked). Each run checks the number of Recoveries on both ends, at most one cut flit per Recovery, one IDLE Flit Handshake per Recovery, and the data scoreboard. 32 and 64 GT/s, with and without equalization, both roles: clean traffic, CRC errors both ways with Standard and Selective Naks, Recovery; x16 at 64 GT/s with 256-flit retry buffers must take at most 2.2 PCLKs per flit; first bit errors at 1e-4 with bursts (x4, x16). At x16 one Sequence Number Handshake timeout is allowed before 64 GT/s is reached: Ordered Set slots are up to 748 flits apart (Table 4-21), so the partner may leave L0 later than the 256-flit limit |
| `test_flit_selective` | `dv/test/vip/test_flit_selective.py` | Selective Nak of the VIP flit layer against itself ([vip_arch.md](vip_arch.md)) |
| `test_flit_link` | `dv/test/vip/test_flit_link.py` | The VIP flit layer against itself, same checks, without a simulator |
| `test_flit_dll` | `dv/test/flit_dll/test_flit_dll.py` | `p6_flit_link` + `p6_dll` (no MAC) exchanging flits with the VIP `FlitLink`. Every flit the DUT sends is checked by the VIP `FlitChecker` (CRC, reserved bits, IDLE Flits, sequence numbers, explicit-number runs ≤ 6, Prior Flit bit, Ack / Nak contents, DLLP type for the DL state). Cases: 2200 clean flits (the 10-bit sequence numbers wrap twice), 1100 flits with errors both ways (Nak, replay), a blackout in both directions (replay timeout), link drop mid-traffic (IDLE Flits, DL_Inactive, a new epoch with fresh numbers). M8: Recovery four times (two back to back) and three times with flit errors: no flits for a while, then `idle_hs` (both sides restart the handshake, IDLE Flits, then L0); a Sequence Number Handshake that never ends (every flit to the DUT corrupted): one Recovery request, right after the 256th flit sent in the phase. Selective Nak: one lost flit each way costs exactly one Selective Replay, also with random NOP Flits between; errors at 32 and 64 GT/s with both Nak types; a slow receiver and small buffers; Recovery and link drop with a Selective Nak outstanding; the number of replays before the rollover for both types and encodings; replays that start on the third Explicit flit of a group and lose it. This test found the RTL skipping the number of the flit that was waiting when Recovery started (fixed, see above) |

**Formal proofs** (`make formal`, k-induction):

| Job | Block | Proven |
|---|---|---|
| `p6_flit_link` | `p6_flit_link` (retry buffer depth 4; CRC / FEC black-boxed) | Buffer count ≤ depth, replay pointer inside the buffer; sequence numbers never 0; oldest stored flit = ACKD_FLIT_SEQ_NUM + 1 and oldest + count = NEXT_TX_FLIT_SEQ_NUM; TLPs taken only in DL_Active; numbering of every flit sent (new, NOP, Ack / Nak, implicit, explicit during the handshake phases); a delivered flit is NEXT_EXPECTED + 1; a replayed flit carries the stored bytes. M8: after `idle_hs` both directions are in the IDLE Flit Handshake Phase, the waiting flit is an IDLE Flit, Prior Flit and the Explicit / Nak runs are cleared; the handshake flit counter runs only in the Sequence Number Handshake Phase and the timeout pulse comes only from there. Selective Nak: the Ack / Nak number is always NEXT_EXPECTED − 1; IMPLICIT_RX_FLIT_SEQ_NUM = 0 only with NEXT_EXPECTED = 1; an invalid flit while a Selective Nak is outstanding makes it a Standard Nak (Nak Schedule 6) |
| `p6_flit_rx_buf` | RX Retry Buffer | Never above its depth; the slot of the missing flit is kept; every flit comes out once, in order and unchanged; output stable until taken |
| `p6_dll` | `p6_dll` | Legal DL states and only the allowed transitions; LinkUp = 0 → DL_Inactive; the DLLP sent matches the state (Feature, InitFC1, InitFC2, UpdateFC, NOP2) |

**Shared reading of the spec.** The rule for when a flit must carry an explicit sequence number after a gap (§4.2.3.4.2.1.2) was written from the same reading into both the RTL and the VIP `FlitLink`. The `FlitChecker` checks the numbers that result, but a wrong reading shared by both would not be caught.

Error injection changes flit bytes before scrambling, so framing and Ordered Sets are not hit. Random error rates stay low enough that a flit is not lost three times in a row; the REPLAY_NUM rollover → Recovery path is tested on purpose with a one-way burst.

**Shared reading of the spec (M8).** On a new IDLE Flit Handshake the counts that end the Sequence Number Handshake Phase (Explicit flits sent, Acks sent after an Explicit flit was received) start over in both the RTL and the VIP; §4.2.3.4.2.1.1 says the Port "enters this phase" but does not say so in words.
