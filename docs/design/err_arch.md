# Errors, messages and interrupts (M9)

What the Endpoint does when it finds an error: which register bits it sets, which header it logs and which message it sends. Also received messages, Completion Timeout and interrupts. The Transaction Layer itself is in [tl_arch.md](tl_arch.md).

## 1. Structure

```
 p6_link events ───────────────┐
 (rollover, replay timeout,    │      ┌────────── p6_err ──────────┐   set bits    ┌────────┐
  protocol error, framing) ────┼────▶ │ one pending bit per error  │ ────────────▶ │ p6_cfg │ AER, Device Status,
 p6_tl_rx: error + header ─────┼────▶ │ one error per clock through│ ◀──────────── │        │ Status, Command
 (malformed, UR, poisoned)     │      │ Figure 6-2                 │ mask, severity└────────┘
 credit errors ────────────────┘      │ one pending bit per message│   enables
                                      └──────────────┬─────────────┘
                                                     │ ERR_COR / ERR_NONFATAL / ERR_FATAL
                                                     ▼
                                      p6_tl_tx: core Posted TLPs share the Posted queue with the application
```

| Block | File | Job | Spec |
|---|---|---|---|
| `p6_err` | `rtl/ctrl/err/p6_err.sv` | Takes every error, applies severity, mask and enables, sets status bits, records the header, asks for messages | 6.2.5, Figure 6-2 |
| `p6_cfg` | `rtl/ctrl/cfg/p6_cfg.sv` | Advanced Error Reporting (AER) Extended Capability at 100h. Sticky registers keep their value through Hot Reset and DL_Down: they are reset by `rst_n` only | 7.8.4, 7.4 |
| `p6_tl_rx` | `rtl/ctrl/tl/p6_tl_rx.sv` | Gives each bad TLP one error, the one with the highest precedence, with its header | 6.2.3.2.3 |
| `p6_tl_tx` | `rtl/ctrl/tl/p6_tl_tx.sv` | Sends core Posted TLPs (messages, MSI, MSI-X) in order with the application's Posted TLPs. Error messages go before interrupts | 2.2.8, 2.4.1 |
| `p6_tl_cpl_track` | `rtl/ctrl/tl/p6_tl_cpl_track.sv` | Outstanding memory reads of the application: checks completions, Completion Timeout | 2.3.2, 2.8 |
| `p6_intr` | `rtl/ctrl/intr/p6_intr.sv` | INTx, MSI and MSI-X, with the MSI-X Table and Pending Bit Array | 6.1.4, 7.7.1, 7.7.2 |
| `p6_flit_log` | `rtl/ctrl/err/p6_flit_log.sv` | Flit Error Log, Flit Error Counter and FBER counters | 7.7.8 |

## 2. Build order

| Stage | Content |
|---|---|
| 9.1 | AER, `p6_err`, error messages, poisoned TLPs, received-message rules |
| 9.2 | Tag tracking: Unexpected Completion, Completion Timeout and its registers |
| 9.3 | Interrupts: INTx messages, MSI, MSI-X |
| 9.4 | Capabilities a 6.0 Endpoint must have (Secondary PCI Express, Physical Layer 32 / 64 GT/s, Flit Logging, Device 3, Lane Margining registers), Device Readiness Status |
| 9.5 | Full error matrix over the link, requirement mapping |

## 3. Errors

Severity is the default; software can change it (Uncorrectable Error Severity register).

| Error | AER bit | Default severity | Header logged | Found by | Spec |
|---|---|---|---|---|---|
| Receiver Error | Cor 0 | Correctable | — | MAC: Framing Error in L0 at 32 / 64 GT/s. Not for a bad 8b/10b Symbol: in Flit Mode the FEC corrects it | 4.2.1.1.3, 4.2.5.8, Table 4-48 |
| Bad TLP, Bad DLLP | Cor 6, 7 | Correctable | — | Non-Flit Mode only: the bits exist and never set | Table 6-4 |
| REPLAY_NUM Rollover | Cor 8 | Correctable | — | Flit layer | 4.2.3.4.2.1.7 |
| Replay Timer Timeout | Cor 12 | Correctable | — | Flit layer (Replay Schedule Rule 0) | 4.2.3.4.2.1.6 |
| Advisory Non-Fatal Error | Cor 13 | Correctable, masked | — | `p6_err`, for the cases of §4 | 6.2.3.2.4 |
| Data Link Protocol Error | Unc 4 | Fatal | — | Flit layer (sequence number checks) | 4.2.3.4.2 |
| Poisoned TLP Received | Unc 12 | Non-Fatal | yes | `p6_tl_rx` | 2.7.2.1 |
| Flow Control Protocol Error | Unc 13 | Fatal | — | `p6_tl_fc_tx` | 2.6.1 |
| Completion Timeout | Unc 14 | Non-Fatal | — | `p6_tl_cpl_track` | 2.8 |
| Unexpected Completion | Unc 16 | Non-Fatal | yes | `p6_tl_cpl_track`; `p6_tl_rx` for CplLk, CplDLk and Reserved Types of FC Type CPL | 2.3.2, 2.2.1.2 |
| Receiver Overflow | Unc 17 | Fatal | — | `p6_tl_fc_rx` | 2.6.1.2 |
| Malformed TLP | Unc 18 | Fatal | yes | `p6_tl_rx` | 2.3 |
| Unsupported Request | Unc 20 | Non-Fatal | yes | `p6_tl_rx`, also for Reserved Types of FC Type PR and NPR | 2.3.1, 2.2.1.2 |

A masked error sets its status bit but sends no message and records no header. If two messages of the same kind are waiting, one is sent (§6.2.3.2).

## 4. Which message: Figure 6-2

| Case | Handled as |
|---|---|
| Correctable error | Correctable: ERR_COR if not masked and Correctable Error Reporting Enable is set |
| Severity set to Fatal | ERR_FATAL if Fatal Error Reporting Enable or SERR# Enable is set |
| Unsupported Request for a Non-Posted request, severity Non-Fatal | Advisory: the completion already tells the Requester (6.2.3.2.4.1) |
| Unexpected Completion, severity Non-Fatal | Advisory (6.2.3.2.4.5) |
| Poisoned completion, severity Non-Fatal | Advisory: the poison is passed on to the application in `ep` (6.2.3.2.4.3) |
| Poisoned Memory Write or Configuration Write | **Not** advisory: the target may be a control register (2.7.2.1). The Configuration Write is not performed and gets a UR completion |
| Any other uncorrectable error, severity Non-Fatal | ERR_NONFATAL if Non-Fatal Error Reporting Enable or SERR# Enable is set |
| Unsupported Request without Unsupported Request Reporting Enable | No message. Exception: SERR# Enable is enough when the error is not advisory |

An advisory error uses the correctable path: it sets Advisory Non-Fatal Error Status and, only if that is not masked, the bit of the real error, and sends ERR_COR.

## 5. AER registers (100h)

| Item | Choice | Spec |
|---|---|---|
| Version | 3h (Flit Mode Supported) | Table 7-134 |
| Header Log | 14 DW, so any header with its OHC fits. DW are read as in the spec's figures: header byte 0 in bits [31:24] | 7.8.4.8 |
| Recorded headers | One. While First Error Pointer is valid, later errors set only their status bit | 6.2.4.2 |
| First Error Pointer when nothing is recorded | 1, a reserved bit that is never set. It goes back to this value when software clears the recorded error | 6.2.4.2, implementation note |
| Not built (bits read 0) | Completer Abort, Internal Errors, ECRC, Multiple Header Recording, Header Log Overflow, and the errors of features this Endpoint does not have (ACS, IDE, Multicast, ...). All optional | Table 7-135 |

## 6. Outstanding reads and Completion Timeout

| Item | Choice | Spec |
|---|---|---|
| Entries | 256, chosen by Tag[7:0]; the whole Tag is kept. The application may use 8-, 10- or 14-bit Tags, as long as the low 8 bits of its outstanding reads differ. A read whose entry is in use waits | — |
| Match | Tag, Requester ID, Traffic Class, Attributes without IDO, Byte Count, Lower Address, and no more data than was asked for. Anything else is an Unexpected Completion: dropped, and the request goes on waiting | 2.3.2 |
| Completion with a status other than Successful Completion | Ends the request; passed on to the application. Received Master Abort (UR and Reserved) or Received Target Abort (CA) is set in the Status register | 2.3.2, 7.5.1.1.4 |
| Timeout | 43 to 44 ms after the request was sent (required: 40 to 50 ms). The value cannot be programmed; Completion Timeout Disable is supported, as an Endpoint that sends requests must | 2.8, 7.5.3.15 |
| After a timeout | The Tag is free again; the application is told with `app_cpl_tmo` and `app_cpl_tmo_tag`. Data that came earlier must be thrown away. The core does not send the request again, so the error is not an advisory case | 6.2.3.2.4.4 |
| Transactions Pending | Set while any read is outstanding | 7.5.3.5 |

## 7. Interrupts

| Item | Choice | Spec |
|---|---|---|
| Application side | `app_irq`, one level per source (`NUM_IRQ` = 16), high as long as the source needs service | — |
| INTx | INTA follows the OR of all sources; Interrupt Disable takes it back. Used only while MSI and MSI-X are both off | 2.2.8.1 |
| MSI | 16 vectors, 64-bit address, per-vector masking, no Extended Message Data (capability at 90h) | 7.7.1 |
| MSI-X | 16 entries (capability at B0h). Table at offset 0 and Pending Bit Array at offset 800h of **BAR4**, a 4 KB memory BAR that belongs to the core | 7.7.2 |
| When a message is sent | Each time a source becomes active, also when another source of the same vector already is. A source that is active when MSI or MSI-X is enabled counts as becoming active | 6.1.4.6 |
| Fewer MSI vectors than sources | Source *n* uses vector *n* modulo the number allocated | 6.1.4.4 |
| Masked vector | The event is kept as the Pending bit. It is dropped if all sources of the vector become inactive first | 6.1.4.5 |
| Masking and messages under way | A message is chosen in the clock in which the transmitter takes it, so none can follow the completion of the write that masks its vector | 6.1.4.5, 2.4.1 |
| Access to BAR4 | 1 or 2 DW. Longer: Unsupported Request | 7.7.2 |

## 8. Capabilities, readiness, flit error log

| Offset | Capability | What is real | Spec |
|---|---|---|---|
| 160h | Secondary PCI Express | Header only. Lane Error Status and Link Control 3 read 0 | 7.7.3 |
| 190h | Physical Layer 32.0 GT/s | Equalization Bypass and No Equalization Needed (Supported and Disable bits, which steer the LTSSM), equalization status, Received Enhanced Link Behavior Control, precoding, the preset received on each Lane | 7.7.6 |
| 1C0h | Physical Layer 64.0 GT/s | Equalization status, precoding, the preset received on each Lane. The Lane registers start at 1D0h (offset 10h, Figure 7-97; the title of §7.7.7.5 is not the same) | 7.7.7 |
| 1E0h | Flit Logging | All registers, see below | 7.7.8 |
| 220h | Device 3 | 14-Bit Tag Completer and Requester; Segment Captured; Initial Link Width; L0p ([pm_arch.md](pm_arch.md) §6) | 7.7.9 |
| 230h | Lane Margining at the Receiver | Registers only, Margining Ready = 0 | 7.7.10 |

| Item | Choice | Spec |
|---|---|---|
| Device Readiness Status | One DRS Message after every DL_Up, before anything else. Configuration Requests wait until it is in the transmit queue | 6.22.1, 2.2.8.6.2 |
| Segment | Captured with its DSV bit from every Configuration Write; sent as Completer Segment in each OHC-A5, and as Requester Segment (OHC-C) in every Message once it is captured. A Requester Segment received with a read comes back as Destination Segment of its completions; the application copies it like the Tag (`seg_v`, `seg` of `tl_hdr_t`) | 2.2.1.2, 2.2.6.2, 2.2.9.2 |
| Flit Error Log | 4 entries. An entry also collects the errors of the next 5 flits. New errors are not logged while it is full | 7.7.8.2 |
| Flit Error Counter | Counts the chosen events and leaks at the rate of Table 7-95; a change of the link rate starts a new period. Above the trigger value: an interrupt on INTA or vector 0 | 7.7.8.3, 7.7.8.4 |
| FBER counters | Flits, invalid flits, corrected bits on each physical Lane | 7.7.8.5 and later |
| Reset | The log and the counters are sticky (`rst_n` only) | 7.4 |

## 9. Verification

| Test | Shows |
|---|---|
| `refmodel/aer.py` | Figure 6-2 as a Python model, written from the figure |
| `test_err` | `p6_err` with the AER registers against the model: random errors, several at once, random masks, severities and enables, software clearing bits. Compares every status bit, the header log, the First Error Pointer and the messages. Also: an error in the same clock as software's clear is not lost; sticky registers keep their value through Hot Reset |
| `test_tl_rx` | Exactly one error record per bad TLP: AER bit, advisory case, header. Every message rule |
| `test_tl_cpl_track` | `p6_tl_cpl_track` against a model: random reads and completions, each field wrong in turn, too much data, no request, request not sent yet; the timeout at each PCLK rate, its start, and while it is disabled |
| `test_intr` | `p6_intr` against a model, 8, 16 and 32 vectors: random levels, masks, enables, vector counts and changes of the mechanism; a busy transmitter; the MSI-X Table (1 vector too) |
| `test_core`, case `x4_interrupts` | The Root Complex as system software: INTx, MSI with 16 and 4 vectors, MSI-X; masks and Pending bits; an interrupt never passes the application's earlier writes; an error message and an interrupt in the same clock |
| `test_core`, every case | The application reads and writes host memory while the Root Complex reads and writes the BARs |
| `test_core`, cases `x4_err_tlp`, `x4_err_link`, `x4_err_cpl` | 19 errors made on the link by the VIP. Five settings each (all off, all reported, masked, severity changed, SERR# only); two for correctable errors, three for Completion Timeout. AER bits and header read over the link, and the message the Root Complex receives |
| `test_core`, case `x4_64g_err_fatal` | Receiver Error (noise at 64 GT/s) and Receiver Overflow (writes sent without credits); the sticky registers keep their values through a Hot Reset |
| `test_flit_log` | `p6_flit_log` against a model: log entries and offsets, a full log, the leak period at each rate and width and after a change of the rate, corrected bits per Lane with Lane reversal |
| `dv/formal/p6_err.sby` (k-induction) | No error lost, several in one clock too; each sets its own status bit; no message lost, none without an error or for a masked one; the First Error Pointer stays while its error is set |
| `dv/formal/p6_intr.sby` (k-induction, 4 vectors) | Every event becomes pending; pending ends only with its message, with MSI and MSI-X off, or masked without an active source; no message for a masked vector; INTA messages take turns |
| `dv/formal/p6_flit_log.sby` (k-induction, 2 Lanes) | A log entry stays unchanged, in order, with the errors of the next 5 flits; counters never wrap; the counter leaks exactly when a period of Table 7-95 is over, for any rate and width; a rate change starts a new full period |
| `test_core`, cases `enum_rw` and `backpressure` (`caps_case.py`) | The capabilities read over the link: equalization results and presets are those the VIP asked for; flit counters agree with the errors made; the counter's interrupt |
| `test_core`, every case | One DRS Message after each DL_Up, before any completion; the Segment in every OHC-A5 and in every Message; reads with a Requester Segment (ours, or of another hierarchy) get it back |
| `test_mac_train` | Equalization status given to the registers; with Equalization Bypass Disable the Link stays at 2.5 GT/s |

Every error type of §3 that can happen in Flit Mode has been made over the link.

## 10. Gaps

| Gap | Plan |
|---|---|
| Lane Margining: Margining Ready stays 0 | Needs the PIPE message bus in the MAC and a PHY that margins |
| Lane Error Status, Perform Equalization, Control SKP parity count, Longest / First Burst | Read 0 |
| Physical Layer 16.0 GT/s capability | 16 GT/s is not supported (Tier 2) |
| Target Link Speed has no effect | It limits a Downstream Port; on an Endpoint it is the speed for Polling.Compliance, which is not built (7.5.3.19) |
| Receiver Error and Receiver Overflow over the link with one setting only; all settings at block level (`test_err`) | — |
| Completion Timeout does not log the header of the request (Completion Timeout Prefix/Header Log Capable = 0) | Optional |
| Reads are the only Non-Posted requests of the application (no AtomicOps, DMWr) | Tier 2 |
| Completer Abort and Internal Errors reported by the application | Optional; needs an error input on the application interface |
