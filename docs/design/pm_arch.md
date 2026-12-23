# Power management (M10)

How the Endpoint puts the Link into L1 and L2, what it does in D3Hot, and how it sends power management events (PME). Errors and interrupts are in [err_arch.md](err_arch.md), the LTSSM in [mac_arch.md](mac_arch.md).

## 1. Structure

| Block | File | Job | Spec |
|---|---|---|---|
| `p6_pm` | `rtl/ctrl/pm/p6_pm.sv` | Decides when to leave L0, runs the negotiation with DLLPs, blocks new TLPs, sends PM_PME and PME_TO_Ack | 5.2, 5.3, 5.4.1.3 |
| `p6_ltssm` | `rtl/ctrl/mac/p6_ltssm.sv` | States L1 and L2 | 4.2.7.5, 4.2.7.7, 4.2.7.8 |
| `p6_cfg` | `rtl/ctrl/cfg/p6_cfg.sv` | PowerState, PME_En, PME_Status, ASPM Control | 7.5.2, 7.5.3.7 |
| `p6_tl_rx` | `rtl/ctrl/tl/p6_tl_rx.sv` | D3Hot: only Configuration Requests and Messages are taken | 5.3.1.4.1 |

## 2. Build order

| Stage | Content | State |
|---|---|---|
| 10.1 | L1 by ASPM and by D3Hot | done |
| 10.2 | D3Hot rules, PME, PME_Turn_Off, L2/L3 Ready | done |
| 10.3 | L0p: Link width changes inside L0 | open |

## 3. Entry to L1 and L2

| Step | `p6_pm` state | What happens |
|---|---|---|
| 1 | `S_ACT` | A reason is there (table below), nothing waits, every flit is acknowledged |
| 2 | `S_BLK` | No new TLP goes to the flit layer. Wait for credits for the largest TLP of every type |
| 3 | `S_REQ` | Request DLLP in three of four flits, an UpdateFC in the fourth, until PM_Request_Ack |
| 4 | `S_ENT` | The LTSSM ends the Data Stream with an EIOS at its next Ordered Set slot and waits for the partner's EIOS |
| 5 | `S_LOW` | LTSSM in L1 or L2, PowerDown = P1 |

| Reason | DLLP | Condition | Goes to |
|---|---|---|---|
| ASPM | PM_Active_State_Request_L1 | ASPM Control bit 1; nothing sent for 4 µs (`T_ASPM`, our choice) | L1 |
| PCI-PM | PM_Enter_L1 | PowerState = D3Hot, no PM_PME waiting to be served | L1 |
| PME_Turn_Off | PM_Enter_L23 | PME_TO_Ack sent and acknowledged | L2 |

| Case | Behaviour | Spec |
|---|---|---|
| A TLP shows up before the first request | The negotiation is dropped, the TLP goes | our choice |
| A TLP shows up after it | Waits until the Link was in L1, then wakes it up | 5.4.1.3.1 |
| Recovery interrupts the negotiation | It starts again with the request DLLPs | 5.2 |
| PM_Active_State_Nak | Back to normal; next request after 10 µs in L0. Also when the Nak is seen after Recovery started | 5.4.1.3.1 |
| An EIOS that was not agreed | Recovery (L0s is not supported) | 4.2.7.5 |

## 4. Exit

| From | Reason | Way |
|---|---|---|
| L1 | A TLP or message to send, or an exit from Electrical Idle on any configured Lane; not before 64 ns | P0, then Recovery at the same rate |
| L2 | An exit from Electrical Idle on any configured Lane | Detect, LinkUp = 0 |

`RxElecIdle` is used directly in L1 and L2, because `RxValid` is 0 in P1. A Lane that is still active 1 µs after the entry counts as an exit too: the partner came back before our receiver saw the idle time.

## 5. D3Hot and PME

| Item | Choice | Spec |
|---|---|---|
| D-states | D0 and D3Hot; No_Soft_Reset = 1, so all registers are kept | 5.3.1.4.1 |
| Received memory requests in D3Hot | Unsupported Request | 5.3.1.4.1 |
| Application in D3Hot | `app_tx_ready` = 0 at the start of a TLP, interrupts wait. `pm_d3` tells the application | 5.3.1.4.1 |
| PME_Support | D0 and D3Hot. Event input: `app_pme` (pulse), sets PME_Status | 7.5.2.1 |
| PM_PME | With PME_En. Sent again after 100 ms until software clears PME_Status; the Link stays in L0 for that time | 5.3.3.3 |
| PME_Turn_Off | PM_PME is blocked, PME_TO_Ack goes out, then L2/L3 Ready | 5.3.3.4 |

## 6. Verification

| Test | Shows |
|---|---|
| `test_pm` | `p6_pm` with a flit layer, LTSSM and Downstream Port played at random speeds, at each PCLK rate: blocking, retry buffer and credits before the request, Nak timer, interruptions, PME timer, L2 |
| `test_ltssm_low` | L1 and L2 at 2.5 and 64 GT/s: both EIOS, minimum stay, each exit, an EIOS that was not agreed |
| `test_rx_align` | EIOS found at each bit position, both polarities, with one damaged IDL |
| `test_core`, cases `x4_pm`, `x4_32g_pm`, `x4_64g_pm` (`pm_case.py`) | Over the link: reads and writes of both sides with pauses, L1 in between, every read checked; TLPs that show up during a negotiation; D3Hot; PME; PME_Turn_Off, L2 and a new enumeration |
| `dv/formal/p6_pm.sby` | New TLPs are blocked during a negotiation; L1 and L2 only after the acknowledged request; L2 only after PME_TO_Ack |
| `dv/vip/link/pm.py` | The Downstream Port. Reports a new Payload Flit during a negotiation, a request that software did not allow, and one too soon after a Nak |

## 7. Gaps

| Gap | Plan |
|---|---|
| L0p | Stage 10.3 |
| L1 PM Substates (L1.1, L1.2) | Later (needs the deep power management signals of PIPE) |
| L2 uses P1, not P2: PCLK keeps running | P2 needs an auxiliary clock |
| WAKE# and Beacon, PME from D3Cold | Not planned: needs auxiliary power |
| A Downstream Port has no power management controller | The core is an Endpoint. The LTSSM supports L1 and L2 for both port types |
| The PME service timeout is tested over the link at 2.5 GT/s only | Block test at all rates |
