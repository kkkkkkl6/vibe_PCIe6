# PCIe in 5 minutes: the layers above the PHY

Written for an engineer who knows the PCIe PHY. Section numbers refer to the PCIe 6.0 Base Spec.

## The three layers (§1.5)

```
 Application (DMA engine, NIC, accelerator ...)
 ───────────────────────────────────────────────────────────────────────
 Transaction Layer (Ch.2)   WHAT to send
   - Builds and reads TLPs (Transaction Layer Packets): memory read/write,
     config read/write, messages, completions
   - Flow-control CREDITS: never send more than the receiver has room for
   - Ordering rules, tags (to match a read with its completion), timeouts
   - Configuration space (Ch.7) and error reporting (§6.2)
 ───────────────────────────────────────────────────────────────────────
 Data Link Layer (Ch.3)     Deliver it RELIABLY over one link
   - Link up/down: DL_Inactive → DL_Feature → DL_Init → DL_Active ("DL_Up")
   - Sets up credits at link-up, sends credit updates (UpdateFC DLLPs)
   - Ack/Nak + replay buffer: anything received with errors is sent again
 ───────────────────────────────────────────────────────────────────────
 Physical Layer, logical (Ch.4)   HOW the bits move   ← the "MAC", we build this
   - LTSSM: Detect, Polling, Configuration, Recovery, L0, L1 ...
   - Ordered Sets (TS1/TS2/EIOS/SKP ...), encoding, scrambling,
     lane striping, deskew, equalization control
   - 6.0: flit framing, flit CRC and FEC
 ───────────────────────────────────────────────────────────────────────
 Physical Layer, electrical (Ch.8)  SerDes, PAM4, analog  ← NOT built here
```

## One memory read, end to end

1. The application asks the TL: "read 64 bytes at address A".
2. The TL builds a MemRd TLP with a **Tag**, checks it has a **Non-Posted credit**, and sends it down.
3. The flit layer puts it in a **flit** with a **sequence number**, CRC and FEC, and keeps a copy in the **replay buffer**.
4. The PHY stripes the bytes across lanes and sends them.
5. The other side checks CRC/FEC. If good, it returns an **Ack**; if bad, a **Nak**, and the sender replays from its replay buffer.
6. The other side's TL handles the read, frees the credit (**UpdateFC**), and later sends back a **Completion with data** (CplD) carrying the same Tag.
7. Our TL matches the Tag and gives the data to the application. If no completion arrives in time, that is a **Completion Timeout** error.

## What changed in 6.0

| Topic | 5.0 and earlier ("Non-Flit Mode") | 6.0 at 64 GT/s ("Flit Mode", required) |
|---|---|---|
| Signaling | NRZ | PAM4, Gray coding, precoding |
| Encoding | 8b/10b (2.5/5G), 128b/130b (8/16/32G) | 1b/1b |
| Unit of transfer | Variable-length TLPs with STP/SDP/END framing | Fixed **256-byte flit** |
| Error check | 32-bit LCRC per TLP, optional ECRC | 8-byte CRC per flit + **FEC** (3 interleaved ECC groups) |
| Retry | Sequence number per TLP, Ack/Nak DLLPs | Sequence number per **flit**, in the DLP bytes; Standard Nak and **Selective Nak** |
| TLP header | Fmt/Type, 3 or 4 DW | New header: 8-bit Type + **OHC** (Orthogonal Header Content) |
| Credits | Per type, per VC | Adds **shared credits** |
| Low power | L0s, L1 | **L0p** (turn off some lanes without retraining) replaces L0s; L1 stays |

## The flit (§4.2.3.4, Table 4-15)

```
 | 236 B TLP bytes | 6 B DLP | 8 B CRC | 6 B FEC |  = 256 bytes
                     │
                     └─ Flit Usage, Prior Flit was Payload, Replay Command,
                        Flit Sequence Number, plus one DLLP (e.g. UpdateFC)
```

- When there is nothing to send, the TL fills with NOP TLPs (1 DW each, they use no credits).
- A TLP can cross from one flit into the next.
- Flit Mode can also run at 2.5–32 GT/s on top of 8b/10b or 128b/130b. Every link trains at 2.5 GT/s first, and Flit Mode is agreed in the TS1/TS2 exchange (§4.2.7.3.2).
