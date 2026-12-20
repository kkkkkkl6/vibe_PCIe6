# Definition of done

The rules every piece of work must meet before it counts as done, whoever does it (any chat, agent or person). [FLOW.md](FLOW.md) explains *how* the flow works and where files go; this page says *what is required*. If the two ever disagree, this page wins for "is it done?".

A check is only "passed" when it was actually run and its output was read. "It should pass" is not a result.

---

## 1. Rules that always apply

| # | Rule |
|---|---|
| A1 | **The spec decides.** Every behavior is taken from the PCIe 6.0 spec (or PIPE 7.1 for the PHY interface), and the code cites the section, table or figure next to it. Never guess a field, encoding or timing: look it up. For bit positions in figures, read the figure itself (the extracted text loses positions). |
| A2 | **Two independent implementations.** RTL and its checker (reference model or VIP) are written separately from the spec. Never copy logic from one into the other, and never change a model to match the RTL (or the RTL to match a model) without finding the spec rule that says which one is right. Write that rule in the commit message. Generating both from the same YAML/SystemRDL source is allowed: that source is then checked against the spec by hand-made golden vectors. |
| A3 | **No weakened checks.** Never delete, skip, loosen or "expect-fail" a test, assertion, tolerance or formal property to make something pass. The only allowed skip is a test that needs the local spec (`requires_spec` / `requires_attachments`). If a check is wrong, fix it and say why. |
| A4 | **Every check must be able to fail.** For each new test, assertion or proof, put a deliberate bug in the design once (wrong bit, missing condition, off-by-one), confirm the check fails, then remove the bug. State what was tried in the commit message. |
| A5 | **The spec stays local.** Never commit the spec PDF, its extracted text, its attached files (`pcie6_base_spec/`), or long passages copied from it. Cite section numbers instead. |
| A6 | **Frozen interfaces need approval.** Do not change a frozen interface (the PIPE interface in [design/phy_arch.md](design/phy_arch.md), and any interface a doc marks as frozen), the project scope or the milestone list without asking the project owner first. |
| A7 | **Honest status.** A milestone is marked ✅ in [PROJECT_PLAN.md](PROJECT_PLAN.md) only when its "Done when" is met exactly as written. Anything left out is listed as a gap in the design doc and in the end-of-work summary, not quietly dropped. |
| A8 | **Repo content.** Only technical project content goes in the repo: code, tests, design docs, plans. Write plain English and use tables. Explanations and discussion stay in chat. |

---

## 2. Required checks by kind of work

✔ = required. **if** = required when the condition holds. — = not needed.

| Check | Command / where | New or changed RTL block | Reference model (Python) | VIP component | Field / register definitions | Docs only |
|---|---|---|---|---|---|---|
| Spec sections cited in the file header and next to each rule | in the code | ✔ | ✔ | ✔ | ✔ (`ref:` field) | — |
| Lint clean: Verilator `-Wall` and Verible, no new global waivers | `make lint` | ✔ | — | — | ✔ (generated SV) | — |
| Synthesis clean (no latches, no multiple drivers); top added to `UNITS` | `make syn` | ✔ | — | — | — | — |
| Generated files up to date | `make gen-check` | — | — | — | ✔ | — |
| Checked against spec data: examples, tables, figures (spec-vector tests or hand-made golden vectors) | `dv/test/refmodel/`, `dv/test/fields/` | — | ✔ | **if** the spec has examples for it | ✔ | — |
| Block test against the reference model (§3) | `dv/test/<block>/`, `make test` | ✔ | — | — | ✔ (SV-vs-Python cross-check) | — |
| Self-test: VIP against itself, including error injection | `dv/test/vip/` | — | — | ✔ | — | — |
| Assertions on interfaces and internal invariants (§4) | in the RTL under `` `ifdef FORMAL `` or bound SVA | ✔ | — | — | — | — |
| Formal proof (§5) | `dv/formal/`, `make formal` | **if** §5 lists the block type | — | — | — | — |
| Integration test with the VIP over PIPE | `dv/test/<area>/` | **if** the block is part of a layer that is already connected | — | ✔ (used by an RTL test) | — | — |
| Deliberate-bug check (rule A4) | by hand, noted in the commit | ✔ | ✔ | ✔ | — | — |
| Requirement IDs it covers recorded in `tests` | `dv/reqs/requirements.csv` | ✔ | ✔ | ✔ | — | — |
| Design doc updated: blocks, interfaces, spec mapping, tests, gaps | `docs/design/` | ✔ | **if** behavior changed | ✔ | — | ✔ |
| Test list in FLOW.md updated (new test folder) | `docs/FLOW.md` §3 | **if** new folder | **if** new folder | **if** new folder | — | — |
| Full local run: `make gen-check lint test formal syn` | all pass | ✔ | ✔ | ✔ | ✔ | — |
| Local-only checks still pass when they touch the change | `make formal-ref`, spec-vector tests | **if** CRC/FEC changed | ✔ | — | — | — |
| CI green after push | GitHub Actions | ✔ | ✔ | ✔ | ✔ | ✔ |

---

## 3. What a block test must contain

| # | Requirement |
|---|---|
| T1 | Compares **every output** against the reference model or the spec, every cycle or every transaction. A test that only checks "no crash" or "it finished" does not count. |
| T2 | **Exhaustive** inputs when the input space is small enough to run in a few minutes (roughly up to a million cases, e.g. all 10-bit codes × both disparities). Otherwise **random** inputs plus all **corner cases**: zero, all-ones, maximum sizes, wrap-around of counters and sequence numbers, back-pressure, reset in the middle of traffic. |
| T3 | **Error paths** are tested, not only the good path: injected bit errors, malformed packets, timeouts, illegal inputs, with the expected detection or recovery checked. |
| T4 | Random tests use a seed that is printed in the log and can be fixed with `SEED=n`, so any failure can be run again exactly. |
| T5 | Checks that the test really ran: the expected number of cocotb tests passed in `build/sim/<name>/results.xml` and the expected number of items were compared. |

---

## 4. Assertions in RTL

Add assertions for rules that must hold every cycle, so a bug shows up where it happens rather than later in the data.

| Where | Examples |
|---|---|
| Valid/ready interfaces | Data and valid stay stable while `valid && !ready`; nothing is accepted while in reset |
| Counters and pointers | Never exceed their range; credits never go negative; sequence numbers move by one, modulo their size |
| State machines | Always in a legal state; illegal transitions never happen; every wait has a timeout that leads out |
| Buffers | No overflow, no underflow, no read of an empty entry |

Assertions are written under `` `ifdef FORMAL `` (or in a `bind` file) so that both simulation and SymbiYosys use the same ones.

---

## 5. When a formal proof is required

Formal proves a property for **all** inputs, but only for the properties written down and only for small blocks. Use it where simulation can easily miss a corner.

| Block type | Required proof | Mode |
|---|---|---|
| FIFOs, buffers, replay buffers | No overflow or underflow, no lost or reordered data | `prove` (k-induction) |
| Clock-domain crossings (async FIFO, handshakes) | Safe at any clock ratio | `prove`, `multiclock on` |
| Credit counters, sequence numbers, any modulo arithmetic | Range, conservation (credits returned = consumed), correct wrap-around | `prove` |
| Arbiters | One grant at a time, no grant without request, no starvation (bounded) | `prove` |
| State machines (LTSSM, DL state machine, ...) | Safety only: legal states, no illegal transitions, timeouts exit | `prove`, or deep `bmc` if induction fails (see below) |
| Datapath with a reference implementation (CRC, FEC) | Equivalence with the reference | `make formal-ref` |
| Large datapaths without a reference (packers, parsers) | Not required; exhaustive or dense random simulation instead | — |

Rules for proofs:
- A proof counts only when the log says **"successful proof by k-induction"** (or equivalence passed). A bounded check (BMC) alone is reported as "checked to depth N", never as "proven".
- If induction fails, add invariants until it passes. If it still cannot pass, run BMC as deep as practical, write the depth and the reason in the design doc, and list it as a gap.
- Input assumptions (`assume`) must be things the real environment guarantees. Each one gets a comment saying why it is true.

---

## 6. How a chat or agent works in this repo

| When | Do |
|---|---|
| Start | Read [CLAUDE.md](../CLAUDE.md), [PROJECT_PLAN.md](PROJECT_PLAN.md) (milestone table), [FLOW.md](FLOW.md), this page, and the design docs of the area you will touch. Run `git status` and `git log --oneline -5`. |
| Before editing | Changes you did not make may belong to another session working at the same time. Do not edit, revert, format or commit them. Work in files of your own area; if you must touch a shared file (Makefile, FLOW.md, PROJECT_PLAN.md), keep the edit small and re-read the file right before editing. |
| While working | Follow §1 to §5. Run commands through `make` in WSL (see [ENV_SETUP.md](ENV_SETUP.md)). Keep generated files in sync (`make gen`). |
| Commit | Stage only your own files by name (`git add <paths>`, never `git add -A` when other changes are present). The message says what was built, which checks ran, the deliberate-bug checks (A4), and any gaps. End with the co-author line. Never force-push. |
| After push | Wait for CI and check it passed. If it fails, fix it before starting anything else. |
| End | Give the project owner a full summary in chat: what was added or changed, which checks ran and their results, what is not done yet, and what comes next. A one-line "done" is not enough. |
| Ask first | Before changing a frozen interface, the scope or milestones, adding a new tool or dependency, or anything that cannot be undone. |
