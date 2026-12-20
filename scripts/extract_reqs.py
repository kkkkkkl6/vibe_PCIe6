#!/usr/bin/env python3
"""Extract normative requirements ("must", "required", "shall", "not permitted") from the PCIe 6.0 spec.

Reads the local spec PDF (never committed) and writes:
  pcie6_base_spec/reqs/requirements_text.csv   id, section, title, page, text   (LOCAL ONLY: spec text)
  dv/reqs/requirements.csv                     id, section, page, priority, priority_override, status, tests, notes
  dv/reqs/summary.md                           counts per priority and chapter

The committed files contain no spec text, only IDs, section numbers and tracking columns.
Re-running keeps the manual columns (priority_override, status, tests, notes) of existing IDs.

IDs are R-<section>-<hash>, where the hash comes from the requirement text, so an ID stays the same
as long as the sentence does not change. Requirements that disappear are kept with status "removed".

Usage: python3 scripts/extract_reqs.py [--pdf PATH]
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import re
import sys
from collections import Counter, defaultdict
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
PDF = ROOT / "pcie6_base_spec" / "NCB-PCI_Express_Base_6.0.pdf"
LOCAL_OUT = ROOT / "pcie6_base_spec" / "reqs" / "requirements_text.csv"
REQ_CSV = ROOT / "dv" / "reqs" / "requirements.csv"
SUMMARY = ROOT / "dv" / "reqs" / "summary.md"
PRIO_MAP = ROOT / "dv" / "reqs" / "priority_map.yaml"

FIRST_CHAPTER, LAST_CHAPTER = 2, 10
PRIORITIES = ["P0", "P1", "P2", "P3", "later", "PHY", "out", "unassigned"]
TRACK_COLS = ["priority_override", "status", "tests", "notes"]

NORMATIVE = re.compile(r"\b(must|shall|is required|are required|required to|is not permitted|are not permitted)\b")
FOOTER = re.compile(r"PCI Express.{0,3} Base Specification Revision 6\.0|^\s*Page \d+\s*$|^\s*§\s*$")
TOC_SECTION = re.compile(r"^Section ([0-9]+(?:\.[0-9]+)*) (.+)$")


def load_sections(doc) -> list[tuple[int, float, str, str]]:
    """(page_index, y, section_number, title) for every numbered section in the PDF outline."""
    out = []
    for _lvl, title, page in doc.get_toc():
        m = TOC_SECTION.match(title)
        if not m:
            continue
        num, name = m.group(1), m.group(2)
        chapter = int(num.split(".")[0])
        if not FIRST_CHAPTER <= chapter <= LAST_CHAPTER:
            continue
        pidx = page - 1
        y = 0.0
        hits = doc[pidx].search_for(f"{num} {name[:40]}")
        if not hits:
            hits = doc[pidx].search_for(name[:40])
        if hits:
            y = hits[0].y0
        out.append((pidx, y, num, name))
    out.sort()
    return out


def sentences(text: str) -> list[str]:
    text = re.sub(r"\s+", " ", text).strip()
    # Bullets start new items; sentence ends start new items.
    parts = re.split(r"\s*[•◦▪]\s+|(?<=[.;])\s+(?=[A-Z(])", text)
    return [p.strip() for p in parts if len(p.strip()) > 12]


def normalize(s: str) -> str:
    return re.sub(r"\s+", " ", s).strip().lower()


def section_prefix_match(section: str, prefix: str) -> bool:
    return section == prefix or section.startswith(prefix + ".")


def priority_for(section: str, rules: dict[str, str], default: str) -> str:
    best, best_len = default, -1
    for prefix, prio in rules.items():
        if section_prefix_match(section, prefix) and len(prefix) > best_len:
            best, best_len = prio, len(prefix)
    return best


def extract(pdf: Path) -> list[dict]:
    import pymupdf  # only needed here; see scripts/tool_versions.env

    doc = pymupdf.open(pdf)
    secs = load_sections(doc)
    if not secs:
        raise SystemExit("extract_reqs: no numbered sections found in the PDF outline")
    first_page, last_page = secs[0][0], len(doc) - 1
    end = [s for s in doc.get_toc() if s[1].startswith("Appendix")]
    if end:
        last_page = end[0][2] - 2

    # Collect text per section in reading order.
    buckets: dict[str, list[tuple[int, str]]] = defaultdict(list)
    titles = {num: name for _p, _y, num, name in secs}
    si = 0
    for pidx in range(first_page, last_page + 1):
        for x0, y0, x1, y1, text, *_ in doc[pidx].get_text("blocks", sort=True):
            if FOOTER.search(text) and len(text) < 120:
                continue
            while si + 1 < len(secs) and (secs[si + 1][0], secs[si + 1][1]) <= (pidx, y0 + 1):
                si += 1
            num = secs[si][2]
            if (secs[si][0], secs[si][1]) > (pidx, y0 + 1):
                continue  # before the first section
            buckets[num].append((pidx + 1, text))

    reqs: list[dict] = []
    seen: Counter = Counter()
    for num, blocks in buckets.items():
        # Keep the page of each block so each requirement gets the page it starts on.
        joined, pages = "", []
        for page, text in blocks:
            pages.append((len(joined), page))
            joined += " " + text
        for sent in sentences(joined):
            if not NORMATIVE.search(sent):
                continue
            pos = joined.find(sent[:30])
            page = next((p for off, p in reversed(pages) if off <= max(pos, 0)), pages[0][1])
            h = hashlib.sha1(normalize(sent).encode()).hexdigest()[:6]
            rid = f"R-{num}-{h}"
            seen[rid] += 1
            if seen[rid] > 1:
                rid = f"{rid}-{seen[rid]}"
            reqs.append({"id": rid, "section": num, "title": titles.get(num, ""), "page": page, "text": sent})
    return reqs


def section_key(s: str) -> tuple:
    return tuple(int(x) for x in s.split("."))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--pdf", type=Path, default=PDF)
    args = ap.parse_args()
    if not args.pdf.exists():
        print(f"extract_reqs: spec PDF not found: {args.pdf} (it is kept locally, not in git)", file=sys.stderr)
        return 2

    pmap = yaml.safe_load(PRIO_MAP.read_text())
    rules = {str(k): v for k, v in pmap["rules"].items()}
    bad = {v for v in rules.values()} - set(PRIORITIES)
    if bad:
        print(f"extract_reqs: unknown priorities in {PRIO_MAP.name}: {bad}", file=sys.stderr)
        return 2

    reqs = extract(args.pdf)
    reqs.sort(key=lambda r: (section_key(r["section"]), r["page"]))

    LOCAL_OUT.parent.mkdir(parents=True, exist_ok=True)
    with LOCAL_OUT.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=["id", "section", "title", "page", "text"])
        w.writeheader()
        w.writerows(reqs)

    old: dict[str, dict] = {}
    if REQ_CSV.exists():
        with REQ_CSV.open(newline="", encoding="utf-8") as f:
            old = {r["id"]: r for r in csv.DictReader(f)}

    rows = []
    for r in reqs:
        prev = old.pop(r["id"], {})
        row = {"id": r["id"], "section": r["section"], "page": r["page"],
               "priority": priority_for(r["section"], rules, pmap.get("default", "unassigned"))}
        for c in TRACK_COLS:
            row[c] = prev.get(c, "")
        if row["status"] in ("", "removed"):
            row["status"] = "open" if row["status"] == "" else "open"
        rows.append(row)
    for rid, prev in old.items():  # no longer found in the spec text
        prev["status"] = "removed"
        rows.append(prev)

    fieldnames = ["id", "section", "page", "priority"] + TRACK_COLS
    REQ_CSV.parent.mkdir(parents=True, exist_ok=True)
    with REQ_CSV.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fieldnames, lineterminator="\n")
        w.writeheader()
        for row in rows:
            w.writerow({k: row.get(k, "") for k in fieldnames})

    write_summary(rows)
    eff = Counter((r["priority_override"] or r["priority"]) for r in rows if r["status"] != "removed")
    print(f"extract_reqs: {len(reqs)} requirements; " + ", ".join(f"{p}={eff[p]}" for p in PRIORITIES if eff[p]))
    print(f"extract_reqs: wrote {REQ_CSV.relative_to(ROOT)}, {SUMMARY.relative_to(ROOT)}, "
          f"and (local only) {LOCAL_OUT.relative_to(ROOT)}")
    return 0


def write_summary(rows: list[dict]) -> None:
    live = [r for r in rows if r.get("status") != "removed"]
    eff = lambda r: r["priority_override"] or r["priority"]  # noqa: E731
    by_prio = Counter(eff(r) for r in live)
    by_ch = defaultdict(Counter)
    for r in live:
        by_ch[r["section"].split(".")[0]][eff(r)] += 1
    unassigned = Counter(r["section"] for r in live if eff(r) == "unassigned")
    tested = Counter(eff(r) for r in live if r.get("tests"))

    L = ["<!-- GENERATED by scripts/extract_reqs.py. Do not edit. -->", "", "# Requirement summary", "",
         "Normative sentences (must / shall / required / not permitted) extracted from PCIe 6.0 chapters "
         f"{FIRST_CHAPTER}-{LAST_CHAPTER}. Priorities come from `dv/reqs/priority_map.yaml`.", "",
         "| Priority | Requirements | With a test |", "|---|---|---|"]
    L += [f"| {p} | {by_prio[p]} | {tested[p]} |" for p in PRIORITIES if by_prio[p]]
    L += [f"| **Total** | **{len(live)}** | **{sum(tested.values())}** |", "",
          "## Per chapter", "", "| Chapter | " + " | ".join(PRIORITIES) + " |",
          "|---|" + "---|" * len(PRIORITIES)]
    for ch in sorted(by_ch, key=int):
        L.append(f"| {ch} | " + " | ".join(str(by_ch[ch][p]) for p in PRIORITIES) + " |")
    if unassigned:
        L += ["", "## Unassigned sections (to review)", "", "| Section | Requirements |", "|---|---|"]
        L += [f"| {s} | {n} |" for s, n in sorted(unassigned.items(), key=lambda kv: section_key(kv[0]))]
    SUMMARY.write_text("\n".join(L) + "\n", encoding="utf-8")


if __name__ == "__main__":
    sys.exit(main())
