#!/usr/bin/env python3
"""Merge the coverage files of the simulations (COV=1, build/cov/*.dat) and compare them with the goals.

A point counts as covered when any instance in any test reached it. Three kinds:
  line     blocks and branches of the RTL
  toggle   each bit of each signal, 0 to 1 and 1 to 0
  fsm      states and transitions of dv/cov/fsm.py
dv/cov/exceptions.yaml lists what cannot or need not be reached, each entry with a reason; an entry that matches nothing
uncovered is an error, so the list cannot get out of date.

Usage: python3 scripts/coverage.py [--dir build/cov ...] [--missing FILE] [--report FILE] [--goal]"""

from __future__ import annotations

import argparse
import re
import sys
from collections import defaultdict
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
GOAL = {"line": 95.0, "toggle": 90.0, "fsm": 100.0}
POINT = re.compile(r"^C '(.*)' (\d+)$")


def read(files: list[Path]) -> dict[tuple, int]:
    """(kind, file, line, name) -> hits, over all files and instances."""
    hits: dict[tuple, int] = defaultdict(int)
    for f in files:
        with f.open(encoding="latin-1") as fh:
            for ln in fh:
                m = POINT.match(ln)
                if not m:
                    continue
                d = dict(x.split("\x02", 1) for x in m[1].split("\x01") if "\x02" in x)
                src, page = d["f"], d.get("page", "")
                if page.startswith("v_user") and "_cov" in src:
                    mod = re.search(r"([^/]+)_cov\.sv$", src)[1]
                    label = re.search(r"((?:state|arc)_\w+)", d.get("h", "") + " " + d.get("o", ""))
                    if label:
                        hits[("fsm", mod, 0, label[1])] += int(m[2])
                    continue
                i = src.rfind("/rtl/ctrl/")
                if i < 0 or "/gen/" in src or src.endswith("p6_fields_pkg.sv"):      # test benches, generated files
                    continue
                kind = "line" if page.startswith("v_line") or page.startswith("v_branch") else "toggle"
                if not page.startswith(("v_line", "v_branch", "v_toggle")):
                    continue
                hits[(kind, src[i + 1:], int(d["l"]), d.get("n", "") + " " + d.get("o", "") if kind == "line" else d["o"])] \
                    += int(m[2])
    return hits


class Exceptions:
    def __init__(self, path: Path) -> None:
        self.rules = yaml.safe_load(path.read_text(encoding="utf-8")) if path.exists() else []
        self.used = [0] * len(self.rules or [])
        self.text: dict[str, list[str]] = {}

    def source(self, file: str, line: int) -> str:
        if file not in self.text:
            p = ROOT / file
            self.text[file] = p.read_text(encoding="utf-8").splitlines() if p.exists() else []
        t = self.text[file]
        return t[line - 1] if 0 < line <= len(t) else ""

    def reason(self, key: tuple) -> str | None:
        kind, file, line, name = key
        for i, r in enumerate(self.rules or []):
            if r["kind"] == kind and re.search(r["file"], file) and re.search(r.get("name", ""), name) and \
                    ("text" not in r or re.search(r["text"], self.source(file, line))):
                self.used[i] += 1
                return r["reason"]
        return None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--dir", type=Path, nargs="+", default=[ROOT / "build" / "cov"])
    ap.add_argument("--missing", type=Path, help="write the points that were not reached and are not excepted")
    ap.add_argument("--report", type=Path, help="write the result as a table")
    ap.add_argument("--goal", action="store_true", help="fail when a goal is not met")
    args = ap.parse_args()
    files = [f for d in args.dir for f in d.glob("*.dat")]
    if not files:
        print("coverage: no files; run the tests with COV=1", file=sys.stderr)
        return 2
    exc = Exceptions(ROOT / "dv" / "cov" / "exceptions.yaml")
    n: dict[tuple, list[int]] = defaultdict(lambda: [0, 0, 0])            # (kind, file) -> points, reached, excepted
    missing = []
    for key, h in sorted(read(files).items()):
        c = n[key[:2]]
        c[0] += 1
        if h:
            c[1] += 1
        elif exc.reason(key):
            c[2] += 1
        else:
            missing.append(key)
    out = ["| Kind | Points | Reached | Excepted | Coverage | Goal |", "|---|---|---|---|---|---|"]
    bad = 0
    for kind, goal in GOAL.items():
        t = [sum(v[i] for k, v in n.items() if k[0] == kind) for i in range(3)]
        pct = 100.0 * t[1] / max(1, t[0] - t[2])
        bad += pct < goal
        out.append(f"| {kind} | {t[0]} | {t[1]} | {t[2]} | {pct:.1f} % | {goal:.0f} % |")
    out += ["", "| File | Line | Toggle | FSM |", "|---|---|---|---|"]

    def pc(k: str, f: str) -> str:
        v = n.get((k, f))
        return f"{100.0 * v[1] / max(1, v[0] - v[2]):.1f} %" if v else "–"
    names = sorted({k[1] for k in n})
    out += [f"| {f} | {pc('line', f)} | {pc('toggle', f)} | {pc('fsm', f)} |" for f in names]
    print(f"coverage: {len(files)} files")
    print("\n".join(out))
    if args.report:
        args.report.write_text("\n".join(out) + "\n", encoding="utf-8", newline="\n")
    if args.missing:
        args.missing.write_text("".join(f"{k} {f}:{ln} {nm} | {exc.source(f, ln).strip()}\n" for k, f, ln, nm in missing),
                                encoding="utf-8", newline="\n")
    stale = [r for r, u in zip(exc.rules or [], exc.used) if not u]
    for r in stale:
        print(f"coverage: this exception matches nothing: {r}", file=sys.stderr)
    return int(args.goal and (bad > 0 or bool(stale)))


if __name__ == "__main__":
    sys.exit(main())
