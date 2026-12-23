#!/usr/bin/env python3
"""Merge the coverage files of the simulations (COV=1, build/cov/*.dat) and compare them with the goals.

A point counts as covered when any instance in any test reached it. Four kinds:
  line     blocks and branches of the RTL
  toggle   each bit of each signal, 0 to 1 and 1 to 0
  fsm      states and transitions of dv/cov/fsm.py
  func     protocol cases of dv/cov/func.py
dv/cov/exceptions.yaml lists what cannot or need not be reached, each entry with a reason. An entry that matches nothing
uncovered is an error, so the list cannot get out of date; so is a signal listed as constant that some test has moved (both ways).

Usage: python3 scripts/coverage.py [--dir build/cov ...] [--missing FILE] [--report FILE] [--goal]"""

from __future__ import annotations

import argparse
import json
import re
import sys
from collections import defaultdict
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
GOAL = {"line": 95.0, "toggle": 90.0, "fsm": 100.0, "func": 95.0}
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
    for f in {p for d in {x.parent for x in files} for p in d.glob("func.*.json")}:
        for k, v in json.loads(f.read_text(encoding="utf-8")).items():
            point, b = k.split("|")
            hits[("func", point, 0, b)] += v
    return hits


def _ranges(t: str):
    """"4-7,9" or "*" -> a test for a bit number."""
    if t == "*":
        return lambda k: True
    r = [(int(a), int(b or a)) for a, b in (re.fullmatch(r"(\d+)(?:-(\d+))?", x).groups() for x in t.split(","))]
    return lambda k: any(a <= k <= b for a, b in r)


class Signal:
    """A pattern for bits of a signal: "file: name[*][4-7].field". "*" as the file: any; a name may use * for any text."""

    def __init__(self, text: str) -> None:
        f, name = text.split(": ")
        self.file = None if f == "*" else f + ".sv"
        self.base = re.compile(re.escape(re.sub(r"\[[^\]]*\]", "[]", name)).replace(r"\*", r"[\w.\[\]]*?") + "$")
        self.idx = [_ranges(x) for x in re.findall(r"\[([^\]]*)\]", name)]

    def names(self, file: str, flat: str) -> bool:
        """flat: the name of the point with empty brackets, without the direction."""
        return (not self.file or file.endswith("/" + self.file)) and bool(self.base.match(flat))

    def bits(self, got: list[int]) -> bool:
        return len(got) < len(self.idx) or all(f(k) for f, k in zip(self.idx, got))


class Exceptions:
    def __init__(self, path: Path) -> None:
        self.rules = (yaml.safe_load(path.read_text(encoding="utf-8")) or []) if path.exists() else []
        self.used = [0] * len(self.rules)
        self.sig = [[Signal(x) for x in r.get("signals", [])] for r in self.rules]
        self.sig_used = [[0] * len(x) for x in self.sig]
        self.text: dict[str, list[str]] = {}
        self.by_name: dict[tuple[str, str], list[tuple[int, int]]] = {}      # signal -> patterns (rule, number) that name it

    def _signals(self, file: str, name: str) -> list[tuple[int, int]]:
        """Patterns that cover this bit."""
        name = name.rsplit(":", 1)[0]
        flat = re.sub(r"\[\d+\]", "[]", name)
        k = (file, flat)
        if k not in self.by_name:
            self.by_name[k] = [(i, j) for i, sig in enumerate(self.sig) for j, x in enumerate(sig) if x.names(file, flat)]
        if not self.by_name[k]:
            return []
        got = [int(x) for x in re.findall(r"\[(\d+)\]", name)]
        return [(i, j) for i, j in self.by_name[k] if self.sig[i][j].bits(got)]

    def source(self, file: str, line: int) -> str:
        if file not in self.text:
            p = ROOT / file
            self.text[file] = p.read_text(encoding="utf-8").splitlines() if p.exists() else []
        t = self.text[file]
        return t[line - 1] if 0 < line <= len(t) else ""

    def reason(self, key: tuple) -> str | None:
        kind, file, line, name = key
        if kind == "toggle":
            for i, j in self._signals(file, name)[:1]:
                self.used[i] += 1
                self.sig_used[i][j] += 1
                return self.rules[i]["reason"]
        for i, r in enumerate(self.rules):
            if r["kind"] == kind and "signals" not in r and re.search(r["file"], file) and \
                    re.search(r.get("name", ""), name) and ("text" not in r or re.search(r["text"], self.source(file, line))):
                self.used[i] += 1
                return r["reason"]
        return None

    def moved(self, key: tuple) -> bool:
        """A point that was reached, although an exception says that it is constant."""
        return any(self.rules[i].get("constant") for i, _ in self._signals(key[1], key[3]))

    def stale(self) -> list[str]:
        out = [str(r["reason"]) for r, u in zip(self.rules, self.used) if not u]
        for r, sig, used in zip(self.rules, self.sig, self.sig_used):
            out += [f"{x}: {r['reason']}" for x, u in zip(r.get("signals", []), used) if not u]
        return out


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
    missing, wrong = [], []
    points = read(files)

    def both(k: tuple) -> bool:              # a bit that is always 1 shows one rise at the start
        return bool(points.get((*k[:3], k[3][:-4] + "1->0")) and points.get((*k[:3], k[3][:-4] + "0->1")))
    for key, h in sorted(points.items()):
        c = n[key[:2]]
        c[0] += 1
        if h:
            c[1] += 1
            if key[0] == "toggle" and both(key) and exc.moved(key):
                wrong.append(key)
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
    out += ["", "| Protocol cases (dv/cov/func.py) | Reached |", "|---|---|"]
    out += [f"| {k[1]} | {v[1]} of {v[0] - v[2]} |" for k, v in sorted(n.items()) if k[0] == "func"]
    out += ["", "| File or state machine | Line | Toggle | FSM |", "|---|---|---|---|"]

    def pc(k: str, f: str) -> str:
        v = n.get((k, f))
        return f"{100.0 * v[1] / max(1, v[0] - v[2]):.1f} %" if v else "–"
    names = sorted({k[1] for k in n if k[0] != "func"})
    out += [f"| {f} | {pc('line', f)} | {pc('toggle', f)} | {pc('fsm', f)} |" for f in names]
    print(f"coverage: {len(files)} files")
    print("\n".join(out))
    if args.report:
        head = ["<!-- GENERATED by scripts/coverage.py (make coverage). Do not edit. -->", "", "# Coverage", "",
                f"All tests together, {len(files)} simulations. What is counted: [FLOW.md](../FLOW.md) §5. "
                "Exceptions and their reasons: `dv/cov/exceptions.yaml`.", ""]
        args.report.write_text("\n".join(head + out) + "\n", encoding="utf-8", newline="\n")
    if args.missing:
        args.missing.write_text("".join(f"{k} {f}:{ln} {nm} | {exc.source(f, ln).strip()}\n" for k, f, ln, nm in missing),
                                encoding="utf-8", newline="\n")
    stale = exc.stale() if args.goal else []       # only the full set of tests can say so
    for r in stale:
        print(f"coverage: this exception matches nothing: {r}", file=sys.stderr)
    for k, f, _, nm in wrong[:40]:
        print(f"coverage: not constant, but excepted as constant: {f} {nm}", file=sys.stderr)
    if wrong:
        print(f"coverage: {len(wrong)} points of this kind", file=sys.stderr)
    return int(args.goal and (bad > 0 or bool(stale) or bool(wrong)))


if __name__ == "__main__":
    sys.exit(main())
