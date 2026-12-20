"""Access to the local (git-ignored) copy of the PCIe 6.0 spec for spec-vector tests.

The spec PDF, its extracted text and its attached reference files live in pcie6_base_spec/ and are
never committed. Tests that read them are marked with `requires_spec` / `requires_attachments` and
are skipped where the spec is not present (for example in CI).

    pcie6_base_spec/txt/<chapter>.txt     text per chapter, with ===== PAGE n ===== markers
    pcie6_base_spec/attachments/          files embedded in the PDF (CRC matrix, FEC reference RTL)
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest

from dv.common.runner import REPO_ROOT

SPEC_DIR = REPO_ROOT / "pcie6_base_spec"
TXT_DIR = SPEC_DIR / "txt"
ATT_DIR = SPEC_DIR / "attachments"

requires_spec = pytest.mark.skipif(not TXT_DIR.exists(), reason="local spec text not present")
requires_attachments = pytest.mark.skipif(not ATT_DIR.exists(), reason="spec attachments not present")


def spec_text(chapter: str) -> str:
    """Text of one chapter file, e.g. spec_text('appendix')."""
    return (TXT_DIR / f"{chapter}.txt").read_text(encoding="utf-8")


def pages(chapter: str, first: int, last: int) -> str:
    """Text of pages first..last (PDF page numbers) of a chapter file, page markers removed."""
    text = spec_text(chapter)
    out, keep = [], False
    for line in text.splitlines():
        m = re.match(r"^===== PAGE (\d+) =====$", line)
        if m:
            keep = first <= int(m.group(1)) <= last
            continue
        if keep and "Base Specification Revision 6.0" not in line and not re.match(r"^Page \d+$", line):
            out.append(line)
    return "\n".join(out)


def attachment(name: str) -> Path:
    return ATT_DIR / name
