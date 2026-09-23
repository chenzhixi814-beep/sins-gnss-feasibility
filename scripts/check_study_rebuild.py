"""Acceptance: rebuild twice, preserving raw evidence and exact Markdown bytes.

Usage: uv run python scripts/check_study_rebuild.py runs/study_<UTC>
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

from sins_feas.study_rebuild import rebuild_study_docs
from sins_feas.study_validation import digest, evidence_hashes


def raw_hashes(root: Path) -> dict[str, str]:
    result = evidence_hashes(root)
    for name in ("gramian.json", "attitude_convergence.json", "run_metadata.json"):
        result.update({p.relative_to(root).as_posix(): digest(p) for p in root.rglob(name)})
    return result


def main() -> None:
    root = Path(sys.argv[1]).resolve()
    raw_before = raw_hashes(root)
    markdown_before = {p.relative_to(root).as_posix(): digest(p) for p in root.rglob("*.md")}
    results = []
    for iteration in range(2):
        result = rebuild_study_docs(root)
        raw_after = raw_hashes(root)
        markdown_after = {p.relative_to(root).as_posix(): digest(p) for p in root.rglob("*.md")}
        record = {
            "iteration": iteration + 1,
            "validation_passed": result["passed"],
            "raw_evidence_unchanged": raw_before == raw_after,
            "markdown_identical": markdown_before == markdown_after,
            "raw_files": len(raw_after),
            "markdown_files": len(markdown_after),
        }
        results.append(record)
        print(json.dumps(record), flush=True)
        (root / "rebuild_acceptance.json").write_text(json.dumps(results, indent=2) + "\n")
        if not all(record[key] for key in (
            "validation_passed", "raw_evidence_unchanged", "markdown_identical"
        )):
            raise SystemExit(1)


if __name__ == "__main__":
    main()
