"""Quote operator/analysis notes about a run from the repository's written records.

Only records that name the run's source file (or record its SHA-256) are used,
and every quote carries its source path and line, so nothing is attributed
without evidence.  Each note has a ``relation``:

``describes`` - the record is about this run:
  * a ``telemetry_logs/TUNING_HISTORY.md`` "Telemetry Files" table row (Notes cell);
  * a bold run paragraph such as ``**Run 14** (`bal_...csv`, 56.0s, "basically perfect"):``;
  * the ``#`` title of an ``evidence/**/README.md`` that, before its first ``##``
    section, names the file or links an ``archive.json`` recording the file's
    path or SHA-256, or whose own directory ``archive.json`` records it;
  * the heading of a dated TUNING_HISTORY session section (``### September 14 ...``)
    whose text names this file and no other telemetry file.

``mentions`` - the record refers to the file in passing (comparison, reproduction):
  * a TUNING_HISTORY section that names this file among others (quote = heading);
  * a later README section naming the file (quote = "title / section").

Catalog one-line notes use only ``describes`` notes.
"""
from __future__ import annotations

import json
import re
from pathlib import Path
from typing import Dict, Iterable, List, Optional

MAX_QUOTE = 320
_SESSION = re.compile(r"^(January|February|March|April|May|June|July|August|September|October|November|December) \d")
_TICKED = re.compile(r"`?((?:bal_|latest_run|200hz_)[A-Za-z0-9_.\-]*?)(?:\.csv|\.wire|\.serial|\.bal)?`")
_BARE = re.compile(r"\b(bal_[A-Za-z0-9_\-]+)")
_PRIORITY = {"tuning_table_row": 0, "tuning_run_paragraph": 1, "evidence_readme_subject": 2,
             "tuning_section_subject": 3, "tuning_section_mention": 4, "evidence_readme_mention": 5}


def _clean(text: str) -> str:
    text = re.sub(r"\s+", " ", text).strip().replace("**", "")
    if len(text) > MAX_QUOTE:
        text = text[:MAX_QUOTE - 3].rstrip() + "..."
    return text


def _ticked(text: str) -> List[str]:
    return [m.group(1) for m in _TICKED.finditer(text)]


def _bare(text: str) -> List[str]:
    return sorted({m.group(1).rstrip("-_") for m in _BARE.finditer(text)})


class NoteIndex:
    """Notes keyed by source-file stem and by source SHA-256."""

    def __init__(self) -> None:
        self.by_stem: Dict[str, List[Dict[str, str]]] = {}
        self.by_sha: Dict[str, List[Dict[str, str]]] = {}

    @staticmethod
    def _add(table: Dict[str, List[Dict[str, str]]], key: str, note: Dict[str, str]) -> None:
        bucket = table.setdefault(key, [])
        if note not in bucket:
            bucket.append(note)

    def note(self, stem: Optional[str], kind: str, relation: str, source: str, line: int, quote: str,
             sha: Optional[str] = None) -> None:
        item = {"kind": kind, "relation": relation, "source": source, "line": str(line), "quote": _clean(quote)}
        if stem:
            self._add(self.by_stem, stem, item)
        if sha:
            self._add(self.by_sha, sha, item)

    def for_run(self, stems: Iterable[str], shas: Iterable[str] = ()) -> List[Dict[str, str]]:
        found: List[Dict[str, str]] = []
        for key in stems:
            found += self.by_stem.get(key, [])
        for key in shas:
            found += self.by_sha.get(key, [])
        # A record that describes the run supersedes a mention of it in the same place.
        describing = {(n["source"], n["line"]) for n in found if n["relation"] == "describes"}
        unique: List[Dict[str, str]] = []
        seen_mentions = set()
        for item in found:
            if item in unique:
                continue
            if item["relation"] == "mentions":
                if (item["source"], item["quote"]) in seen_mentions:
                    continue
                seen_mentions.add((item["source"], item["quote"]))
            if item["relation"] == "mentions" and (item["source"], item["line"]) in describing:
                continue
            unique.append(item)
        sources_described = {n["source"] for n in unique if n["relation"] == "describes"}
        unique = [n for n in unique if not (n["kind"] == "evidence_readme_mention" and n["source"] in sources_described)]
        return sorted(unique, key=lambda n: (_PRIORITY.get(n["kind"], 9), n["source"], int(n["line"])))

    # -- loaders -------------------------------------------------------------
    def load_tuning_history(self, path: Path, rel: str) -> None:
        lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
        section, section_line = None, 0
        section_stems: List[str] = []

        def close_section() -> None:
            # A section naming exactly one file is about that run; otherwise it compares runs.
            unique = sorted(set(section_stems))
            dated = bool(_SESSION.match(section or ""))
            for stem in unique:
                if len(unique) == 1 and dated:
                    self.note(stem, "tuning_section_subject", "describes", rel, section_line, section)
                else:
                    self.note(stem, "tuning_section_mention", "mentions", rel, section_line, section)

        for number, line in enumerate(lines, 1):
            if line.startswith(("## ", "### ")):
                if section:
                    close_section()
                section, section_line, section_stems = line.lstrip("#").strip(), number, []
                continue
            if line.startswith("|") and "`" in line:
                cells = [c.strip() for c in line.strip().strip("|").split("|")]
                if len(cells) >= 3:
                    quote = cells[2] if cells[1] in ("", "-") else f"{cells[1]}: {cells[2]}"
                    for stem in _ticked(cells[0]):
                        self.note(stem, "tuning_table_row", "describes", rel, number, quote)
                continue
            if line.startswith("**") and "`" in line:
                block, index = [line], number
                while not block[-1].rstrip().endswith(":") and index < len(lines) and len(block) < 4:
                    nxt = lines[index]
                    if not nxt.strip() or nxt.lstrip().startswith("-"):
                        break
                    block.append(nxt)
                    index += 1
                text = " ".join(block)
                head = text.split("):", 1)[0] + ")" if "):" in text else text
                for stem in _ticked(head):
                    self.note(stem, "tuning_run_paragraph", "describes", rel, number, head)
                continue
            if section:
                section_stems += _ticked(line)
        if section:
            close_section()

    def load_evidence_dir(self, directory: Path, repo: Path) -> None:
        readme = directory / "README.md"
        if not readme.exists():
            return
        rel = readme.relative_to(repo).as_posix()
        lines = readme.read_text(encoding="utf-8", errors="replace").splitlines()
        title = next((line[2:].strip() for line in lines if line.startswith("# ")), None)
        if not title:
            return
        section = None
        for number, line in enumerate(lines, 1):
            if line.startswith("## "):
                section = line[3:].strip()
            relation = "describes" if section is None else "mentions"
            kind = "evidence_readme_subject" if section is None else "evidence_readme_mention"
            quote = title if section is None else f"{title} / {section}"
            line_no = 1 if section is None else number
            for stem in _bare(line):
                self.note(stem, kind, relation, rel, line_no, quote)
            for link in re.findall(r"\]\(([^)\s]*archive\.json)\)", line):
                self._archive((directory / link).resolve(), repo, kind, relation, rel, line_no, quote)
        own = directory / "archive.json"
        if own.exists():
            self._archive(own, repo, "evidence_readme_subject", "describes", rel, 1, title)

    def _archive(self, path: Path, repo: Path, kind: str, relation: str, rel: str, line: int, quote: str) -> None:
        """Link a note to the files an evidence ``archive.json`` records (by SHA-256 and path)."""
        try:
            path.relative_to(repo)
            record = json.loads(path.read_text(encoding="utf-8"))
        except (ValueError, OSError):
            return
        if not isinstance(record, dict):
            return
        for key, value in sorted(record.items()):
            if not isinstance(value, str):
                continue
            if key.endswith("_sha256") and re.fullmatch(r"[0-9a-f]{64}", value):
                self.note(None, kind, relation, rel, line, quote, sha=value)
            elif key.endswith("_path") and "bal_" in value:
                self.note(Path(value).name.rsplit(".", 1)[0], kind, relation, rel, line, quote)


def build_note_index(repo: Path) -> NoteIndex:
    index = NoteIndex()
    tuning = repo / "telemetry_logs" / "TUNING_HISTORY.md"
    if tuning.exists():
        index.load_tuning_history(tuning, tuning.relative_to(repo).as_posix())
    evidence = repo / "evidence"
    if evidence.exists():
        for readme in sorted(evidence.rglob("README.md")):
            index.load_evidence_dir(readme.parent, repo)
    return index
