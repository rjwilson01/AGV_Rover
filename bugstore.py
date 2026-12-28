"""The bug files: bugs/<date>_<time>.md with a YAML frontmatter block, and the summary table in bugs/README.md.
No Tk here, so it can be tested headless.  `python bugstore.py` rebuilds the table after editing files by hand."""
from __future__ import annotations

import json
import subprocess
from pathlib import Path

BUGS_DIR = Path(__file__).resolve().parent / "bugs"
FIELDS = ("id", "title", "status", "priority", "owner", "commit")
STATUSES = ("open", "in-progress", "closed")          # claude.md lists these; change both together
PRIORITIES = ("low", "medium", "high")
NOT_BUGS = ("readme.md", "template.md")


def parse(text: str) -> tuple[dict, str]:
    """(fields, body).  A file without frontmatter is still listed: title from its first heading, status open."""
    meta = dict.fromkeys(FIELDS, "")
    body = text
    lines = text.lstrip("\ufeff").split("\n")
    if lines and lines[0].strip() == "---":
        for i in range(1, len(lines)):
            if lines[i].strip() == "---":
                for line in lines[1:i]:
                    key, sep, value = line.partition(":")
                    if not sep:
                        continue
                    value = value.strip()
                    if value.startswith('"'):
                        try:
                            value = json.loads(value)
                        except ValueError:
                            pass
                    meta[key.strip()] = value
                body = "\n".join(lines[i + 1:]).lstrip("\n")
                break
    if not meta["title"]:
        head = next((ln[2:] for ln in body.split("\n") if ln.startswith("# ")), "")
        meta["title"] = head.removeprefix("Bug: ").strip()
    meta["status"] = meta["status"] or "open"
    meta["priority"] = meta["priority"] or "medium"
    return meta, body


def compose(meta: dict, body: str) -> str:
    out = ["---"]
    for key in [*FIELDS, *(k for k in meta if k not in FIELDS)]:
        value = " ".join(str(meta.get(key, "")).split())
        if key in ("title", "owner", "commit") and value:
            value = json.dumps(value, ensure_ascii=False)          # quoted, so colons and # stay valid YAML
        out.append(f"{key}: {value}".rstrip())
    out.append("---")
    return "\n".join(out) + "\n\n" + body.strip("\n") + "\n"


def read(path: Path) -> tuple[dict, str]:
    meta, body = parse(Path(path).read_text(encoding="utf-8-sig"))
    meta["id"] = meta["id"] or Path(path).stem
    return meta, body


def save(path: Path, meta: dict, body: str) -> None:
    """Write one bug file and bring the README table up to date."""
    if meta.get("status") not in STATUSES:
        raise ValueError(f"status must be one of {', '.join(STATUSES)}")
    if meta.get("priority") not in PRIORITIES:
        raise ValueError(f"priority must be one of {', '.join(PRIORITIES)}")
    Path(path).write_text(compose(meta, body), encoding="utf-8")
    write_readme(Path(path).parent)


def list_bugs(directory: Path | None = None) -> list[tuple[Path, dict]]:
    """Open and in-progress first, then closed; each group sorted by id."""
    d = Path(directory) if directory else BUGS_DIR
    out = [(p, read(p)[0]) for p in d.glob("*.md") if p.name.lower() not in NOT_BUGS]
    return sorted(out, key=lambda pm: (pm[1]["status"] == "closed", pm[1]["id"]))


def readme_text(directory: Path | None = None) -> str:
    cell = lambda s: str(s).replace("|", "\\|")
    rows = ["# Bug Tracker", "",
            "Made by `bugstore.py` from the frontmatter of each file. Edit the bug files, not this table.", "",
            "| ID | Title | Status | Priority | Owner | Commit | Report |",
            "|---|---|---|---|---|---|---|"]
    for p, m in list_bugs(directory):
        rows.append("| " + " | ".join(cell(m[k]) for k in FIELDS) + f" | [{p.name}]({p.name}) |")
    return "\n".join(rows) + "\n"


def write_readme(directory: Path | None = None) -> None:
    d = Path(directory) if directory else BUGS_DIR
    path, text = d / "README.md", readme_text(d)
    if not path.exists() or path.read_text(encoding="utf-8-sig") != text:
        path.write_text(text, encoding="utf-8")


def _git(*args: str) -> str:
    try:
        return subprocess.run(["git", *args], capture_output=True, text=True, encoding="utf-8", errors="replace",
                              timeout=10, cwd=str(BUGS_DIR.parent)).stdout.strip()
    except Exception:
        return ""


def git_user() -> str:
    return _git("config", "user.name")


def commits(bug_id: str, limit: int = 60) -> list[str]:
    """'hash date subject' lines: commits whose message names the bug first, then the recent ones."""
    fmt = ["--date=short", "--format=%h %ad %s"]
    named = _git("log", f"--grep={bug_id}", "--fixed-strings", *fmt).splitlines() if bug_id else []
    recent = _git("log", f"-{limit}", *fmt).splitlines()
    return named + [c for c in recent if c not in named]


if __name__ == "__main__":
    write_readme()
    print(f"bugs/README.md: {len(list_bugs())} bugs")
