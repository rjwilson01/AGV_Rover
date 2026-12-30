"""Raise ONE bug issue for a failed selfcheck, however many checks failed; commit and push it.
No new bug while an open one already lists the same failures (make reruns the check until it passes).
Ids are the time of the run; a second bug in the same second gets .01, .02, ...  The failures inside are numbered the same way."""
from __future__ import annotations

import subprocess
from datetime import datetime
from pathlib import Path

import issuestore


def _key(chassis: str, fails: list[str]) -> str:
    """Chassis and check names only: the measured numbers differ from run to run."""
    return f"selfcheck-key: {chassis} | " + " ; ".join(sorted(f.split(" | ")[1] for f in fails))


def _git(root: Path, *args: str) -> bool:
    try:
        return subprocess.run(["git", *args], cwd=str(root), timeout=60).returncode == 0
    except (OSError, subprocess.SubprocessError):
        return False


def report(chassis: str, fails: list[str], directory: Path | None = None, commit: bool = True, now: datetime | None = None) -> Path | None:
    """The new issue file, or None when an open one already covers these failures."""
    d = Path(directory) if directory else issuestore.ISSUES_DIR
    key = _key(chassis, fails)
    for path, meta in issuestore.list_issues(d):
        if meta["status"] != "closed" and key in issuestore.read(path)[1].split("\n"):
            print(f"[selfcheck] already raised as issue {meta['id']}")
            return None
    stamp = (now or datetime.now()).strftime("%Y%m%d_%H%M%S")
    ident, n = stamp, 0
    while (d / f"{ident}.md").exists():
        n += 1
        ident = f"{stamp}.{n:02d}"
    title = f"{chassis} selfcheck: {len(fails)} check{'s' if len(fails) != 1 else ''} failed"
    body = "\n".join([f"# {title}", "", "## Actual Behavior", "",
                      *[f"- {ident}.{i:02d}: {f.replace('FAIL | ', '', 1)}" for i, f in enumerate(fails, 1)],
                      "", "## Notes / Fix Log", "", "- Raised automatically by the selfcheck.", "", key])
    path = d / f"{ident}.md"
    issuestore.save(path, {"id": ident, "type": "bug", "title": title, "status": "open", "priority": "high", "owner": "", "commit": ""}, body)
    print(f"[selfcheck] raised issue {ident}")
    if commit:
        files = [str(path), str(d / "README.md")]
        if not (_git(d.parent, "add", *files) and _git(d.parent, "commit", "-q", "-m", f"selfcheck raised issue {ident}", "--", *files)
                and _git(d.parent, "push", "-q")):
            print(f"[selfcheck] WARNING: issue {ident} is written but was not committed and pushed")
    return path
