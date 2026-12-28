"""Bug reports as files: issues/<date>_<time>.md holding your note plus the state of the simulator at the moment you pressed the button
(settings changed, algorithm switches, control levels, sensors, the live readout, the git commit). It is a plain file in the repository,
so it reaches GitHub (where Claude can read it) and any mirror of the repository (GitBucket, Gitea) without a tracker in between."""
from __future__ import annotations

import subprocess
import time
from pathlib import Path

import issuestore
from issuestore import ISSUES_DIR


def _section(title: str, fn) -> str:
    try:
        body = fn()
    except Exception as exc:                       # a report must still be written when one part cannot be read
        body = f"(could not read: {exc})"
    return f"## {title}\n\n{body}\n"


def _git_line() -> str:
    try:
        out = subprocess.run(["git", "rev-parse", "--short", "HEAD"], capture_output=True, text=True, timeout=5,
                             cwd=str(ISSUES_DIR.parent))
        dirty = subprocess.run(["git", "status", "--porcelain", "--untracked-files=no"], capture_output=True, text=True, timeout=5,
                               cwd=str(ISSUES_DIR.parent)).stdout.strip()
        return out.stdout.strip() + (" (with local changes)" if dirty else "")
    except Exception:
        return "unknown"


def collect(note: str, ctl, sandbox=None, session=None, readout: str = "") -> str:
    """The report text. Everything is read at call time; nothing here changes the simulation."""
    note = note.strip() or "(no note)"
    first = note.splitlines()[0][:80]
    parts = [f"# Bug: {first}\n", f"Reported {time.strftime('%Y-%m-%d %H:%M:%S')}  |  git {_git_line()}\n", f"## What happened\n\n{note}\n"]

    def run():
        cfg = getattr(sandbox, "cfg", None) or ctl.direct.cfg
        lines = [f"- chassis / controller: {getattr(cfg, 'chassis_type', '?')} / {type(getattr(sandbox, 'controller', None)).__name__}",
                 f"- trailers: {cfg.num_trailers}", f"- lead: {ctl.lead_label()}", f"- steering mode: {ctl.steer_mode}",
                 f"- sim time: {float(sandbox.data.time):.2f} s" if sandbox is not None else "- no simulation attached"]
        return "\n".join(lines)
    parts.append(_section("Run", run))

    def cmd():
        txt = session.command_line() if session is not None else "(no config session)"
        diff = session.diff_vs_base() if session is not None else {}
        return f"Command-line equivalent: `{txt}`\n\n" + ("\n".join(f"- {'.'.join(k)} = {v}" for k, v in sorted(diff.items())) or "(no changes from the defaults)")
    parts.append(_section("Settings changed from the defaults", cmd))
    parts.append(_section("Algorithm switches", lambda: "\n".join(f"- {k}: {'on' if v else 'off'}" for k, v in ctl.flags.items())))

    def sens():
        sn = ctl.sensors
        return "\n".join(f"- {k}: exist={'yes' if sw.exist else 'NO'}  noise={'on' if sw.noise else 'off'}" for k, sw in sn.sw.items())
    parts.append(_section("Sensors", sens))

    def levels():
        out = []
        for p in ctl.direct.panels:
            out.append(f"- chassis {p.index}: wheel level {p.wheel_level} ({'torque' if p.wheel_mode.startswith('torque') else 'speed'}), "
                       f"hitch level {p.hitch_level if p.has_hitch else '-'}")
            if p.algo:
                out.append("    algorithm output: " + ", ".join(f"{k}={v:+.3g}" for k, v in p.algo.items() if isinstance(v, (int, float))))
        return "\n".join(out)
    parts.append(_section("Control levels (0 = algorithm; 3/2/1 = lowest level you set yourself)", levels))
    if readout.strip():
        parts.append(f"## Live readout\n\n```\n{readout.rstrip()}\n```\n")
    parts.append("## To reproduce\n\n(add the steps you took, and what you expected)\n")
    return "\n".join(parts)


def write(note: str, ctl, sandbox=None, session=None, readout: str = "", directory: Path | None = None,
          priority: str = "medium", owner: str = "", kind: str = "bug") -> Path:
    return save_with_files(collect(note, ctl, sandbox, session, readout), [], directory, priority, owner, kind)


def save_with_files(text: str, files, directory: Path | None = None, priority: str = "medium", owner: str = "",
                    kind: str = "bug") -> Path:
    """Write the report and its attachments side by side: files is [(suggested name, bytes)]. Each is saved as <stamp>_<n><ext> and listed
    under 'Screenshots and files' with an image link, so GitHub (and anything mirroring it) shows them.  The frontmatter is added here
    and issues/README.md is rebuilt."""
    d = Path(directory) if directory else ISSUES_DIR
    d.mkdir(parents=True, exist_ok=True)
    stamp = base = time.strftime("%Y%m%d_%H%M%S")
    k = 1
    while (d / f"{stamp}.md").exists():            # two reports within a second must not overwrite each other
        k += 1
        stamp = f"{base}_{k}"
    lines = []
    for n, (name, data) in enumerate(files, 1):
        ext = Path(name).suffix.lower() or ".png"
        fname = f"{stamp}_{n}{ext}"
        (d / fname).write_bytes(data)
        lines.append(f"![{name}]({fname})" if ext in (".png", ".jpg", ".jpeg", ".gif") else f"[{name}]({fname})")
    if lines:
        text = text.rstrip() + "\n\n## Screenshots and files\n\n" + "\n\n".join(lines) + "\n"
    text = text.replace("# Bug: ", f"# {kind.title()}: ", 1)
    meta = issuestore.parse(text)[0]
    meta.update(id=stamp, type=kind, status="open", priority=priority, owner=owner)
    path = d / f"{stamp}.md"
    issuestore.save(path, meta, text)
    return path
