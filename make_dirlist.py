"""Turn dirlist.txt (a Windows dir listing of the clone, one full path per line) into dirlist.csv.

Columns: path, in_git, created_by_python, makefile, internal_to_tool
  in_git             yes / no ("yes" for a folder that holds tracked files); from `git ls-files`
  created_by_python  the script that writes the file (blank if none)
  makefile           /C created or /U updated, then the make targets that do it, semicolon separated
                     (/U if the file is tracked in git, /C if it is not)
  internal_to_tool   the tool that owns the file or folder (git, python, uv)
The rules below are maintained by hand: add a line when a script or target starts writing a new file.
Run from the repo root:  python make_dirlist.py
"""
import csv, fnmatch, subprocess
from pathlib import Path

SRC, OUT = "dirlist.txt", "dirlist.csv"
PY = {  # glob -> script that writes it
    "README.md": "make_readme.py", "docs/architecture.drawio": "make_diagram.py", "docs/hitch_forces.drawio": "make_diagram.py",
    "docs/design.html": "make_design_html.py", "Subdesigns/BOM.csv": "bom.py", "Subdesigns/BOM.md": "bom.py",
    "BOM.csv": "bom.py (stale copy: bom.py used to write to the current folder)", "BOM.md": "bom.py (stale copy: as BOM.csv)",
    "Subdesigns/PARTS.md": "train_spec.py --parts", "Subdesigns/mjmodel.xml": "gen_mjcf.py", "mjmodel.xml": "viewmodel.py (dump_xml)",
    "sim_log.csv": "telemetry.py", "sim_log_*.csv": "telemetry.py", "sim_test_log.csv": "selfcheck.py", "plotjuggler.log": "pj_launcher.py", "pj_auto_layout.pj4.xml": "pj_launcher.py (build_plotjuggler_layout)",
    "configs/test/*.toml": "configsession.py (when saved from the --view window)",
    "*/__pycache__/*": "python", "__pycache__/*": "python",
}
MAKE = {  # glob -> targets that write it
    "README.md": "readme,docs,all", "docs/architecture.drawio": "diagrams,docs,all", "docs/hitch_forces.drawio": "diagrams,docs,all",
    "docs/design.html": "design,docs,all", "Subdesigns/mjmodel.xml": "animate", "Subdesigns/PARTS.md": "parts",
    "Subdesigns/BOM.csv": "bom", "Subdesigns/BOM.md": "bom", "*__pycache__/*": "compile,all",
}
TOOL = [("*/.git/*", "git"), (".git/*", "git"), (".git", "git"), (".venv*", "uv"), (".python-version", "uv"), ("uv.lock", "uv"),
        ("*__pycache__*", "python"), ("MUJOCO_LOG.TXT", "mujoco"), ("MJDATA.TXT", "mujoco"), ("MJMODEL.TXT", "mujoco"), ("mjmodel.mjb", "mujoco")]


def first(rules, p):
    return next((v for g, v in rules if fnmatch.fnmatch(p, g) or fnmatch.fnmatch(p.lower(), g.lower())), "")


def main():
    tracked = {t.lower() for t in subprocess.run(["git", "ls-files"], capture_output=True, text=True, check=True).stdout.splitlines()}
    lines = [l.strip().replace("\\", "/") for l in Path(SRC).read_text(encoding="utf-8-sig", errors="replace").splitlines() if l.strip()]
    root = "/".join(lines[0].split("/")[:-1]) + "/"      # the first entry is .gitignore, so this is the repo folder
    for l in lines:
        while not l.startswith(root):
            root = root.rsplit("/", 2)[0] + "/"
    rows = []
    for l in lines:
        p = l[len(root):]
        pl = p.lower()
        in_git = pl in tracked or any(t.startswith(pl + "/") for t in tracked)
        mk = first(list(MAKE.items()), p)
        mk_txt = f"{'/U' if in_git else '/C'} {mk.replace(',', ';')}" if mk else ""
        tool = first(TOOL, p)
        rows.append([p, "yes" if in_git else "no", first(list(PY.items()), p), mk_txt, tool])
    with open(OUT, "w", encoding="utf-8", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["path", "in_git", "created_by_python", "makefile", "internal_to_tool"])
        w.writerows(rows)
    print(f"{len(rows)} rows -> {OUT}")


if __name__ == "__main__":
    main()
