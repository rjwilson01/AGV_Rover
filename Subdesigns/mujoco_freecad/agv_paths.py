"""Where things live.  Text and code are in the git clone; binaries (.FCStd) go to the OneDrive mirror
of the same folder, so they are viewable and backed up but not in git.

  clone:   <LOCAL_HEAD>\\GitProjects\\FC Macros\\AGV_Rover\\Subdesigns\\mujoco_freecad
  mirror:  <BIN_HEAD>\\GitProjects\\FC Macros\\AGV_Rover\\Subdesigns\\mujoco_freecad

Nothing is hard-coded to the clone's location: the folder of this file is found at run time and its path
below LOCAL_HEAD is reused below BIN_HEAD.  Moving the clone up one level just works as long as it stays
under LOCAL_HEAD and the same relative folders exist (they are created) under BIN_HEAD.
Overrides: environment variables AGV_LOCAL_HEAD and AGV_BIN_HEAD.
"""
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))


def local_head():
    return os.environ.get("AGV_LOCAL_HEAD") or os.path.join(os.path.expanduser("~"), "LocalDocuments")


def bin_head():
    od = os.environ.get("AGV_BIN_HEAD")
    if od:
        return od
    root = os.environ.get("OneDrive") or os.path.join(os.path.expanduser("~"), "OneDrive")
    return os.path.join(root, "Documents")


def repo_root(start=HERE):
    d = start
    while True:
        if os.path.exists(os.path.join(d, ".git")):
            return d
        up = os.path.dirname(d)
        if up == d:
            return start
        d = up


def mirror_dir(folder=HERE):
    """Folder under BIN_HEAD that mirrors `folder` (default: the folder of the scripts)."""
    lh = os.path.normcase(os.path.abspath(local_head()))
    f = os.path.abspath(folder)
    if os.path.normcase(f).startswith(lh + os.sep):
        rel = os.path.relpath(f, local_head())
    else:   # clone somewhere else: keep GitProjects\<repo folder>\<path inside repo>
        rr = repo_root(f)
        rel = os.path.join("GitProjects", os.path.basename(rr), os.path.relpath(f, rr))
    return os.path.join(bin_head(), rel)


def binary_path(filename, folder=HERE):
    d = mirror_dir(folder)
    os.makedirs(d, exist_ok=True)
    return os.path.join(d, filename)


LINK = os.path.join(HERE, "_binary")      # junction/symlink to mirror_dir(): lets make use relative paths with no spaces


def ensure_link():
    """Create <this folder>/_binary pointing at the OneDrive mirror folder (a directory junction on Windows,
    which needs no admin rights; a symlink elsewhere).  Safe to run repeatedly."""
    target = mirror_dir()
    os.makedirs(target, exist_ok=True)
    if os.path.lexists(LINK):
        if os.path.samefile(LINK, target):
            return LINK
        raise SystemExit("%s exists but points elsewhere; remove it and rerun" % LINK)
    if os.name == "nt":
        r = subprocess.run(["cmd", "/c", "mklink", "/J", LINK, target], capture_output=True, text=True)
        if r.returncode:
            raise SystemExit("mklink /J failed: %s%s" % (r.stdout, r.stderr))
    else:
        os.symlink(target, LINK, target_is_directory=True)
    return LINK


if __name__ == "__main__":
    if "--link" in sys.argv:
        print("link:", ensure_link(), "->", mirror_dir())
    else:
        print(binary_path("train3.FCStd"))
