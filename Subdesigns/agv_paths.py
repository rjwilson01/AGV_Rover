"""Where things live.  Text and code are in the git clone; binaries (.FCStd) go to the OneDrive mirror
of the same folder, so they are viewable and backed up but not in git.

  clone:   <LOCAL_HEAD>\\GitProjects\\AGV_Rover\\Subdesigns
  mirror:  <BIN_HEAD>\\GitProjects\\AGV_Rover\\Subdesigns

Nothing is hard-coded to the clone's location and no junction or link is used (junctions upset both git and
OneDrive): the folder of this file is found at run time and its path below LOCAL_HEAD is reused below BIN_HEAD.
Moving the clone up one level just works as long as it stays under LOCAL_HEAD; the mirror folders are created
as needed.  Any shortcuts you keep between the two folders are for people only, nothing here reads them.
LOCAL_HEAD defaults to <home>\\LocalDocuments, BIN_HEAD to <OneDrive>\\Documents (the OneDrive environment variable).
Overrides: environment variables AGV_LOCAL_HEAD and AGV_BIN_HEAD.

  python agv_paths.py          prints the path of train3.FCStd
  python agv_paths.py --dir    prints the mirror folder of this folder with forward slashes (used by the Makefile)
"""
import os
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


if __name__ == "__main__":
    if "--dir" in sys.argv:
        print(mirror_dir().replace("\\", "/"))
    else:
        print(binary_path("train3.FCStd"))
