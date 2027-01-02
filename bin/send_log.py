"""Put the latest logs where Claude can read them without adding them to main: python bin/send_log.py [file ...]

Each log is gzipped into a commit with no parent, which replaces the `logs` branch on GitHub, so old logs do not pile up.
The working tree, the index and main are not touched."""
import gzip
import subprocess
import sys
import time
from pathlib import Path

LOGS = ["sim_log.csv", "sim_test_log.csv", "sim_view_log.csv", "runtestscripts.log", "test.log", "plotjuggler.log"]
LIMIT = 50_000_000      # compressed bytes; GitHub refuses files over 100 MB


def git(*args: str, data: bytes | None = None) -> str:
    return subprocess.run(["git", *args], input=data, stdout=subprocess.PIPE, check=True).stdout.decode().strip()


def github_remote() -> str:
    for name in git("remote").split():
        if "github.com" in git("remote", "get-url", name).lower():
            return name
    sys.exit("send-log: this clone has no GitHub remote: git remote add github https://github.com/rjwilson01/AGV_Rover.git")


def main(names: list[str]) -> None:
    remote = github_remote()
    entries = {}
    for path in (Path(n) for n in names or LOGS):
        if not path.is_file():
            continue
        packed = gzip.compress(path.read_bytes())
        if len(packed) > LIMIT:
            print(f"send-log: skipped {path}: {len(packed) / 1e6:.0f} MB compressed is too big")
            continue
        entries[f"{path.name}.gz"] = git("hash-object", "-w", "--stdin", data=packed)
        print(f"send-log: {path} ({path.stat().st_size / 1e6:.2f} MB, written {time.ctime(path.stat().st_mtime)})")
    if not entries:
        sys.exit("send-log: no log files found")
    tree = git("mktree", data="".join(f"100644 blob {sha}\t{name}\n" for name, sha in sorted(entries.items())).encode())
    commit = git("commit-tree", tree, "-m", f"logs {time.strftime('%Y-%m-%d %H:%M')} from main {git('rev-parse', '--short', 'HEAD')}")
    git("push", "--force", remote, f"{commit}:refs/heads/logs")
    print(f"send-log: pushed to the logs branch on {remote}")


if __name__ == "__main__":
    main(sys.argv[1:])
