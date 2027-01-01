"""Closing the programs the simulator opened (PlotJuggler, FreeCAD)."""
from __future__ import annotations

import os
import subprocess


def end_process(proc, name: str, wait_s: float = 0.0) -> None:
    """Make sure `proc` (a Popen, or None) has gone: give it `wait_s` to leave by itself, then end it.
    On Windows the whole process tree is ended, so a program that started helpers takes them with it."""
    if proc is None:
        return
    if proc.poll() is not None:
        if not wait_s:      # nobody asked it to leave, yet it is gone: the window may belong to a process it started
            print(f"[{name}] the process started here had already exited; if its window is still open, close it by hand")
        return
    if wait_s:
        try:
            proc.wait(wait_s)
            return
        except subprocess.TimeoutExpired:
            print(f"[{name}] did not close by itself in {wait_s:g} s: ending it")
    try:
        if os.name == "nt":
            subprocess.run(["taskkill", "/T", "/F", "/PID", str(proc.pid)], capture_output=True, timeout=10)
        else:
            proc.terminate()
        proc.wait(5)
    except Exception:
        try:
            proc.kill()
        except OSError as exc:
            print(f"[{name}] could not be closed: {exc}")
