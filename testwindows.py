"""The Forces (F2) and Levels (F6) windows for scripted runs (--tests and the normal run), fed from the run's own model, data and controller.

The sandbox builds these windows around its Sandbox object. A scripted run has no Sandbox, so _RunSandbox stands in for the few things the windows
read (cfg, model, data, controller, the cable baseline) and borrows Sandbox's own methods, so the numbers are the same as in the sandbox.
The Levels chart shows the measured chassis and ball always; the desired poses and wheel/bar commands only when the controller runs the levels
(control_levels), as in the sandbox. Everything here is optional: main.py builds it inside try/except and carries on without it.
"""
from __future__ import annotations

import time
from types import SimpleNamespace


class _RunSandbox:
    def __init__(self, cfg, model, data, get_controller):
        from sandbox import Sandbox
        self.cfg, self.model, self.data = cfg, model, data
        self._get_controller = get_controller
        n = max(cfg.num_trailers - 1, 0)
        self.baseline, self._cable_sum = [None] * n, [0.0] * n
        self.states = None
        self.swapped = False
        self.ctl = SimpleNamespace(bars=bool(cfg.bar_yaw_control), level_manual=False, level_poses=None)
        # Sandbox's own methods, called on this object: they only touch the attributes above
        self.force_snapshot = Sandbox.force_snapshot.__get__(self)
        self.tare = Sandbox.tare.__get__(self)
        self.levels_measured_balls = Sandbox.levels_measured_balls.__get__(self)

    @property
    def controller(self):
        return self._get_controller()

    def reset_controller(self) -> None:          # "Reset to controller" in the Levels window: nothing to reset in a scripted run
        pass


class TestWindows:
    """Call update() about every frame from the run loop; request_show(name) is safe to call from the viewer's key thread."""

    def __init__(self, cfg, model, data, get_controller, tk_module=None, show=("forces", "levels")):
        if tk_module is None:
            import tkinter as tk_module              # ImportError when there is no Tk: the caller runs without the windows
        from tkpanel import ForceWindow, LevelsWindow
        tk = tk_module
        self.root = tk.Tk()
        self.root.withdraw()
        self.sb = _RunSandbox(cfg, model, data, get_controller)
        self.forces = ForceWindow(self.root, self.sb, tk)
        self.levels = LevelsWindow(self.root, self.sb, self.sb.ctl, tk)
        self.forces.win.title("AGV hitch forces (live)  F2")
        self.levels.win.title("AGV levels (live)  F6")
        for name, w in (("forces", self.forces), ("levels", self.levels)):
            if name not in show:
                w.set_visible(False)
        self.alive = True
        self._pending: set[str] = set()
        self._last = 0.0

    def request_show(self, name: str) -> None:
        self._pending.add(name)

    def update(self, min_interval_s: float = 0.04) -> bool:
        if not self.alive:
            return False
        now = time.time()
        if now - self._last < min_interval_s:
            return True
        self._last = now
        try:
            for name in list(self._pending):         # a key press: show the window again if hidden, hide it if shown
                self._pending.discard(name)
                w = {"forces": self.forces, "levels": self.levels}.get(name)
                if w is not None:
                    w.set_visible(not w.visible)
            if self.forces.visible:
                self.forces.refresh()
            if self.levels.visible:
                self.levels.refresh()
            self.root.update()
        except Exception:
            self.alive = False
        return self.alive

    def close(self) -> None:
        try:
            self.root.destroy()
        except Exception:
            pass
        self.alive = False
