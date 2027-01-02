"""The graphical Pose window of the manual sandbox. Drawing, dragging and the maths are in poseview.py."""
from __future__ import annotations

import poseview as PV
from numbox import NumBox
from uiscale import ScaledCanvas


class PoseWindow:
    def __init__(self, parent, ctl, sandbox, tk):
        self.tk, self.ctl, self.sb = tk, ctl, sandbox
        self.visible = True
        self._what, self._at = None, (0.0, 0.0)
        self._centre = None                                  # the path view's middle: fixed while L4 is shown, so clicks do not move it
        self.zoom = PV.SW                                    # the path view's px per metre (mouse wheel)
        self.win = tk.Toplevel(parent)
        self.win.title("AGV pose: levels L1 to L4")
        self.win.protocol("WM_DELETE_WINDOW", lambda: self.set_visible(False))
        fit = min(1.6, 0.9 * self.win.winfo_screenwidth() / PV.W, 0.82 * self.win.winfo_screenheight() / PV.H)
        fit = min(fit, max(1.0, self.win.winfo_fpixels("1i") / 96.0))
        self.cv = tk.Canvas(self.win, width=int(PV.W * fit), height=int(PV.H * fit), bg="white", highlightthickness=0)
        self.cv.pack(fill="both", expand=True)
        self.cv.bind("<Configure>", lambda e: self.refresh())
        self.cv.bind("<ButtonPress-1>", self._press)
        self.cv.bind("<B1-Motion>", self._move)
        self.cv.bind("<ButtonRelease-1>", self._release)
        self.cv.bind("<MouseWheel>", lambda e: self._zoom(e.delta > 0))
        self.cv.bind("<Button-4>", lambda e: self._zoom(True))
        self.cv.bind("<Button-5>", lambda e: self._zoom(False))
        self.num = NumBox(self.cv, tk)
        self.num.bind_right_click(self.win, self._type_in)

    def set_visible(self, on: bool) -> None:
        self.visible = bool(on)
        (self.win.deiconify if on else self.win.withdraw)()

    def rebind(self, ctl, sandbox) -> None:
        self.ctl, self.sb, self._what, self._centre = ctl, sandbox, None, None

    def scaled(self) -> ScaledCanvas:
        w, h = self.cv.winfo_width(), self.cv.winfo_height()
        if w < 50 or h < 50:
            w, h = int(self.cv.cget("width")), int(self.cv.cget("height"))
        f = max(0.3, min(w / PV.W, h / PV.H))
        return ScaledCanvas(self.cv, f, 0.5 * (w - PV.W * f), 0.5 * (h - PV.H * f))

    def view(self) -> PV.View:
        if PV.level_name(self.ctl.direct) != "L4":
            self._centre = None
        elif self._centre is None:
            lead = PV.poses(self.sb)[0]
            self._centre = (lead[0], lead[1])
        return PV.View(self.sb, self._centre or (0.0, 0.0), self.zoom)

    def refresh(self) -> None:
        PV.draw(self.scaled(), self.sb, self.view(), tip=None if self._what is None else (self._what, *self._at))

    def _zoom(self, closer: bool) -> None:
        self.zoom = max(PV.SW_MIN, min(PV.SW_MAX, self.zoom * (1.2 if closer else 1.0 / 1.2)))
        self.refresh()

    def _press(self, e) -> None:
        self.num.close()
        view = self.view()
        x, y = self.scaled().design(e.x, e.y)
        what = PV.hit(self.sb, view, x, y)
        if what is None:
            return
        if what[0] == "level":
            PV.take(self.sb, what[1])
        elif what[0] == "clear":
            PV.clear_path(self.sb)
        elif what[0] == "plane":
            PV.add_point(self.sb, view, x, y)
        else:
            self._what, self._at = what, (x, y)
        self.refresh()

    def _move(self, e) -> None:
        if self._what is not None:
            self._at = self.scaled().design(e.x, e.y)
            PV.drag(self.sb, self.view(), self._what, *self._at)
            self.refresh()

    def _release(self, _e) -> None:
        if self._what is not None and self._what[0] == "stick":
            self.ctl.release_joystick()
        self._what = None
        self.refresh()

    def _type_in(self, e) -> None:
        what = PV.hit(self.sb, self.view(), *self.scaled().design(e.x, e.y))
        if what is None or what[0] in ("level", "clear", "plane", "stick"):
            return
        now, unit, lo, hi = PV.value(self.sb, what)
        kind, i, side = what
        title = {"speed": "forward speed", "kappa": "L3 turn radius, all chassis", "turn": f"L3 turn radius, chassis {i}", "L1": f"L1 chassis {i} {'left' if side == 'l' else 'right'} wheel",
                 "L2": f"L2 chassis {i} yaw"}[kind]
        span = "+ port, - starboard" if kind in ("kappa", "turn") else f"{lo:+.1f} to {hi:+.1f}"

        def apply(new):
            PV.set_value(self.sb, what, new)
            self.refresh()
        self.num.open(e.x, e.y, f"{title}  ({unit}; {span})", now, apply)
