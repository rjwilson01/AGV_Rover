"""The graphical Hitch window of the manual sandbox (A5). Drawing and dragging are in hitchview.py, the maths in hitch_levels.py.

It reads and writes the same Panel (directstate.py) as the Actuators window, so the two stay in step: a drag here moves the sliders
there, and touching a brace control there takes over from this window."""
from __future__ import annotations

import hitch_levels as hl
import hitchview as HV


class HitchWindow:
    def __init__(self, parent, ctl, sandbox, tk):
        self.tk, self.ctl, self.sb = tk, ctl, sandbox
        self.visible = True
        self.hitch = 1
        self._what, self._start = None, {}
        self.win = tk.Toplevel(parent)
        self.win.title("AGV hitch: levels L1 to L3, drag the handles")
        self.win.protocol("WM_DELETE_WINDOW", lambda: self.set_visible(False))
        self.bar = tk.Frame(self.win)
        self.bar.pack(fill="x")
        self.cv = tk.Canvas(self.win, width=HV.W, height=HV.H, bg="white", highlightthickness=0)
        self.cv.pack()
        self.cv.bind("<ButtonPress-1>", self._press)
        self.cv.bind("<B1-Motion>", self._move)
        self.cv.bind("<ButtonRelease-1>", lambda e: setattr(self, "_what", None))
        self._build_bar()

    def set_visible(self, on: bool) -> None:
        self.visible = bool(on)
        (self.win.deiconify if on else self.win.withdraw)()

    def rebind(self, ctl, sandbox) -> None:
        self.ctl, self.sb, self._what = ctl, sandbox, None
        self._build_bar()

    def _hitches(self) -> list:
        return [p for p in self.ctl.direct.panels if p.has_hitch and p.two_braces]

    def _build_bar(self) -> None:
        for w in self.bar.winfo_children():
            w.destroy()
        hitches = self._hitches()
        self.hitch = min(self.hitch, max(len(hitches), 1))
        if len(hitches) > 1:
            var = self.tk.IntVar(value=self.hitch)
            for p in hitches:
                self.tk.Radiobutton(self.bar, text=f"hitch {p.index}-{p.index + 1}", variable=var, value=p.index,
                                    command=lambda: (setattr(self, "hitch", var.get()), self.refresh())).pack(side="left")

    def _panel(self):
        return next((p for p in self._hitches() if p.index == self.hitch), None)

    def _geom(self) -> hl.Geom:
        return hl.Geom.from_cfg(self.ctl.direct.cfg)

    def refresh(self) -> None:
        p = self._panel()
        if p is None:
            self.cv.delete("all")
            self.cv.create_text(HV.W / 2, HV.H / 2, text="This window is for the two-brace hitch of chassis A5.", fill="#666")
            return
        st = getattr(getattr(self.sb, "brace_dyn", None), "state", {})
        screws = {e: st.get(n) for e, n in ((1, f"act_pitch_rear_{p.index}"), (2, f"act_pitch_front_{p.index + 1}"))}
        p.solve_l3(self.ctl.direct.cfg)          # so a paused sim still shows what a drag asks for
        HV.draw(self.cv, self._geom(), p, screws)

    def _press(self, e) -> None:
        p = self._panel()
        if p is None:
            return
        g = self._geom()
        what = HV.hit(g, p, e.x, e.y)
        if what is None:
            return
        if what[0] == "level":
            HV.take(g, p, what[1])
        elif what[0] == "mode":
            p.l3_mode = hl.MODES[1 - hl.MODES.index(p.l3_mode)]
        else:
            q = HV.command(g, p)[what[1] - 1]
            self._what, self._start = what, {"y": e.y, "mm": hl.stroke_mm(g, q)}
            HV.take(g, p, what[0])
        self.refresh()

    def _move(self, e) -> None:
        p = self._panel()
        if p is not None and self._what is not None:
            HV.drag(self._geom(), p, self._what, self._start, e.x, e.y)
            self.refresh()
