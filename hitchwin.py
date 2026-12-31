"""The graphical Hitch window of the manual sandbox (A5). Drawing and dragging are in hitchview.py, the maths in hitch_levels.py.

It reads and writes the same Panel (directstate.py) as the Actuators window, so the two stay in step: a drag here moves the sliders
there, and touching a brace control there takes over from this window."""
from __future__ import annotations

import hitch_levels as hl
import hitchview as HV
from uiscale import ScaledCanvas


class HitchWindow:
    def __init__(self, parent, ctl, sandbox, tk):
        self.tk, self.ctl, self.sb = tk, ctl, sandbox
        self.visible = True
        self.hitch = 1
        self._what, self._start, self._at = None, {}, (0.0, 0.0)
        self.win = tk.Toplevel(parent)
        self.win.title("AGV hitch: levels L1 to L3, drag the handles")
        self.win.protocol("WM_DELETE_WINDOW", lambda: self.set_visible(False))
        self.bar = tk.Frame(self.win)
        self.bar.pack(fill="x")
        fit = min(1.6, 0.9 * self.win.winfo_screenwidth() / HV.W, 0.82 * self.win.winfo_screenheight() / HV.H)
        fit = min(fit, max(1.0, self.win.winfo_fpixels("1i") / 96.0))       # as large as the screen's text scaling, if it fits
        self.cv = tk.Canvas(self.win, width=int(HV.W * fit), height=int(HV.H * fit), bg="white", highlightthickness=0)
        self.cv.pack(fill="both", expand=True)                              # resizing the window resizes the drawing
        self.cv.bind("<Configure>", lambda e: self.refresh())
        self.cv.bind("<ButtonPress-1>", self._press)
        self.cv.bind("<B1-Motion>", self._move)
        self.cv.bind("<ButtonRelease-1>", self._release)
        for button in ("<ButtonPress-3>", "<ButtonPress-2>") if self.win.tk.call("tk", "windowingsystem") == "aqua" else ("<ButtonPress-3>",):
            self.cv.bind(button, self._type_in)
        self.entry = None                                                   # the pop-up number box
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

    def scaled(self) -> ScaledCanvas:
        """The drawing fitted to the canvas as it is now, centred."""
        w, h = self.cv.winfo_width(), self.cv.winfo_height()
        if w < 50 or h < 50:                                                # not laid out yet
            w, h = int(self.cv.cget("width")), int(self.cv.cget("height"))
        f = max(0.3, min(w / HV.W, h / HV.H))
        return ScaledCanvas(self.cv, f, 0.5 * (w - HV.W * f), 0.5 * (h - HV.H * f))

    def refresh(self) -> None:
        p = self._panel()
        sc = self.scaled()
        if p is None:
            sc.delete("all")
            sc.create_text(HV.W / 2, HV.H / 2, text="This window is for the two-brace hitch of chassis A5.", fill="#666")
            return
        st = getattr(getattr(self.sb, "brace_dyn", None), "state", {})
        screws = {e: st.get(n) for e, n in ((1, f"act_pitch_rear_{p.index}"), (2, f"act_pitch_front_{p.index + 1}"))}
        p.solve_l3(self.ctl.direct.cfg)          # so a paused sim still shows what a drag asks for
        HV.draw(sc, self._geom(), p, screws, tip=None if self._what is None else (self._what, *self._at))

    def _press(self, e) -> None:
        self._close_entry()
        p = self._panel()
        if p is None:
            return
        g = self._geom()
        x, y = self.scaled().design(e.x, e.y)
        what = HV.hit(g, p, x, y)
        if what is None:
            return
        if what[0] == "level":
            HV.take(g, p, what[1])
        elif what[0] == "mode":
            p.l3_mode = hl.MODES[1 - hl.MODES.index(p.l3_mode)]
        else:
            q = HV.command(g, p)[what[1] - 1]
            self._what, self._start, self._at = what, {"y": y, "mm": hl.stroke_mm(g, q)}, (x, y)
            HV.take(g, p, what[0])
        self.refresh()

    def _move(self, e) -> None:
        p = self._panel()
        if p is not None and self._what is not None:
            self._at = self.scaled().design(e.x, e.y)
            HV.drag(self._geom(), p, self._what, self._start, *self._at)
            self.refresh()

    def _type_in(self, e) -> None:
        """Right-click on a handle: a box to type its value. Enter sets it, Escape or clicking away closes it."""
        p = self._panel()
        if p is None:
            return
        g = self._geom()
        what = HV.hit(g, p, *self.scaled().design(e.x, e.y))
        if what is None or what[0] in ("level", "mode"):
            return
        self._close_entry()
        now, unit, lo, hi = HV.value(g, p, what)
        name = {"L3": "pitch", "L2": "drawbar pitch", "L1": "brace stroke"}[what[0]]
        box = self.tk.Frame(self.cv, bd=1, relief="solid", bg="#ffffe1")
        self.tk.Label(box, text=f"{what[0]} {name} {what[1]}  ({lo:+.0f} to {hi:+.0f} {unit})", bg="#ffffe1").pack(padx=4)
        ent = self.tk.Entry(box, width=10, justify="center")
        ent.insert(0, f"{now:+.1f}")
        ent.select_range(0, "end")
        ent.pack(pady=(0, 4))

        def apply(_e=None):
            try:
                new = float(ent.get())
            except ValueError:
                ent.config(bg="#f4cccc")                                    # not a number: stays open
                return
            HV.set_value(g, p, what, new)
            self._close_entry()
            self.refresh()
        ent.bind("<Return>", apply)
        ent.bind("<KP_Enter>", apply)
        ent.bind("<Escape>", lambda _e: self._close_entry())
        box.place(x=max(0, min(e.x, self.cv.winfo_width() - 230)), y=max(0, min(e.y + 14, self.cv.winfo_height() - 60)))
        ent.focus_force()
        self.entry = (box, ent)

    def _close_entry(self) -> None:
        if self.entry is not None:
            self.entry[0].destroy()
            self.entry = None

    def _release(self, _e) -> None:
        self._what = None
        self.refresh()
