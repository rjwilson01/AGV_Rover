"""Regression test of the pop-out windows: the real Tk windows on the real MuJoCo sandbox (chassis A5), clicked from code.
Needs a display (on Linux: xvfb-run). Windows appear for a few seconds. Exit status 1 on any failure.

Checks: each level tick enables exactly its own controls; the same for a window that something else put on screen; no error in any
window callback; readouts follow the simulation; the Hitch window's handles (and tooltip) work before and after resizing; the
Actuators window scales with its width."""
from __future__ import annotations

import sys
import time

import mujoco
import tkinter as tk

import config
import hitchview as HV
import poseview as PV
import tkpanel
from sandbox import Sandbox
from viewmodel import apply_view_options
from xml_builder import generate_mujoco_xml

LEVELS = {("wheels", 1): {"left N*m", "right N*m"}, ("wheels", 2): {"left m/s", "right m/s"}, ("wheels", 3): set(),      # L3 = joystick
          ("hitch", 1): {"rear brace mm", "front brace mm"}, ("hitch", 2): {"brace rear deg", "brace front deg"},
          ("hitch", 3): {"both braces deg"}}


def walk(w):
    yield w
    for child in w.winfo_children():
        yield from walk(child)


class Rig:
    def __init__(self):
        cfg = config.load_config("A5")
        self.model = mujoco.MjModel.from_xml_string(apply_view_options(generate_mujoco_xml(cfg), "free", False))
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)
        self.sb = Sandbox(cfg, self.model, self.data)
        self.sb.base = "free"
        create = tk.Tk.__init__

        def spaced_font(root, *a, **kw):      # Windows' default font, "Segoe UI", has a space in its family name: do the same here
            create(root, *a, **kw)
            root.option_add("*Font", "{DejaVu Sans} 9")
        tk.Tk.__init__ = spaced_font
        self.win = tkpanel.ControlWindow(self.sb.ctl, sandbox=self.sb, show=(False, False, False))
        self.errors: list = []
        self.win.root.report_callback_exception = lambda kind, value, tb: self.errors.append(f"{kind.__name__}: {value}")
        self.act, self.hitch = self.win.actwin, self.win.hitchwin
        for key in ("actuators", "hitch"):
            self.win.sub_vars[key].set(True)
            self.win._toggle_sub(key)
        self.step(10)

    def step(self, n: int = 3) -> None:
        for _ in range(n):
            self.sb.step()
            for _ in range(5):
                mujoco.mj_step(self.model, self.data)
            self.win.refresh(force=True)
            self.win.root.update()

    def enabled(self, chassis: int) -> set:
        """Labels of the sliders that can be moved in one column."""
        out = set()
        for w in walk(self.act.cols[chassis]):
            if isinstance(w, tk.Scale) and str(w.cget("state")) == "normal":
                label = next(c for c in w.master.winfo_children() if isinstance(c, tk.Label))
                out.add(label.cget("text"))
        return out

    def ticks(self, chassis: int) -> dict:
        """{(part, level): checkbutton} for the 'from below' boxes of one column; wheels come first, then the hitch."""
        boxes = [w for w in walk(self.act.cols[chassis]) if isinstance(w, tk.Checkbutton) and " from " in w.cget("text")]
        keys = [("wheels", 1), ("wheels", 2), ("wheels", 3), ("hitch", 1), ("hitch", 2), ("hitch", 3)]
        return dict(zip(keys, boxes))

    def texts(self) -> str:
        return "\n".join(w.cget("text") for w in walk(self.act.win) if isinstance(w, tk.Label))


def check_ticks(rig: Rig) -> None:
    for chassis in rig.act.cols:
        for key in rig.ticks(chassis):
            rig.act._all_off()
            rig.step()
            assert rig.enabled(chassis) == set(), f"chassis {chassis}: sliders live with everything on the algorithms"
            rig.ticks(chassis)[key].invoke()
            rig.step()
            got = rig.enabled(chassis)
            assert got == LEVELS[key], f"chassis {chassis} {key}: enabled {sorted(got)}, expected {sorted(LEVELS[key])}"
    rig.act._all_off()
    rig.step()


def check_shown_from_outside(rig: Rig) -> None:
    """A layout tool shows a window the program has hidden: it must be refreshed again."""
    rig.act.set_visible(False)
    rig.step()
    real = tkpanel._shown_outside
    if sys.platform == "win32":
        import ctypes
        ctypes.windll.user32.ShowWindow(int(rig.act.win.wm_frame(), 16), 5)      # what such a tool does
    else:
        tkpanel._shown_outside = lambda top: top is rig.act.win                  # no Win32 here: pretend it was seen on screen
    try:
        rig.step()
        assert rig.act.visible, "a window shown from outside is not being refreshed"
        assert rig.win.sub_vars["actuators"].get(), "main window tick does not follow"
    finally:
        tkpanel._shown_outside = real
    check_ticks(rig)


def check_hitch_with_actuators(rig: Rig) -> None:
    """With the Actuators window open and following, L3 keeps hold (its sliders must not write back what they were given), and a
    right-click box sets a handle."""
    h, p = rig.hitch, rig.hitch._panel()
    g = h._geom()
    for end, new in ((1, 7.3), (2, -4.1)):
        HV.set_value(g, p, ("L3", end), new)
        for _ in range(8):
            rig.step(2)
            h.refresh()
            rig.win.root.update()
        assert p.l3_on and HV.level_name(p) == "L3", "L3 let go on its own"
        assert abs(getattr(p, f"l3_pitch{end}") - new) < 1e-9
    sc = h.scaled()
    x, y = HV.handles(g, p)[("L2", 1)]
    px, py = int(x * sc.f + sc.ox), int(y * sc.f + sc.oy)
    h.cv.event_generate("<ButtonPress-3>", x=px, y=py)
    rig.win.root.update()
    assert h.entry is not None, "no number box on right-click"
    ent = h.entry
    ent.delete(0, "end")
    ent.insert(0, "6.5")
    ent.focus_force()
    rig.win.root.update()
    ent.event_generate("<Return>")
    for _ in range(5):
        rig.step(2)
        rig.win.root.update()
    assert h.entry is None and HV.level_name(p) == "L2" and abs(p.brace_deg - 6.5) < 1e-9, p.brace_deg
    HV.take(g, p, "Auto")


def check_pose_window(rig: Rig) -> None:
    """Every level of the Pose window from its ladder, a drag on each kind of handle, a typed value and a clicked path point."""
    w = rig.win.posewin
    rig.win.sub_vars["pose"].set(True)
    rig.win._toggle_sub("pose")
    rig.step()

    def at(x, y):
        sc = w.scaled()
        return dict(x=int(x * sc.f + sc.ox), y=int(y * sc.f + sc.oy))

    def click(x, y, to=None):
        w.cv.event_generate("<ButtonPress-1>", **at(x, y))
        if to is not None:
            w.cv.event_generate("<B1-Motion>", state=256, **at(*to))
        w.cv.event_generate("<ButtonRelease-1>", **at(*(to or (x, y))))
        rig.step()

    def level(name):
        k = [n for n, _ in PV.LADDER].index(name)
        click(PV.LAD_X + 20, PV.LAD_Y + k * PV.LAD_H + 10)
        assert PV.level_name(rig.sb.ctl.direct) == name, (name, PV.level_name(rig.sb.ctl.direct))

    def handle(key):
        return PV.handles(rig.sb, w.view())[key]
    level("L1")
    x, y = handle(("L1", 1, "l"))
    click(x, y, to=(x + 40, y))
    panel = rig.sb.ctl.direct.panels[0]
    assert panel.wheel_l > 0.2, panel.wheel_l
    level("L2")
    x, y = handle(("L2", 1, ""))
    click(x, y, to=(x, y - 30))
    assert panel.yaw_target > 5.0, panel.yaw_target
    level("L3")
    click(PV.GAUGE_X, PV.gauge_y(0.2))
    w.cv.event_generate("<ButtonPress-1>", **at(PV.GAUGE_X, PV.gauge_y(0.2)))
    w.cv.event_generate("<B1-Motion>", state=256, **at(PV.GAUGE_X, PV.gauge_y(0.15)))
    w.cv.event_generate("<ButtonRelease-1>", **at(PV.GAUGE_X, PV.gauge_y(0.15)))
    rig.step()
    assert all(abs(k - 0.15) < 0.01 for k in rig.sb.ctl.direct.pose.kappas), rig.sb.ctl.direct.pose.kappas
    x, y = handle(("turn", 2, ""))
    click(x, y, to=(x + 30, y))                                     # chassis 2 alone, to starboard of where it was
    assert rig.sb.ctl.direct.pose.kappas[1] < 0.0 < rig.sb.ctl.direct.pose.kappas[0], rig.sb.ctl.direct.pose.kappas
    assert PV.level_name(rig.sb.ctl.direct) == "L3", "L3 let go with the Actuators window open"
    w.cv.event_generate("<ButtonPress-3>", **at(*handle(("speed", 0, ""))))
    rig.win.root.update()
    assert w.num.entry is not None, "no number box"
    w.num.entry.delete(0, "end")
    w.num.entry.insert(0, "0.3")
    w.num.entry.focus_force()
    rig.win.root.update()
    w.num.entry.event_generate("<Return>")
    rig.step()
    assert rig.sb.ctl.direct.pose.speed == 0.3
    level("L4")
    click(600, 200)
    assert rig.sb.ctl.direct.pose.follow and len(rig.sb.ctl.direct.pose.path) == 2
    click(*[0.5 * (PV.CLEAR_BOX[0] + PV.CLEAR_BOX[2]), 0.5 * (PV.CLEAR_BOX[1] + PV.CLEAR_BOX[3])])
    assert not rig.sb.ctl.direct.pose.path


def check_wheel_after_reload(rig: Rig) -> None:
    """The mouse wheel after a model reload rebuilt the Actuators window: no error from the old canvas, and the page still scrolls."""
    act = rig.act
    act.win.geometry("500x300")                                     # small, so there is something to scroll
    for _ in range(2):
        rig.step()
        canvas = act.body.master
        canvas.yview_moveto(0.0)
        canvas.event_generate("<Enter>")
        rig.win.root.update()
        act.body.event_generate("<Button-5>")                       # wheel down, over the page
        rig.win.root.update()
        assert canvas.yview()[0] > 0.0, "the wheel did not scroll the page"
        rig.hitch.cv.event_generate("<Button-5>")                   # over another window: nothing to do with this page
        act.rebind(act.ctl, rig.sb)                                 # what a reload does: the old canvas is destroyed
        rig.hitch.cv.event_generate("<Button-5>")
        rig.win.root.update()


def check_turn_to_angle(rig: Rig) -> None:
    """Turn-to-angle mode: each chassis reaches the asked yaw to the drawbar, then stops turning."""
    for index, target in ((1, 12.0), (2, -12.0)):
        rig.act._all_off()
        panel = rig.sb.ctl.direct.panels[index - 1]
        panel.set_wheel_level(3)
        panel.joy[:] = [0.0, 0.0]
        panel.yaw_mode, panel.yaw_target = True, target
        rig.step(10)
        assert "yaw deg" in rig.enabled(index), "the yaw slider is not live"
        held = 0
        for i in range(1500):                       # arrives in about 300; stops once it has stayed there
            rig.sb.step()
            for _ in range(5):
                mujoco.mj_step(rig.model, rig.data)
            held = held + 1 if panel.yaw_diff == 0.0 and abs((panel.yaw_now or 0.0) - target) < 1.5 else 0
            if held >= 100:
                break
            if i % 50 == 0:
                rig.win.update()                    # keep the window answering, so it does not look hung
        rig.step()
        assert abs(panel.yaw_now - target) < 1.5, f"chassis {index}: asked {target:+.0f} deg, at {panel.yaw_now:+.1f}"
        assert panel.yaw_diff == 0.0 or abs(panel.yaw_now - target) > 0.4, "still turning after arriving"
        panel.yaw_mode = False
        panel.set_wheel_level(0)
    rig.step()


def check_readouts(rig: Rig) -> None:
    assert "target     --" not in rig.texts(), "brace readout never filled in"
    assert "chassis     absent" not in rig.texts(), "IMU readout never filled in"
    before = rig.texts()
    next(p for p in rig.sb.ctl.params if p.key == "lead_speed").value = 0.5
    rig.step(150)
    assert rig.texts() != before, "readouts are frozen while the simulation runs"
    next(p for p in rig.sb.ctl.params if p.key == "lead_speed").value = 0.0


def drag(rig: Rig, level: str, end: int, dy: int) -> None:
    """Press on a handle, move, check the tooltip, release: real mouse events on the canvas."""
    h, panel = rig.hitch, rig.hitch._panel()
    g = h._geom()
    sc = h.scaled()
    x, y = HV.handles(g, panel)[(level, end)]
    px, py = int(x * sc.f + sc.ox), int(y * sc.f + sc.oy)
    h.cv.event_generate("<ButtonPress-1>", x=px, y=py)
    h.cv.event_generate("<B1-Motion>", x=px, y=py + int(dy * sc.f), state=256)
    rig.win.root.update()
    tips = [h.cv.itemcget(i, "text") for i in h.cv.find_all() if h.cv.type(i) == "text"]
    assert any(t.startswith(level + " ") and ("mm" if level == "L1" else "deg") in t for t in tips), f"no tooltip dragging {level}"
    h.cv.event_generate("<ButtonRelease-1>", x=px, y=py + int(dy * sc.f))
    rig.step()
    assert HV.level_name(panel) == level, f"dragging {level} left the level at {HV.level_name(panel)}"
    assert abs(HV.command(g, panel)[end - 1]) > 0.5, f"dragging {level} end {end} commanded nothing"


def check_hitch(rig: Rig) -> None:
    seen = []
    for size in ("1100x680", "700x450"):
        rig.hitch.win.geometry(size)
        rig.step(10)
        seen.append(rig.hitch.scaled().f)
        for level in ("L3", "L2", "L1"):
            for end in (1, 2):
                rig.hitch._panel().set_hitch_level(0)
                drag(rig, level, end, -25)
    assert seen[1] < seen[0] * 0.8, f"hitch drawing does not scale with its window: {seen}"
    rig.hitch._panel().set_hitch_level(0)


def check_actuator_resize(rig: Rig) -> None:
    zooms = []
    for size in ("1150x700", "760x600"):
        rig.act.win.geometry(size)
        rig.step()
        end = time.time() + 0.6                      # the rebuild waits for the dragging to stop
        while time.time() < end:
            rig.step(1)
        zooms.append(rig.act.zoom)
    assert zooms[1] < zooms[0] - 0.1, f"Actuators window does not scale: {zooms}"
    check_ticks(rig)


def check_parameters_window(rig: Rig) -> None:
    """Parameters window: a refresh or a tuning panel keeps the built rows (rebuilding 800 widgets was the long pause),
    and filtering while scrolled down shows the matches from the top."""
    from configsession import ConfigSession
    root = rig.win.root
    pw = tkpanel.ParamWindow(root, ConfigSession("A5", (), ()), tk, lambda: None, lambda: None)
    pw.set_visible(True)
    root.update()

    def widgets() -> set:
        return {str(w) for sc in pw.panes.values() for w in sc.inner.winfo_children()}

    built = widgets()
    pw.refresh(force=True)
    root.update()
    assert widgets() == built, "a refresh with nothing changed rebuilt the rows"
    pw.show_tune("t", "d", [], ["pose_corr"])
    root.update()
    assert pw.rows and len(pw.rows) < 30, f"tuning panel lists {len(pw.rows)} rows"
    pw.show_tune("t", "d", [], ["tube_geometry"])
    pw.clear_tune()
    root.update()
    assert widgets() == built and len(pw.rows) > 100, "leaving the tuning panel rebuilt the rows"

    canvas, inner = pw.panes["live"].canvas, pw.panes["live"].inner
    canvas.yview_moveto(1.0)
    root.update()
    assert canvas.yview()[0] > 0.3, "the list does not scroll"
    pw.filter.set("show")
    root.update()
    assert canvas.yview()[0] == 0.0, "filtering left the view scrolled past the matches"
    first = min((w["lab"] for w in pw.rows.values() if w["shown"] and w["lab"].master is inner), key=lambda x: x.winfo_y())
    assert 0 <= first.winfo_rooty() - canvas.winfo_rooty() < 80, "the first match is not at the top"
    canvas.yview_scroll(-20, "units")
    canvas.yview_scroll(20, "units")
    root.update()
    assert canvas.yview() == (0.0, 1.0), f"a short list still scrolls into blank space: {canvas.yview()}"
    pw.filter.set("")
    root.update()
    assert widgets() == built
    pw.win.destroy()


def main() -> int:
    rig = Rig()
    failed = 0
    for check in (check_ticks, check_shown_from_outside, check_readouts, check_hitch, check_actuator_resize, check_hitch_with_actuators, check_pose_window, check_wheel_after_reload, check_parameters_window, check_turn_to_angle):
        rig.errors.clear()
        print("...", check.__name__, flush=True)      # says what is running: some drive the simulation for a while
        try:
            check(rig)
            assert not rig.errors, "errors in window callbacks: " + "; ".join(rig.errors[:3])
            assert rig.win.update(), "the window loop stopped (see the traceback above)"
            print("PASS", check.__name__)
        except Exception as exc:
            failed += 1
            print(f"FAIL {check.__name__}: {type(exc).__name__}: {exc}")
    rig.win.root.destroy()
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
