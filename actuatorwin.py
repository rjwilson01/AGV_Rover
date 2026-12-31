"""Actuators window for the manual sandbox: one column per chassis, drawn as a flow diagram (state and mapping: directstate.py).

Data flows UP each column:  algorithm / path  ->  L3 combined  ->  L2 geometric  ->  L1 actuator (top).
Every arrow between two levels carries a tick and a COPY button:
    tick  = that level comes from the one below it (the algorithm, for L3).  Untick = YOU set it; its widgets go live, the ones above it
            follow from it (greyed) and the ones below show the algorithm only.  The lowest level you take over wins.
    COPY  = load the algorithm's current output for that level into your own set-points (and take the level over).
The wheel law is drawn open: the stick or path gives a forward speed and a turn, the algorithms add a differential (wheel law, from the hitch
kinematics, with 'tube geom' choosing the geometry it uses) and a level (balance) term, and the sum gives each wheel speed, so you see the
differential before it is added. Sensors (exist / noise ticks) sit under what they measure and a coloured line runs from each to the
algorithms that read it. The layout is fixed: nothing is added or removed when you tick things, widgets are only greyed, and every number is
printed in a fixed-width field so nothing shifts. Angles are always yaw, pitch, roll in that order. The mouse wheel scrolls the page."""
from __future__ import annotations

import numpy as np

from directstate import CABLE_MODES, WHEEL_TORQUE_MAX_NM
from hitch_levels import stroke_from_pitch_mm
from uiscale import zoom_column

SMALL, MONO = ("TkDefaultFont", 8), ("Courier", 8)
GREY, GREEN, BLUE, EDIT_BG = "#808080", "#1d5e1d", "#3070c0", "#fff2cc"
LANES = {"imu": "#c0392b", "gnss": "#8e44ad", "ir": "#d35400", "enc": "#16a085", "loadcell": "#7f8c8d", "brace": "#2c3e90", "slide": "#2c7090"}   # one colour per sensor line
# which algorithm rows (flag names; "path" = the path follower) read each sensor
SENSOR_USES = {"brace": [], "slide": [], "imu": ["level_wheels"], "gnss": ["path"], "ir": ["wheel_law", "pitch_limit", "ball_hold_ir"],
               "enc": ["tube_geometry", "cable_measured"], "loadcell": []}
# words that pick out one algorithm's tuning constants in the Parameters window (it shows every parameter whose name contains any of them)
from algodocs import DOCS, PATH_PARTS, TUNE, TUNE_LIVE            # noqa: E402  (what each tune button opens, and what the algorithm does)
BOUNDARY = {3: "L3 from algorithm / path", 2: "L2 from L3", 1: "L1 from L2"}
LEVEL_TAG = {3: "L3", 2: "L2", 1: "L1"}
X0, ROW_H, BUS_H, BX = 46, 25, 30, 14        # cells start at X0; the arrows run up the left gutter at BX
COL_W, LANE0, SENS_R = 480, 402, 396                      # column width; first sensor lane x
YPR_HEAD = "               yaw  pitch   roll deg"


def ypr(y=None, pch=None, r=None) -> str:
    """Yaw, pitch, roll in fixed columns; '--' where the sensor has no such axis."""
    f = lambda v: "    --" if v is None else f"{np.degrees(v):+6.1f}"
    return f"{f(y)} {f(pch)} {f(r)}"


class _Col:
    """One chassis column: a canvas, a downward cursor, and the y of every algorithm row (for the sensor lines)."""

    def __init__(self, cv, owner):
        self.cv, self.owner, self.y = cv, owner, 4
        self.flag_y: dict = {}
        self.sensor_y: dict = {}


class ActuatorWindow:
    PAD, KNOB = 90, 6

    def __init__(self, parent, ctl, sandbox, tk, on_tune=None, on_flag=None):
        self.tk = tk
        self.on_tune = on_tune
        self.on_flag = on_flag            # (flag name, value): also writes the matching config parameter, so the Parameters window agrees
        self.visible = True
        self.win = tk.Toplevel(parent)
        self.win.title("AGV actuators: flow of levels, algorithms and sensors, one column per chassis")
        sw, sh = int(self.win.winfo_screenwidth()), int(self.win.winfo_screenheight())     # int: test_direct mocks Tk
        self.win.geometry(f"{min(1180, sw - 40)}x{min(820, sh - 100)}")     # never bigger than a laptop screen
        self.zoom, self._rezoom_job = 1.0, None
        self.win.bind("<Configure>", self._on_resize)
        self.win.protocol("WM_DELETE_WINDOW", lambda: self.set_visible(False))
        self.ctl, self.sb = ctl, sandbox
        self._sv = {}
        self._quiet = False
        self._build()

    def set_visible(self, on: bool) -> None:
        self.visible = bool(on)
        (self.win.deiconify if on else self.win.withdraw)()

    def fit_zoom(self) -> float:
        """The zoom at which all columns fit across the window."""
        n = max(1, len(self.ctl.direct.panels))
        return max(0.6, min(2.0, (self.win.winfo_width() - 24) / (n * (COL_W + 8.0))))

    def _on_resize(self, e) -> None:
        if e.widget is self.win and e.width > 100:
            if self._rezoom_job is not None:
                self.win.after_cancel(self._rezoom_job)
            self._rezoom_job = self.win.after(250, self.rezoom)             # once the dragging stops

    def rezoom(self) -> None:
        self._rezoom_job = None
        z = self.fit_zoom()
        if abs(z - self.zoom) > 0.03:
            self.zoom = z
            self._build()

    def rebind(self, ctl, sandbox) -> None:
        self.ctl, self.sb = ctl, sandbox
        self._build()

    def _sig(self, p):
        return (p.cable_mode, self._leader() == p.index)            # only a change of widget set rebuilds a column; levels just grey and un-grey

    def _leader(self) -> int:
        """The chassis that leads: the front one, or the caboose after Swap lead."""
        return self.ctl.direct.cfg.num_trailers if getattr(self.ctl, "swapped", False) else 1

    def _vmax(self) -> float:
        try:
            return float(self.ctl.get("joy_speed_max"))
        except Exception:
            return 1.5

    def _flags(self) -> dict:
        return getattr(self.ctl, "flags", {})

    # -- frame update ------------------------------------------------------------------------------------------------------
    def refresh(self) -> None:
        if self.sb is not None:
            try:
                self._sv = self.sb.sensor_view()
            except Exception:
                self._sv = {}
        for p in self.ctl.direct.panels:
            if self.sigs.get(p.index) != self._sig(p):
                self._fill(p)
            else:
                for fn in self.syncs.get(p.index, ()):
                    fn()
        self._cable_readout()

    def _cable_readout(self) -> None:
        """Per hitch with cables: measured pose, and per cable the JUST-TIGHT length, how far the command is from it, the real slack and the tension."""
        sb = self.sb
        if sb is None or not self.cable_lbls:
            return
        try:
            from bar_geometry import ball_ypr_from_joints, trailer_cable_len
            cfg, d = sb.cfg, sb.data
            r_max, f_max = cfg.rear_bar_range_m[1], cfg.front_bar_range_m[1]
            for j, lbl in self.cable_lbls.items():
                yaw, pit, rol = ball_ypr_from_joints(cfg, d, j)
                psi_r = float(d.joint(f"yaw_rear_{j}").qpos.item())
                psi_f = float(d.joint(f"yaw_front_{j + 1}").qpos.item())
                r = r_max - float(d.joint(f"slide_rear_{j}").qpos.item()) if f"slide_rear_{j}" in sb.joints else r_max
                f = f_max - float(d.joint(f"slide_front_{j + 1}").qpos.item()) if f"slide_front_{j + 1}" in sb.joints else f_max
                deg = lambda v: f"{np.degrees(v):+6.1f}"
                lines = [f"ball yaw{deg(yaw)} pitch{deg(pit)} roll{deg(rol)} | tubes{deg(psi_r)}{deg(psi_f)} | bars {r:.3f} {f:.3f}",
                         "cable   just-tight   cmd-tight   real slack   tension"]
                for code, ys, zs in (("tl", 1.0, 1.0), ("tr", -1.0, 1.0), ("bl", 1.0, -1.0), ("br", -1.0, -1.0)):
                    name = f"t{j}_t{j + 1}_{code}"
                    cap = d.actuator(f"cap_{name}")
                    ctrl = float(cap.ctrl.item() if hasattr(cap.ctrl, "item") else cap.ctrl)
                    tight = trailer_cable_len(psi_r, psi_f, (yaw, pit, rol), ys, zs, cfg, r, f) - cfg.cable_preload_offset_m
                    real = (ctrl - float(d.tendon(name).length.item())) * 1000.0
                    lines.append(f"  {code}    {tight:8.4f} m  {(ctrl - tight) * 1000.0:+8.0f} mm  {real:+8.0f} mm  {abs(float(cap.force.item())):7.1f} N")
                lbl.config(text="\n".join(lines))
        except Exception:
            pass                        # model reloading, or no cables on this chassis

    # -- layout -----------------------------------------------------------------------------------------------------------
    def _build(self) -> None:
        tk = self.tk
        for w in self.win.winfo_children():
            w.destroy()
        bar = tk.Frame(self.win)
        bar.pack(fill="x")
        tk.Button(bar, text="Everything back to the algorithms", command=self._all_off).pack(side="left", padx=4, pady=1)
        tk.Label(bar, text="data flows UP each column.  tick on an arrow = that level comes from below;  untick = you set it;  COPY = load the algorithm's value.",
                 fg="#555", font=SMALL, anchor="w").pack(side="left", fill="x")
        outer = tk.Frame(self.win)
        outer.pack(fill="both", expand=True)
        cv = tk.Canvas(outer, highlightthickness=0)
        sx = tk.Scrollbar(outer, orient="horizontal", command=cv.xview)
        sy = tk.Scrollbar(outer, orient="vertical", command=cv.yview)
        cv.configure(xscrollcommand=sx.set, yscrollcommand=sy.set)
        sx.pack(side="bottom", fill="x")
        sy.pack(side="right", fill="y")
        cv.pack(side="left", fill="both", expand=True)
        self.body = tk.Frame(cv)
        cv.create_window((0, 0), window=self.body, anchor="nw")
        self.body.bind("<Configure>", lambda e: cv.configure(scrollregion=cv.bbox("all")))

        def wheel(e):                                       # mouse wheel scrolls the page (shift: sideways)
            d = -1 if (getattr(e, "num", 0) == 4 or getattr(e, "delta", 0) > 0) else 1
            (cv.xview_scroll if (getattr(e, "state", 0) & 1) else cv.yview_scroll)(3 * d, "units")
        # Bound on this window (every widget in it passes events on to it), NOT bind_all: that stays on the whole program after a
        # rebuild destroys this canvas, and every later turn of the wheel, anywhere, then fails
        for event in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
            self.win.bind(event, wheel)
        self.cols, self.cable_lbls, self.syncs, self.sigs = {}, {}, {}, {}
        for p in self.ctl.direct.panels:
            col = tk.Frame(self.body, bd=1, relief="groove")
            col.pack(side="left", fill="y", padx=2, pady=2, anchor="n")
            self.cols[p.index] = col
            self._fill(p)

    def _all_off(self) -> None:
        for p in self.ctl.direct.panels:
            p.wheels_on = p.hitch_on = False

    def _fill(self, p) -> None:
        holder = self.cols[p.index]
        for w in holder.winfo_children():
            w.destroy()
        self.syncs[p.index] = []
        self.sigs[p.index] = self._sig(p)
        self.cable_lbls.pop(p.index, None)
        z = self.zoom
        self.PAD, self.KNOB = int(round(type(self).PAD * z)), int(round(type(self).KNOB * z))      # joystick pads are built at size
        cv = self.tk.Canvas(holder, width=int(COL_W * z), height=3000, highlightthickness=0)
        cv.pack()
        c = _Col(cv, p.index)
        self._title(c, f"CHASSIS {p.index}  wheels" + ("   - LEAD (driven by the main joystick)" if self._leader() == p.index else ""))
        self._wheels(c, p)
        if p.has_hitch:
            c.y += 8
            self._title(c, f"HITCH {p.index}-{p.index + 1}")
            self._hitch(c, p)
        self._sensor_lines(c)
        zoom_column(cv, z)
        cv.config(height=int((c.y + 6) * z))

    # -- drawing helpers ---------------------------------------------------------------------------------------------------
    def _title(self, c, text):
        tk = self.tk
        c.cv.create_rectangle(0, c.y, COL_W, c.y + 16, fill="#dde6f0", outline="")
        c.cv.create_text(6, c.y + 8, text=text, anchor="w", font=("TkDefaultFont", 9, "bold"))
        c.y += 20

    def _put(self, c, widget, x=X0, y=None):
        c.cv.create_window(x, c.y if y is None else y, window=widget, anchor="nw")

    def _text(self, parent, fn, owner, color=GREY, font=MONO, width=48, lines=1):
        lbl = self.tk.Label(parent, text="", justify="left", anchor="nw", font=font, fg=color, width=width, height=lines)
        lbl.pack(anchor="w")

        def upd():
            try:
                s = fn()
            except Exception:
                s = ""
            if lbl.cget("text") != s:
                lbl.config(text=s)
        upd()
        self.syncs[owner].append(upd)
        return lbl

    def _check(self, parent, text, obj, attr, owner, side="left", fg=None):
        tk = self.tk
        var = tk.BooleanVar(value=bool(getattr(obj, attr)))
        tk.Checkbutton(parent, text=text, variable=var, font=SMALL, pady=0, **({"fg": fg} if fg else {}),
                       command=lambda: setattr(obj, attr, bool(var.get()))).pack(side=side)
        self.syncs[owner].append(lambda: var.get() != bool(getattr(obj, attr)) and var.set(bool(getattr(obj, attr))))

    def _flag(self, parent, name, text, owner):
        tk = self.tk
        flags = self._flags()
        if name not in flags:
            return
        var = tk.BooleanVar(value=bool(flags[name]))
        tk.Checkbutton(parent, text=text, variable=var, fg="#7a3a00", font=("TkDefaultFont", 8, "bold"), pady=0,
                       command=lambda: self._flag_set(flags, name, bool(var.get()))).pack(side="left")
        self.syncs[owner].append(lambda: var.get() != bool(flags.get(name)) and var.set(bool(flags.get(name))))
        self._tune_button(parent, name)

    def _flag_set(self, flags, name, value):
        flags[name] = value
        if self.on_flag is not None:
            self.on_flag(name, value)

    def _tune_button(self, parent, name):
        """A small 'tune' button: shows only this algorithm's constants in the Parameters window."""
        if name in TUNE_LIVE:
            self.tk.Button(parent, text="tune", font=("TkDefaultFont", 7), pady=0, padx=2, command=lambda: self._live_tune(name)).pack(side="left")
        elif self.on_tune is not None and name in TUNE:
            self.tk.Button(parent, text="tune", font=("TkDefaultFont", 7), pady=0, padx=2, command=lambda: self.on_tune(name)).pack(side="left")

    def _live_tune(self, name):
        """A little window of sliders for an algorithm whose constants are live sandbox parameters."""
        tk = self.tk
        win = tk.Toplevel(self.win)
        win.title(f"tune: {name}")
        title, text, eq = DOCS.get(name, (name, "", []))
        tk.Label(win, text=text, wraplength=480, justify="left", anchor="w", font=SMALL).pack(fill="x", padx=6, pady=(4, 0))
        tk.Label(win, text="\n".join(eq), justify="left", anchor="w", font=MONO, fg="#1d3d6e").pack(fill="x", padx=6, pady=4)
        for key in TUNE_LIVE[name]:
            prm = next((q for q in self.ctl.params if q.key == key), None)
            if prm is None:
                continue
            fr = tk.Frame(win)
            fr.pack(fill="x", padx=4)
            tk.Label(fr, text=f"{prm.label} [{prm.unit}]", width=52, anchor="w", font=SMALL).pack(side="left")
            sc = tk.Scale(fr, from_=prm.lo, to=prm.hi, resolution=prm.step, orient="horizontal", length=200,
                          command=lambda v, q=prm: setattr(q, "value", float(v)))
            sc.set(prm.value)
            sc.pack(side="left")
            tk.Button(fr, text="reset", font=SMALL, command=lambda s=sc, q=prm: s.set(q.default)).pack(side="left")

    def _level_tag(self, c, k):
        c.cv.create_text(BX + 12, c.y + 11, text=LEVEL_TAG[k], anchor="w", font=("TkDefaultFont", 8, "bold"), fill=BLUE)

    def _row(self, c, p, home, edit, label, lo, hi, res, get, put, eff, algo, level, fmt="{:+.2f}"):
        """A cell: label, slider, zero button and the algorithm's value (fixed-width). Live when the level you took over is in `edit`;
        otherwise greyed, showing what this level currently is (eff())."""
        tk = self.tk
        fr = tk.Frame(c.cv)
        self._put(c, fr)
        tk.Label(fr, text=label, width=14, anchor="w", font=SMALL).pack(side="left")

        state = {"en": None, "set": None}           # set: the value the window itself last put on the slider

        def moved(v):
            # Tk calls this later, also for sc.set() from upd(): writing that rounded value back would look like the user taking over
            if state["set"] is not None and abs(float(v) - state["set"]) < res / 4:
                return
            state["set"] = None
            if not self._quiet and level() in edit:
                put(float(v))
        sc = tk.Scale(fr, from_=lo, to=hi, resolution=res, orient="horizontal", length=130, width=9, sliderlength=12, font=("TkDefaultFont", 7),
                      command=moved)
        sc.pack(side="left")
        zb = tk.Button(fr, text="0", width=1, font=SMALL, pady=0, command=lambda: level() in edit and (sc.set(0.0 if lo <= 0.0 <= hi else lo), put(float(sc.get()))))
        zb.pack(side="left")
        al = tk.Label(fr, text="", width=15, anchor="w", font=MONO, fg=GREY)
        al.pack(side="left")

        def upd():
            en = level() in edit
            want = get() if en else eff()
            if state["en"] != en:
                state["en"] = en
                sc.config(state="normal" if en else "disabled", troughcolor=EDIT_BG if en else "#d9d9d9")
                zb.config(state="normal" if en else "disabled")
            if abs(float(sc.get()) - float(want)) > res / 2:
                self._quiet = True
                try:
                    sc.config(state="normal")
                    sc.set(want)
                    state["set"] = float(sc.get())
                finally:
                    sc.config(state="normal" if en else "disabled")
                    self._quiet = False
            t = "algo " + fmt.format(algo())
            if al.cget("text") != t:
                al.config(text=t)
        upd()
        self.syncs[p.index].append(upd)
        self._level_tag(c, home)
        c.y += ROW_H

    def _info(self, c, p, fn, flag=None, flag_label="", lines=1, tag=None):
        """A read-only fixed-width line (an algorithm's contribution), with its algorithm switch at the right."""
        tk = self.tk
        fr = tk.Frame(c.cv)
        self._put(c, fr)
        self._text_inline(fr, fn, p.index, lines)
        if flag:
            self._flag(fr, flag, flag_label, p.index)
            c.flag_y[flag] = c.y + (ROW_H * lines) // 2
        c.y += ROW_H * lines - (4 if lines > 1 else 0)

    def _text_inline(self, parent, fn, owner, lines=1):
        lbl = self.tk.Label(parent, text="", justify="left", anchor="nw", font=MONO, fg="#222", width=43, height=lines)
        lbl.pack(side="left")

        def upd():
            try:
                s = fn()
            except Exception:
                s = ""
            if lbl.cget("text") != s:
                lbl.config(text=s)
        upd()
        self.syncs[owner].append(upd)

    def _bus(self, c, p, k, part, level, set_level, flag=None, flag_label=""):
        """The arrow up from the level below into level k: a tick (where level k comes from), COPY, and an algorithm switch if one acts here."""
        tk = self.tk
        y0 = c.y
        c.cv.create_line(BX, y0 + BUS_H, BX, y0, arrow="last", width=2, fill=BLUE)
        fr = tk.Frame(c.cv)
        self._put(c, fr, x=BX + 8, y=y0 + 4)
        var = tk.BooleanVar(value=(level() != k))

        def tick():
            if var.get():
                if level() == k:
                    set_level(k + 1 if k < 3 else 0)        # hand control up ONE level (L1 from L2 leaves you setting L2), not back to the algorithm
            else:
                set_level(k)
        tk.Checkbutton(fr, text=BOUNDARY[k], variable=var, command=tick, font=("TkDefaultFont", 8, "bold"), pady=0).pack(side="left")
        tk.Button(fr, text="COPY", font=SMALL, pady=0,
                  command=lambda: self.ctl.direct.copy_algo(p.index, part, k, self._vmax())).pack(side="left", padx=2)
        if flag:
            self._flag(fr, flag, flag_label, p.index)
            c.flag_y[flag] = y0 + BUS_H // 2
        self.syncs[p.index].append(lambda: var.get() != (level() != k) and var.set(level() != k))
        if k == 3 and part == "wheels":
            c.flag_y["path"] = y0 + BUS_H // 2
            if p.index == 1 and self.on_tune is not None:                 # the path, split into its sub-algorithms
                mb = tk.Menubutton(fr, text="tune \u25be", font=("TkDefaultFont", 7), pady=0, padx=2, relief="raised")
                menu = tk.Menu(mb, tearoff=0)
                for label, name in PATH_PARTS:
                    menu.add_command(label=label, command=lambda n=name: self.on_tune(n))
                mb.config(menu=menu)
                mb.pack(side="left")
        c.y += BUS_H

    def _sensor(self, c, p, key, label, fn, lines):
        """A sensor slot of fixed height: name, exist / noise ticks, then its value text. The slot keeps its size when the sensor is absent."""
        tk = self.tk
        sn = getattr(self.ctl, "sensors", None)
        if sn is None or key not in sn.sw:
            return
        fr = tk.Frame(c.cv)
        self._put(c, fr)
        row = tk.Frame(fr)
        row.pack(anchor="w")
        tk.Label(row, text=label, width=15, anchor="w", font=("TkDefaultFont", 8, "bold"), fg=LANES[key]).pack(side="left")
        self._check(row, "exist", sn.sw[key], "exist", p.index)
        self._check(row, "noise", sn.sw[key], "noise", p.index)
        self._text(fr, fn, p.index, color=LANES[key], width=52, lines=lines)
        c.cv.create_line(X0 - 8, c.y + 4, X0 - 2, c.y + 4, fill=LANES[key], width=3)
        c.sensor_y[key] = c.y + 10
        c.y += ROW_H + 14 * lines

    def _sensor_lines(self, c):
        """A coloured line from each sensor to the algorithm rows that read it (runs up the right-hand lanes)."""
        for i, (key, y_s) in enumerate(c.sensor_y.items()):
            lane = LANE0 + 12 * i
            targets = [c.flag_y[f] for f in SENSOR_USES.get(key, []) if f in c.flag_y]
            col = LANES[key]
            c.cv.create_line(SENS_R, y_s, lane, y_s, fill=col, width=2)
            if targets:
                c.cv.create_line(lane, y_s, lane, min(targets), fill=col, width=2)
                for y_t in targets:
                    c.cv.create_line(lane, y_t, SENS_R, y_t, fill=col, width=2, arrow="last")
            else:
                c.cv.create_text(lane - 6, y_s - 8, text="display only", anchor="e", font=("TkDefaultFont", 7), fill=col)

    def _pad(self, c, p, level):
        tk, S = self.tk, self.PAD
        fr = tk.Frame(c.cv)
        self._put(c, fr)
        cv = tk.Canvas(fr, width=S, height=S, bg="#f4f4f4", highlightthickness=1)
        cv.pack(side="left")
        cv.create_line(S / 2, 0, S / 2, S, fill="#ccc")
        cv.create_line(0, S / 2, S, S / 2, fill="#ccc")
        knob = cv.create_oval(0, 0, 0, 0, fill=BLUE)
        vmax = self._vmax()

        def draw():
            en = level() == 3
            x, y = (p.joy if en else p.algo_joy(vmax))
            px, py = S / 2 + x * (S / 2 - self.KNOB), S / 2 - y * (S / 2 - self.KNOB)
            cv.coords(knob, px - self.KNOB, py - self.KNOB, px + self.KNOB, py + self.KNOB)
            cv.config(bg=EDIT_BG if en else "#f4f4f4")
            cv.itemconfig(knob, fill=BLUE if en else "#a8b8cc")

        def move(e):
            if level() != 3:
                return
            half = S / 2 - self.KNOB
            p.joy[0] = max(-1.0, min(1.0, (e.x - S / 2) / half))
            p.joy[1] = max(-1.0, min(1.0, (S / 2 - e.y) / half))
            draw()

        def release(_e):
            if level() == 3 and not p.joy_latch:
                p.joy[0] = p.joy[1] = 0.0
            draw()
        cv.bind("<Button-1>", move)
        cv.bind("<B1-Motion>", move)
        cv.bind("<ButtonRelease-1>", release)
        draw()
        self.syncs[p.index].append(draw)
        side = tk.Frame(fr)
        side.pack(side="left", anchor="n", padx=4)
        self._check(side, "latch", p, "joy_latch", p.index, side="top")
        self._text(side, lambda: "algo stick\n fwd  {1:+.2f}\n turn {0:+.2f}".format(*p.algo_joy(vmax)), p.index, width=14, lines=3)
        self._level_tag(c, 3)
        c.y += type(self).PAD + 4

    def _turn_to(self, c, p, level):
        """L3 second mode: a yaw angle to the drawbar; the wheels turn the chassis until it is there, then stop turning."""
        tk = self.tk
        fr = tk.Frame(c.cv)
        self._put(c, fr)
        self._check(fr, "turn to angle", p, "yaw_mode", p.index)
        tk.Label(fr, text="yaw deg", font=SMALL).pack(side="left")
        state = {"en": None, "set": None}           # set: the value the window itself last put on the slider

        def moved(v):                               # also called, late, for sc.set(): that echo must not count as the user (see row)
            if state["set"] is not None and abs(float(v) - state["set"]) < 0.25:
                return
            state["set"] = None
            if live():
                p.yaw_target = float(v)
        sc = tk.Scale(fr, from_=35, to=-35, resolution=1, orient="horizontal", length=130, width=9, sliderlength=12,
                      font=("TkDefaultFont", 7), command=moved)
        sc.set(p.yaw_target)
        state["set"] = float(sc.get())
        sc.pack(side="left")
        shown = [p.yaw_target]                      # the target the slider was last matched to
        now = tk.Label(fr, text="", width=12, anchor="w", font=MONO, fg=GREY)
        now.pack(side="left")
        live = lambda: level() == 3 and p.yaw_mode

        def upd():
            if state["en"] != live():
                state["en"] = live()
                sc.config(state="normal" if state["en"] else "disabled", troughcolor=EDIT_BG if state["en"] else "#d9d9d9")
                shown[0] = None                                     # a disabled Scale ignores set(): match it again now
            if state["en"] and shown[0] != p.yaw_target:             # set elsewhere (Pose window): the slider follows
                shown[0] = p.yaw_target
                sc.set(p.yaw_target)
                state["set"] = float(sc.get())
            t = "now --" if p.yaw_now is None else "now {:+5.1f}".format(p.yaw_now)
            if now.cget("text") != t:
                now.config(text=t)
        upd()
        self.syncs[p.index].append(upd)
        c.y += ROW_H

    # -- wheels ------------------------------------------------------------------------------------------------------------
    def _wheels(self, c, p) -> None:
        cfg = self.ctl.direct.cfg
        vmax = self._vmax()
        level = lambda: p.wheel_level
        ma = lambda k: p.algo.get(k, 0.0)

        def lev_mps():
            sb = self.sb
            try:
                add = sb.level_adds[p.index - 1] if sb is not None and p.index - 1 < len(sb.level_adds) else 0.0
            except Exception:
                add = 0.0
            return add * cfg.wheel_radius_m

        def parts():
            """The algorithm's wheel speeds taken apart: forward v, differential d, level add."""
            l, r, lv = ma("wheel_l_mps"), ma("wheel_r_mps"), lev_mps()
            return 0.5 * (l + r) - lv, 0.5 * (l - r), lv

        # L1 actuator
        self._row(c, p, 1, {1}, "left N*m", -WHEEL_TORQUE_MAX_NM, WHEEL_TORQUE_MAX_NM, 0.5, lambda: p.torque_l, lambda v: setattr(p, "torque_l", v),
                  lambda: ma("torque_l"), lambda: ma("torque_l"), level, "{:+7.1f}")
        self._row(c, p, 1, {1}, "right N*m", -WHEEL_TORQUE_MAX_NM, WHEEL_TORQUE_MAX_NM, 0.5, lambda: p.torque_r, lambda v: setattr(p, "torque_r", v),
                  lambda: ma("torque_r"), lambda: ma("torque_r"), level, "{:+7.1f}")
        self._bus(c, p, 1, "wheels", level, p.set_wheel_level)
        # L2 geometric
        eff2 = lambda i, a: (lambda: p.wheel_speeds_mps(vmax)[i] if p.wheel_level == 3 else ma(a))
        self._row(c, p, 2, {2}, "left m/s", -1.5, 1.5, 0.05, lambda: p.wheel_l, lambda v: setattr(p, "wheel_l", v), eff2(0, "wheel_l_mps"),
                  lambda: ma("wheel_l_mps"), level, "{:+7.2f}")
        self._row(c, p, 2, {2}, "right m/s", -1.5, 1.5, 0.05, lambda: p.wheel_r, lambda v: setattr(p, "wheel_r", v), eff2(1, "wheel_r_mps"),
                  lambda: ma("wheel_r_mps"), level, "{:+7.2f}")

        def measured():
            sb = self.sb
            if sb is None:
                return "measured     (no model)"
            r = cfg.wheel_radius_m
            return "measured  L {:+7.2f}  R {:+7.2f} m/s".format(float(sb.data.joint(f"j_t{p.index}_l").qvel.item()) * r,
                                                              float(sb.data.joint(f"j_t{p.index}_r").qvel.item()) * r)
        self._info(c, p, measured)
        self._bus(c, p, 2, "wheels", level, p.set_wheel_level)
        # what the algorithm adds up to get the wheel speeds: shown before it is added
        self._info(c, p, lambda: "forward v  {:+6.2f} m/s   (stick / path)".format(parts()[0]))
        self._info(c, p, lambda: "differential d {:+6.2f} m/s  (turns it)".format(parts()[1]), "wheel_law", "wheel law")
        self._info(c, p, lambda: "   from hitch kinematics, geometry:", "tube_geometry", "tube geom")
        self._info(c, p, lambda: "level add {:+6.2f} m/s   (pitch balance)".format(parts()[2]), "level_wheels", "level")
        self._info(c, p, lambda: "left v+d+lev {:+6.2f}  right v-d+lev {:+6.2f}".format(
            parts()[0] + parts()[1] + parts()[2], parts()[0] - parts()[1] + parts()[2]))
        c.cv.create_line(X0 - 2, c.y - ROW_H * 3, X0 - 2, c.y - 6, fill=BLUE, width=2)           # the terms that are summed
        # L3 combined
        self._pad(c, p, level)
        self._turn_to(c, p, level)
        self._bus(c, p, 3, "wheels", level, p.set_wheel_level, "pose_corr", "pose corr")

        def imu():
            ch = (self._sv.get("chassis") or {}).get(p.index)
            if ch is None:
                return YPR_HEAD + "\nchassis      absent"
            return YPR_HEAD + "\nchassis     " + ypr(None, ch[0], None) + f"   rate {np.degrees(ch[1]):+6.1f}/s"

        def gnss():
            g = self._sv.get("gnss")
            return "absent" if g is None else f"x{g[0]:+10.3f} y{g[1]:+10.3f} m {g[2]:5.2f} m/s {'fix   ' if g[3] else 'NO FIX'}"
        if p.index == 1:
            self._sensor(c, p, "gnss", "GNSS", gnss, 1)
        self._sensor(c, p, "imu", "IMU", imu, 2)

    # -- hitch -------------------------------------------------------------------------------------------------------------
    def _hitch(self, c, p) -> None:
        tk, cfg = self.tk, self.ctl.direct.cfg
        a = p.algo
        level = lambda: p.hitch_level
        lim = cfg.brace_pitch_range_deg
        r_min, r_max = cfg.rear_bar_range_m
        f_min, f_max = cfg.front_bar_range_m
        rl, rh = cfg.rear_bar_yaw_range_deg
        fl, fh = cfg.front_bar_yaw_range_deg
        driven = p.has_bars and p.bars_driven
        S = "{:+7.1f}"
        E = lambda home, manual, algo: (lambda: manual() if p.hitch_level > home else algo())
        yaws, lens, braces = (lambda: p.tube_yaws_deg()), (lambda: p.bar_lengths_m()), (lambda: p.brace_degs(cfg))
        cm_man = lambda: {k: v * 1000.0 for k, v in p.cable_delta_m().items()}
        cm_alg = lambda: a.get("cable_mm", {k: 0.0 for k in ("tl", "tr", "bl", "br")})
        a_yr, a_yf = (lambda: a.get("yaw_rear_deg", 0.0)), (lambda: a.get("yaw_front_deg", 0.0))
        a_lr, a_lf = (lambda: a.get("len_rear", r_max)), (lambda: a.get("len_front", f_max))
        a_br, a_bf = (lambda: a.get("brace_rear_deg", 0.0)), (lambda: a.get("brace_front_deg", 0.0))
        sinr = lambda deg: stroke_from_pitch_mm(cfg.brace_d_m, cfg.brace_h_m, deg)      # brace above the bar: + pitch = shorter
        row = lambda home, edit, *args, **kw: self._row(c, p, home, edit, *args, level, **kw)

        # L1 actuator
        n1 = 0
        if p.two_braces:
            row(1, {1}, "rear brace mm", sinr(lim), sinr(-lim), 1.0, lambda: p.brace_mm, lambda v: setattr(p, "brace_mm", v),
                E(1, lambda: sinr(braces()[0]), lambda: sinr(a_br())), lambda: sinr(a_br()), fmt=S)
            row(1, {1}, "front brace mm", sinr(lim), sinr(-lim), 1.0, lambda: p.brace_front_mm, lambda v: setattr(p, "brace_front_mm", v),
                E(1, lambda: sinr(braces()[1]), lambda: sinr(a_bf())), lambda: sinr(a_bf()), fmt=S)
            n1 += 2
        if p.has_cables:
            for code, label in (("tl", "cable top port"), ("tr", "cable top stbd"), ("bl", "cable bot port"), ("br", "cable bot stbd")):
                row(1, {1}, label + " mm", -150.0, 150.0, 1.0, lambda k=code: p.cable_mm[k], lambda v, k=code: p.cable_mm.__setitem__(k, v),
                    E(1, lambda k=code: cm_man()[k], lambda k=code: cm_alg().get(k, 0.0)), lambda k=code: cm_alg().get(k, 0.0), fmt="{:+7.0f}")
            n1 += 4

            def loadcells():
                h = (self._sv.get("hitch") or {}).get(p.index)
                cc = h.get("loadcell") if h else None
                return "absent" if not cc else " ".join(f"{k} {v:6.1f}" for k, v in cc) + " N"
            self._sensor(c, p, "loadcell", "load cells", loadcells, 1)
            lbl = tk.Label(c.cv, text="", justify="left", anchor="nw", font=MONO, fg="#444", width=66, height=6)
            self._put(c, lbl)
            self.cable_lbls[p.index] = lbl
            c.y += 6 * 13 + 4
        if p.two_braces:
            def screw():
                st = getattr(self.sb, "brace_dyn", None)
                st = st.state if st is not None else {}
                out = []
                for nm, lab in ((f"act_pitch_rear_{p.index}", "rear "), (f"act_pitch_front_{p.index + 1}", "front")):
                    s = st.get(nm)
                    out.append(f"{lab} target {s['target_mm']:+7.2f}  actual {s['actual_mm']:+7.2f} mm   err {s['actual_mm'] - s['target_mm']:+6.2f}"
                               if s else f"{lab} target     --      actual     -- mm")
                return "\n".join(out)
            self._sensor(c, p, "brace", "brace screw", screw, 2)
        if n1 == 0:
            c.cv.create_text(X0, c.y + 8, text="(no L1 actuators on this chassis)", anchor="w", font=SMALL, fill=GREY)
            c.y += ROW_H
        self._bus(c, p, 1, "hitch", level, p.set_hitch_level)

        # L2 geometric
        n2 = 0
        if driven:
            row(2, {2, 1}, "tube yaw rear", rl, rh, 0.5, lambda: p.yaw_rear, lambda v: setattr(p, "yaw_rear", v), E(2, lambda: yaws()[0], a_yr), a_yr, fmt=S)
            row(2, {2, 1}, "tube yaw front", fl, fh, 0.5, lambda: p.yaw_front, lambda v: setattr(p, "yaw_front", v), E(2, lambda: yaws()[1], a_yf), a_yf, fmt=S)
            row(2, {2, 1}, "bar rear m", r_min, r_max, 0.01, lambda: p.len_rear, lambda v: setattr(p, "len_rear", v), E(2, lambda: lens()[0], a_lr), a_lr,
                fmt="{:7.3f}")
            row(2, {2, 1}, "bar front m", f_min, f_max, 0.01, lambda: p.len_front, lambda v: setattr(p, "len_front", v), E(2, lambda: lens()[1], a_lf), a_lf,
                fmt="{:7.3f}")
            n2 += 4
        if p.has_brace:
            row(2, {2, 1, 3} if not p.two_braces else {2}, "brace rear deg" if p.two_braces else "brace deg", -lim, lim, 0.5, lambda: p.brace_deg,
                lambda v: setattr(p, "brace_deg", v), E(2, lambda: braces()[0], a_br), a_br, fmt=S)
            n2 += 1
            if p.two_braces:
                row(2, {2}, "brace front deg", -lim, lim, 0.5, lambda: p.brace_front_deg, lambda v: setattr(p, "brace_front_deg", v),
                    E(2, lambda: braces()[1], a_bf), a_bf, fmt=S)
                n2 += 1
        if driven:
            def bar_screw():
                st = getattr(self.sb, "slide_dyn", None)
                st = st.state if st is not None else {}
                out = []
                for nm, lab in ((f"act_slide_rear_{p.index}", "rear "), (f"act_slide_front_{p.index + 1}", "front")):
                    s = st.get(nm)
                    out.append(f"{lab} target {s['target_mm']:+8.2f}  actual {s['actual_mm']:+8.2f} mm   err {s['actual_mm'] - s['target_mm']:+6.2f}"
                               if s else f"{lab} target      --      actual      -- mm")
                return "\n".join(out)
            self._sensor(c, p, "slide", "bar screws", bar_screw, 2)
        if p.has_bars and not driven:
            self._info(c, p, lambda: "length fixed, yaw passive (measured)")
            n2 += 1
        if n2 == 0:
            c.cv.create_text(X0, c.y + 8, text="(no L2 actuators on this chassis)", anchor="w", font=SMALL, fill=GREY)
            c.y += ROW_H

        def encoders():
            h = (self._sv.get("hitch") or {}).get(p.index)
            keys = ("yaw_rear", "yaw_front", "pitch_rear", "pitch_front", "roll")
            if not h or not any(k in h for k in keys):
                return YPR_HEAD + "\nrear bar     absent\nfront bar\ncentre"
            g = h.get
            return "\n".join([YPR_HEAD, "rear bar    " + ypr(g("yaw_rear"), g("pitch_rear"), None), "front bar   " + ypr(g("yaw_front"), g("pitch_front"), None),
                              "centre      " + ypr(None, None, g("roll"))])

        def ir():
            h = (self._sv.get("hitch") or {}).get(p.index)
            v = h.get("ir") if h else None
            return YPR_HEAD + "\nhitch        absent" if v is None else YPR_HEAD + "\nhitch       " + ypr(*v)
        self._sensor(c, p, "enc", "hinge encoders", encoders, 4)
        self._sensor(c, p, "ir", "IR camera", ir, 2)
        self._bus(c, p, 2, "hitch", level, p.set_hitch_level)

        # what the hitch algorithms produce, shown as rows each with its switch
        if driven:
            self._info(c, p, lambda: "yaw  R {:+6.1f}  F {:+6.1f} deg".format(a_yr(), a_yf()), "bar_yaw_law", "tube-yaw law")
            self._info(c, p, lambda: "bars R {:6.3f}  F {:6.3f} m".format(a_lr(), a_lf()), "bar_len_law", "bar-length law")
        if driven:
            self._info(c, p, lambda: "shorten bars near the ground (ball pitch)", "pitch_limit", "pitch limit")
        if p.has_cables:
            self._info(c, p, lambda: "size cables for the measured tubes / bars", "cable_measured", "cables meas")
        if driven:
            self._info(c, p, lambda: "hold ball pitch / roll from the IR camera", "ball_hold_ir", "ball IR")

        # L3 combined
        n3 = 0
        if driven:
            row(3, {3}, "total yaw", rl + fl, rh + fh, 0.5, lambda: p.yaw_total, lambda v: setattr(p, "yaw_total", v),
                E(3, lambda: sum(yaws()), lambda: a_yr() + a_yf()), lambda: a_yr() + a_yf(), fmt=S)
            row(3, {3}, "both bars m", r_min, r_max, 0.01, lambda: p.len_rear, lambda v: setattr(p, "len_rear", v),
                E(3, lambda: 0.5 * sum(lens()), lambda: 0.5 * (a_lr() + a_lf())), lambda: 0.5 * (a_lr() + a_lf()), fmt="{:7.3f}")
            n3 += 2
        if p.two_braces:
            row(3, {3}, "both braces deg", -lim, lim, 0.5, lambda: p.brace_deg, lambda v: setattr(p, "brace_deg", v),
                E(3, lambda: 0.5 * sum(braces()), lambda: 0.5 * (a_br() + a_bf())), lambda: 0.5 * (a_br() + a_bf()), fmt=S)
            n3 += 1
        if p.has_cables:
            mv = tk.StringVar(value=p.cable_mode)
            fr = tk.Frame(c.cv)
            self._put(c, fr)
            tk.OptionMenu(fr, mv, *CABLE_MODES, command=lambda m: p.set_cable_mode(m)).pack(anchor="w")
            c.y += 28
            names = ("top mm", "bottom mm", "yaw mm") if p.cable_mode == CABLE_MODES[0] else ("port mm", "starboard mm", "pitch mm")

            def combo(i):
                cm = cm_alg()
                if not cm:
                    return 0.0
                if p.cable_mode == CABLE_MODES[0]:
                    return (0.5 * (cm["tl"] + cm["tr"]), 0.5 * (cm["bl"] + cm["br"]), 0.5 * (cm["tl"] - cm["tr"]))[i]
                return (0.5 * (cm["tl"] + cm["bl"]), 0.5 * (cm["tr"] + cm["br"]), 0.5 * (cm["tl"] - cm["bl"]))[i]
            for i, n in enumerate(names):
                row(3, {3, 2}, n, -150.0, 150.0, 1.0, lambda i=i: p.combo_mm[i], lambda v, i=i: p.combo_mm.__setitem__(i, v),
                    lambda i=i: combo(i), lambda i=i: combo(i), fmt="{:+7.0f}")
            n3 += 3
        if n3 == 0:
            c.cv.create_text(X0, c.y + 8, text="(no L3 controls on this chassis)", anchor="w", font=SMALL, fill=GREY)
            c.y += ROW_H
        self._bus(c, p, 3, "hitch", level, p.set_hitch_level)
