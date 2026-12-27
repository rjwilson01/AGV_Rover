"""Actuators window for the manual sandbox: one column per chassis with its wheels and the hitch behind it (state and mapping: directstate.py).

Read each column as a flow, bottom to top:  algorithm / path  ->  L3 combined  ->  L2 geometric  ->  L1 actuator.
    L1  the actuator         wheel torque (N*m), the four cable lengths (mm), brace stroke (mm)            (top)
    L2  geometric            left / right wheel speed (m/s), tube yaws (deg), bar lengths (m), brace pitch (deg)
    L3  combined geometric   joystick (speed, turn), total yaw / both bar lengths / three cable trims, one brace pitch   (bottom)
Under each level box is its boundary row: the tick says where that level's value comes from. Ticked = the level below (the algorithm, for L3)
sets it and its widgets are greyed; unticked = you set it. The lowest level you take over wins: levels above it are derived from it and
greyed, levels below it show the algorithm's output only. Every row shows the algorithm's current output at its right even when you are not
using it, and COPY loads the algorithm's output for that level into your set-points. The layout never changes when you tick things: widgets
are greyed, not removed. Algorithm switches sit on the boundary they act on; sensors (with exist / noise ticks) sit under the level they
measure, angles always in the order yaw, pitch, roll. The last chassis has no hitch behind it, so only wheels."""
from __future__ import annotations

import numpy as np

from directstate import CABLE_MODES, WHEEL_TORQUE_MAX_NM

# algorithm switches (manual.FLAGS names) on the boundary under the level they act on: {level: [(flag, short label)]}
WHEEL_FLAGS = {3: [("pose_corr", "pose corr")], 2: [("wheel_law", "wheel law"), ("tube_geometry", "tube geom"), ("level_wheels", "level")]}
HITCH_FLAGS = {3: [("bar_yaw_law", "yaw law"), ("bar_len_law", "len law")],
               2: [("pitch_limit", "pitch limit"), ("cable_measured", "cable meas"), ("ball_hold_ir", "ball IR")]}
BOUNDARY = {3: "from algorithm / path", 2: "from L3", 1: "from L2"}
TITLE = {3: "L3 combined", 2: "L2 geometric", 1: "L1 actuator"}
SMALL = ("TkDefaultFont", 8)
MONO = ("Courier", 8)
GREY, GREEN, EDIT_BG = "#808080", "#1d5e1d", "#fff2cc"


class ActuatorWindow:
    PAD, KNOB = 96, 6

    def __init__(self, parent, ctl, sandbox, tk):
        self.tk = tk
        self.visible = True
        self.win = tk.Toplevel(parent)
        self.win.title("AGV actuators: levels, algorithm switches and sensors, one column per chassis")
        self.win.geometry("1180x800")
        self.win.protocol("WM_DELETE_WINDOW", lambda: self.set_visible(False))
        self.ctl, self.sb = ctl, sandbox
        self._sv = {}
        self._quiet = False
        self._build()

    def set_visible(self, on: bool) -> None:
        self.visible = bool(on)
        (self.win.deiconify if on else self.win.withdraw)()

    def rebind(self, ctl, sandbox) -> None:
        self.ctl, self.sb = ctl, sandbox
        self._build()

    def _sig(self, p):
        return (p.cable_mode,)            # only a change of widget set rebuilds a column; levels just grey and un-grey

    def _vmax(self) -> float:
        try:
            return float(self.ctl.get("joy_speed_max"))
        except Exception:
            return 1.5

    def _flags(self) -> dict:
        return getattr(self.ctl, "flags", {})

    # -- frame update ------------------------------------------------------------------------------------------------------
    def refresh(self) -> None:
        """Every frame: sensors, then every widget follows the state (greyed or not, value, algorithm text), then the cable readout."""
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
        """Per hitch with cables: the measured pose and, for each cable, the JUST-TIGHT length at that pose, how far the commanded length is
        from it (+ = slack by geometry), the real tendon slack (commanded minus actual length) and the tension."""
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
                deg = lambda v: f"{np.degrees(v):+5.1f}"
                lines = [f"measured ball yaw {deg(yaw)} pitch {deg(pit)} roll {deg(rol)} | tubes {deg(psi_r)} {deg(psi_f)} deg | bars {r:.3f} {f:.3f} m",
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
        tk.Label(bar, text="flow runs upward: algorithm -> L3 -> L2 -> L1.  tick = that level comes from below; untick = you set it.", fg="#555",
                 font=SMALL).pack(side="left")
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
        for w in (cv, self.body):
            w.bind("<Enter>", lambda e: (self.win.bind_all("<MouseWheel>", wheel), self.win.bind_all("<Button-4>", wheel), self.win.bind_all("<Button-5>", wheel)))
        self.cols, self.cable_lbls, self.syncs, self.sigs = {}, {}, {}, {}
        for p in self.ctl.direct.panels:
            col = tk.LabelFrame(self.body, text=f"Chassis {p.index}" + (f" + hitch {p.index}-{p.index + 1}" if p.has_hitch else " (last)"),
                                padx=2, pady=0, font=("TkDefaultFont", 9, "bold"))
            col.pack(side="left", fill="y", padx=2, pady=2, anchor="n")
            self.cols[p.index] = col
            self._fill(p)

    def _all_off(self) -> None:
        for p in self.ctl.direct.panels:
            p.wheels_on = p.hitch_on = False

    def _fill(self, p) -> None:
        col = self.cols[p.index]
        for w in col.winfo_children():
            w.destroy()
        self.syncs[p.index] = []
        self.sigs[p.index] = self._sig(p)
        self.cable_lbls.pop(p.index, None)
        self._wheels(col, p)
        if p.has_hitch:
            self._hitch(col, p)

    # -- widgets -----------------------------------------------------------------------------------------------------------
    def _text(self, parent, fn, owner, color=GREY, font=MONO, width=None):
        lbl = self.tk.Label(parent, text="", justify="left", anchor="w", font=font, fg=color, **({"width": width} if width else {}))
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
        tk.Checkbutton(parent, text=text, variable=var, fg="#7a3a00", font=SMALL, pady=0,
                       command=lambda: flags.__setitem__(name, bool(var.get()))).pack(side="left")
        self.syncs[owner].append(lambda: var.get() != bool(flags.get(name)) and var.set(bool(flags.get(name))))

    def _row(self, box, p, home, edit, label, lo, hi, res, get, put, eff, algo, level, fmt="{:+.2f}"):
        """One actuator row in a level box: label, slider, zero button, then the algorithm's value. The slider is live when the level you took
        over is in `edit`; otherwise it is greyed and shows what this level currently is (eff())."""
        tk = self.tk
        fr = tk.Frame(box)
        fr.pack(fill="x")
        tk.Label(fr, text=label, width=12, anchor="w", font=SMALL).pack(side="left")

        def moved(v):
            if not self._quiet and level() in edit:
                put(float(v))
        sc = tk.Scale(fr, from_=lo, to=hi, resolution=res, orient="horizontal", length=118, width=9, sliderlength=12, font=("TkDefaultFont", 7),
                      command=moved)
        sc.pack(side="left")
        zb = tk.Button(fr, text="0", width=1, font=SMALL, pady=0, command=lambda: level() in edit and (sc.set(0.0 if lo <= 0.0 <= hi else lo), put(float(sc.get()))))
        zb.pack(side="left")
        al = tk.Label(fr, text="", width=11, anchor="w", font=MONO, fg=GREY)
        al.pack(side="left")
        state = {"en": None}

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
                finally:
                    sc.config(state="normal" if en else "disabled")
                    self._quiet = False
            t = "algo " + fmt.format(algo())
            if al.cget("text") != t:
                al.config(text=t)
        upd()
        self.syncs[p.index].append(upd)

    def _pad(self, box, p, level):
        tk, S = self.tk, self.PAD
        cv = tk.Canvas(box, width=S, height=S, bg="#f4f4f4", highlightthickness=1)
        cv.pack(side="left", pady=1)
        cv.create_line(S / 2, 0, S / 2, S, fill="#ccc")
        cv.create_line(0, S / 2, S, S / 2, fill="#ccc")
        knob = cv.create_oval(0, 0, 0, 0, fill="#3070c0")
        vmax = self._vmax()

        def draw():
            en = level() == 3
            x, y = (p.joy if en else p.algo_joy(vmax))
            px, py = S / 2 + x * (S / 2 - self.KNOB), S / 2 - y * (S / 2 - self.KNOB)
            cv.coords(knob, px - self.KNOB, py - self.KNOB, px + self.KNOB, py + self.KNOB)
            cv.config(bg="#fff2cc" if en else "#f4f4f4")
            cv.itemconfig(knob, fill="#3070c0" if en else "#a8b8cc")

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
        side = tk.Frame(box)
        side.pack(side="left", anchor="n")
        self._check(side, "latch", p, "joy_latch", p.index, side="top")
        self._text(side, lambda: "algo fwd {1:+.2f}\n     turn {0:+.2f}".format(*p.algo_joy(vmax)), p.index)

    def _boundary(self, col, p, k, part, level, set_level, flags):
        """The row under level box k: arrow, tick (where the level comes from), the algorithm switches that act on it, and COPY."""
        tk = self.tk
        bd = tk.Frame(col)
        bd.pack(fill="x")
        var = tk.BooleanVar(value=(level() != k))
        tk.Label(bd, text="\u25B2", font=SMALL, fg="#3070c0").pack(side="left")

        def tick():
            if var.get():
                if level() == k:
                    set_level(0)
            else:
                set_level(k)
        tk.Checkbutton(bd, text=BOUNDARY[k], variable=var, command=tick, font=("TkDefaultFont", 8, "bold"), pady=0).pack(side="left")
        for name, label in flags.get(k, ()):
            self._flag(bd, name, label, p.index)
        tk.Button(bd, text="COPY", font=SMALL, pady=0, command=lambda: self.ctl.direct.copy_algo(p.index, part, k, self._vmax())).pack(side="right")
        self.syncs[p.index].append(lambda: var.get() != (level() != k) and var.set(level() != k))

    def _sensor(self, parent, key, label, owner, fn):
        tk = self.tk
        sn = getattr(self.ctl, "sensors", None)
        if sn is None or key not in sn.sw:
            return
        row = tk.Frame(parent)
        row.pack(fill="x")
        tk.Label(row, text=label, font=("TkDefaultFont", 8, "bold"), fg=GREEN).pack(side="left")
        self._check(row, "exist", sn.sw[key], "exist", owner)
        self._check(row, "noise", sn.sw[key], "noise", owner)
        self._text(parent, fn, owner, color=GREEN)

    @staticmethod
    def _ypr(y=None, pch=None, r=None) -> str:
        """Yaw, pitch, roll in fixed columns, '    --' where the sensor has no such axis."""
        f = lambda v: "    --" if v is None else f"{np.degrees(v):+6.1f}"
        return f"{f(y)} {f(pch)} {f(r)}"

    YPR_HEAD = "               yaw  pitch   roll deg"

    def _box(self, col, title):
        tk = self.tk
        fr = tk.LabelFrame(col, text=title, padx=2, pady=0, font=SMALL)
        fr.pack(fill="x")
        return fr

    # -- wheels ------------------------------------------------------------------------------------------------------------
    def _wheels(self, col, p) -> None:
        tk = self.tk
        cfg = self.ctl.direct.cfg
        vmax = self._vmax()
        level = lambda: p.wheel_level
        tk.Label(col, text="WHEELS", font=("TkDefaultFont", 8, "bold"), bg="#dde6f0").pack(fill="x")

        def speeds():
            return p.wheel_speeds_mps(vmax)
        eff2 = lambda i, a: (lambda: speeds()[i] if p.wheel_level == 3 else p.algo.get(a, 0.0))
        b1 = self._box(col, TITLE[1] + "  torque")
        self._row(b1, p, 1, {1}, "left N*m", -WHEEL_TORQUE_MAX_NM, WHEEL_TORQUE_MAX_NM, 0.5, lambda: p.torque_l, lambda v: setattr(p, "torque_l", v),
                  lambda: p.algo.get("torque_l", 0.0), lambda: p.algo.get("torque_l", 0.0), level, "{:+.1f}")
        self._row(b1, p, 1, {1}, "right N*m", -WHEEL_TORQUE_MAX_NM, WHEEL_TORQUE_MAX_NM, 0.5, lambda: p.torque_r, lambda v: setattr(p, "torque_r", v),
                  lambda: p.algo.get("torque_r", 0.0), lambda: p.algo.get("torque_r", 0.0), level, "{:+.1f}")
        self._boundary(col, p, 1, "wheels", level, p.set_wheel_level, WHEEL_FLAGS)
        b2 = self._box(col, TITLE[2] + "  wheel speed")
        self._row(b2, p, 2, {2}, "left m/s", -1.5, 1.5, 0.05, lambda: p.wheel_l, lambda v: setattr(p, "wheel_l", v), eff2(0, "wheel_l_mps"),
                  lambda: p.algo.get("wheel_l_mps", 0.0), level)
        self._row(b2, p, 2, {2}, "right m/s", -1.5, 1.5, 0.05, lambda: p.wheel_r, lambda v: setattr(p, "wheel_r", v), eff2(1, "wheel_r_mps"),
                  lambda: p.algo.get("wheel_r_mps", 0.0), level)

        def measured():
            sb = self.sb
            if sb is None:
                return ""
            r = cfg.wheel_radius_m
            return "measured L {:+.2f} R {:+.2f} m/s".format(float(sb.data.joint(f"j_t{p.index}_l").qvel.item()) * r,
                                                            float(sb.data.joint(f"j_t{p.index}_r").qvel.item()) * r)
        self._text(b2, measured, p.index, color=GREEN)
        self._boundary(col, p, 2, "wheels", level, p.set_wheel_level, WHEEL_FLAGS)
        b3 = self._box(col, TITLE[3] + "  joystick")
        self._pad(b3, p, level)

        def imu():
            c = (self._sv.get("chassis") or {}).get(p.index)
            return "absent" if c is None else f"chassis  yaw     -- pitch {np.degrees(c[0]):+5.1f}  roll    -- deg   rate {np.degrees(c[1]):+5.1f}/s"

        def gnss():
            g = self._sv.get("gnss")
            return "absent" if g is None else f"x {g[0]:.3f} y {g[1]:.3f} m  {g[2]:.2f} m/s  {'fix' if g[3] else 'NO FIX'}"
        if p.index == 1:
            self._sensor(b3, "gnss", "GNSS", p.index, gnss)
        self._sensor(b3, "imu", "IMU", p.index, imu)
        self._boundary(col, p, 3, "wheels", level, p.set_wheel_level, WHEEL_FLAGS)

    # -- hitch -------------------------------------------------------------------------------------------------------------
    def _hitch(self, col, p) -> None:
        tk, cfg = self.tk, self.ctl.direct.cfg
        tk.Label(col, text=f"HITCH {p.index}-{p.index + 1}", font=("TkDefaultFont", 8, "bold"), bg="#dde6f0").pack(fill="x", pady=(6, 0))
        a = p.algo
        level = lambda: p.hitch_level
        lim = cfg.brace_pitch_range_deg
        lev = cfg.brace_lever_m * 1000.0
        r_min, r_max = cfg.rear_bar_range_m
        f_min, f_max = cfg.front_bar_range_m
        rl, rh = cfg.rear_bar_yaw_range_deg
        fl, fh = cfg.front_bar_yaw_range_deg
        driven = p.has_bars and p.bars_driven
        flags = {k: [f for f in v if f[0] not in ("bar_yaw_law", "bar_len_law") or driven] for k, v in HITCH_FLAGS.items()}
        S = "{:+.1f}"

        def E(home, manual, algo):
            """What this row's level currently is: derived from your level when you have taken over a level below it, else the algorithm's."""
            return lambda: manual() if p.hitch_level > home else algo()

        yaws = lambda: p.tube_yaws_deg()
        lens = lambda: p.bar_lengths_m()
        braces = lambda: p.brace_degs(cfg)
        cm_man = lambda: {c: v * 1000.0 for c, v in p.cable_delta_m().items()}
        cm_alg = lambda: a.get("cable_mm", {c: 0.0 for c in ("tl", "tr", "bl", "br")})
        a_yr, a_yf = (lambda: a.get("yaw_rear_deg", 0.0)), (lambda: a.get("yaw_front_deg", 0.0))
        a_lr, a_lf = (lambda: a.get("len_rear", r_max)), (lambda: a.get("len_front", f_max))
        a_br, a_bf = (lambda: a.get("brace_rear_deg", 0.0)), (lambda: a.get("brace_front_deg", 0.0))
        row = lambda box, home, edit, *args, **kw: self._row(box, p, home, edit, *args, level, **kw)

        # ---- L1 actuator
        b1 = self._box(col, TITLE[1])
        if p.two_braces:
            row(b1, 1, {1}, "rear brace mm", -lev * np.sin(np.radians(lim)), lev * np.sin(np.radians(lim)), 1.0, lambda: p.brace_mm,
                lambda v: setattr(p, "brace_mm", v), E(1, lambda: lev * np.sin(np.radians(braces()[0])), lambda: lev * np.sin(np.radians(a_br()))),
                lambda: lev * np.sin(np.radians(a_br())), fmt=S)
            row(b1, 1, {1}, "front brace mm", -lev * np.sin(np.radians(lim)), lev * np.sin(np.radians(lim)), 1.0, lambda: p.brace_front_mm,
                lambda v: setattr(p, "brace_front_mm", v), E(1, lambda: lev * np.sin(np.radians(braces()[1])), lambda: lev * np.sin(np.radians(a_bf()))),
                lambda: lev * np.sin(np.radians(a_bf())), fmt=S)
        if p.has_cables:
            for code, label in (("tl", "cable top port"), ("tr", "cable top stbd"), ("bl", "cable bot port"), ("br", "cable bot stbd")):
                row(b1, 1, {1}, label + " mm", -150.0, 150.0, 1.0, lambda c=code: p.cable_mm[c], lambda v, c=code: p.cable_mm.__setitem__(c, v),
                    E(1, lambda c=code: cm_man()[c], lambda c=code: cm_alg().get(c, 0.0)), lambda c=code: cm_alg().get(c, 0.0), fmt="{:+.0f}")
        if not p.two_braces and not p.has_cables:
            tk.Label(b1, text="-", font=SMALL).pack()

        def loadcells():
            h = (self._sv.get("hitch") or {}).get(p.index)
            c = h.get("loadcell") if h else None
            return "absent" if not c else " ".join(f"{code} {v:6.1f}" for code, v in c) + " N"
        if p.has_cables:
            self._sensor(b1, "loadcell", "load cells", p.index, loadcells)
            self.cable_lbls[p.index] = tk.Label(b1, text="", justify="left", anchor="w", font=MONO, fg="#444")
            self.cable_lbls[p.index].pack(anchor="w")
        self._boundary(col, p, 1, "hitch", level, p.set_hitch_level, flags)

        # ---- L2 geometric
        b2 = self._box(col, TITLE[2])
        if driven:
            row(b2, 2, {2, 1}, "tube yaw rear", rl, rh, 0.5, lambda: p.yaw_rear, lambda v: setattr(p, "yaw_rear", v), E(2, lambda: yaws()[0], a_yr), a_yr, fmt=S)
            row(b2, 2, {2, 1}, "tube yaw front", fl, fh, 0.5, lambda: p.yaw_front, lambda v: setattr(p, "yaw_front", v), E(2, lambda: yaws()[1], a_yf), a_yf, fmt=S)
            row(b2, 2, {2, 1}, "bar rear m", r_min, r_max, 0.01, lambda: p.len_rear, lambda v: setattr(p, "len_rear", v), E(2, lambda: lens()[0], a_lr), a_lr,
                fmt="{:.3f}")
            row(b2, 2, {2, 1}, "bar front m", f_min, f_max, 0.01, lambda: p.len_front, lambda v: setattr(p, "len_front", v), E(2, lambda: lens()[1], a_lf), a_lf,
                fmt="{:.3f}")
        if p.has_brace:
            ed = {2, 1} if not p.two_braces else {2}
            row(b2, 2, ed | ({3} if not p.two_braces else set()), "brace rear deg" if p.two_braces else "brace deg", -lim, lim, 0.5, lambda: p.brace_deg,
                lambda v: setattr(p, "brace_deg", v), E(2, lambda: braces()[0], a_br), a_br, fmt=S)
            if p.two_braces:
                row(b2, 2, {2}, "brace front deg", -lim, lim, 0.5, lambda: p.brace_front_deg, lambda v: setattr(p, "brace_front_deg", v),
                    E(2, lambda: braces()[1], a_bf), a_bf, fmt=S)
        if not driven and not p.has_brace:
            tk.Label(b2, text="-", font=SMALL).pack()
        if p.has_bars and not driven:
            tk.Label(b2, text="length fixed; yaw passive (measured)", font=SMALL, fg=GREY).pack(anchor="w")

        def encoders():
            h = (self._sv.get("hitch") or {}).get(p.index)
            if not h:
                return "absent"
            y = lambda k: h.get(k)
            lines = [self.YPR_HEAD,
                     "rear bar    " + self._ypr(y("yaw_rear"), y("pitch_rear"), None),
                     "front bar   " + self._ypr(y("yaw_front"), y("pitch_front"), None),
                     "centre      " + self._ypr(None, None, y("roll"))]
            return "\n".join(lines) if any(k in h for k in ("yaw_rear", "yaw_front", "pitch_rear", "pitch_front", "roll")) else "absent"

        def ir():
            h = (self._sv.get("hitch") or {}).get(p.index)
            v = h.get("ir") if h else None
            return "absent" if v is None else "hitch       " + self._ypr(*v)
        self._sensor(b2, "enc", "hinge encoders", p.index, encoders)
        self._sensor(b2, "ir", "IR camera", p.index, ir)
        self._boundary(col, p, 2, "hitch", level, p.set_hitch_level, flags)

        # ---- L3 combined
        b3 = self._box(col, TITLE[3])
        if driven:
            row(b3, 3, {3}, "total yaw", rl + fl, rh + fh, 0.5, lambda: p.yaw_total, lambda v: setattr(p, "yaw_total", v),
                E(3, lambda: sum(yaws()), lambda: a_yr() + a_yf()), lambda: a_yr() + a_yf(), fmt=S)
            row(b3, 3, {3}, "both bars m", r_min, r_max, 0.01, lambda: p.len_rear, lambda v: setattr(p, "len_rear", v),
                E(3, lambda: 0.5 * sum(lens()), lambda: 0.5 * (a_lr() + a_lf())), lambda: 0.5 * (a_lr() + a_lf()), fmt="{:.3f}")
        if p.two_braces:
            row(b3, 3, {3}, "both braces deg", -lim, lim, 0.5, lambda: p.brace_deg, lambda v: setattr(p, "brace_deg", v),
                E(3, lambda: 0.5 * sum(braces()), lambda: 0.5 * (a_br() + a_bf())), lambda: 0.5 * (a_br() + a_bf()), fmt=S)
        if p.has_cables:
            mv = tk.StringVar(value=p.cable_mode)
            tk.OptionMenu(b3, mv, *CABLE_MODES, command=lambda m: p.set_cable_mode(m)).pack(anchor="w")
            names = ("top mm", "bottom mm", "yaw mm") if p.cable_mode == CABLE_MODES[0] else ("port mm", "starboard mm", "pitch mm")

            def combo(i):
                cm = cm_alg()
                if not cm:
                    return 0.0
                if p.cable_mode == CABLE_MODES[0]:
                    return (0.5 * (cm["tl"] + cm["tr"]), 0.5 * (cm["bl"] + cm["br"]), 0.5 * (cm["tl"] - cm["tr"]))[i]
                return (0.5 * (cm["tl"] + cm["bl"]), 0.5 * (cm["tr"] + cm["br"]), 0.5 * (cm["tl"] - cm["bl"]))[i]
            for i, n in enumerate(names):
                row(b3, 3, {3, 2}, n, -150.0, 150.0, 1.0, lambda i=i: p.combo_mm[i], lambda v, i=i: p.combo_mm.__setitem__(i, v),
                    lambda i=i: p.combo_mm[i] if p.hitch_level > 3 else combo(i), lambda i=i: combo(i), fmt="{:+.0f}")
        if not driven and not p.two_braces and not p.has_cables:
            tk.Label(b3, text="-", font=SMALL).pack()
        self._boundary(col, p, 3, "hitch", level, p.set_hitch_level, flags)
