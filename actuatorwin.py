"""Actuators window for the manual sandbox: one column per chassis with its wheels and the hitch behind it (state and mapping: directstate.py).

Tick 'Direct' on a column's wheels or hitch to take them over from the controller's laws; the combine boxes merge actuators into fewer controls
(two wheels -> one joystick, bar lengths, tube yaws, four cables -> three). The last chassis has no hitch behind it, so only wheels."""
from __future__ import annotations

import numpy as np

from directstate import BRACE_MODES, CABLE_MODES, WHEEL_MODES, WHEEL_TORQUE_MAX_NM


class ActuatorWindow:
    PAD, KNOB = 120, 7

    def __init__(self, parent, ctl, sandbox, tk):
        self.tk = tk
        self.visible = True
        self.win = tk.Toplevel(parent)
        self.win.title("AGV actuators: one column per chassis (wheels + the hitch behind it)")
        self.win.geometry("1240x640")
        self.win.protocol("WM_DELETE_WINDOW", lambda: self.set_visible(False))
        self.ctl, self.sb = ctl, sandbox
        self._build()

    def set_visible(self, on: bool) -> None:
        self.visible = bool(on)
        (self.win.deiconify if on else self.win.withdraw)()

    def rebind(self, ctl, sandbox) -> None:
        self.ctl, self.sb = ctl, sandbox
        self._build()

    def _sig(self, p):
        return (p.wheels_combined, p.len_combined, p.yaw_combined, p.cables_combined, p.cable_mode, p.brace_combined, p.brace_mode, p.wheel_mode)

    def refresh(self) -> None:
        """Called every frame: redraw widgets whose state was changed elsewhere (the tablet), and update the live cable readout."""
        for p in self.ctl.direct.panels:
            if self.sigs.get(p.index) != self._sig(p):
                self._fill(p)                           # a combine box or cable mode changed from outside: the layout differs
            else:
                for fn in self.syncs.get(p.index, ()):
                    fn()
        self._cable_readout()

    def _a5_readout(self, j: int) -> str:
        """A5 measured pose of hitch j: the two yaw hinges, the centre roll, and each brace's angle and stroke against its command."""
        import math
        sb = self.sb
        cfg, d = sb.cfg, sb.data
        deg = lambda v: f"{math.degrees(v):+6.1f}"
        yr, yf = (float(d.joint(n).qpos.item()) for n in (f"yaw_rear_{j}", f"yaw_front_{j + 1}"))
        roll = float(d.joint(f"roll_front_{j + 1}").qpos.item())
        lines = [f"measured yaw: rear {deg(yr)}  front {deg(yf)}  sum {deg(yr + yf)} deg   centre roll {deg(roll)} deg",
                 "brace      measured  command   stroke(meas)  stroke(cmd)"]
        for name, joint, act in (("rear ", f"pitch_rear_{j}", f"act_pitch_rear_{j}"), ("front", f"pitch_front_{j + 1}", f"act_pitch_front_{j + 1}")):
            q = float(d.joint(joint).qpos.item())
            c = float(d.actuator(act).ctrl.item())
            lines.append(f"  {name}  {deg(q)} deg {deg(c)} deg  {cfg.brace_lever_m * 1000 * math.sin(q):+8.1f} mm {cfg.brace_lever_m * 1000 * math.sin(c):+8.1f} mm")
        return "\n".join(lines)

    def _cable_readout(self) -> None:
        """Per hitch: the measured pose (ball yaw/pitch/roll, tube yaws, bar lengths) and, for each cable, the JUST-TIGHT length for that pose
        (trailer_cable_len, the same geometry the controller sizes cables with), how far the commanded length is from it (+ = slack by geometry),
        the real tendon slack (commanded minus actual length) and the tension."""
        sb = self.sb
        if sb is None or not self.cable_lbls:
            return
        try:
            from bar_geometry import ball_ypr_from_joints, trailer_cable_len
            cfg, d = sb.cfg, sb.data
            r_max, f_max = cfg.rear_bar_range_m[1], cfg.front_bar_range_m[1]
            for j, lbl in self.cable_lbls.items():
                if cfg.chassis_type == "A5":
                    lbl.config(text=self._a5_readout(j))
                    continue
                yaw, pit, rol = ball_ypr_from_joints(cfg, d, j)
                psi_r = float(d.joint(f"yaw_rear_{j}").qpos.item())
                psi_f = float(d.joint(f"yaw_front_{j + 1}").qpos.item())
                r = r_max - float(d.joint(f"slide_rear_{j}").qpos.item()) if f"slide_rear_{j}" in sb.joints else r_max
                f = f_max - float(d.joint(f"slide_front_{j + 1}").qpos.item()) if f"slide_front_{j + 1}" in sb.joints else f_max
                deg = lambda v: f"{__import__('math').degrees(v):+5.1f}"
                lines = [f"measured: ball y {deg(yaw)} p {deg(pit)} r {deg(rol)} deg | tubes {deg(psi_r)} {deg(psi_f)} deg | bars {r:.3f} {f:.3f} m",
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

    # -- layout ----------------------------------------------------------------------------------------------------------
    def _build(self) -> None:
        tk = self.tk
        for w in self.win.winfo_children():
            w.destroy()
        top = tk.Frame(self.win)
        top.pack(fill="x", padx=6, pady=3)
        tk.Button(top, text="All back to the laws", command=self._all_off).pack(side="left")
        tk.Label(top, text="  Direct commands override the controller for that chassis's wheels / hitch. Cable sliders are mm from the neutral length (+ = longer).",
                 fg="#555").pack(side="left")
        outer = tk.Frame(self.win)
        outer.pack(fill="both", expand=True)
        cv = tk.Canvas(outer, highlightthickness=0)
        hs = tk.Scrollbar(outer, orient="horizontal", command=cv.xview)
        cv.configure(xscrollcommand=hs.set)
        hs.pack(side="bottom", fill="x")
        cv.pack(side="left", fill="both", expand=True)
        self.body = tk.Frame(cv)
        cv.create_window((0, 0), window=self.body, anchor="nw")
        self.body.bind("<Configure>", lambda e: cv.configure(scrollregion=cv.bbox("all")))
        self.cols = {}
        self.cable_lbls = {}
        self.syncs = {}
        self.sigs = {}
        for p in self.ctl.direct.panels:
            col = tk.LabelFrame(self.body, text=f"Chassis {p.index}" + (f" + hitch {p.index}-{p.index + 1}" if p.has_hitch else " (last: wheels only)"), padx=4, pady=2)
            col.pack(side="left", fill="y", padx=4, pady=4, anchor="n")
            self.cols[p.index] = col
            self._fill(p)

    def _all_off(self) -> None:
        for p in self.ctl.direct.panels:
            p.wheels_on = p.hitch_on = False
        self._build()

    def _clear(self, col) -> None:
        for w in col.winfo_children():
            w.destroy()

    def _fill(self, p) -> None:
        col = self.cols[p.index]
        self._clear(col)
        self.syncs[p.index] = []
        self.sigs[p.index] = self._sig(p)
        self.cable_lbls.pop(p.index, None)
        self._wheels(col, p)
        if p.has_hitch:
            self._hitch(col, p)

    # -- widgets ---------------------------------------------------------------------------------------------------------
    def _check(self, parent, text, obj, attr, rebuild=None):
        tk = self.tk
        var = tk.BooleanVar(value=bool(getattr(obj, attr)))

        def cb():
            setattr(obj, attr, bool(var.get()))
            if rebuild:
                self._fill(rebuild)
        tk.Checkbutton(parent, text=text, variable=var, command=cb).pack(anchor="w")
        self.syncs[obj.index].append(lambda: var.get() != bool(getattr(obj, attr)) and var.set(bool(getattr(obj, attr))))

    def _slider(self, parent, text, obj, attr, lo, hi, res, key=None):
        tk = self.tk
        fr = tk.Frame(parent)
        fr.pack(fill="x")
        tk.Label(fr, text=text, width=15, anchor="w").pack(side="left")

        def get():
            return getattr(obj, attr)[key] if key is not None else getattr(obj, attr)

        def put(v):
            if key is not None:
                getattr(obj, attr)[key] = float(v)
            else:
                setattr(obj, attr, float(v))
        sc = tk.Scale(fr, from_=lo, to=hi, resolution=res, orient="horizontal", length=170, command=put)
        sc.set(get())
        sc.pack(side="left")
        tk.Button(fr, text="0", width=2, command=lambda: sc.set(0.0 if lo <= 0.0 <= hi else lo)).pack(side="left")
        self.syncs[obj.index].append(lambda: abs(float(sc.get()) - float(get())) > res / 2 and sc.set(get()))

    def _pad(self, parent, p):
        tk, S = self.tk, self.PAD
        cv = tk.Canvas(parent, width=S, height=S, bg="#f4f4f4", highlightthickness=1)
        cv.pack(pady=2)
        cv.create_line(S / 2, 0, S / 2, S, fill="#ccc")
        cv.create_line(0, S / 2, S, S / 2, fill="#ccc")
        knob = cv.create_oval(0, 0, 0, 0, fill="#3070c0")

        def draw():
            x, y = S / 2 + p.joy[0] * (S / 2 - self.KNOB), S / 2 - p.joy[1] * (S / 2 - self.KNOB)
            cv.coords(knob, x - self.KNOB, y - self.KNOB, x + self.KNOB, y + self.KNOB)

        def move(e):
            half = S / 2 - self.KNOB
            p.joy[0] = max(-1.0, min(1.0, (e.x - S / 2) / half))
            p.joy[1] = max(-1.0, min(1.0, (S / 2 - e.y) / half))
            draw()

        def release(_):
            if not p.joy_latch:                 # latched: the stick stays where it was left
                p.joy[0] = p.joy[1] = 0.0
            draw()
        cv.bind("<Button-1>", move)
        cv.bind("<B1-Motion>", move)
        cv.bind("<ButtonRelease-1>", release)
        draw()
        self.syncs[p.index].append(draw)
        tk.Label(parent, text="up = forward, right = turn right", fg="#666", font=("TkDefaultFont", 8)).pack()

    def _wheels(self, col, p) -> None:
        tk = self.tk
        fr = tk.LabelFrame(col, text="Wheels", padx=3)
        fr.pack(fill="x", pady=2)
        self._check(fr, "Direct (override the wheel law)", p, "wheels_on")
        self._check(fr, "Combine two wheels into a joystick", p, "wheels_combined", rebuild=p)
        self._check(fr, "Latch the stick (keeps its deflection on release)", p, "joy_latch")
        wm = tk.StringVar(value=p.wheel_mode)
        tk.OptionMenu(fr, wm, *WHEEL_MODES, command=lambda m: (setattr(p, "wheel_mode", m), self._fill(p))).pack(anchor="w")
        if p.wheel_mode == WHEEL_MODES[0]:
            tk.Label(fr, text="torque: a force at the wheel whatever its speed", fg="#666", font=("TkDefaultFont", 8)).pack(anchor="w")
        vmax = 1.5
        if p.wheels_combined:
            self._pad(fr, p)
        elif p.wheel_mode == WHEEL_MODES[0]:
            self._slider(fr, "left wheel N*m", p, "torque_l", -WHEEL_TORQUE_MAX_NM, WHEEL_TORQUE_MAX_NM, 0.5)
            self._slider(fr, "right wheel N*m", p, "torque_r", -WHEEL_TORQUE_MAX_NM, WHEEL_TORQUE_MAX_NM, 0.5)
        else:
            self._slider(fr, "left wheel m/s", p, "wheel_l", -vmax, vmax, 0.05)
            self._slider(fr, "right wheel m/s", p, "wheel_r", -vmax, vmax, 0.05)

    def _hitch(self, col, p) -> None:
        tk, cfg = self.tk, self.ctl.direct.cfg
        fr = tk.LabelFrame(col, text=f"Hitch {p.index}-{p.index + 1}", padx=3)
        fr.pack(fill="x", pady=2)
        self._check(fr, "Direct (override the bar, yaw and cable laws)", p, "hitch_on")
        if p.has_bars and p.bars_driven:
            r_min, r_max = cfg.rear_bar_range_m
            f_min, f_max = cfg.front_bar_range_m
            tk.Label(fr, text="Drawbar length (dbl)", font=("TkDefaultFont", 9, "bold")).pack(anchor="w")
            self._check(fr, "Combine rear + front", p, "len_combined", rebuild=p)
            self._slider(fr, "rear bar m" if not p.len_combined else "both bars m", p, "len_rear", r_min, r_max, 0.01)
            if not p.len_combined:
                self._slider(fr, "front bar m", p, "len_front", f_min, f_max, 0.01)
            tk.Label(fr, text="Drawbar yaw (dby)", font=("TkDefaultFont", 9, "bold")).pack(anchor="w")
            self._check(fr, "Combine rear + front tube", p, "yaw_combined", rebuild=p)
            rl, rh = cfg.rear_bar_yaw_range_deg
            fl, fh = cfg.front_bar_yaw_range_deg
            if p.yaw_combined:
                self._slider(fr, "total yaw deg", p, "yaw_total", rl + fl, rh + fh, 0.5)
            else:
                self._slider(fr, "rear tube deg", p, "yaw_rear", rl, rh, 0.5)
                self._slider(fr, "front tube deg", p, "yaw_front", fl, fh, 0.5)
        if p.has_bars and p.has_brace:
            tk.Label(fr, text="Pitch brace", font=("TkDefaultFont", 9, "bold")).pack(anchor="w")
            lim = cfg.brace_pitch_range_deg
            if p.two_braces:
                self._check(fr, "Combine rear + front brace", p, "brace_combined", rebuild=p)
                mv = tk.StringVar(value=p.brace_mode)
                tk.OptionMenu(fr, mv, *BRACE_MODES, command=lambda m: (setattr(p, "brace_mode", m), self._fill(p))).pack(anchor="w")
                if p.brace_mode == BRACE_MODES[0]:
                    mm = cfg.brace_lever_m * 1000.0 * float(np.sin(np.radians(lim)))
                    self._slider(fr, "both braces mm" if p.brace_combined else "rear brace mm", p, "brace_mm", -mm, mm, 1.0)
                    if not p.brace_combined:
                        self._slider(fr, "front brace mm", p, "brace_front_mm", -mm, mm, 1.0)
                else:
                    self._slider(fr, "both braces deg" if p.brace_combined else "rear brace deg", p, "brace_deg", -lim, lim, 0.5)
                    if not p.brace_combined:
                        self._slider(fr, "front brace deg", p, "brace_front_deg", -lim, lim, 0.5)
                self.cable_lbls[p.index] = tk.Label(fr, text="", justify="left", anchor="w", font=("Courier", 8), fg="#444")
                self.cable_lbls[p.index].pack(anchor="w")
            else:
                self._slider(fr, "brace pitch deg", p, "brace_deg", -lim, lim, 0.5)
        if p.has_bars and not p.bars_driven:
            tk.Label(fr, text="Length fixed; yaw passive (measured below)", fg="#666", font=("TkDefaultFont", 8)).pack(anchor="w")
        if p.has_cables:
            tk.Label(fr, text="Cables (mm from neutral)", font=("TkDefaultFont", 9, "bold")).pack(anchor="w")
            self.cable_lbls[p.index] = tk.Label(fr, text="", justify="left", anchor="w", font=("Courier", 8), fg="#444")
            self.cable_lbls[p.index].pack(anchor="w")
            self._check(fr, "Combine four cables into three", p, "cables_combined", rebuild=p)
            if p.cables_combined:
                mv = tk.StringVar(value=p.cable_mode)
                menu = tk.OptionMenu(fr, mv, *CABLE_MODES, command=lambda m: (p.set_cable_mode(m), self._fill(p)))
                menu.pack(anchor="w")
                names = ("top", "bottom", "yaw (+ port, - stbd)") if p.cable_mode == CABLE_MODES[0] else ("port", "starboard", "pitch (+ top, - bottom)")
                for k, n in enumerate(names):
                    self._slider(fr, n, p, "combo_mm", -150.0, 150.0, 1.0, key=k)
            else:
                for code, label in (("tl", "top port"), ("tr", "top stbd"), ("bl", "bottom port"), ("br", "bottom stbd")):
                    self._slider(fr, label, p, "cable_mm", -150.0, 150.0, 1.0, key=code)
