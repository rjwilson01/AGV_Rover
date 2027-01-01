"""Pop-out Tk control window for the --view sandbox (algorithm switches, set-points, live readout).

Keys work while this window has focus and auto-repeat when held (Windows/macOS/Linux Tk all deliver repeated key presses);
the +/- buttons also repeat while the mouse button is held. The simulation loop calls update() every frame (no mainloop,
so there are no threads). Closing the window just hides it; the viewer keeps running.
"""
from __future__ import annotations

import sys

import manual as M

KEYSYMS = {
    "Up": M.KEY_UP, "Down": M.KEY_DOWN, "Left": M.KEY_LEFT, "Right": M.KEY_RIGHT,
    "Prior": M.KEY_PAGE_UP, "Next": M.KEY_PAGE_DOWN, "BackSpace": M.KEY_BACKSPACE,
    "r": M.KEY_R, "R": M.KEY_R, "space": M.KEY_SPACE, "j": M.KEY_J, "J": M.KEY_J, "l": M.KEY_L, "L": M.KEY_L,
    "plus": M.KEY_UP, "equal": M.KEY_UP, "KP_Add": M.KEY_UP,
    "minus": M.KEY_DOWN, "KP_Subtract": M.KEY_DOWN,
}
REPEAT_FIRST_MS, REPEAT_MS, REFRESH_S = 350, 60, 0.1
PAD_PX = 200                                       # joystick pad: a square this many pixels across (stick range = the whole square)
KNOB_R = 9


def _shown_outside(toplevel) -> bool:
    """Windows only: is this Tk window on screen although Tk hid it? A window-layout tool (make view runs one) can show a withdrawn
    window; it would then accept clicks but never be refreshed, so its controls stay greyed."""
    if sys.platform != "win32" or toplevel is None:
        return False
    try:
        import ctypes
        return bool(ctypes.windll.user32.IsWindowVisible(int(toplevel.wm_frame(), 16)))
    except Exception:
        return False


class ControlWindow:
    def __init__(self, ctl, tk_module=None, sandbox=None, session=None, on_change=None, show=(True, True, True), on_record=None):
        if tk_module is None:
            import tkinter as tk_module            # may raise ImportError: the caller falls back to the viewer text panel
        self.tk = tk_module
        tk = self.tk
        self.ctl = ctl
        self.sandbox = sandbox
        self.session = session
        self.on_change = on_change or (lambda: None)
        self.on_record = on_record
        self.reload_requested = False
        self.alive = True
        self.visible = True
        self._pending = set()          # window names asked for from the viewer's key callback (another thread): shown in update()
        self._after_id = None
        self._last_refresh = 0.0
        from remote_bridge import TabletRemoteBridge
        try:
            self.remote = TabletRemoteBridge(port=9999)
        except OSError:
            self.remote = None
        self._remote_left_active = False
        self._tab_mem: dict = {}                   # tabletmap scratch (which sliders were applied, which wheels it holds)
        self._remote_right_target = "plate1"   # "plate1", "plate2", or "hitch1"



        self.root = tk.Tk()
        self.root.title("AGV manual sandbox")
        self.root.protocol("WM_DELETE_WINDOW", self._close)       # closing only hides; F1..F4 in the viewer (or the boxes) bring it back
        self.root.bind("<KeyPress>", self._on_key)

        # --- algorithm switches (left) and steering / joystick / lead (right)
        top = tk.Frame(self.root)
        top.pack(fill="x", padx=6, pady=4)
        sw = tk.LabelFrame(top, text="Algorithms (checked = the controller's output is used, unchecked = your set-point)")
        self._build_steering(top)
        self.flag_vars = {}
        for name, _, label, _ in M.FLAGS:
            var = tk.BooleanVar(value=ctl.flags[name])
            self.flag_vars[name] = var
            if sandbox is None:                       # in the sandbox they live in the Actuators window, beside the level they act on
                tk.Checkbutton(sw, text=label, variable=var, anchor="w",
                               command=lambda n=name: self._set_flag(n)).pack(fill="x")
        if sandbox is None:
            sw.pack(side="left", fill="both", expand=True)

        # --- sub-windows and model reload
        wf = tk.LabelFrame(self.root, text="Windows")
        wf.pack(fill="x", padx=6, pady=2)
        self.sub = {}
        self.sub_vars = {}
        self.forces = self.configwin = self.paramwin = self.levelswin = self.plateswin = self.actwin = self.hitchwin = self.posewin = None
        has_levels = bool(sandbox is not None and hasattr(sandbox.controller, "measured_world") and getattr(sandbox.cfg, "control_levels", False))
        self._want = dict(zip(("forces", "config", "params", "levels", "plates", "actuators", "hitch", "pose"), tuple(show) + (has_levels, True, False,
                                                                                          *(2 * (getattr(sandbox and sandbox.cfg, "chassis_type", "") == "A5",)))))
        for key, label in (("forces", "Forces"), ("config", "Config files"), ("params", "Parameters"), ("levels", "Levels (L1-L4)"), ("plates", "Plates"), ("actuators", "Actuators"), ("hitch", "Hitch (graphical)"), ("pose", "Pose (graphical)")):
            var = tk.BooleanVar(value=bool(self._want[key]))
            self.sub_vars[key] = var
            tk.Checkbutton(wf, text=label, variable=var, command=lambda k=key: self._toggle_sub(k)).pack(side="left")
        self.pause_var = tk.BooleanVar(value=bool(ctl.pause_on_compression))
        tk.Checkbutton(wf, text="Pause on compression", variable=self.pause_var,
                       command=lambda: setattr(self.ctl, "pause_on_compression", bool(self.pause_var.get()))).pack(side="left", padx=8)
        tk.Button(wf, text="Show all", command=self.show_all).pack(side="left", padx=4)
        if on_record is not None:
            self.record_var = tk.BooleanVar(value=False)
            tk.Checkbutton(wf, text="Record telemetry", variable=self.record_var, command=self._toggle_record).pack(side="left", padx=8)
            self.record_lbl = tk.Label(wf, text="", fg="#005a00")
            self.record_lbl.pack(side="left")
        self.reload_btn = tk.Button(wf, text="Reload XML", command=self.request_reload)
        self.reload_btn.pack(side="right", padx=4)
        self.reload_lbl = tk.Label(wf, text="", fg="#b00000")
        self.reload_lbl.pack(side="right")

        # --- viewer speed (settings, also in the toml [viewer]): physics steps per frame and redraw rate
        sf = tk.LabelFrame(self.root, text="Speed (the simulation runs at about N x real time: see the readout)")
        sf.pack(fill="x", padx=6, pady=2)
        tk.Label(sf, text="physics steps per frame (0 = auto)").pack(side="left")
        self.steps_var = tk.StringVar(value=str(ctl.steps_per_frame))
        sp1 = tk.Spinbox(sf, from_=0, to=200, width=4, textvariable=self.steps_var, command=self._set_speed)
        sp1.pack(side="left", padx=2)
        tk.Label(sf, text="auto cap").pack(side="left", padx=(8, 0))
        self.cap_var = tk.StringVar(value=str(ctl.max_steps_per_frame))
        sp2 = tk.Spinbox(sf, from_=1, to=200, width=4, textvariable=self.cap_var, command=self._set_speed)
        sp2.pack(side="left", padx=2)
        tk.Label(sf, text="redraw Hz (0 = every frame)").pack(side="left", padx=(8, 0))
        self.hz_var = tk.StringVar(value=f"{ctl.ui_hz:g}")
        sp3 = tk.Spinbox(sf, from_=0, to=120, increment=5, width=5, textvariable=self.hz_var, command=self._set_speed)
        sp3.pack(side="left", padx=2)
        for w in (sp1, sp2, sp3):
            w.bind("<Return>", lambda _e: self._set_speed())
            w.bind("<FocusOut>", lambda _e: self._set_speed())
        self.speed_lbl = tk.Label(sf, text="", fg="#005a00")
        self.speed_lbl.pack(side="left", padx=8)

        # --- set-points
        self.sp = tk.LabelFrame(self.root, text="Set-points (click a row or use Left/Right; Up/Down or +/- change it, hold to repeat; in joystick mode the arrows move the stick)")
        self.sp.pack(fill="x", padx=6, pady=4)
        self.rows = []
        self._build_setpoints()
        self._build_rest(sandbox)

    def _build_steering(self, parent) -> None:
        """Steering mode, the lead (front or caboose) and the joystick pad."""
        tk = self.tk
        st = tk.LabelFrame(parent, text="Steering and lead")
        st.pack(side="right", fill="y", padx=(6, 0))
        row = tk.Frame(st)
        row.pack(fill="x")
        self.steer_var = tk.StringVar(value=self.ctl.steer_mode)
        for value, label in (("setpoints", "Set-points"), ("joystick", "Joystick (J)")):
            tk.Radiobutton(row, text=label, variable=self.steer_var, value=value, command=self._set_steer).pack(side="left")
        row2 = tk.Frame(st)
        row2.pack(fill="x", pady=2)
        self.lead_lbl = tk.Label(row2, text="", anchor="w", font=("TkDefaultFont", 9, "bold"))
        self.lead_lbl.pack(side="left")
        tk.Button(row2, text="Swap lead (L)", command=self._swap_lead).pack(side="right")
        self.pad = tk.Canvas(st, width=PAD_PX, height=PAD_PX, bg="#f4f4f0", highlightthickness=1, highlightbackground="#888")
        self.pad.pack(padx=4, pady=2)
        c = PAD_PX / 2.0
        self.pad.create_line(c, 4, c, PAD_PX - 4, fill="#bbb")
        self.pad.create_line(4, c, PAD_PX - 4, c, fill="#bbb")
        self.pad.create_text(c, 8, text="forward", fill="#888", font=("TkDefaultFont", 8))
        self.pad.create_text(c, PAD_PX - 8, text="reverse", fill="#888", font=("TkDefaultFont", 8))
        self.pad.create_text(18, c - 8, text="left", fill="#888", font=("TkDefaultFont", 8))
        self.pad.create_text(PAD_PX - 20, c - 8, text="right", fill="#888", font=("TkDefaultFont", 8))
        self.knob = self.pad.create_oval(c - KNOB_R, c - KNOB_R, c + KNOB_R, c + KNOB_R, fill="#c0392b", outline="#7b241c")
        self.pad.bind("<ButtonPress-1>", self._pad_mouse)
        self.pad.bind("<B1-Motion>", self._pad_mouse)
        self.pad.bind("<ButtonRelease-1>", self._pad_release)
        row3 = tk.Frame(st)
        row3.pack(fill="x")
        self.latch_var = tk.BooleanVar(value=bool(self.ctl.joy_latch))
        tk.Checkbutton(row3, text="Latch", variable=self.latch_var, command=self._set_latch).pack(side="left")
        tk.Button(row3, text="Stop (centre)", command=self._pad_centre).pack(side="right")
        self.joy_lbl = tk.Label(st, text="", anchor="w", font=("Courier", 9))
        self.joy_lbl.pack(fill="x")

    def _poll_remote(self) -> None:
        if self.remote is None:
            return
        self.remote.poll()
        if not self.remote.connected:
            return

        # 1. Sync checkboxes (toggles) from tablet -> ctl / Tk
        t = self.remote.toggles
        if "latch" in t and bool(self.ctl.joy_latch) != t["latch"]:
            self.latch_var.set(t["latch"])
            self._set_latch()
        if "paused" in t and bool(self.ctl.paused) != t["paused"]:
            self.ctl.paused = t["paused"]
        if "record" in t and hasattr(self, "record_var") and bool(self.record_var.get()) != t["record"]:
            self.record_var.set(t["record"])
            self._toggle_record()
        for flag_name in ("wheel_law", "bar_len_law", "bar_yaw_law", "ball_hold_ir"):
            if flag_name in t and bool(self.ctl.flags.get(flag_name)) != t[flag_name]:
                self.flag_vars[flag_name].set(t[flag_name])
                self._set_flag(flag_name)
        if "right_target" in self.remote.toggles:
            pass

        # 2. One-shot buttons from tablet
        while self.remote.pending_actions:
            act = self.remote.pending_actions.pop(0)
            if act == "swap_lead":
                self._swap_lead()
            elif act == "stop":
                self._pad_centre()
            elif act == "reload_xml":
                self.request_reload()
            elif act == "level_all" and self.plateswin is not None:
                self.plateswin._level_all()
            elif act == "direct_off":
                import tabletmap
                tabletmap.laws_back_on(self.ctl)
            elif act.startswith("target_plate") and act[len("target_plate"):].isdigit():
                self._remote_right_target = "plate" + act[len("target_plate"):]          # any chassis number
            elif act == "target_hitch1":
                self._remote_right_target = "hitch1"

        # 3. Left stick -> Steering & Drive joystick. The panel-layout page (panels.json) sends pads and sliders; the older page, left / right / heights.
        panels = self.remote.pads is not None or self.remote.sliders is not None
        if panels:
            import tabletmap
            drive = tabletmap.apply(self.ctl, self.remote.pads, self.remote.sliders, self._tab_mem)
            lx, ly = drive if drive is not None else (0.0, 0.0)
        else:
            lx, ly = self.remote.left
        if abs(lx) > 1e-3 or abs(ly) > 1e-3:
            if self.ctl.steer_mode != "joystick":
                self.ctl.set_steer_mode("joystick")
                self.steer_var.set("joystick")
            self.ctl.set_joystick(lx, ly)
            self._remote_left_active = True
        elif self._remote_left_active:
            self.ctl.release_joystick()
            self._remote_left_active = False

        # 4. Right stick -> Plate 1 / Plate 2 / Hitch 1 pitch & roll set-points
        rx, ry = self.remote.right if not panels else (0.0, 0.0)
        if abs(rx) > 1e-3 or abs(ry) > 1e-3:
            tgt = self._remote_right_target
            if tgt.startswith("plate") and any(p.key == f"{tgt}_roll" for p in self.ctl.params):
                self._set_param(f"{tgt}_roll", -rx * 20.0)
                self._set_param(f"{tgt}_pitch", ry * 20.0)
            elif tgt == "hitch1":
                self._set_param("h1_roll", -rx * 30.0)
                self._set_param("h1_pitch", ry * 30.0)
        # 6. Actuators page: direct wheel / bar / cable commands (sent only when the page changed them)
        if self.remote.direct is not None:
            for key, msg in self.remote.direct.items():
                try:
                    self.ctl.direct.set_remote(int(key), msg)
                except (TypeError, ValueError):
                    pass
            self.remote.direct = None
            if self.actwin is not None:
                self.actwin.rebind(self.ctl, self.actwin.sb)       # redraw the Tk sliders from the new state
        # 5. Plate height sliders -> plate1_height, plate2_height (0 .. [viewer] plate_height_max_m)
        if self.remote.heights and not panels:
            for idx, h_val in enumerate(self.remote.heights, start=1):
                key = f"plate{idx}_height"
                if any(p.key == key for p in self.ctl.params):
                    self._set_param(key, h_val)

    def _set_param(self, key: str, val: float) -> None:
        for p in self.ctl.params:
            if p.key == key:
                p.value = float(min(max(val, p.lo), p.hi))
                break

    # -- steering ---------------------------------------------------------------------------------------------------
    def _set_steer(self) -> None:
        self.ctl.set_steer_mode(self.steer_var.get())
        self.refresh(force=True)

    def _swap_lead(self) -> None:
        self.ctl.toggle_swap()
        self.refresh(force=True)

    def _set_latch(self) -> None:
        self.ctl.joy_latch = bool(self.latch_var.get())
        if not self.ctl.joy_latch:
            self.ctl.centre_joystick()
        self.refresh(force=True)

    def _pad_mouse(self, event) -> None:
        if self.ctl.steer_mode != "joystick":                  # grabbing the stick switches to it (the stick starts centred)
            self.ctl.set_steer_mode("joystick")
            self.steer_var.set("joystick")
        c = PAD_PX / 2.0
        self.ctl.set_joystick((event.x - c) / (c - KNOB_R), (c - event.y) / (c - KNOB_R))
        self.refresh(force=True)

    def _pad_release(self, _event) -> None:
        self.ctl.release_joystick()
        self.refresh(force=True)

    def _pad_centre(self) -> None:
        self.ctl.centre_joystick()
        self.refresh(force=True)

    def _refresh_steering(self) -> None:
        ctl = self.ctl
        ctl.sync_stick()
        if self.steer_var.get() != ctl.steer_mode:
            self.steer_var.set(ctl.steer_mode)
        if bool(self.latch_var.get()) != ctl.joy_latch:
            self.latch_var.set(ctl.joy_latch)
        self.lead_lbl.config(text="Lead: " + ctl.lead_label(), fg="#b35900" if ctl.swapped else "#000000")
        c, span = PAD_PX / 2.0, PAD_PX / 2.0 - KNOB_R
        x, y = c + ctl.joy[0] * span, c - ctl.joy[1] * span
        self.pad.coords(self.knob, x - KNOB_R, y - KNOB_R, x + KNOB_R, y + KNOB_R)
        live = ctl.steer_mode == "joystick"
        self.pad.config(bg="#f4f4f0" if live else "#dcdcdc")
        v, k = ctl.lead_command()
        self.joy_lbl.config(text=f"v {v:+.2f} m/s   curvature {k:+.3f} /m" + ("" if live else "  (set-points)"))

    def _build_setpoints(self) -> None:
        tk, ctl, sp = self.tk, self.ctl, self.sp
        for w in sp.winfo_children():
            w.destroy()
        self.rows = []
        for i, p in enumerate(ctl.params):
            name = tk.Label(sp, text=p.label, anchor="w", width=38)
            name.grid(row=i, column=0, sticky="w")
            val = tk.Label(sp, text="", anchor="e", width=52, font=("Courier", 10))
            val.grid(row=i, column=1)
            btn_m = tk.Button(sp, text=" - ", width=3)
            btn_p = tk.Button(sp, text=" + ", width=3)
            btn_m.grid(row=i, column=2)
            btn_p.grid(row=i, column=3)
            for w in (name, val):
                w.bind("<Button-1>", lambda e, k=i: self._select(k))
            self._hold(btn_m, i, -1)
            self._hold(btn_p, i, +1)
            self.rows.append((name, val))

    def _build_rest(self, sandbox) -> None:
        tk, ctl = self.tk, self.ctl
        # --- actions
        bar = tk.Frame(self.root)
        bar.pack(fill="x", padx=6)
        tk.Button(bar, text="Zero selected (Backspace)", command=lambda: self._key(M.KEY_BACKSPACE)).pack(side="left")
        tk.Button(bar, text="Reset all (R)", command=lambda: self._key(M.KEY_R)).pack(side="left")
        self.pause_btn = tk.Button(bar, text="Pause physics (Space)", command=lambda: self._key(M.KEY_SPACE))
        self.pause_btn.pack(side="left")
        tk.Button(bar, text="Step bigger (PgUp)", command=lambda: self._key(M.KEY_PAGE_UP)).pack(side="left")
        tk.Button(bar, text="Step smaller (PgDn)", command=lambda: self._key(M.KEY_PAGE_DOWN)).pack(side="left")
        tk.Button(bar, text="Report issue...", fg="#a00000", command=self._bug_report).pack(side="right")
        tk.Button(bar, text="Issues...", command=self._issue_list).pack(side="right", padx=4)

        # --- live readout
        self.text = tk.Text(self.root, height=22, width=100, font=("Courier", 9))
        self.text.pack(fill="both", expand=True, padx=6, pady=4)
        if sandbox is not None:
            self.forces = ForceWindow(self.root, sandbox, tk)
        if self.session is not None:
            self.configwin = ConfigWindow(self.root, self.session, tk, self._changed)
            self.paramwin = ParamWindow(self.root, self.session, tk, self._changed, self.request_reload)
        if sandbox is not None and hasattr(sandbox.controller, "measured_world"):
            self.levelswin = LevelsWindow(self.root, sandbox, ctl, tk)
        self.plateswin = PlatesWindow(self.root, ctl, self.session, tk, self._changed, self.request_reload, sandbox)
        if sandbox is not None:
            from actuatorwin import ActuatorWindow
            self.actwin = ActuatorWindow(self.root, ctl, sandbox, tk, on_tune=self._tune, on_flag=self._flag_to_param)
            from hitchwin import HitchWindow
            self.hitchwin = HitchWindow(self.root, ctl, sandbox, tk)
            from posewin import PoseWindow
            self.posewin = PoseWindow(self.root, ctl, sandbox, tk)
        self.sub = {"forces": self.forces, "config": self.configwin, "params": self.paramwin, "levels": self.levelswin, "plates": self.plateswin,
                    "actuators": self.actwin, "hitch": self.hitchwin, "pose": self.posewin}
        for key, w in self.sub.items():
            if w is not None:
                w.set_visible(bool(self._want[key]))
        self.update_reload_state()
        self.refresh(force=True)

    # -- sub-windows / reload ------------------------------------------------------------------------------------------
    def _set_speed(self) -> None:
        try:
            self.ctl.steps_per_frame = max(int(float(self.steps_var.get())), 0)
            self.ctl.max_steps_per_frame = max(int(float(self.cap_var.get())), 1)
            self.ctl.ui_hz = max(float(self.hz_var.get()), 0.0)
        except ValueError:
            pass

    def _toggle_sub(self, key: str) -> None:
        w = self.sub.get(key)
        if w is not None:
            w.set_visible(bool(self.sub_vars[key].get()))

    def _changed(self) -> None:
        """A file was (de)selected or a parameter edited: apply what can be applied live, update the warnings."""
        self.on_change()
        self.update_reload_state()
        self.refresh(force=True)

    def update_reload_state(self) -> None:
        if self.session is None:
            return
        try:
            need, names = self.session.reload_needed()
        except Exception as exc:                                # a half-typed value must never kill the window
            self.reload_lbl.config(text=f"(cannot check: {exc})")
            return
        bad = self.session.validate() if need else ""
        if bad:
            self.reload_lbl.config(text=f"CANNOT RELOAD - {bad}")
            self.reload_btn.config(bg="#ff6b6b")
        elif need:
            shown = ", ".join(names[:3]) + (" ..." if len(names) > 3 else "")
            self.reload_lbl.config(text=f"MODEL OUT OF DATE ({len(names)} changed: {shown}) - press Reload XML")
            self.reload_btn.config(bg="#ffb3b3")
        else:
            self.reload_lbl.config(text="")
            self.reload_btn.config(bg=self.root.cget("bg"))
        for w in (self.configwin, self.paramwin):
            if w is not None:
                w.refresh(force=True)

    def start_recording(self) -> None:
        if hasattr(self, "record_var"):
            self.record_var.set(True)
            self._toggle_record()

    def _toggle_record(self) -> None:
        try:
            msg = self.on_record(bool(self.record_var.get()))
        except Exception as exc:
            self.record_var.set(False)
            msg = f"recording failed: {exc}"
        self.record_lbl.config(text=msg)

    def request_reload(self) -> None:
        bad = self.session.validate() if self.session is not None else ""
        if bad:                                          # refuse instead of crashing the viewer
            self.reload_lbl.config(text=f"CANNOT RELOAD - {bad}")
            return
        self.reload_requested = True

    # hide / show (nothing is ever destroyed, so a closed window can always be brought back)
    def set_main_visible(self, on: bool) -> None:
        self.visible = bool(on)
        (self.root.deiconify if on else self.root.withdraw)()
        if on:
            self.root.lift()

    def show_all(self) -> None:
        self.set_main_visible(True)
        for key, w in self.sub.items():
            if w is not None:
                w.set_visible(True)
                self.sub_vars[key].set(True)

    def request_show(self, name: str) -> None:
        """Thread-safe: ask for 'main', 'forces', 'config', 'params' or 'all' to be shown (handled on the next update())."""
        self._pending.add(name)

    def _handle_pending(self) -> None:
        while self._pending:
            name = self._pending.pop()
            if name in ("main", "all"):
                self.set_main_visible(True)
            if name == "all":
                self.show_all()
            w = self.sub.get(name)
            if w is not None:
                w.set_visible(True)
                self.sub_vars[name].set(True)

    def take_reload(self) -> bool:
        r, self.reload_requested = self.reload_requested, False
        return r

    def rebind(self, ctl, sandbox) -> None:
        """After an XML reload: new set-point list and a new simulation behind the same windows."""
        self.ctl, self.sandbox = ctl, sandbox
        self.pause_var.set(ctl.pause_on_compression)
        self.steer_var.set(ctl.steer_mode)
        self.latch_var.set(ctl.joy_latch)
        self.steps_var.set(str(ctl.steps_per_frame))
        self.cap_var.set(str(ctl.max_steps_per_frame))
        self.hz_var.set(f"{ctl.ui_hz:g}")
        for name, var in self.flag_vars.items():
            var.set(ctl.flags[name])
        self._build_setpoints()
        if self.forces is not None:
            self.forces.rebind(sandbox)
        if self.levelswin is not None:
            self.levelswin.rebind(sandbox, ctl)
        if self.plateswin is not None:
            self.plateswin.rebind(ctl, sandbox)
        if self.actwin is not None:
            self.actwin.rebind(ctl, sandbox)
        if self.hitchwin is not None:
            self.hitchwin.rebind(ctl, sandbox)
        if self.posewin is not None:
            self.posewin.rebind(ctl, sandbox)
        for w in (self.configwin, self.paramwin):
            if w is not None:
                w.refresh(force=True)
        self.refresh(force=True)

    # -- input ----------------------------------------------------------------------------------------------------
    def _on_key(self, event) -> None:
        try:
            if event.widget.winfo_class() in ("Spinbox", "Entry"):       # typing a number must not move the set-points
                return
        except Exception:
            pass
        code = KEYSYMS.get(getattr(event, "keysym", ""))
        if code is not None:
            self._key(code)

    def _key(self, code: int) -> None:
        self.ctl.key(code)
        self.refresh(force=True)

    def _select(self, i: int) -> None:
        self.ctl.sel = i
        self.refresh(force=True)

    def _issue_list(self) -> None:
        """The list of issue files, with an editor for their fields and text."""
        from issuewin import IssueWindow
        win = getattr(self, "issuewin", None)
        if win is not None and win.alive():
            win.show()
        else:
            self.issuewin = IssueWindow(self.root, self.tk, on_new=self._bug_report)

    def _bug_report(self) -> None:
        """Ask what went wrong, then save it with the state of the simulator as issues/<time>.md (the state is read now, not when you save)."""
        import bugreport
        from pathlib import Path
        tk = self.tk
        try:
            readout = self.text.get("1.0", "end")
        except Exception:
            readout = ""
        state = {"ctl": self.ctl, "sandbox": self.sandbox, "session": self.session, "readout": readout}
        try:                                                      # capture now: the text is built from this moment's state
            frozen = bugreport.collect("@@NOTE@@", **state)
        except Exception as exc:
            frozen = f"@@NOTE@@\n\n(state could not be read: {exc})"
        win = tk.Toplevel(self.root)
        win.title("Report an issue")
        tk.Label(win, text="What happened, and what did you expect? (the settings, switches, levels and readout are added for you)",
                 anchor="w").pack(fill="x", padx=6, pady=4)
        box = tk.Text(win, height=8, width=80)
        box.pack(padx=6)
        import issuestore
        who = tk.Frame(win)
        who.pack(fill="x", padx=6, pady=2)
        kind = tk.StringVar(master=win, value="bug")
        priority = tk.StringVar(master=win, value="medium")
        owner = tk.StringVar(master=win, value=issuestore.git_user())
        tk.Label(who, text="Type").pack(side="left")
        tk.OptionMenu(who, kind, *issuestore.TYPES).pack(side="left")
        tk.Label(who, text="Priority").pack(side="left", padx=(8, 0))
        tk.OptionMenu(who, priority, *issuestore.PRIORITIES).pack(side="left")
        tk.Label(who, text="Owner").pack(side="left", padx=(8, 0))
        tk.Entry(who, textvariable=owner, width=20).pack(side="left")
        msg = tk.Label(win, text="", anchor="w", fg="#005a00")
        msg.pack(fill="x", padx=6)
        files: list = []                                          # [(name, bytes)] screenshots and files to save beside the report
        att = tk.Label(win, text="no screenshots attached", anchor="w", fg="#555555")
        att.pack(fill="x", padx=6)

        def added(name, data):
            files.append((name, data))
            att.config(text=f"{len(files)} attached: " + ", ".join(n for n, _ in files))

        def png_bytes(img):
            import io
            buf = io.BytesIO()
            img.save(buf, "PNG")
            return buf.getvalue()

        def grab_screen():
            try:
                from PIL import ImageGrab
            except ImportError:
                msg.config(text="needs Pillow: pip install pillow (or use Paste / Attach file)", fg="#b00000")
                return
            win.withdraw()                                        # keep this dialog out of the picture

            def snap():
                try:
                    added("screen.png", png_bytes(ImageGrab.grab(all_screens=True)))
                except Exception as exc:
                    msg.config(text=f"screen grab failed: {exc}", fg="#b00000")
                win.deiconify()
            win.after(400, snap)

        def paste():
            try:
                from PIL import ImageGrab
                img = ImageGrab.grabclipboard()
            except Exception as exc:
                msg.config(text=f"cannot read the clipboard: {exc} (needs Pillow; Windows or macOS)", fg="#b00000")
                return
            if img is None:
                msg.config(text="the clipboard holds no picture: take one with the Snipping Tool first", fg="#b00000")
            elif isinstance(img, list):                           # files copied in Explorer
                for f in img:
                    try:
                        added(Path(f).name, Path(f).read_bytes())
                    except Exception as exc:
                        msg.config(text=f"{f}: {exc}", fg="#b00000")
            else:
                added("clipboard.png", png_bytes(img))

        def attach():
            from tkinter import filedialog
            for f in filedialog.askopenfilenames(parent=win, title="Attach screenshots or files"):
                added(Path(f).name, Path(f).read_bytes())
        row = tk.Frame(win)
        row.pack(fill="x", padx=6)
        tk.Button(row, text="Grab screen", command=grab_screen).pack(side="left")
        tk.Button(row, text="Paste screenshot from clipboard", command=paste).pack(side="left", padx=4)
        tk.Button(row, text="Attach file...", command=attach).pack(side="left")

        def save():
            note = box.get("1.0", "end").strip()
            first = (note.splitlines() or ["(no note)"])[0][:80]
            text = frozen.replace("# Bug: @@NOTE@@", f"# Bug: {first or '(no note)'}", 1).replace("@@NOTE@@", note or "(no note)")
            path = bugreport.save_with_files(text, files, priority=priority.get(), owner=owner.get().strip(), kind=kind.get())
            listing = getattr(self, "issuewin", None)
            if listing is not None and listing.alive():
                listing.refresh()
            msg.config(text=f"saved {path.name} (+{len(files)} file(s)) in the issues folder - commit and push it so Claude can read it", fg="#005a00")
        tk.Button(win, text="Save report", command=save).pack(side="left", padx=6, pady=6)
        tk.Button(win, text="Close", command=win.destroy).pack(side="right", padx=6, pady=6)

    def _tune(self, name) -> None:
        """The Actuators window's tune buttons: open the Parameters window as one small panel with this algorithm's description
        and only its constants."""
        if self.paramwin is None:
            return
        from algodocs import DOCS, TUNE
        title, text, eq = DOCS.get(name, (name, "", []))
        self.paramwin.set_visible(True)
        self.paramwin.show_tune(title, text, eq, TUNE[name])
        if "params" in self.sub_vars:
            self.sub_vars["params"].set(True)

    def _flag_to_param(self, name: str, value: bool) -> None:
        """An algorithm tick in the Actuators window also sets the config parameter it mirrors, so the Parameters window agrees."""
        if self.session is None:
            return
        from config import migrate_key
        from manual import FLAGS
        field = next((f for n, _, _, f in FLAGS if n == name), None)
        if field is None or name == "ball_hold_ir":            # ball_hold_ir starts off (manual) whatever the config says
            return
        path = tuple(migrate_key("controller." + field).split("."))
        try:
            # The flag already took effect live, so only the stored setting needs the new value. Do NOT run the full _changed() chain
            # (it reloads the whole config several times: a pause of seconds). Refresh the Parameters window once, later, if it is open.
            self.session.set_linked(path, bool(value))
        except Exception:
            return
        pw = self.paramwin
        if pw is not None:
            pw.stale = True
            if pw.visible and not getattr(pw, "_refresh_queued", False):
                pw._refresh_queued = True
                self.root.after(300, pw.refresh_if_stale)

    def _set_flag(self, name: str) -> None:
        self.ctl.flags[name] = bool(self.flag_vars[name].get())

    def _hold(self, button, i: int, direction: int) -> None:
        """Press: act once, then repeat while the mouse button is held."""
        def tick():
            self.ctl.sel = i
            self.ctl.params[i].nudge(direction)
            self.refresh(force=True)
            self._after_id = self.root.after(REPEAT_MS, tick)

        def press(_e):
            self.ctl.sel = i
            self.ctl.params[i].nudge(direction)
            self.refresh(force=True)
            self._after_id = self.root.after(REPEAT_FIRST_MS, tick)

        def release(_e):
            if self._after_id is not None:
                self.root.after_cancel(self._after_id)
                self._after_id = None

        button.bind("<ButtonPress-1>", press)
        button.bind("<ButtonRelease-1>", release)

    def _close(self) -> None:
        self.set_main_visible(False)

    # -- display --------------------------------------------------------------------------------------------------
    def refresh(self, force: bool = False, now: float | None = None) -> None:
        if not self.alive:
            return
        import time
        now = time.time() if now is None else now
        if not force and now - self._last_refresh < REFRESH_S:
            return
        self._last_refresh = now
        for name, var in self.flag_vars.items():          # keep the boxes in step with any other change
            if var.get() != self.ctl.flags[name]:
                var.set(self.ctl.flags[name])
        for i, (p, (name, val)) in enumerate(zip(self.ctl.params, self.rows)):
            sel = i == self.ctl.sel
            name.config(bg="#ffe9a8" if sel else self.root.cget("bg"), text=("> " if sel else "  ") + p.label)
            val.config(text=f"{p.value:+8.3f} {p.unit}   step {p.step * p.scale:g}   [{p.lo:g}..{p.hi:g}]",
                       bg="#ffe9a8" if sel else self.root.cget("bg"))
        self._refresh_steering()
        rtf = getattr(self.ctl, "rtf", None)
        self.speed_lbl.config(text=(f"now {rtf:.2f}x real time, {self.ctl.steps_now} steps/frame" if rtf else ""))
        self.pause_btn.config(text="Resume physics (Space)" if self.ctl.paused else "Pause physics (Space)")
        if self.pause_var.get() != self.ctl.pause_on_compression:
            self.pause_var.set(self.ctl.pause_on_compression)
        self.text.delete("1.0", "end")
        self.text.insert("1.0", self.ctl.readout or "(readout appears once the simulation is running)")
        for w in self.sub.values():                       # a hidden window that something else put on screen: adopt it
            if w is not None and not w.visible and _shown_outside(getattr(w, "win", None)):
                w.set_visible(True)
        for key, w in self.sub.items():                   # keep the tick boxes in step with windows closed by their X
            if w is not None and bool(self.sub_vars[key].get()) != w.visible:
                self.sub_vars[key].set(w.visible)
        if self.forces is not None and self.forces.visible:
            self.forces.refresh()
        if self.levelswin is not None and self.levelswin.visible:
            self.levelswin.refresh()
        if self.plateswin is not None and self.plateswin.visible:
            self.plateswin.refresh()
        if self.actwin is not None and self.actwin.visible:
            self.actwin.refresh()
        if self.hitchwin is not None and self.hitchwin.visible:
            self.hitchwin.refresh()
        if self.posewin is not None and self.posewin.visible:
            self.posewin.refresh()

    def update(self) -> bool:
        """Call every frame. False once the window has been closed."""
        if not self.alive:
            return False
        try:
            self._poll_remote()
            self._handle_pending()
            self.refresh()
            self.root.update()
        except Exception:
            import traceback
            traceback.print_exc()                      # say why the pop-out windows are about to stop updating
            self.alive = False
        return self.alive


class ForceWindow:
    """Second window: the live force diagram of one hitch (see forceview.py). Buttons pick the hitch, tare the resting
    cable sum, and change the arrow scale."""

    def __init__(self, parent, sandbox, tk_module):
        tk = tk_module
        self.sb = sandbox
        self.hitch = 1
        self.scale = 0.25
        self.w, self.h = 760, 440
        self.win = tk.Toplevel(parent)
        self.win.title("AGV hitch forces (live)")
        bar = tk.Frame(self.win)
        bar.pack(fill="x")
        self.n_hitches = max(sandbox.cfg.num_trailers - 1, 1)
        for j in range(1, self.n_hitches + 1):
            tk.Button(bar, text=f"Hitch {j}", command=lambda jj=j: self.select(jj)).pack(side="left")
        tk.Button(bar, text="Tare resting tension", command=self.sb.tare).pack(side="left", padx=8)
        tk.Button(bar, text="Arrows x2", command=lambda: self.zoom(2.0)).pack(side="left")
        tk.Button(bar, text="Arrows /2", command=lambda: self.zoom(0.5)).pack(side="left")
        self.canvas = tk.Canvas(self.win, width=self.w, height=self.h, bg="white")
        self.canvas.pack(fill="both", expand=True)
        self._last = 0.0
        self.visible = True
        self.win.protocol("WM_DELETE_WINDOW", lambda: self.set_visible(False))
        self.bar = bar

    def set_visible(self, on: bool) -> None:
        self.visible = bool(on)
        (self.win.deiconify if on else self.win.withdraw)()

    def rebind(self, sandbox) -> None:
        self.sb = sandbox
        self.n_hitches = max(sandbox.cfg.num_trailers - 1, 1)
        self.hitch = min(self.hitch, self.n_hitches)

    def select(self, j: int) -> None:
        self.hitch = j
        self.refresh(force=True)

    def zoom(self, f: float) -> None:
        self.scale = max(0.01, min(5.0, self.scale * f))
        self.refresh(force=True)

    def refresh(self, force: bool = False) -> None:
        import time
        from forceview import draw_forces
        now = time.time()
        if not force and now - self._last < REFRESH_S:
            return
        self._last = now
        try:
            snap = self.sb.force_snapshot(self.hitch)
            draw_forces(self.canvas, snap, self.scale, self.w, self.h)
        except Exception:
            pass


class LevelsWindow:
    """Layered-control window (A2): level 1 and 2 on one top-down chart, with measured chassis, error lines, level 3 wheel commands
    and the level 4 bars and ball. Tick 'Set poses myself' to drag the desired chassis poses (see levelview.py); the controller then
    drives the wheels (L3, with pose-error correction) and bars (L4) to YOUR poses. Untick: the controller's own poses again.
    The chart follows the train (tick 'Follow') unless you pan (drag empty space) or zoom (wheel, buttons)."""

    def __init__(self, parent, sandbox, ctl, tk_module):
        import levelview as LV
        tk = tk_module
        self.tk, self.LV = tk, LV
        self.sb, self.ctl = sandbox, ctl
        self.view = LV.View(860, 420)
        self._last = 0.0
        self._drag = None
        self._pan = None
        self.visible = True
        self.win = tk.Toplevel(parent)
        self.win.title("AGV levels: path, desired poses, wheels, bars")
        self.win.geometry("900x700")
        self.win.protocol("WM_DELETE_WINDOW", lambda: self.set_visible(False))
        bar = tk.Frame(self.win)
        bar.pack(fill="x")
        self.manual_var = tk.BooleanVar(value=bool(ctl.level_manual))
        tk.Checkbutton(bar, text="Set poses myself (drag)", variable=self.manual_var, command=self._toggle_manual).pack(side="left")
        tk.Button(bar, text="Reset to controller", command=self._reset).pack(side="left", padx=4)
        tk.Button(bar, text="Clear trail", command=self._clear_trail).pack(side="left")
        self.follow_var = tk.BooleanVar(value=True)
        tk.Checkbutton(bar, text="Follow (auto mode)", variable=self.follow_var).pack(side="left", padx=4)
        tk.Button(bar, text="Fit", command=self._fit).pack(side="left")
        tk.Button(bar, text="Zoom +", command=lambda: self._zoom(1.25)).pack(side="left")
        tk.Button(bar, text="Zoom -", command=lambda: self._zoom(0.8)).pack(side="left")
        tk.Label(bar, text="  drag empty space = pan, wheel = zoom", fg="#666").pack(side="left")
        # the numbers at the bottom first, so the chart gets the rest of the window and the text always keeps its scroll bars
        tf = tk.Frame(self.win)
        tf.pack(side="bottom", fill="x")
        self.text = tk.Text(tf, height=9, width=100, font=("Courier", 9), wrap="none")
        ys = tk.Scrollbar(tf, orient="vertical", command=self.text.yview)
        xs = tk.Scrollbar(tf, orient="horizontal", command=self.text.xview)
        self.text.configure(yscrollcommand=ys.set, xscrollcommand=xs.set)
        xs.pack(side="bottom", fill="x")
        ys.pack(side="right", fill="y")
        self.text.pack(side="left", fill="x", expand=True)
        self.canvas = tk.Canvas(self.win, width=self.view.w, height=self.view.h, bg="white")
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Configure>", self._resized)
        self.canvas.bind("<ButtonPress-1>", self._press)
        self.canvas.bind("<B1-Motion>", self._motion)
        self.canvas.bind("<ButtonRelease-1>", self._release)
        self.canvas.bind("<MouseWheel>", lambda e: self._zoom(1.15 if e.delta > 0 else 1 / 1.15))
        self.canvas.bind("<Button-4>", lambda e: self._zoom(1.15))
        self.canvas.bind("<Button-5>", lambda e: self._zoom(1 / 1.15))

    def set_visible(self, on: bool) -> None:
        self.visible = bool(on)
        (self.win.deiconify if on else self.win.withdraw)()

    def rebind(self, sandbox, ctl) -> None:
        self.sb, self.ctl = sandbox, ctl
        self.manual_var.set(bool(ctl.level_manual))
        self.follow_var.set(True)

    def _resized(self, e) -> None:
        self.view.w, self.view.h = max(int(e.width), 100), max(int(e.height), 100)

    def _lev(self):
        return getattr(self.sb.controller, "last_levels", None)

    def _dims(self):
        cfg = self.sb.cfg
        return float(cfg.chassis_half_len_m), float(cfg.chassis_half_width_m)

    def _points(self, lev):
        hl, _ = self._dims()
        pts = [(p[0] + sx * hl, p[1] + sy * hl) for p in lev["poses"] for sx in (-1, 1) for sy in (-1, 1)]
        pts += [(x, y) for x, y, _ in lev.get("trail", [])]
        pts += [(p[0], p[1]) for p in (lev.get("measured") or [])]
        return pts

    def _toggle_manual(self) -> None:
        if self.manual_var.get():
            lev = self._lev()
            if not lev:
                self.manual_var.set(False)
                return
            self.ctl.level_poses = [tuple(p) for p in lev["poses"]]          # start where the controller has them
            self.ctl.level_manual = True
        else:
            self.ctl.level_manual, self.ctl.level_poses = False, None
        self.refresh(force=True)

    def _reset(self) -> None:
        lev = self._lev()
        if lev and self.ctl.level_manual:
            self.ctl.level_poses = [tuple(p) for p in lev["auto_poses"]]
        self.refresh(force=True)

    def _clear_trail(self) -> None:
        """Forget the lead's trail (the physics goes on): the followers' desired poses start straight behind the lead again."""
        self.sb.reset_controller()
        self.refresh(force=True)

    def _fit(self) -> None:
        lev = self._lev()
        if lev:
            self.view.fit(self._points(lev))
        self.refresh(force=True)

    def _follow(self, lev) -> None:
        """Keep the whole train on screen without jitter: refit only when something leaves the window or the picture got small."""
        if not self.follow_var.get() or self.ctl.level_manual or self._drag is not None or self._pan is not None:
            return
        pts = self._points(lev)
        v = self.view
        out = any(not (30 < v.to_px(x, y)[0] < v.w - 30 and 30 < v.to_px(x, y)[1] < v.h - 30) for x, y in pts)
        probe = self.LV.View(v.w, v.h)
        probe.fit(pts)
        if out or probe.s > 1.5 * v.s:
            v.s, v.ox, v.oy = probe.s, probe.ox, probe.oy

    def _zoom(self, f: float) -> None:
        self.follow_var.set(False)
        self.view.zoom(f)
        self.refresh(force=True)

    def _press(self, e) -> None:
        lev = self._lev()
        self._drag = self._pan = None
        if self.ctl.level_manual and lev and self.ctl.level_poses:
            self._drag = self.LV.hit_test(self.view, self.ctl.level_poses, self._dims()[0], e.x, e.y)
        if self._drag is None:
            self._pan = (e.x, e.y)

    def _motion(self, e) -> None:
        if self._pan is not None:
            self.view.ox += e.x - self._pan[0]
            self.view.oy += e.y - self._pan[1]
            self._pan = (e.x, e.y)
            self.follow_var.set(False)
            self.refresh(force=True)
            return
        if self._drag is None or not self.ctl.level_poses:
            return
        mx, my = self.view.to_m(e.x, e.y)
        self.ctl.level_poses = self.LV.drag_pose(self.ctl.level_poses, self._drag[0], self._drag[1], mx, my)
        self.refresh(force=True)

    def _release(self, _e) -> None:
        self._drag = self._pan = None

    def refresh(self, force: bool = False) -> None:
        import time
        now = time.time()
        if not force and now - self._last < REFRESH_S:
            return
        self._last = now
        if self.manual_var.get() != bool(self.ctl.level_manual):             # e.g. cleared by Swap lead or Reset all
            self.manual_var.set(bool(self.ctl.level_manual))
        lev = self._lev()
        try:
            if lev:
                self._follow(lev)
            balls = self.sb.levels_measured_balls() if hasattr(self.sb, "levels_measured_balls") else None
            hl, hw = self._dims()
            if lev and self.ctl.level_manual and self.ctl.level_poses:      # draw the poses as you hold them, this very frame
                lev = dict(lev, poses=list(self.ctl.level_poses))
            self.LV.draw(self.canvas, self.view, lev, hl, hw, balls)
            first = self.text.yview()[0]
            xfirst = self.text.xview()[0]
            self.text.delete("1.0", "end")
            self.text.insert("1.0", self.LV.levels_text(lev))
            self.text.yview_moveto(first)
            self.text.xview_moveto(xfirst)
        except Exception:
            pass


class _SubWindow:
    """Toplevel that hides instead of closing; the control window's check boxes show it again."""

    def _init_window(self, parent, tk, title: str, geometry: str):
        self.tk = tk
        self.visible = True
        self.win = tk.Toplevel(parent)
        self.win.title(title)
        self.win.geometry(geometry)
        self.win.protocol("WM_DELETE_WINDOW", lambda: self.set_visible(False))

    def set_visible(self, on: bool) -> None:
        self.visible = bool(on)
        (self.win.deiconify if on else self.win.withdraw)()


class PlatesWindow(_SubWindow):
    """Test-rig control: one panel per chassis plate. The pad is the plate's stick (right = right side up, up = nose up, the plate
    follows at 'plate speed'; it stays where you leave it, 'Level' brings it back), the slider is the plate height, and the figures
    are the set-point and the plate's actual angle. The rig itself ([viewer] plates) needs a model reload: the tick box sets it."""
    PAD, KNOB, LIM = 170, 8, 20.0

    def __init__(self, parent, ctl, session, tk, on_change, on_reload, sandbox):
        self._init_window(parent, tk, "AGV test rig: plates (pitch, roll, height)", "720x420")
        self.ctl, self.session, self.on_change, self.on_reload, self.sb = ctl, session, on_change, on_reload, sandbox
        self._build()

    def rebind(self, ctl, sandbox) -> None:
        self.ctl, self.sb = ctl, sandbox
        self._build()

    def _has(self) -> bool:
        return any(p.key == "plate1_roll" for p in self.ctl.params)

    def _build(self) -> None:
        tk = self.tk
        for w in self.win.winfo_children():
            w.destroy()
        top = tk.Frame(self.win)
        top.pack(fill="x", padx=6, pady=4)
        try:
            on = bool(self.session.cfg().view_plates) if self.session is not None else self._has()
        except Exception:
            on = self._has()
        self.rig_var = tk.BooleanVar(value=on)
        tk.Checkbutton(top, text="Rig on (plates under the chassis; reloads the model)", variable=self.rig_var, command=self._toggle_rig).pack(side="left")
        self.cols = []
        if not self._has():
            tk.Label(self.win, text="The rig is off in this model: tick the box above (it reloads the model with the plates).", fg="#b35900").pack(pady=20)
            return
        self.rate_lbl = tk.Label(top, text="")
        self.rate_lbl.pack(side="left", padx=10)
        for txt, d in (("plate speed -", -1), ("+", +1)):
            tk.Button(top, text=txt, command=lambda d=d: self._bump("plate_rate", d)).pack(side="left")
        tk.Button(top, text="Level all", command=self._level_all).pack(side="right")
        body = tk.Frame(self.win)
        body.pack(fill="both", expand=True, padx=6)
        n = self.ctl.cfg.num_trailers
        for i in range(1, n + 1):
            f = tk.LabelFrame(body, text=f"plate {i}" + (" (front)" if i == 1 else " (caboose)" if i == n else ""))
            f.pack(side="left", fill="both", expand=True, padx=3)
            pad = tk.Canvas(f, width=self.PAD, height=self.PAD, bg="#f4f4f0", highlightthickness=1, highlightbackground="#888")
            pad.grid(row=0, column=0, padx=4, pady=4)
            c = self.PAD / 2
            pad.create_line(c, 0, c, self.PAD, fill="#bbb")
            pad.create_line(0, c, self.PAD, c, fill="#bbb")
            pad.create_text(c, 8, text="nose up", fill="#888", font=("Helvetica", 8))
            pad.create_text(c, self.PAD - 8, text="nose down", fill="#888", font=("Helvetica", 8))
            pad.create_text(28, c - 8, text="left up", fill="#888", font=("Helvetica", 8))
            pad.create_text(self.PAD - 30, c - 8, text="right up", fill="#888", font=("Helvetica", 8))
            ghost = pad.create_oval(0, 0, 0, 0, outline="#2a7", width=2)          # where the plate actually is
            knob = pad.create_oval(0, 0, 0, 0, fill="#c0392b", outline="#7b241c")
            for ev in ("<Button-1>", "<B1-Motion>"):
                pad.bind(ev, lambda e, i=i: self._pad(i, e))
            h = tk.Scale(f, from_=float(self.sb.cfg.view_plate_height_max_m), to=0.0, resolution=0.01, length=self.PAD, label="height m", orient="vertical",
                         command=lambda v, i=i: self._set_h(i, v))
            h.grid(row=0, column=1, padx=4)
            h.set(self.ctl.get(f"plate{i}_height"))
            lbl = tk.Label(f, text="", font=("Courier", 9), justify="left")
            lbl.grid(row=1, column=0, columnspan=2, sticky="w")
            tk.Button(f, text="Level", command=lambda i=i: self._level(i)).grid(row=2, column=0, sticky="w", padx=4, pady=2)
            self.cols.append((pad, knob, ghost, h, lbl))
        self.refresh()

    def _toggle_rig(self) -> None:
        if self.session is None:
            return
        self.session.set_value(("viewer", "plates"), bool(self.rig_var.get()))
        self.on_change()
        self.on_reload()

    def _set(self, key: str, v: float) -> None:
        p = next(p for p in self.ctl.params if p.key == key)
        p.value = float(min(max(v, p.lo), p.hi))

    def _bump(self, key: str, d: int) -> None:
        p = next(p for p in self.ctl.params if p.key == key)
        self._set(key, p.value + d * p.step)

    def _pad(self, i: int, e) -> None:
        c = self.PAD / 2
        span = c - self.KNOB
        x, y = max(-1.0, min(1.0, (e.x - c) / span)), max(-1.0, min(1.0, (c - e.y) / span))
        self._set(f"plate{i}_roll", -x * self.LIM)        # roll + = left side up, so the pad's right edge is negative roll
        self._set(f"plate{i}_pitch", y * self.LIM)
        self.refresh()

    def _set_h(self, i: int, v) -> None:
        self._set(f"plate{i}_height", float(v))

    def _level(self, i: int) -> None:
        self._set(f"plate{i}_roll", 0.0)
        self._set(f"plate{i}_pitch", 0.0)
        self.refresh()

    def _level_all(self) -> None:
        for i in range(1, len(self.cols) + 1):
            self._level(i)

    def _dot(self, pad, item, roll: float, pitch: float) -> None:
        c, span = self.PAD / 2, self.PAD / 2 - self.KNOB
        x, y = c - roll / self.LIM * span, c - pitch / self.LIM * span
        r = self.KNOB
        pad.coords(item, x - r, y - r, x + r, y + r)

    def refresh(self, force: bool = False) -> None:
        if not self.cols:
            return
        self.rate_lbl.config(text=f"plate speed {self.ctl.get('plate_rate'):g} deg/s")
        ang = getattr(self.sb, "_plate_ang", None) or []
        hs = getattr(self.sb, "_plate_h", None) or []
        for i, (pad, knob, ghost, h, lbl) in enumerate(self.cols, start=1):
            r, p, z = self.ctl.get(f"plate{i}_roll"), self.ctl.get(f"plate{i}_pitch"), self.ctl.get(f"plate{i}_height")
            self._dot(pad, knob, r, p)
            a = ang[i - 1] if i <= len(ang) else (0.0, 0.0)
            self._dot(pad, ghost, a[0], a[1])
            if abs(float(h.get()) - z) > 1e-6:                 # moved by something else (Reset all, a key): keep the slider in step
                h.set(z)
            az = hs[i - 1] if i <= len(hs) else z
            lbl.config(text=f"set  roll {r:+5.1f}  pitch {p:+5.1f}  h {z:.3f}\nnow  roll {a[0]:+5.1f}  pitch {a[1]:+5.1f}  h {az:.3f}")


class ConfigWindow(_SubWindow):
    """Which config files are loaded, and in what order (the LAST one wins where two set the same parameter)."""

    def __init__(self, parent, session, tk, on_change):
        self._init_window(parent, tk, "AGV config files", "760x620+40+40")
        self.session, self.on_change = session, on_change
        self.info = tk.Label(self.win, anchor="w", justify="left", wraplength=720)
        self.info.pack(fill="x", padx=6, pady=4)
        self.list_frame = tk.LabelFrame(self.win, text="Test files (tick to load; order = precedence, later wins)")
        self.list_frame.pack(fill="x", padx=6, pady=4)
        self.conflict_text = tk.Text(self.win, height=10, width=90, font=("Courier", 9))
        self.conflict_text.pack(fill="both", expand=True, padx=6, pady=4)
        bar = tk.Frame(self.win)
        bar.pack(fill="x", padx=6, pady=4)
        tk.Label(bar, text="Save current setup as configs/test/").pack(side="left")
        self.save_name = tk.StringVar(value="t_my_setup")
        tk.Entry(bar, textvariable=self.save_name, width=22).pack(side="left")
        tk.Label(bar, text=".toml").pack(side="left")
        tk.Button(bar, text="Save", command=self.save).pack(side="left", padx=6)
        tk.Button(bar, text="Clear my parameter edits", command=self.clear_edits).pack(side="right")
        self.status = tk.Label(self.win, anchor="w", fg="#005a00")
        self.status.pack(fill="x", padx=6)
        self._vars = {}
        self.refresh(force=True)

    def _toggle(self, name: str) -> None:
        self.session.set_enabled(name, bool(self._vars[name].get()))
        self.on_change()

    def _move(self, name: str, delta: int) -> None:
        self.session.move(name, delta)
        self.on_change()

    def clear_edits(self) -> None:
        self.session.manual.clear()
        self.on_change()

    def save(self) -> None:
        from pathlib import Path
        name = self.save_name.get().strip()
        if not name or any(c in name for c in "/\\ .:"):
            self.status.config(text="give a plain file name (letters, digits, _ or -)", fg="#b00000")
            return
        path = Path(__file__).resolve().parent / "configs" / "test" / f"{name}.toml"
        if path.exists():
            self.status.config(text=f"{path.name} already exists - choose another name", fg="#b00000")
            return
        try:
            self.session.save_toml(path, name.replace("_", " "))
            self.status.config(text=f"saved {path} (run it later with --tests <seconds>-{name})", fg="#005a00")
        except Exception as exc:
            self.status.config(text=f"could not save: {exc}", fg="#b00000")

    def refresh(self, force: bool = False) -> None:
        tk, ses = self.tk, self.session
        self.info.config(text=f"controller: {ses.impl}    equivalent command line: {ses.command_line()}")
        for w in self.list_frame.winfo_children():
            w.destroy()
        files = dict(ses.available_files())
        order = list(ses.enabled) + [n for n in files if n not in ses.enabled]
        self._vars = {}
        for i, name in enumerate(order):
            on = name in ses.enabled
            var = tk.BooleanVar(value=on)
            self._vars[name] = var
            tk.Checkbutton(self.list_frame, variable=var, command=lambda n=name: self._toggle(n)).grid(row=i, column=0)
            tk.Label(self.list_frame, text=f"{ses.enabled.index(name) + 1}." if on else "", width=3).grid(row=i, column=1)
            if on:
                tk.Button(self.list_frame, text="^", width=2, command=lambda n=name: self._move(n, -1)).grid(row=i, column=2)
                tk.Button(self.list_frame, text="v", width=2, command=lambda n=name: self._move(n, +1)).grid(row=i, column=3)
            tk.Label(self.list_frame, text=f"{name}   {files.get(name, '')}"[:100], anchor="w",
                     font=("Courier", 9, "bold" if on else "normal")).grid(row=i, column=4, sticky="w")
        lines = []
        conflicts = ses.conflicts()
        if conflicts:
            lines.append("Parameters set by more than one file (the last one listed wins):")
            for key, lst in conflicts.items():
                lines.append(f"  {key}: " + "  <  ".join(f"{lab}={val}" for lab, val in lst))
        else:
            lines.append("No parameter is set to different values by different files.")
        if ses.manual:
            lines.append("")
            lines.append("Your edits from the Parameters window (applied on top of every file):")
            lines += [f"  {'.'.join(p)} = {v}" for p, v in ses.manual.items()]
        self.conflict_text.delete("1.0", "end")
        self.conflict_text.insert("1.0", "\n".join(lines))


class _Scroll:
    """Vertically scrollable frame (Canvas + inner Frame)."""

    def __init__(self, parent, tk):
        self.outer = tk.Frame(parent)
        self.canvas = tk.Canvas(self.outer, highlightthickness=0)
        sb = tk.Scrollbar(self.outer, orient="vertical", command=self.canvas.yview)
        self.canvas.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.canvas.pack(side="left", fill="both", expand=True)
        self.inner = tk.Frame(self.canvas)
        self.canvas.create_window((0, 0), window=self.inner, anchor="nw")
        self.inner.bind("<Configure>", lambda e: self.fit())
        self.canvas.bind("<Configure>", lambda e: self.fit())
        for w in (self.canvas, self.inner):
            w.bind("<MouseWheel>", self.wheel)

    def wheel(self, e) -> None:
        self.canvas.yview_scroll(int(-e.delta / 120), "units")

    def fit(self) -> None:
        """Scroll region = the content, but never shorter than the window: a shorter region lets Tk scroll into blank space."""
        h = max(self.inner.winfo_reqheight(), self.canvas.winfo_height())
        self.canvas.configure(scrollregion=(0, 0, self.inner.winfo_reqwidth(), h))
        self.canvas.yview_moveto(self.canvas.yview()[0])        # content got shorter (rows folded away): pull the view back onto it

    def to_top(self) -> None:
        self.inner.update_idletasks()
        if not any(w.winfo_manager() for w in self.inner.winfo_children()):
            self.inner.configure(height=1)          # Tk keeps the old height when a frame's last row is removed
        self.inner.update_idletasks()
        self.fit()
        self.canvas.yview_moveto(0)


class ParamWindow(_SubWindow):
    """Every parameter, grouped as configs/ui.toml says, in two lists: LIVE (applied at once) and XML RELOAD (applied by the
    Reload XML button). Tick boxes for booleans, drop-downs for the parameters ui.toml gives choices for, text boxes otherwise."""

    def __init__(self, parent, session, tk, on_change, on_reload):
        self._init_window(parent, tk, "AGV parameters", "1380x720+60+60")
        self.session, self.on_change, self.on_reload = session, on_change, on_reload
        top = tk.Frame(self.win)
        top.pack(fill="x", padx=6, pady=4)
        tk.Label(top, text="Filter:").pack(side="left")
        self.filter = tk.StringVar(value="")
        e = tk.Entry(top, textvariable=self.filter, width=24)
        e.pack(side="left")
        self.filter.trace_add("write", lambda *a: self._filter_typed())
        tk.Button(top, text="Collapse all", command=lambda: self.collapse_all(True)).pack(side="left", padx=(10, 0))
        tk.Button(top, text="Expand all", command=lambda: self.collapse_all(False)).pack(side="left")
        tk.Button(top, text="Reload XML", command=on_reload).pack(side="right")
        self.banner = tk.Label(top, text="", fg="#b00000", anchor="e")
        self.banner.pack(side="right", padx=8)
        self.tune_mode = False
        self.tune_words = []
        self.desc = tk.Frame(self.win, bg="#f3f6fb", highlightthickness=1, highlightbackground="#b8c4d6")      # shown only while tuning one algorithm
        self.desc_title = tk.Label(self.desc, text="", anchor="w", bg="#f3f6fb", font=("TkDefaultFont", 10, "bold"))
        self.desc_title.pack(fill="x", padx=6, pady=(4, 0))
        self.desc_text = tk.Label(self.desc, text="", anchor="w", justify="left", bg="#f3f6fb", wraplength=540)
        self.desc_text.pack(fill="x", padx=6)
        self.desc_eq = tk.Label(self.desc, text="", anchor="w", justify="left", bg="#f3f6fb", font=("Courier", 9), fg="#1d3d6e")
        self.desc_eq.pack(fill="x", padx=6, pady=(2, 4))
        tk.Button(self.desc, text="Show all parameters", command=self.clear_tune).pack(anchor="e", padx=6, pady=(0, 4))
        body = tk.Frame(self.win)
        body.pack(fill="both", expand=True, padx=6)
        self.body = body
        self.frames = {}
        self.panes = {}
        for col, (kind, title) in enumerate((("live", "LIVE parameters - take effect immediately"),
                                             ("xml", "XML-RELOAD parameters - change the model; press Reload XML"))):
            frame = tk.LabelFrame(body, text=title)
            frame.grid(row=0, column=col, sticky="nsew", padx=2)
            self.frames[kind] = frame
            body.columnconfigure(col, weight=1)
            sc = _Scroll(frame, tk)
            sc.outer.pack(fill="both", expand=True)
            self.panes[kind] = sc
        # one algorithm's few constants have their own list, so the full one (800 widgets) is kept, not rebuilt, meanwhile
        self.tune_pane = _Scroll(self.frames["live"], tk)
        self._full = None
        body.rowconfigure(0, weight=1)
        self.status = tk.Label(self.win, anchor="w", justify="left", wraplength=1300)
        self.status.pack(fill="x", padx=6)
        self.rows = {}            # key -> dict(var, ent, lab, src, undo, widgets, wtype)
        self.headers = []         # [(header widget, [keys of its rows], (pane, group))]
        self.collapsed = set()
        self._built = None
        self.refresh(force=True)

    # -- one algorithm's tuning: a single small panel with its description --------------------------------------------
    stale = False

    def set_visible(self, on: bool) -> None:
        super().set_visible(on)
        if on:
            self.refresh_if_stale()

    def refresh_if_stale(self) -> None:
        self._refresh_queued = False
        if self.stale and self.visible:
            self.stale = False
            self.refresh(force=True)

    @staticmethod
    def _words_match(key: str, words) -> bool:
        k = key.lower()
        return any((k.startswith(t) or "." + t in k) if "." in t else t in k for t in words)

    def show_tune(self, title, text, eq, terms) -> None:
        if not self.tune_mode:
            self._full = (self.rows, self.headers, self._built)
            self.panes["live"].outer.pack_forget()
            self.tune_pane.outer.pack(fill="both", expand=True)
        self.rows, self.headers, self._built = {}, [], None
        self.tune_words = [w.lower() for w in terms]
        self.tune_mode = True
        self.desc_title.config(text=title)
        self.desc_text.config(text=text)
        self.desc_eq.config(text="\n".join(eq))
        self.desc.pack(fill="x", padx=6, pady=(0, 4), before=self.body)
        self.frames["xml"].grid_remove()                      # one panel: the reload-needed ones join the live list, marked
        self.frames["live"].config(text="constants (XML ones are marked: press Reload XML)")
        self.win.geometry("620x600")
        self.filter.set(" ".join(terms))
        self.refresh(force=True)

    def clear_tune(self) -> None:
        if not self.tune_mode:
            return
        self.tune_mode = False
        self.tune_pane.outer.pack_forget()
        self.panes["live"].outer.pack(fill="both", expand=True)
        self.rows, self.headers, self._built = self._full
        self.desc.pack_forget()
        self.frames["xml"].grid()
        self.frames["live"].config(text="LIVE parameters - take effect immediately")
        self.win.geometry("1380x720+60+60")
        self.filter.set("")
        self.refresh(force=True)

    # -- building / refreshing --------------------------------------------------------------------------------------
    def _build(self, rows, raw) -> None:
        tk, ui = self.tk, self.session.ui
        panes = {"live": self.tune_pane} if self.tune_mode else self.panes
        for sc in panes.values():
            for w in sc.inner.winfo_children():
                w.destroy()
        self.rows, self.headers = {}, []
        if not hasattr(self, "collapsed"):
            self.collapsed = set()                  # (pane, group) headings folded shut; kept across rebuilds
        order = {g: n for n, g in enumerate(ui.group_order())}
        unused = "Unused by the code (typo?)"

        def group(r):
            return unused if r.kind == "unused" else ui.group_of(r.key)

        ordered = sorted(rows, key=lambda r: 999 if r.kind == "unused" else order[group(r)])       # stable inside a group
        n = {"live": 0, "xml": 0}
        last = {"live": None, "xml": None}
        members_of: dict = {}                      # (pane, group) -> keys; the live and XML rows of one group interleave in `ordered`
        for r in ordered:
            kind = "xml" if r.kind == "xml" and not self.tune_mode else "live"
            sc = panes[kind]
            if not self.tune_mode and last[kind] != group(r):
                last[kind] = group(r)
                hdr = tk.Label(sc.inner, text=group(r), anchor="w", bg="#dde6f0", font=("TkDefaultFont", 9, "bold"), cursor="hand2")
                hdr.grid(row=n[kind], column=0, columnspan=4, sticky="we", pady=(6, 0))
                hkey = (kind, group(r))
                hdr.bind("<Button-1>", lambda e, k=hkey: self._toggle_group(k))
                n[kind] += 1
                members_of[hkey] = []
                self.headers.append((hdr, members_of[hkey], hkey))
            i = n[kind]
            n[kind] += 1
            if not self.tune_mode:
                members_of[(kind, group(r))].append(r.key)
            wtype, opts = ui.widget(r.key, r.value, raw) if r.kind != "unused" else ("text", [])
            lab = tk.Label(sc.inner, text=r.key + ("  [XML]" if self.tune_mode and r.kind == "xml" else ""), anchor="w", width=36)
            if wtype == "bool":
                var = tk.BooleanVar(value=bool(r.value))
                ent = tk.Checkbutton(sc.inner, variable=var, anchor="w", command=lambda k=r.path: self._commit(k))
            elif wtype == "choice":
                var = tk.StringVar(value=str(r.value))
                ent = tk.OptionMenu(sc.inner, var, *[str(o) for o in opts], command=lambda v, k=r.path: self._commit(k))
                ent.config(width=24, anchor="w")
            else:
                var = tk.StringVar(value=_fmt(r.value))
                ent = tk.Entry(sc.inner, textvariable=var, width=26)
                ent.bind("<Return>", lambda e, k=r.path: self._commit(k))
                ent.bind("<FocusOut>", lambda e, k=r.path: self._commit(k))
                ent.bind("<FocusIn>", lambda e, k=r.key: self._help(k))
            src = tk.Label(sc.inner, text=r.source, anchor="w", width=18, fg="#555555")
            undo = tk.Button(sc.inner, text="undo", width=4, command=lambda k=r.path: self._undo(k))
            lab.grid(row=i, column=0, sticky="w")
            ent.grid(row=i, column=1, sticky="w")
            src.grid(row=i, column=2, sticky="w")
            undo.grid(row=i, column=3)
            lab.bind("<Enter>", lambda e, k=r.key: self._help(k))
            for widget in (lab, ent, src, undo):
                widget.bind("<MouseWheel>", sc.wheel)
            self.rows[r.key] = dict(var=var, ent=ent, lab=lab, src=src, undo=undo, wtype=wtype, widgets=(lab, ent, src, undo), shown=True)
        self._built = self._signature(rows, raw)

    def _listed(self, rows):
        """The rows the window shows: not the hidden ones, and while tuning only that algorithm's."""
        ui = self.session.ui
        rows = [r for r in rows if r.kind == "unused" or not ui.is_hidden(r.key)]
        if self.tune_mode:
            rows = [r for r in rows if self._words_match(r.key, self.tune_words)]
        return rows

    def _signature(self, rows, raw):
        ui = self.session.ui
        return (self.tune_mode, tuple(self.tune_words) if self.tune_mode else (), tuple(r.key for r in rows), tuple((r.key, tuple(map(str, ui.widget(r.key, r.value, raw)[1]))) for r in rows
                                                 if r.kind != "unused" and ui.widget(r.key, r.value, raw)[0] == "choice"))

    def refresh(self, force: bool = False) -> None:
        try:
            rows = self.session.params()
            raw, _ = self.session.raw_current()
        except Exception as exc:
            self.status.config(text=f"cannot list parameters: {exc}", fg="#b00000")
            return
        rows = self._listed(rows)                   # _build and this check must see the same rows, or every refresh rebuilds
        if self._built != self._signature(rows, raw):
            self._build(rows, raw)
        focus = None
        try:
            focus = self.win.focus_get()
        except Exception:
            pass
        for r in rows:
            w = self.rows.get(r.key)
            if w is None:
                continue
            if focus is not w["ent"]:                 # write only what changed: Tk redraws are the slow part
                val = bool(r.value) if w["wtype"] == "bool" else (str(r.value) if w["wtype"] == "choice" else _fmt(r.value))
                if w["var"].get() != val:
                    w["var"].set(val)
            if w["src"].cget("text") != r.source:
                w["src"].config(text=r.source)
            differs_built = r.kind == "xml" and r.built is not None and r.value != r.built
            bg = "#ffb36b" if differs_built else ("#fff2a8" if r.manual else "white")
            if w["ent"].cget("bg") != bg:
                w["ent"].config(bg=bg)
        need, names = self.session.reload_needed()
        bad = self.session.validate() if need else ""
        self.banner.config(text=(f"CANNOT RELOAD - {bad}" if bad else
                                 f"MODEL OUT OF DATE: {len(names)} XML parameter(s) differ from the loaded model - press Reload XML"
                                 if need else "model matches the settings"))
        self._apply_filter()

    def _filter_typed(self) -> None:
        self._apply_filter()
        for sc in ([self.tune_pane] if self.tune_mode else self.panes.values()):
            sc.to_top()

    def _apply_filter(self) -> None:
        text = self.filter.get().strip().lower()
        words = text.split()                       # several words = any of them; a word with a dot matches whole key parts
        match = {key: not text or self._words_match(key, words) for key in self.rows}
        folded_keys = set()
        for hdr, keys, hkey in self.headers:
            folded = hkey in self.collapsed and not text        # a filter always shows its matches
            if folded:
                folded_keys.update(keys)
            label = ("\u25b8 " if folded else "\u25be ") + hkey[1] + (f"  ({len(keys)})" if folded else "")
            if hdr.cget("text") != label:
                hdr.config(text=label)
            want = any(match.get(k, False) for k in keys)
            if want != bool(hdr.winfo_manager()):
                (hdr.grid if want else hdr.grid_remove)()
        for key, w in self.rows.items():
            show = match[key] and key not in folded_keys
            if show != w["shown"]:
                w["shown"] = show
                for widget in w["widgets"]:
                    (widget.grid if show else widget.grid_remove)()

    def _toggle_group(self, hkey) -> None:
        self.collapsed.symmetric_difference_update({hkey})
        self._apply_filter()

    def collapse_all(self, on: bool) -> None:
        self.collapsed = {h[2] for h in self.headers} if on else set()
        self._apply_filter()

    def _help(self, key: str) -> None:
        txt = self.session.help_text(key)
        self.status.config(text=f"{key}: {txt}" if txt else key, fg="#333333")

    # -- editing -----------------------------------------------------------------------------------------------------
    def _row(self, path):
        return next((r for r in self.session.params() if r.path == tuple(path)), None)

    def _commit(self, path) -> None:
        key = ".".join(path)
        w = self.rows.get(key)
        r = self._row(path)
        if w is None or r is None:
            return
        if w["wtype"] == "bool":
            val = bool(w["var"].get())
        elif w["wtype"] == "choice":
            val = w["var"].get()
        else:
            text = w["var"].get().strip()
            if text == _fmt(r.value):
                return
            try:
                val = self.session.parse_text(text, r.loaded if r.loaded is not _MISSING_ else r.default)
            except Exception as exc:
                w["ent"].config(bg="#ff9a9a")
                self.status.config(text=f"{key}: {exc}", fg="#b00000")
                return
        if val == r.value:
            return
        changed = self.session.set_linked(path, val)
        also = [k for k in changed if k != key]
        self.status.config(text=f"{key} = {_fmt(val)}" + (f"   (also set {', '.join(also)})" if also else "")
                           + ("   (XML parameter: press Reload XML)" if r.kind == "xml" else "   (applied)"),
                           fg="#b00000" if r.kind == "xml" else "#005a00")
        self.on_change()

    def _undo(self, path) -> None:
        self.session.clear_linked(path)
        self.on_change()


def _fmt(v) -> str:
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, float):
        return f"{v:.10g}"
    if isinstance(v, (list, tuple)):
        return "[" + ", ".join(_fmt(x) for x in v) + "]"
    return str(v)


try:
    from configsession import _MISSING as _MISSING_
except Exception:                                  # keep the module importable without the config code
    _MISSING_ = object()
