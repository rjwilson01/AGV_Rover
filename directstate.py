"""Direct actuator control for the manual sandbox (--view): one panel per chassis, each with that chassis's wheels and the hitch behind it.

No Tk here, so it can be tested headless; the window is actuatorwin.py.

Per chassis i (the last chassis has no hitch behind it, so no drawbar or cable actuators):
  wheels   left and right wheel speeds (m/s), or combined: one joystick (up = forward, right = turn right, the left wheel runs faster).
  bars     dbl: rear and front bar length (m), or combined: one length for both.
           dby: rear and front tube yaw (deg), or combined: one total hitch yaw, shared equally by the two tubes (as the manual yaw does).
  cables   the four cable lengths as a change from the geometric neutral length (mm, + = longer), or combined into three:
             mode "top / bottom / yaw"      top = both upper cables, bottom = both lower cables, yaw = + on the port (left) pair, - on the starboard pair
             mode "port / starboard / pitch" port = both left cables, starboard = both right cables, pitch = + on the upper pair, - on the lower pair
           so a zero third control leaves the pair midpoint where the other two put it.
  brace    (chassis A3 and A5, which have no cables) the pitch brace angle (deg). A5 has a brace at each end of its fixed bar and no length or
           yaw actuators (yaw is passive and only measured): the two braces are separate sliders, or combined into one pitch.
A panel's wheels and its hitch each have a 'direct' switch; off = the controller's laws drive them as before.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

YAW_GAIN, YAW_DIFF_MAX_MPS, YAW_DEADBAND_DEG = 0.012, 0.3, 0.5     # turn-to-angle: m/s per deg, limit, stop band
YAW_I_GAIN, YAW_I_MAX_MPS, YAW_I_BAND_DEG = 0.004, 0.15, 8.0      # its integral: m/s per deg.s, limit, only this close (no wind-up on big turns)
WHEEL_MODES = ("torque (N*m)", "speed (m/s)")      # level 1 is the actuator (force); speed is the geometric level above it
WHEEL_TORQUE_MAX_NM = 40.0                        # PLACEHOLDER: full-stick wheel torque in torque mode (set from the motor and gearbox)
BRACE_MODES = ("length (mm)", "pitch (deg)")     # A5: the brace is a straight length at the lowest level; pitch is the next level up
CABLE_MODES = ("top / bottom / yaw", "port / starboard / pitch")
CODES = (("tl", 1.0, 1.0), ("tr", -1.0, 1.0), ("bl", 1.0, -1.0), ("br", -1.0, -1.0))     # (code, y sign: + = port/left, z sign: + = top)


@dataclass
class Panel:
    index: int                       # chassis number, 1 = lead
    has_hitch: bool                  # False for the last chassis
    has_bars: bool                   # telescoping bars and yaw tubes (A2, A3, A4)
    has_cables: bool                 # False on A3
    has_brace: bool                  # A3
    wheels_on: bool = False
    wheels_combined: bool = True
    yaw_mode: bool = False           # L3 wheels: turn until this chassis is at yaw_target to its drawbar, then stop turning
    yaw_target: float = 0.0          # deg, + = chassis nose to port of the drawbar
    yaw_now: float | None = None     # measured, same sense (None: no hinge)
    yaw_diff: float = 0.0            # m/s the right wheel gets extra, the left less
    yaw_ff: float = 0.0              # m/s of that difference a steady turn needs (Pose window L3); the angle error is added to it
    yaw_sum: float = 0.0             # m/s, the integral part: takes out the offset a moving turn leaves
    yaw_time: float | None = None    # sim time of the last measurement
    wheel_now: tuple = (0.0, 0.0)    # measured wheel speeds (m/s), left and right
    joy_latch: bool = False          # the stick keeps its deflection when released (Tk window; the tablet has its own Latch)
    wheel_mode: str = WHEEL_MODES[1]  # torque: the wheels push with a force whatever the speed (opposite pairs can hold a tension with no movement)
    torque_active: bool = False      # torque was written last step: zero it when the mode or Direct goes off
    torque_l: float = 0.0            # N*m, torque mode with separate wheels
    torque_r: float = 0.0
    wheel_l: float = 0.0
    wheel_r: float = 0.0
    joy: list = field(default_factory=lambda: [0.0, 0.0])
    hitch_on: bool = False
    len_combined: bool = True
    len_rear: float = 0.0
    len_front: float = 0.0
    yaw_combined: bool = True
    yaw_total: float = 0.0           # deg
    yaw_rear: float = 0.0
    yaw_front: float = 0.0
    cables_combined: bool = True
    cable_mode: str = CABLE_MODES[0]
    cable_mm: dict = field(default_factory=lambda: {"tl": 0.0, "tr": 0.0, "bl": 0.0, "br": 0.0})
    combo_mm: list = field(default_factory=lambda: [0.0, 0.0, 0.0])     # first, second, third control of the current mode
    algo: dict = field(default_factory=dict)   # what the algorithm commanded last step (even when you override it): wheel_l_mps, yaw_rear_deg, ...
    brace_deg: float = 0.0           # A3: the brace; A5: the rear brace (both braces when brace_combined)
    brace_front_deg: float = 0.0     # A5: the front brace (used when not brace_combined)
    brace_combined: bool = True      # A5: one pitch control for both braces
    brace_mode: str = BRACE_MODES[0]  # A5: sliders are brace stroke (mm) or pitch (deg)
    brace_mm: float = 0.0            # A5 stroke, rear (or both when combined)
    brace_front_mm: float = 0.0
    two_braces: bool = False         # A5: a pitch brace at each end of the bar
    bars_driven: bool = True         # False on A5: fixed length and passive yaw, so no length or yaw actuators to drive
    l3_on: bool = False              # Hitch window level 3: the two chassis pitches below set the braces (hitch_levels.py)
    l3_pitch1: float = 0.0           # deg, nose up +
    l3_pitch2: float = 0.0
    l3_mode: str = "share"           # hitch_levels.MODES
    l3_wrote: tuple | None = None    # what L3 last put in the brace fields: anything else changing them takes over from L3
    feed: dict = field(default_factory=dict)     # measured, fed into the hitch: yaw1, yaw2, roll, pitch1, pitch2, q1, q2 (deg), rise (m)

    prev = None                      # the hitch ahead and the one behind (set by DirectState): each shares a chassis with this one
    next = None

    def set_l3(self, end: int, pitch: float) -> None:
        """The pitch asked of the chassis at this hitch's end 1 (ahead) or 2 (behind). One value per chassis: the neighbouring hitch on
        that chassis gets it too."""
        setattr(self, f"l3_pitch{end}", float(pitch))
        other = self.prev if end == 1 else self.next
        if other is not None and other.l3_on:
            setattr(other, f"l3_pitch{3 - end}", float(pitch))

    # -- levels ------------------------------------------------------------------------------------------------------------
    # 0 = the algorithm drives it; otherwise the LOWEST level you edit by hand: 3 combined geometric (joystick, total yaw, pitch of both braces),
    # 2 geometric (left / right wheel speed m/s, tube yaws deg, bar lengths m, brace pitch deg), 1 the actuator itself (wheel torque N*m,
    # brace stroke mm, the four cable lengths mm). Everything below the level you edit is derived from it; everything above is shown as the
    # algorithm's value only.
    @property
    def wheel_level(self) -> int:
        if not self.wheels_on:
            return 0
        if self.wheel_mode == WHEEL_MODES[0]:
            return 1
        return 3 if self.wheels_combined else 2

    def set_wheel_level(self, level: int) -> None:
        self.wheels_on = level != 0
        if level == 1:
            self.wheel_mode, self.wheels_combined = WHEEL_MODES[0], False
        elif level in (2, 3):
            self.wheel_mode, self.wheels_combined = WHEEL_MODES[1], level == 3

    @property
    def hitch_level(self) -> int:
        if not self.hitch_on:
            return 0
        if self.two_braces:                                           # A5: brace stroke / separate pitches / one pitch for both
            return 1 if self.brace_mode == BRACE_MODES[0] else (3 if self.brace_combined else 2)
        flags = [self.len_combined, self.yaw_combined] + ([self.cables_combined] if self.has_cables else [])
        if self.has_cables and not self.cables_combined:
            return 1
        return 3 if all(flags) else 2

    def _brace_fields(self) -> tuple:
        return (self.hitch_on, self.brace_mode, self.brace_combined, self.brace_deg, self.brace_front_deg, self.brace_mm, self.brace_front_mm)

    def start_l3(self, pitch1: float, pitch2: float) -> None:
        """Hand the two chassis pitches to level 3."""
        self.l3_on, self.l3_wrote = True, None
        self.l3_pitch1, self.l3_pitch2 = float(pitch1), float(pitch2)
        if self.prev is not None and self.prev.l3_on:                 # a chassis already asked for keeps that value
            self.l3_pitch1 = self.prev.l3_pitch2
        if self.next is not None and self.next.l3_on:
            self.l3_pitch2 = self.next.l3_pitch1

    def solve_l3(self, cfg) -> None:
        """L3 -> the brace fields every other window reads and writes. If one of them was changed elsewhere since, L3 lets go."""
        if not self.l3_on:
            return
        if self.l3_wrote is not None and self.l3_wrote != self._brace_fields():
            self.l3_on = False
            return
        import hitch_levels as hl
        g = hl.Geom.from_cfg(cfg)
        f = self.feed
        q1, q2 = hl.solve(g, self.l3_pitch1, self.l3_pitch2, self.l3_mode, f.get("yaw1", 0.0), f.get("yaw2", 0.0), f.get("roll", 0.0),
                          f.get("rise", 0.0))
        self.hitch_on, self.brace_mode, self.brace_combined = True, BRACE_MODES[1], False
        self.brace_deg, self.brace_front_deg = q1, q2
        self.brace_mm, self.brace_front_mm = hl.stroke_mm(g, q1), hl.stroke_mm(g, q2)
        self.l3_wrote = self._brace_fields()

    def set_hitch_level(self, level: int) -> None:
        self.l3_on = False
        self.hitch_on = level != 0
        if level == 0:
            return
        self.brace_mode = BRACE_MODES[0] if level == 1 else BRACE_MODES[1]
        self.brace_combined = level == 3
        self.len_combined = self.yaw_combined = level == 3
        self.cables_combined = level != 1

    def algo_joy(self, vmax: float) -> tuple[float, float]:
        """The algorithm's wheel speeds as a stick (x = turn right, y = forward), the inverse of wheel_speeds_mps."""
        a = self.algo
        if not a or "wheel_l_mps" not in a or vmax <= 0:
            return 0.0, 0.0
        l, r = a["wheel_l_mps"], a["wheel_r_mps"]
        return float(np.clip((l - r) / vmax, -1, 1)), float(np.clip((l + r) / (2 * vmax), -1, 1))

    # -- mapping -------------------------------------------------------------------------------------------------------
    def wheel_torques_nm(self) -> tuple[float, float]:
        """Torque mode: the stick or the two sliders give N*m (the same mixing as the speeds: up = forward, right = turn right)."""
        if not self.wheels_combined:
            return self.torque_l, self.torque_r
        x, y = self.joy
        return (float(np.clip(y + 0.5 * x, -1, 1)) * WHEEL_TORQUE_MAX_NM, float(np.clip(y - 0.5 * x, -1, 1)) * WHEEL_TORQUE_MAX_NM)

    def wheel_speeds_mps(self, vmax: float) -> tuple[float, float]:
        if not self.wheels_combined:
            return self.wheel_l, self.wheel_r
        x, y = self.joy
        if self.yaw_mode:                       # the stick keeps forward and back; the turn comes from the angle
            return float(np.clip(vmax * y - self.yaw_diff, -vmax, vmax)), float(np.clip(vmax * y + self.yaw_diff, -vmax, vmax))
        left, right = vmax * (y + 0.5 * x), vmax * (y - 0.5 * x)
        return float(np.clip(left, -vmax, vmax)), float(np.clip(right, -vmax, vmax))

    def turn_to_angle(self, sb) -> None:
        """Measure this chassis's yaw to its drawbar (the lead: its rear hinge; a follower: its front one) and set the wheel
        differential towards yaw_target: proportional, limited, zero within YAW_DEADBAND_DEG."""
        name, sign = (f"yaw_rear_{self.index}", -1.0) if self.index == 1 else (f"yaw_front_{self.index}", 1.0)
        try:                                    # the rear hinge reads bar from chassis, the front one chassis from bar
            self.yaw_now = sign * float(np.degrees(sb.ctl.sensors.encoder(float(sb.data.joint(name).qpos.item()))))
        except (AttributeError, KeyError, TypeError, ValueError):
            self.yaw_now = None
        err = 0.0 if self.yaw_now is None or not self.yaw_mode else self.yaw_target - self.yaw_now
        fix = 0.0 if abs(err) < YAW_DEADBAND_DEG else float(np.clip(YAW_GAIN * err, -YAW_DIFF_MAX_MPS, YAW_DIFF_MAX_MPS))
        t = float(getattr(sb.data, "time", 0.0))
        dt = 0.0 if self.yaw_time is None else min(max(t - self.yaw_time, 0.0), 0.1)
        self.yaw_time = t
        if not self.yaw_mode:
            self.yaw_sum = 0.0
        elif YAW_DEADBAND_DEG / 2 < abs(err) < YAW_I_BAND_DEG:
            self.yaw_sum = float(np.clip(self.yaw_sum + YAW_I_GAIN * err * dt, -YAW_I_MAX_MPS, YAW_I_MAX_MPS))
        self.yaw_diff = fix + self.yaw_sum + (self.yaw_ff if self.yaw_mode else 0.0)

    def tube_yaws_deg(self) -> tuple[float, float]:
        if self.yaw_combined:
            return self.yaw_total / 2.0, self.yaw_total / 2.0
        return self.yaw_rear, self.yaw_front

    def bar_lengths_m(self) -> tuple[float, float]:
        return (self.len_rear, self.len_rear) if self.len_combined else (self.len_rear, self.len_front)

    def cable_delta_m(self) -> dict:
        """Change from the neutral length (m) for tl, tr, bl, br."""
        if not self.cables_combined:
            return {c: v / 1000.0 for c, v in self.cable_mm.items()}
        a, b, c = (v / 1000.0 for v in self.combo_mm)
        if self.cable_mode == CABLE_MODES[0]:           # a = top, b = bottom, c = yaw
            return {"tl": a + c, "tr": a - c, "bl": b + c, "br": b - c}
        return {"tl": a + c, "bl": a - c, "tr": b + c, "br": b - c}      # a = port, b = starboard, c = pitch

    def brace_degs(self, cfg) -> tuple[float, float]:
        """(rear, front) brace pitch in deg that the sliders ask for. In length mode the stroke is turned into pitch by the lever arm."""
        if self.brace_mode == BRACE_MODES[1] or not self.two_braces:
            return self.brace_deg, (self.brace_deg if self.brace_combined else self.brace_front_deg)
        from hitch_levels import pitch_from_stroke_deg
        conv = lambda mm: pitch_from_stroke_deg(cfg.brace_d_m, cfg.brace_h_m, mm)
        r = conv(self.brace_mm)
        return r, (r if self.brace_combined else conv(self.brace_front_mm))

    def set_cable_mode(self, mode: str) -> None:
        self.cable_mode = mode
        self.combo_mm = [0.0, 0.0, 0.0]


@dataclass
class PoseState:
    """What the Pose window (poseview.py) holds beyond the panels: the turn of level 3 and the lead's path of level 4."""
    kappas: list | None = None       # level 3: each chassis's own turn, 1/m, + = to port, lead first; None = not in use
    speed: float = 0.0               # m/s for levels 2, 3 and the path
    wrote: tuple | None = None       # the yaw targets level 3 last set: anything else changing them takes over
    path: list = field(default_factory=list)     # world (x, y) points for the lead
    follow: bool = False
    at: int = 0                      # how far along the (finely split) path the lead has got


class DirectState:
    def __init__(self, cfg):
        self.cfg = cfg
        self.panels: list[Panel] = []
        n = int(cfg.num_trailers)
        bars = bool(cfg.bar_yaw_control)
        brace = cfg.chassis_type in ("A3", "A5")
        for i in range(1, n + 1):
            p = Panel(i, i < n, bars, not brace, brace)
            p.len_rear, p.len_front = cfg.rear_bar_range_m[1], cfg.front_bar_range_m[1]
            p.two_braces = cfg.chassis_type == "A5"
            p.bars_driven = cfg.chassis_type != "A5"
            self.panels.append(p)
        hitches = [p for p in self.panels if p.has_hitch and p.two_braces]
        for a, b in zip(hitches, hitches[1:]):
            a.next, b.prev = b, a
        self.pose = PoseState()

    def copy_state_from(self, old: "DirectState") -> None:
        if old is not None:
            self.pose = old.pose
        if old is not None and len(old.panels) == len(self.panels):
            for new, o in zip(self.panels, old.panels):
                for k, v in o.__dict__.items():
                    if k not in ("has_hitch", "has_bars", "has_cables", "has_brace", "index", "prev", "next"):
                        setattr(new, k, v)

    def set_remote(self, index: int, msg: dict) -> None:
        """Apply one chassis's fields from the tablet page. Every value is clipped here (the page does not know the config ranges):
        lengths and yaws arrive as fractions (len_frac_*: 0 = shortest, 1 = longest; *_yaw_frac and brace_frac: -1..1 of the travel)."""
        if not 1 <= index <= len(self.panels) or not isinstance(msg, dict):
            return
        p, cfg = self.panels[index - 1], self.cfg

        def num(k, lo, hi, default=0.0):
            try:
                return float(np.clip(float(msg[k]), lo, hi))
            except (KeyError, TypeError, ValueError):
                return default

        for k in ("wheels_on", "wheels_combined", "hitch_on", "len_combined", "yaw_combined", "cables_combined"):
            if k in msg:
                setattr(p, k, bool(msg[k]))
        if "wheel_mode" in msg:
            p.wheel_mode = WHEEL_MODES[0 if int(num("wheel_mode", 0, 1)) == 0 else 1]
        if "wheel_l" in msg:
            p.wheel_l = num("wheel_l", -1.5, 1.5)
        if "wheel_r" in msg:
            p.wheel_r = num("wheel_r", -1.5, 1.5)
        if isinstance(msg.get("joy"), (list, tuple)) and len(msg["joy"]) == 2:
            p.joy[:] = [float(np.clip(float(v), -1.0, 1.0)) for v in msg["joy"]]
        if "cable_mode" in msg:
            mode = CABLE_MODES[1 if int(num("cable_mode", 0, 1)) == 1 else 0]
            if mode != p.cable_mode:
                p.set_cable_mode(mode)
        if isinstance(msg.get("combo_mm"), (list, tuple)) and len(msg["combo_mm"]) == 3:
            p.combo_mm[:] = [float(np.clip(float(v), -150.0, 150.0)) for v in msg["combo_mm"]]
        if isinstance(msg.get("cable_mm"), dict):
            for c in ("tl", "tr", "bl", "br"):
                if c in msg["cable_mm"]:
                    p.cable_mm[c] = float(np.clip(float(msg["cable_mm"][c]), -150.0, 150.0))
        if "len_frac_rear" in msg:
            lo, hi = cfg.rear_bar_range_m
            p.len_rear = lo + num("len_frac_rear", 0.0, 1.0) * (hi - lo)
        if "len_frac_front" in msg:
            lo, hi = cfg.front_bar_range_m
            p.len_front = lo + num("len_frac_front", 0.0, 1.0) * (hi - lo)
        rl, rh = cfg.rear_bar_yaw_range_deg
        fl, fh = cfg.front_bar_yaw_range_deg

        def span(frac, lo, hi):
            return frac * (hi if frac >= 0.0 else -lo)
        if "yaw_total_frac" in msg:
            p.yaw_total = span(num("yaw_total_frac", -1.0, 1.0), rl + fl, rh + fh)
        if "yaw_rear_frac" in msg:
            p.yaw_rear = span(num("yaw_rear_frac", -1.0, 1.0), rl, rh)
        if "yaw_front_frac" in msg:
            p.yaw_front = span(num("yaw_front_frac", -1.0, 1.0), fl, fh)
        if "brace_frac" in msg:
            p.brace_deg = num("brace_frac", -1.0, 1.0) * cfg.brace_pitch_range_deg
        if "brace_front_frac" in msg:
            p.brace_front_deg = num("brace_front_frac", -1.0, 1.0) * cfg.brace_pitch_range_deg
        if "brace_combined" in msg:
            p.brace_combined = bool(msg["brace_combined"])

    def any_on(self) -> bool:
        return any(p.wheels_on or p.hitch_on for p in self.panels)

    def reset(self) -> None:
        self.pose = PoseState()
        for p in self.panels:
            keep = (p.index, p.has_hitch, p.has_bars, p.has_cables, p.has_brace)
            fresh = Panel(*keep)
            fresh.two_braces, fresh.bars_driven = p.two_braces, p.bars_driven
            fresh.len_rear, fresh.len_front = self.cfg.rear_bar_range_m[1], self.cfg.front_bar_range_m[1]
            p.__dict__.update(fresh.__dict__)

    # -- what the algorithm says, and copying it into the manual widgets ----------------------------------------------------
    def snapshot(self, sb) -> None:
        """Record every panel's algorithm outputs from the actuator set-points the laws just wrote (call it BEFORE the direct commands go in)."""
        from bar_geometry import trailer_cable_len
        from BaseSnakeController import calc_cable_len
        cfg, data, acts = sb.cfg, sb.data, sb.actuators
        r_max, f_max = cfg.rear_bar_range_m[1], cfg.front_bar_range_m[1]
        deg = np.degrees

        def ctrl(name, default=0.0):
            if name not in acts:
                return default
            try:
                return float(np.asarray(data.actuator(name).ctrl).item())
            except (TypeError, ValueError):
                return default

        for p in self.panels:
            i, j = p.index, p.index
            a = {}
            if not p.wheels_on or p.wheel_mode != WHEEL_MODES[0]:
                a["wheel_l_mps"] = ctrl(f"m_t{i}_l") * cfg.wheel_radius_m      # when wheels are overridden in torque mode the law is not written: keep the last
                a["wheel_r_mps"] = ctrl(f"m_t{i}_r") * cfg.wheel_radius_m
            else:
                a["wheel_l_mps"], a["wheel_r_mps"] = p.algo.get("wheel_l_mps", 0.0), p.algo.get("wheel_r_mps", 0.0)
            for side in ("l", "r"):
                try:
                    a[f"torque_{side}"] = float(data.actuator(f"m_t{i}_{side}").force) if f"m_t{i}_{side}" in acts else 0.0
                except (TypeError, ValueError, AttributeError):
                    a[f"torque_{side}"] = 0.0
            if p.has_hitch and p.has_bars:
                if p.hitch_on:
                    a.update({k: v for k, v in p.algo.items() if k.startswith(("yaw", "len", "brace", "cable"))})    # laws may not be running: hold
                else:
                    yr, yf = ctrl(f"act_yaw_rear_{j}"), ctrl(f"act_yaw_front_{j + 1}")
                    rl = r_max - ctrl(f"act_slide_rear_{j}") if f"act_slide_rear_{j}" in acts else r_max
                    fl = f_max - ctrl(f"act_slide_front_{j + 1}") if f"act_slide_front_{j + 1}" in acts else f_max
                    a.update(yaw_rear_deg=float(deg(yr)), yaw_front_deg=float(deg(yf)), len_rear=rl, len_front=fl,
                             brace_rear_deg=0.0, brace_front_deg=0.0)            # no pitch law yet: the algorithm holds the braces level
                    if p.has_cables:
                        a["cable_mm"] = {c: (ctrl(f"cap_t{j}_t{j + 1}_{c}") - (trailer_cable_len(yr, yf, (0.0, 0.0, 0.0), ys, zs, cfg, rl, fl)
                                              - cfg.cable_preload_offset_m)) * 1000.0 for c, ys, zs in CODES}
            elif p.has_hitch and p.has_cables and not p.hitch_on:
                a["cable_mm"] = {c: (ctrl(f"cap_t{j}_t{j + 1}_{c}") - (calc_cable_len(0.0, 0.0, 0.0, ys, zs, cfg) - cfg.cable_preload_offset_m)) * 1000.0
                                 for c, ys, zs in CODES}
            p.algo = a

    def copy_algo(self, index: int, part: str, level: int, vmax: float) -> None:
        """Load the algorithm's current output into the manual widgets of one level (part = 'wheels' or 'hitch') and switch that part to the level."""
        p, cfg = self.panels[index - 1], self.cfg
        a = p.algo
        if part == "wheels":
            if level == 3:
                p.joy[:] = list(p.algo_joy(vmax))
            elif level == 2:
                p.wheel_l, p.wheel_r = a.get("wheel_l_mps", 0.0), a.get("wheel_r_mps", 0.0)
            elif level == 1:
                p.torque_l, p.torque_r = a.get("torque_l", 0.0), a.get("torque_r", 0.0)
            p.set_wheel_level(level)
            return
        if not p.has_hitch or not a:
            return
        rl, fl = a.get("len_rear", cfg.rear_bar_range_m[1]), a.get("len_front", cfg.front_bar_range_m[1])
        yr, yf = a.get("yaw_rear_deg", 0.0), a.get("yaw_front_deg", 0.0)
        br, bf = a.get("brace_rear_deg", 0.0), a.get("brace_front_deg", 0.0)
        if level == 3:
            p.len_rear, p.yaw_total, p.brace_deg = 0.5 * (rl + fl), yr + yf, 0.5 * (br + bf)
            cm = a.get("cable_mm")
            if cm:
                if p.cable_mode == CABLE_MODES[0]:
                    p.combo_mm = [0.5 * (cm["tl"] + cm["tr"]), 0.5 * (cm["bl"] + cm["br"]), 0.5 * (cm["tl"] - cm["tr"])]
                else:
                    p.combo_mm = [0.5 * (cm["tl"] + cm["bl"]), 0.5 * (cm["tr"] + cm["br"]), 0.5 * (cm["tl"] - cm["bl"])]
        elif level == 2:
            p.len_rear, p.len_front, p.yaw_rear, p.yaw_front, p.brace_deg, p.brace_front_deg = rl, fl, yr, yf, br, bf
        elif level == 1:
            if a.get("cable_mm"):
                p.cable_mm.update(a["cable_mm"])
            p.len_rear, p.len_front, p.yaw_rear, p.yaw_front = rl, fl, yr, yf
            from hitch_levels import stroke_from_pitch_mm
            p.brace_mm, p.brace_front_mm = (stroke_from_pitch_mm(cfg.brace_d_m, cfg.brace_h_m, q) for q in (br, bf))
        p.set_hitch_level(level)

    # -- what the hitch is fed --------------------------------------------------------------------------------------------
    def measure_hitch(self, sb) -> None:
        """Yaw at both ends, centre roll, chassis pitches and brace angles of every two-brace hitch, as the sensors report them."""
        import hitch_levels as hl
        for p in self.panels:
            if not (p.has_hitch and p.two_braces):
                continue
            j = p.index
            try:
                enc = lambda n: float(np.degrees(sb.ctl.sensors.encoder(float(sb.data.joint(n).qpos.item()))))
                got = dict(yaw1=enc(f"yaw_rear_{j}"), yaw2=enc(f"yaw_front_{j + 1}"), roll=enc(f"roll_front_{j + 1}"),
                           q1=enc(f"pitch_rear_{j}"), q2=enc(f"pitch_front_{j + 1}"),
                           pitch1=float(np.degrees(sb.chassis_pitch(j)[0])), pitch2=float(np.degrees(sb.chassis_pitch(j + 1)[0])))
                g = hl.Geom.from_cfg(sb.cfg)
                rise = hl.rise_from_measured(g, got["pitch1"], got["pitch2"], got["pitch1"] - got["q1"])
                got["rise"] = p.feed.get("rise", 0.0) + 0.02 * (rise - p.feed.get("rise", 0.0))      # smoothed: IMU noise is in it
                p.feed = got
            except (AttributeError, KeyError, TypeError, ValueError):
                pass                                                  # model without these joints (tests, reload)

    # -- apply to the model ------------------------------------------------------------------------------------------------
    def apply(self, sb, vmax: float) -> None:
        """Write the direct commands into the actuators, after the laws have written theirs."""
        from bar_geometry import trailer_cable_len
        from BaseSnakeController import calc_cable_len
        cfg, data, acts = sb.cfg, sb.data, sb.actuators
        rad = np.deg2rad
        r_max, f_max = cfg.rear_bar_range_m[1], cfg.front_bar_range_m[1]
        self.snapshot(sb)
        self.measure_hitch(sb)
        import poseview
        poseview.step(self, sb, vmax)
        for p in self.panels:
            i = p.index
            try:
                p.wheel_now = tuple(float(data.qvel[sb.model.joint(f"j_t{i}_{s}").dofadr[0]]) * cfg.wheel_radius_m for s in ("l", "r"))
            except (AttributeError, KeyError, TypeError):
                pass
            p.solve_l3(cfg)
            p.turn_to_angle(sb)
            torque = p.wheels_on and p.wheel_mode == WHEEL_MODES[0]
            if torque:
                # Force at the wheel: the speed servo is told the wheel's own speed (zero error, no force) and the torque goes on the joint directly.
                for side, tq in zip(("l", "r"), p.wheel_torques_nm()):
                    d = sb.model.joint(f"j_t{i}_{side}").dofadr[0]
                    data.actuator(f"m_t{i}_{side}").ctrl = float(data.qvel[d])
                    data.qfrc_applied[d] = tq
                p.torque_active = True
            else:
                if p.torque_active:
                    for side in ("l", "r"):
                        data.qfrc_applied[sb.model.joint(f"j_t{i}_{side}").dofadr[0]] = 0.0
                    p.torque_active = False
                if p.wheels_on:
                    left, right = p.wheel_speeds_mps(vmax)
                    data.actuator(f"m_t{i}_l").ctrl = left / cfg.wheel_radius_m
                    data.actuator(f"m_t{i}_r").ctrl = right / cfg.wheel_radius_m
            if not (p.has_hitch and p.hitch_on):
                continue
            j = i
            delta = p.cable_delta_m()
            if p.has_bars:
                r_len, f_len = p.bar_lengths_m()
                yr, yf = (rad(v) for v in p.tube_yaws_deg())
                if p.bars_driven:                       # A5: fixed bar, passive yaw: nothing to drive here
                    if f"act_slide_rear_{j}" in acts:
                        data.actuator(f"act_slide_rear_{j}").ctrl = r_max - r_len
                    if f"act_slide_front_{j + 1}" in acts:
                        data.actuator(f"act_slide_front_{j + 1}").ctrl = f_max - f_len
                    data.actuator(f"act_yaw_rear_{j}").ctrl = yr
                    data.actuator(f"act_yaw_front_{j + 1}").ctrl = yf
                br, bf = p.brace_degs(cfg)
                if p.has_brace and f"act_pitch_rear_{j}" in acts:
                    data.actuator(f"act_pitch_rear_{j}").ctrl = rad(br)
                if p.has_brace and f"act_pitch_front_{j + 1}" in acts:      # A5: the front brace (the rear one's angle when combined)
                    data.actuator(f"act_pitch_front_{j + 1}").ctrl = rad(bf)
                if p.has_cables:
                    for code, ys, zs in CODES:
                        data.actuator(f"cap_t{j}_t{j + 1}_{code}").ctrl = (
                            trailer_cable_len(yr, yf, (0.0, 0.0, 0.0), ys, zs, cfg, r_len, f_len)
                            - cfg.cable_preload_offset_m + delta[code])
            elif p.has_cables:
                for code, ys, zs in CODES:
                    data.actuator(f"cap_t{j}_t{j + 1}_{code}").ctrl = (
                        calc_cable_len(0.0, 0.0, 0.0, ys, zs, cfg) - cfg.cable_preload_offset_m + delta[code])
