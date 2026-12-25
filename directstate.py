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
  brace    (chassis A3 only, which has no cables) the pitch brace angle (deg).
A panel's wheels and its hitch each have a 'direct' switch; off = the controller's laws drive them as before.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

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
    brace_deg: float = 0.0

    # -- mapping -------------------------------------------------------------------------------------------------------
    def wheel_speeds_mps(self, vmax: float) -> tuple[float, float]:
        if not self.wheels_combined:
            return self.wheel_l, self.wheel_r
        x, y = self.joy
        left, right = vmax * (y + 0.5 * x), vmax * (y - 0.5 * x)
        return float(np.clip(left, -vmax, vmax)), float(np.clip(right, -vmax, vmax))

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

    def set_cable_mode(self, mode: str) -> None:
        self.cable_mode = mode
        self.combo_mm = [0.0, 0.0, 0.0]


class DirectState:
    def __init__(self, cfg):
        self.cfg = cfg
        self.panels: list[Panel] = []
        n = int(cfg.num_trailers)
        bars = bool(cfg.bar_yaw_control)
        brace = cfg.chassis_type == "A3"
        for i in range(1, n + 1):
            p = Panel(i, i < n, bars, not brace, brace)
            p.len_rear, p.len_front = cfg.rear_bar_range_m[1], cfg.front_bar_range_m[1]
            self.panels.append(p)

    def copy_state_from(self, old: "DirectState") -> None:
        if old is not None and len(old.panels) == len(self.panels):
            for new, o in zip(self.panels, old.panels):
                for k, v in o.__dict__.items():
                    if k not in ("has_hitch", "has_bars", "has_cables", "has_brace", "index"):
                        setattr(new, k, v)

    def any_on(self) -> bool:
        return any(p.wheels_on or p.hitch_on for p in self.panels)

    def reset(self) -> None:
        for p in self.panels:
            keep = (p.index, p.has_hitch, p.has_bars, p.has_cables, p.has_brace)
            fresh = Panel(*keep)
            fresh.len_rear, fresh.len_front = self.cfg.rear_bar_range_m[1], self.cfg.front_bar_range_m[1]
            p.__dict__.update(fresh.__dict__)

    # -- apply to the model ------------------------------------------------------------------------------------------------
    def apply(self, sb, vmax: float) -> None:
        """Write the direct commands into the actuators, after the laws have written theirs."""
        from bar_geometry import trailer_cable_len
        from BaseSnakeController import calc_cable_len
        cfg, data, acts = sb.cfg, sb.data, sb.actuators
        rad = np.deg2rad
        r_max, f_max = cfg.rear_bar_range_m[1], cfg.front_bar_range_m[1]
        for p in self.panels:
            i = p.index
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
                if f"act_slide_rear_{j}" in acts:
                    data.actuator(f"act_slide_rear_{j}").ctrl = r_max - r_len
                if f"act_slide_front_{j + 1}" in acts:
                    data.actuator(f"act_slide_front_{j + 1}").ctrl = f_max - f_len
                data.actuator(f"act_yaw_rear_{j}").ctrl = yr
                data.actuator(f"act_yaw_front_{j + 1}").ctrl = yf
                if p.has_brace and f"act_pitch_rear_{j}" in acts:
                    data.actuator(f"act_pitch_rear_{j}").ctrl = rad(p.brace_deg)
                if p.has_cables:
                    for code, ys, zs in CODES:
                        data.actuator(f"cap_t{j}_t{j + 1}_{code}").ctrl = (
                            trailer_cable_len(yr, yf, (0.0, 0.0, 0.0), ys, zs, cfg, r_len, f_len)
                            - cfg.cable_preload_offset_m + delta[code])
            elif p.has_cables:
                for code, ys, zs in CODES:
                    data.actuator(f"cap_t{j}_t{j + 1}_{code}").ctrl = (
                        calc_cable_len(0.0, 0.0, 0.0, ys, zs, cfg) - cfg.cable_preload_offset_m + delta[code])
