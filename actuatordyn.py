"""Brace actuator dynamics (no Tk, no MuJoCo: headless-testable).

A lead-screw brace does not jump to its command: the command is a TARGET, the screw takes it up after a dead time and at a limited speed,
and a real screw has backlash and jitter. For each pitch brace this keeps target and actual (as stroke in mm and pitch in deg) and writes
the ACTUAL angle into the position servo. Switch 'brace' in SensorState: exist = the dynamics are on (off = the servo gets the target
at once, as before); noise = backlash and stroke jitter on top. Only the braces so far (A3, A5)."""
from __future__ import annotations

from collections import deque

import numpy as np


class BraceDynamics:
    def __init__(self, cfg, sensors):
        self.cfg, self.sn = cfg, sensors
        self.rng = np.random.default_rng(11)
        self.t_prev = None
        self.state: dict = {}          # actuator name -> dict(target_mm, actual_mm, target_deg, actual_deg)
        self._q: dict = {}             # actuator name -> deque of (time, target stroke mm)
        self._s: dict = {}             # actuator name -> actual stroke mm
        self._hold: dict = {}          # actuator name -> last stroke inside the backlash band

    def reset(self) -> None:
        self.t_prev, self._q, self._s, self._hold, self.state = None, {}, {}, {}, {}

    def _stroke(self, deg: float) -> float:
        return self.cfg.brace_lever_m * 1000.0 * float(np.sin(np.radians(deg)))

    def _angle(self, mm: float) -> float:
        return float(np.degrees(np.arcsin(np.clip(mm / (self.cfg.brace_lever_m * 1000.0), -1.0, 1.0))))

    def advance(self, name: str, target_deg: float, t: float, dt: float) -> float:
        """One actuator: target pitch (deg) in, actual pitch (deg) out."""
        cfg, sw = self.cfg, self.sn.sw["brace"]
        s_t = self._stroke(target_deg)
        if not sw.exist:                                          # ideal screw: the servo gets the target at once
            self._s[name] = s_t
            actual = s_t
        else:
            q = self._q.setdefault(name, deque())
            q.append((t, s_t))
            while len(q) > 1 and q[1][0] <= t - cfg.brace_delay_s:    # the command that was current one dead time ago
                q.popleft()
            goal = q[0][1]
            s = self._s.get(name, s_t)
            if sw.noise:                                          # backlash: the screw only follows once the command leaves the dead band
                half = 0.5 * cfg.brace_backlash_mm
                last = self._hold.get(name, goal)
                goal = last if abs(goal - last) <= half else goal - np.sign(goal - last) * half
                self._hold[name] = goal
            step = cfg.brace_stroke_rate_mm_s * dt
            s += float(np.clip(goal - s, -step, step))
            self._s[name] = s
            actual = s + (float(self.rng.normal(0.0, cfg.brace_noise_mm)) if sw.noise else 0.0)
        self.state[name] = dict(target_mm=s_t, actual_mm=actual, target_deg=target_deg, actual_deg=self._angle(actual))
        return self.state[name]["actual_deg"]

    def step(self, sb) -> None:
        """Called once per control step after the commands are in: replaces each brace servo set-point by the actual screw position."""
        data, cfg = sb.data, sb.cfg
        self.cfg = cfg
        t = float(data.time)
        dt = 0.0 if self.t_prev is None else max(0.0, min(t - self.t_prev, 0.1))
        self.t_prev = t
        for p in sb.ctl.direct.panels:
            if not (p.has_hitch and p.has_brace):
                continue
            tr, tf = p.brace_degs(cfg) if p.hitch_on else (0.0, 0.0)       # the algorithm holds the braces level (no pitch law yet)
            for name, tgt in ((f"act_pitch_rear_{p.index}", tr), (f"act_pitch_front_{p.index + 1}", tf)):
                if name in sb.actuators:
                    data.actuator(name).ctrl = float(np.radians(self.advance(name, tgt, t, dt)))
