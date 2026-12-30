"""Brace actuator dynamics (no Tk, no MuJoCo: headless-testable).

A lead-screw brace does not jump to its command: the command is a TARGET, the screw takes it up after a dead time and at a limited speed,
and a real screw has backlash and jitter. For each pitch brace this keeps target and actual (as stroke in mm and pitch in deg) and writes
the ACTUAL angle into the position servo. Switch 'brace' in SensorState: exist = the dynamics are on (off = the servo gets the target
at once, as before); noise = backlash and stroke jitter on top. Only the braces so far (A3, A5)."""
from __future__ import annotations

from collections import deque

import numpy as np

from hitch_levels import pitch_from_stroke_deg, stroke_from_pitch_mm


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
        return stroke_from_pitch_mm(self.cfg.brace_d_m, self.cfg.brace_h_m, deg)

    def _angle(self, mm: float) -> float:
        return pitch_from_stroke_deg(self.cfg.brace_d_m, self.cfg.brace_h_m, mm)

    def advance(self, name: str, target_deg: float, t: float, dt: float) -> float:
        """One actuator: target pitch (deg) in, actual pitch (deg) out."""
        cfg, sw = self.cfg, self.sn.sw["brace"]
        s_t = self._stroke(target_deg)
        actual = screw_advance(self.rng, self._q, self._s, self._hold, name, s_t, t, dt, cfg.brace_stroke_rate_mm_s, cfg.brace_delay_s,
                               cfg.brace_backlash_mm, cfg.brace_noise_mm, sw.exist, sw.noise)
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


def screw_advance(rng, q, state, hold, name, s_t, t, dt, rate, delay, backlash, noise_mm, exist, noisy):
    """One lead screw: target stroke s_t (mm) in, actual stroke (mm) out. Dead time `delay`, speed limit `rate` mm/s; with `noisy` also backlash
    and jitter. exist False = ideal (the target at once)."""
    if not exist:
        state[name] = s_t
        return s_t
    d = q.setdefault(name, deque())
    d.append((t, s_t))
    while len(d) > 1 and d[1][0] <= t - delay:
        d.popleft()
    goal = d[0][1]
    s = state.get(name, s_t)
    if noisy:
        half = 0.5 * backlash
        last = hold.get(name, goal)
        goal = last if abs(goal - last) <= half else goal - np.sign(goal - last) * half
        hold[name] = goal
    step = rate * dt
    s += float(np.clip(goal - s, -step, step))
    state[name] = s
    return s + (float(rng.normal(0.0, noise_mm)) if noisy else 0.0)


class SlideDynamics:
    """The telescoping bars' lead screws (A2, A3, A4, A5 with slides): the slide servo's command is a target, the servo gets the screw's actual
    retraction. Switch 'slide' in SensorState (exist = dynamics on, noise = backlash + jitter)."""

    def __init__(self, cfg, sensors):
        self.cfg, self.sn = cfg, sensors
        self.rng = np.random.default_rng(13)
        self.t_prev = None
        self.state: dict = {}          # name -> dict(target_mm, actual_mm)
        self._q, self._s, self._hold = {}, {}, {}

    def step(self, sb) -> None:
        data, cfg = sb.data, sb.cfg
        self.cfg = cfg
        t = float(data.time)
        dt = 0.0 if self.t_prev is None else max(0.0, min(t - self.t_prev, 0.1))
        self.t_prev = t
        sw = self.sn.sw["slide"]
        for name in sb.actuators:
            if not name.startswith("act_slide_"):
                continue
            tgt = float(np.asarray(data.actuator(name).ctrl).item()) * 1000.0
            act = screw_advance(self.rng, self._q, self._s, self._hold, name, tgt, t, dt, cfg.slide_stroke_rate_mm_s, cfg.slide_delay_s,
                                cfg.slide_backlash_mm, cfg.slide_noise_mm, sw.exist, sw.noise)
            self.state[name] = dict(target_mm=tgt, actual_mm=act)
            data.actuator(name).ctrl = act / 1000.0
