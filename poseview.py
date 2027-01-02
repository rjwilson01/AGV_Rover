"""Drawing, hit testing, dragging and the maths of the graphical Pose window (posewin.py). No Tk here (test_pose.py).

TOP view, lead to the right, port upwards. The levels, lowest first:
    L1 wheels   each wheel's speed (drag an arrow tip); the difference left/right is what turns a chassis
    L2 yaw      each chassis's angle to the drawbar (drag its free end); the wheel difference runs until it is there, then stops
    L3 turns    a turn radius for EACH chassis (its slider under its numbers; the gauge at the side sets all), because a turn reaches
                them at different times; each chassis's yaw angle and wheel difference follow from its own radius
    L4 path     the lead follows the stick or a clicked path, the controller steers the followers along the lead's track
It reads and writes the same panels as the Actuators window (directstate.py), so the two stay in step.
"""
from __future__ import annotations

import math

import numpy as np

import hitch_levels as hl
from manual import JOY_DEADZONE

W, H = 1080, 640
S = 95.0                                    # px per metre in the train's own view: the centre of the tightest turn still fits above
TRAIN_Y = 230.0                             # screen y of the middle of the train
SW, SW_MIN, SW_MAX = 80.0, 20.0, 200.0      # px per metre in the path (world) view: to start with, and the mouse-wheel limits
X0 = 780.0                                  # the lead's centre on screen (train view), before the shift right
HALF_L, HALF_W, WHEEL_HALF_L, WHEEL_HALF_W = 0.45, 0.30, 0.15, 0.064
ARROW = 0.8                                 # m of arrow per m/s of wheel speed
KAPPA_MAX = 1.0 / 2.2                       # 1/m, the gauge ends (PLACEHOLDER: tightest turn offered)
LOOKAHEAD_M, PATH_SPEED = 1.2, 0.4          # PLACEHOLDER: path follower (pure pursuit) aim distance and speed
BLUE, INK, GREY, AMBER = "#1f5fbf", "#222222", "#8a8a8a", "#d9822b"
LADDER = (("L4", "path / joystick"), ("L3", "turn radii"), ("L2", "yaw angles"), ("L1", "wheel speeds"))
LAD_X, LAD_Y, LAD_W, LAD_H = 14, 14, 150, 34
GAUGE_X, GAUGE_TOP, GAUGE_BOT = 1040.0, 90.0, 510.0      # curvature
SPEED_Y, SPEED_X0, SPEED_X1 = 610.0, 340.0, 740.0
PAD, PAD_R = (90.0, 540.0), 62.0                         # joystick
CLEAR_BOX = (14.0, 160.0, 164.0, 190.0)
TABLE_Y = 446.0                                          # the numbers under the train
LEGEND = ("left wheel m/s", "right wheel m/s", "difference R-L m/s", "yaw deg", "yaw asked deg", "turn radius m")
TURN_Y = TABLE_Y + 17 * 7 + 6                            # each chassis's turn slider, left = port


# -- maths --------------------------------------------------------------------------------------------------------------------
def turn_yaw_deg(pivot_m: float, bar_m: float, kappa: float) -> float:
    """Angle between a chassis and the drawbar in a steady turn, both axles on a circle of radius 1/|kappa|: each drawbar pivot (pivot_m
    inboard of its axle) is then on radius sqrt(R^2 + p^2) and the bar is a chord of that circle."""
    if abs(kappa) < 1e-9:
        return 0.0
    r = 1.0 / abs(kappa)
    half_chord = math.asin(min(1.0, bar_m / (2.0 * math.hypot(r, pivot_m))))
    return math.copysign(math.degrees(math.atan2(pivot_m, r) + half_chord), kappa)


def targets(g: hl.Geom, kappas: list) -> list:
    """Yaw target of every chassis (+ = nose to port of its drawbar) from its OWN turn: the lead turns in by +psi, a follower trails
    by -psi. Exact when all are equal (a steady turn); while a turn is passing down the train it is each end's share of the bend."""
    return [(1.0 if i == 0 else -1.0) * turn_yaw_deg(g.pivot_m, g.bar_m, k) for i, k in enumerate(kappas)]


def stick_for(ctl, v: float, kappa: float) -> tuple[float, float]:
    """The stick (x, y) that gives the lead speed v and curvature kappa: the inverse of manual's dead-zone shaping."""
    def un(value, full):
        u = max(-1.0, min(1.0, value / full)) if full else 0.0
        return 0.0 if u == 0.0 else math.copysign(abs(u) * (1.0 - JOY_DEADZONE) + JOY_DEADZONE, u)
    return -un(kappa, ctl.get("joy_kappa_max")), un(v, ctl.get("joy_speed_max"))


def pursue(pts, at: int, pose, lookahead: float = LOOKAHEAD_M):
    """Pure pursuit: (kappa, new index, arrived). pts = finely split path, pose = (x, y, heading) of the lead."""
    x, y, h = pose
    end = min(len(pts), at + int(2.0 * lookahead / 0.05) + 1)          # only just ahead: a path that crosses itself stays in order
    near = min(range(at, end), key=lambda i: math.hypot(pts[i][0] - x, pts[i][1] - y))
    aim = next((p for p in pts[near:] if math.hypot(p[0] - x, p[1] - y) >= lookahead), pts[-1])
    dist = max(math.hypot(aim[0] - x, aim[1] - y), 1e-6)
    alpha = math.atan2(aim[1] - y, aim[0] - x) - h
    arrived = near >= len(pts) - 2 or (math.hypot(pts[-1][0] - x, pts[-1][1] - y) < 0.3)
    return 2.0 * math.sin(alpha) / dist, near, arrived


def split(start, path, step_m: float = 0.05) -> list:
    out, last = [], start
    for p in path:
        n = max(1, int(math.dist(last, p) / step_m))
        out += [(last[0] + (p[0] - last[0]) * i / n, last[1] + (p[1] - last[1]) * i / n) for i in range(n)]
        last = p
    return out + [last]


def step(direct, sb, vmax: float) -> None:
    """Called every simulation step (DirectState.apply), before the panels are applied."""
    pose, panels = direct.pose, direct.panels
    if pose.kappas is not None:                                        # L3: keep each chassis's target and wheel difference
        now = tuple((p.wheel_level, p.yaw_mode, p.yaw_target) for p in panels)
        if pose.wrote is not None and pose.wrote != now:
            pose.kappas, pose.wrote = None, None                       # changed elsewhere: let go
        else:
            g = hl.Geom.from_cfg(sb.cfg)
            for p, t, k in zip(panels, targets(g, pose.kappas), pose.kappas):
                p.yaw_target = t
                p.yaw_ff = 0.5 * pose.speed * k * sb.cfg.track_width_m
            pose.wrote = tuple((p.wheel_level, p.yaw_mode, p.yaw_target) for p in panels)
    if pose.kappas is None:
        for p in panels:
            p.yaw_ff = 0.0
    for p in panels:                                                   # L2 and L3: one forward speed for all, the stick's y
        if p.wheels_on and p.yaw_mode and p.wheel_level == 3 and vmax > 0:
            p.joy[1] = float(np.clip(pose.speed / vmax, -1.0, 1.0))
    if pose.follow:
        if len(pose.path) < 2 or any(p.wheels_on for p in panels) or sb.swapped:
            pose.follow = False
            sb.ctl.centre_joystick()
            return
        b = sb.data.body("trailer_1")
        r = np.asarray(b.xmat, dtype=float).reshape(3, 3)
        here = (float(b.xpos[0]), float(b.xpos[1]), math.atan2(r[1, 0], r[0, 0]))
        kappa, pose.at, arrived = pursue(split(pose.path[0], pose.path[1:]), pose.at, here)
        if arrived:
            pose.follow = False
            sb.ctl.centre_joystick()
            return
        v = abs(pose.speed) or PATH_SPEED
        kappa = max(-KAPPA_MAX, min(KAPPA_MAX, kappa))
        sb.ctl.set_steer_mode("joystick")                  # the followers' speed and track come from this
        sb.ctl.set_joystick(*stick_for(sb.ctl, v, kappa))
        # The lead's own wheels are set from the path directly: through the stick it turns less than asked and is held to a wide radius
        half = 0.5 * v * kappa * sb.cfg.track_width_m
        sb.data.actuator("m_t1_l").ctrl = (v - half) / sb.cfg.wheel_radius_m
        sb.data.actuator("m_t1_r").ctrl = (v + half) / sb.cfg.wheel_radius_m


# -- levels -------------------------------------------------------------------------------------------------------------------
def level_name(direct) -> str:
    ps = direct.panels
    if not any(p.wheels_on for p in ps):
        return "L4"
    if all(p.wheels_on and p.wheel_level == 3 and p.yaw_mode for p in ps):
        return "L3" if direct.pose.kappas is not None else "L2"
    return "L1"


def take(sb, name: str) -> None:
    """Switch to a level, starting from what the wheels and angles are doing now."""
    direct = sb.ctl.direct
    pose, panels, vmax = direct.pose, direct.panels, sb.ctl.get("joy_speed_max")
    before = level_name(direct)
    now = [p.wheel_speeds_mps(vmax) if p.wheels_on else (p.algo.get("wheel_l_mps", 0.0), p.algo.get("wheel_r_mps", 0.0)) for p in panels]
    pose.kappas, pose.wrote = None, None
    if name != "L4":
        pose.follow = False
    if name == "L1":
        for p, (left, right) in zip(panels, now):
            p.yaw_mode = False
            p.set_wheel_level(2)
            p.wheel_l, p.wheel_r = left, right
    elif name in ("L2", "L3"):
        if before not in ("L2", "L3"):
            pose.speed = sum(a + b for a, b in now) / (2.0 * len(panels))
        for p in panels:
            p.turn_to_angle(sb)
            p.set_wheel_level(3)
            p.joy[:] = [0.0, max(-1.0, min(1.0, pose.speed / vmax))]
            p.yaw_mode, p.yaw_target = True, round(p.yaw_now or 0.0, 1)
        if name == "L3":
            pose.kappas = [0.0] * len(panels)
    else:
        for p in panels:
            p.yaw_mode = False
            p.set_wheel_level(0)
        pose.speed = 0.0
        sb.ctl.set_steer_mode("joystick")
        sb.ctl.centre_joystick()


# -- where things are on screen -----------------------------------------------------------------------------------------------
def poses(sb) -> list:
    """Measured (x, y, heading) of every chassis, world."""
    out = []
    for i in range(1, len(sb.ctl.direct.panels) + 1):
        b = sb.data.body(f"trailer_{i}")
        r = np.asarray(b.xmat, dtype=float).reshape(3, 3)
        out.append((float(b.xpos[0]), float(b.xpos[1]), math.atan2(r[1, 0], r[0, 0])))
    return out


def local(pose, x: float, y: float) -> tuple[float, float]:
    """A point fixed to a chassis (x forward, y port) -> the frame the pose is in."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return pose[0] + c * x - s * y, pose[1] + s * x + c * y


def in_lead_frame(world: list) -> list:
    x0, y0, h0 = world[0]
    c, s = math.cos(h0), math.sin(h0)
    return [(c * (x - x0) + s * (y - y0), -s * (x - x0) + c * (y - y0), h - h0) for x, y, h in world]


class View:
    """px <-> m. world = True for the path view, centred on `at`."""

    def __init__(self, sb, at=(0.0, 0.0), sw=SW):
        self.world = level_name(sb.ctl.direct) == "L4"
        self.poses = poses(sb) if self.world else in_lead_frame(poses(sb))
        if self.world:
            self.s, self.x0, self.y0 = sw, 540.0 - at[0] * sw, 300.0 + at[1] * sw
            return
        g = hl.Geom.from_cfg(sb.cfg)
        self.s = min(S, 640.0 / max((len(self.poses) - 1) * (g.bar_m + 2.0 * g.pivot_m), 1e-6))      # any number of chassis fits
        ys = [p[1] for p in self.poses]
        self.s = min(self.s, 300.0 / (max(ys) - min(ys) + 1.2))                                      # and stays above the numbers
        self.x0, self.y0 = X0 + 40.0, TRAIN_Y + 0.5 * (min(ys) + max(ys)) * self.s                    # a curved train stays centred

    def px(self, x: float, y: float) -> tuple[float, float]:
        return self.x0 + x * self.s, self.y0 - y * self.s

    def m(self, px: float, py: float) -> tuple[float, float]:
        return (px - self.x0) / self.s, (self.y0 - py) / self.s


def pivot_of(g: hl.Geom, i: int, pose) -> tuple[float, float]:
    """The drawbar pivot of chassis i (0 = lead): behind the lead's centre, ahead of a follower's."""
    return local(pose, -g.pivot_m if i == 0 else g.pivot_m, 0.0)


def asked_pose(g: hl.Geom, i: int, ps: list, yaw_deg: float) -> tuple:
    """Where chassis i would be at this yaw to its drawbar, swung about its pivot."""
    head = bar_heading(g, i, ps) + math.radians(yaw_deg)
    pv = pivot_of(g, i, ps[i])
    sign = 1.0 if i == 0 else -1.0
    return pv[0] + sign * g.pivot_m * math.cos(head), pv[1] + sign * g.pivot_m * math.sin(head), head


def bar_heading(g: hl.Geom, i: int, ps: list) -> float:
    """Which way chassis i's drawbar points (towards the lead)."""
    a, b = (0, 1) if i == 0 else (i - 1, i)
    pa, pb = pivot_of(g, a, ps[a]), local(ps[b], g.pivot_m, 0.0)
    return math.atan2(pa[1] - pb[1], pa[0] - pb[0])


def wheel_speeds(sb, p) -> tuple[float, float]:
    """(left, right) asked of chassis p now."""
    if p.wheels_on:
        return p.wheel_speeds_mps(sb.ctl.get("joy_speed_max"))
    return p.algo.get("wheel_l_mps", 0.0), p.algo.get("wheel_r_mps", 0.0)


def gauge_y(kappa: float) -> float:
    return 0.5 * (GAUGE_TOP + GAUGE_BOT) - kappa / KAPPA_MAX * 0.5 * (GAUGE_BOT - GAUGE_TOP)


def turn_of(pose, i: int) -> float:
    return pose.kappas[i] if pose.kappas is not None else 0.0


def common_kappa(pose) -> float:
    """What the side gauge shows: the turn all chassis share, else the lead's."""
    return turn_of(pose, 0)


def column_gap(view) -> float:
    """Spacing of the number columns (px): fixed by how many chassis there are, not by how the train is drawn."""
    return min(190.0, 720.0 / len(view.poses))


def column_x(view, g: hl.Geom, i: int) -> float:
    return X0 + 40.0 - i * column_gap(view)


def turn_half(view, g: hl.Geom) -> float:
    """Half length of a chassis's turn slider (px): fits under its column however many there are."""
    return min(60.0, 0.4 * column_gap(view))


def speed_x(sb, v: float) -> float:
    return 0.5 * (SPEED_X0 + SPEED_X1) + v / sb.ctl.get("joy_speed_max") * 0.5 * (SPEED_X1 - SPEED_X0)


def handles(sb, view: View) -> dict:
    """{(kind, chassis number or 0, side or ''): (px, py)} of everything that can be dragged at the present level."""
    direct = sb.ctl.direct
    now = level_name(direct)
    g = hl.Geom.from_cfg(sb.cfg)
    y_w = sb.cfg.wheel_y_offset_m
    out = {}
    if now == "L4":
        out[("stick", 0, "")] = (PAD[0] + sb.ctl.joy[0] * PAD_R, PAD[1] - sb.ctl.joy[1] * PAD_R)
    if now != "L1":
        out[("speed", 0, "")] = (speed_x(sb, direct.pose.speed), SPEED_Y)
    out[("kappa", 0, "")] = (GAUGE_X, gauge_y(common_kappa(direct.pose)))
    for i, p in enumerate(direct.panels):
        pose = view.poses[i]
        if not view.world:
            for side, v, y in zip(("l", "r"), wheel_speeds(sb, p), (y_w, -y_w)):
                out[("L1", p.index, side)] = view.px(*local(pose, ARROW * v, y))
            tx = column_x(view, g, i)
            out[("turn", p.index, "")] = (tx - turn_of(direct.pose, i) / KAPPA_MAX * turn_half(view, g), TURN_Y)      # left = port
            out[("L2", p.index, "")] = view.px(*local(pose, HALF_L + 0.3 if i == 0 else -(HALF_L + 0.3), 0.0))
    return out


def hit(sb, view: View, x: float, y: float, radius: float = 14.0):
    """What is under the pixel: a handle key, ("level", name, ""), ("clear", 0, ""), ("plane", 0, "") or None."""
    for k, (name, _) in enumerate(LADDER):
        if LAD_X <= x <= LAD_X + LAD_W and LAD_Y + k * LAD_H <= y < LAD_Y + (k + 1) * LAD_H:
            return "level", name, ""
    if view.world and CLEAR_BOX[0] <= x <= CLEAR_BOX[2] and CLEAR_BOX[1] <= y <= CLEAR_BOX[3]:
        return "clear", 0, ""
    hs = handles(sb, view)
    best = min(hs.items(), key=lambda kv: math.dist(kv[1], (x, y)))
    if math.dist(best[1], (x, y)) <= radius:
        return best[0]
    if math.dist(PAD, (x, y)) <= PAD_R and view.world:
        return "stick", 0, ""
    if abs(x - GAUGE_X) <= 14 and GAUGE_TOP - 10 <= y <= GAUGE_BOT + 10:
        return "kappa", 0, ""
    if abs(y - SPEED_Y) <= 14 and SPEED_X0 - 10 <= x <= SPEED_X1 + 10 and level_name(sb.ctl.direct) != "L1":
        return "speed", 0, ""
    if view.world and 180 <= x <= 990 and 50 <= y <= 580:
        return "plane", 0, ""
    return None


# -- setting things -----------------------------------------------------------------------------------------------------------
def value(sb, what) -> tuple[float, str, float, float]:
    """(value now, unit, lowest, highest) for typing it in."""
    kind, i, side = what
    direct = sb.ctl.direct
    vmax = sb.ctl.get("joy_speed_max")
    if kind == "speed":
        return direct.pose.speed, "m/s", -vmax, vmax
    if kind in ("kappa", "turn"):                                       # typed as a radius: + port, - starboard, 0 straight
        k = common_kappa(direct.pose) if kind == "kappa" else turn_of(direct.pose, i - 1)
        return (0.0 if abs(k) < 1e-9 else 1.0 / k), "m radius, 0 = straight", -1000.0, 1000.0
    p = direct.panels[i - 1]
    if kind == "L1":
        return wheel_speeds(sb, p)[0 if side == "l" else 1], "m/s", -vmax, vmax
    return (p.yaw_target if p.yaw_mode else (p.yaw_now or 0.0)), "deg", -45.0, 45.0


def set_value(sb, what, new: float) -> None:
    """Set a handle, by drag or by typing: takes that handle's level first."""
    kind, i, side = what
    direct = sb.ctl.direct
    if kind in ("kappa", "turn"):                                       # typed value is a radius
        r = float(new)
        set_kappa(sb, 0.0 if r == 0.0 else 1.0 / r, i if kind == "turn" else 0)
        return
    _, _, lo, hi = value(sb, what)
    new = max(lo, min(hi, float(new)))
    if kind == "speed":
        direct.pose.speed = new
        return
    if kind == "L1":
        if level_name(direct) != "L1":
            take(sb, "L1")
        p = direct.panels[i - 1]
        if p.wheel_level != 2:
            left, right = wheel_speeds(sb, p)
            p.yaw_mode = False
            p.set_wheel_level(2)
            p.wheel_l, p.wheel_r = left, right
        setattr(p, "wheel_l" if side == "l" else "wheel_r", new)
        return
    if level_name(direct) != "L2":
        take(sb, "L2")
    direct.panels[i - 1].yaw_target = new


def set_kappa(sb, kappa: float, chassis: int = 0) -> None:
    """The turn of one chassis (its number), or of all of them (0)."""
    if level_name(sb.ctl.direct) != "L3":
        take(sb, "L3")
    k = max(-KAPPA_MAX, min(KAPPA_MAX, kappa))
    kappas = sb.ctl.direct.pose.kappas
    for i in range(len(kappas)):
        if chassis in (0, i + 1):
            kappas[i] = k


def drag(sb, view: View, what, x: float, y: float) -> None:
    """Move the handle to the pixel (x, y)."""
    kind, i, side = what
    vmax = sb.ctl.get("joy_speed_max")
    g = hl.Geom.from_cfg(sb.cfg)
    if kind == "speed":
        v = (x - 0.5 * (SPEED_X0 + SPEED_X1)) / (0.5 * (SPEED_X1 - SPEED_X0)) * vmax
        set_value(sb, what, 0.0 if abs(v) < 0.03 else v)
    elif kind == "kappa":
        k = (0.5 * (GAUGE_TOP + GAUGE_BOT) - y) / (0.5 * (GAUGE_BOT - GAUGE_TOP)) * KAPPA_MAX
        set_kappa(sb, 0.0 if abs(k) < 0.015 else k)
    elif kind == "turn":
        k = (column_x(view, g, i - 1) - x) / turn_half(view, g) * KAPPA_MAX
        set_kappa(sb, 0.0 if abs(k) < 0.03 else k, i)
    elif kind == "stick":
        sb.ctl.direct.pose.follow = False
        sb.ctl.set_steer_mode("joystick")
        dx, dy = (x - PAD[0]) / PAD_R, (PAD[1] - y) / PAD_R
        n = max(1.0, math.hypot(dx, dy))
        sb.ctl.set_joystick(dx / n, dy / n)
    elif kind == "L1":
        pose = view.poses[i - 1]
        mx, my = view.m(x, y)
        v = ((mx - pose[0]) * math.cos(pose[2]) + (my - pose[1]) * math.sin(pose[2])) / ARROW
        set_value(sb, what, 0.0 if abs(v) < 0.03 else v)
    elif kind == "L2":
        pose = view.poses[i - 1]
        px_, py_ = pivot_of(g, i - 1, pose)
        mx, my = view.m(x, y)
        heading = math.atan2(my - py_, mx - px_) + (0.0 if i == 1 else math.pi)
        yaw = heading - bar_heading(g, i - 1, view.poses)
        set_value(sb, what, round(math.degrees(math.atan2(math.sin(yaw), math.cos(yaw))), 1))


def add_point(sb, view: View, x: float, y: float) -> None:
    """A click on the plane in L4: the next point of the lead's path (the first click starts it at the lead)."""
    pose = sb.ctl.direct.pose
    if not pose.follow:
        lead = view.poses[0]
        pose.path, pose.at = [(lead[0], lead[1])], 0
    pose.path.append(view.m(x, y))
    pose.follow = True


def clear_path(sb) -> None:
    sb.ctl.direct.pose.path, sb.ctl.direct.pose.follow, sb.ctl.direct.pose.at = [], False, 0
    sb.ctl.centre_joystick()


def tip_text(sb, what) -> str:
    kind, i, side = what
    if kind == "stick":
        v, k = sb.ctl.joystick_command()
        return f"L4 lead: {v:+.2f} m/s, curvature {k:+.2f} 1/m"
    if kind in ("kappa", "turn"):
        who = "all chassis" if kind == "kappa" else f"chassis {i}"
        k = common_kappa(sb.ctl.direct.pose) if kind == "kappa" else turn_of(sb.ctl.direct.pose, i - 1)
        return f"L3 {who} straight" if abs(k) < 1e-9 else f"L3 {who} radius {abs(1 / k):.1f} m to {'port' if k > 0 else 'starboard'}"
    v = value(sb, what)[0]
    if kind == "speed":
        return f"forward speed {v:+.2f} m/s"
    if kind == "L1":
        left, right = wheel_speeds(sb, sb.ctl.direct.panels[i - 1])
        return f"L1 chassis {i} {'left' if side == 'l' else 'right'} {v:+.2f} m/s (difference R-L {right - left:+.2f})"
    return f"L2 chassis {i} yaw {v:+.1f} deg to the drawbar"


# -- drawing ------------------------------------------------------------------------------------------------------------------
def _box(c, view: View, pose, hl_, hw, at=(0.0, 0.0), **kw):
    pts = []
    for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
        pts += list(view.px(*local(pose, at[0] + sx * hl_, at[1] + sy * hw)))
    c.create_polygon(*pts, **kw)


def _dot(c, at, r, **kw):
    c.create_oval(at[0] - r, at[1] - r, at[0] + r, at[1] + r, **kw)


def draw(c, sb, view: View, tip: tuple | None = None) -> None:
    c.delete("all")
    direct = sb.ctl.direct
    g = hl.Geom.from_cfg(sb.cfg)
    now = level_name(direct)
    pose_s = direct.pose
    ps = view.poses
    y_w = sb.cfg.wheel_y_offset_m
    if not view.world:
        for i, (p, panel) in enumerate(zip(ps, direct.panels)):         # L3: each chassis's circle and centre, drawn where
            if panel.yaw_mode and now == "L3":                           # it is asked to be: equal radii then share one centre
                p = asked_pose(g, i, ps, panel.yaw_target)
            k = turn_of(pose_s, i)
            if abs(k) < 1e-9:
                continue
            r = 1.0 / k
            centre = local(p, 0.0, r)
            c.create_line(*view.px(p[0], p[1]), *view.px(*centre), fill=AMBER, dash=(2, 4))
            arc = []
            for n in range(-10, 11):                                     # a piece of the circle, 1.5 m either side of the chassis
                a = p[2] - math.copysign(math.pi / 2.0, r) + n * 0.15 / r
                arc += view.px(centre[0] + abs(r) * math.cos(a), centre[1] + abs(r) * math.sin(a))
            c.create_line(*arc, fill=AMBER, dash=(6, 4))
            at_ = view.px(*centre)
            if 0 < at_[0] < W and 0 < at_[1] < H:
                _dot(c, at_, 5, fill=AMBER, outline="")
    if view.world and pose_s.path:
        flat = [v for p in pose_s.path for v in view.px(*p)]
        if len(flat) >= 4:
            c.create_line(*flat, fill=AMBER, width=2, dash=() if pose_s.follow else (4, 4))
        for p in pose_s.path[1:]:
            _dot(c, view.px(*p), 4, fill=AMBER, outline="")
    for i in range(len(ps) - 1):                                         # drawbars
        c.create_line(*view.px(*pivot_of(g, i, ps[i])), *view.px(*local(ps[i + 1], g.pivot_m, 0.0)), fill="#555", width=6 if not view.world else 3)
    for i, (p, panel) in enumerate(zip(ps, direct.panels)):
        _box(c, view, p, HALF_L, HALF_W, fill="#e8eef7", outline=INK, width=2)
        for y in (y_w, -y_w):
            _box(c, view, p, WHEEL_HALF_L, WHEEL_HALF_W, at=(0.0, y), fill="#444", outline="")
        c.create_line(*view.px(*local(p, 0.0, 0.0)), *view.px(*local(p, HALF_L, 0.0)), fill=INK, arrow="last")
        _dot(c, view.px(*pivot_of(g, i, p)), 5 if not view.world else 3, fill="white", outline=INK, width=2)
        if view.world:
            continue
        left, right = wheel_speeds(sb, panel)
        for v, meas, y in ((left, panel.wheel_now[0], y_w), (right, panel.wheel_now[1], -y_w)):
            out = math.copysign(0.09, y)
            c.create_line(*view.px(*local(p, 0.0, y + out)), *view.px(*local(p, ARROW * meas, y + out)), fill=GREY, width=2)
            c.create_line(*view.px(*local(p, 0.0, y)), *view.px(*local(p, ARROW * v, y)), fill=BLUE, width=4)
        if panel.yaw_mode and now in ("L2", "L3"):                        # where the chassis is asked to be, about its pivot
            ghost = asked_pose(g, i, ps, panel.yaw_target)
            _box(c, view, ghost, HALF_L, HALF_W, fill="", outline=BLUE, dash=(5, 4))
        k_i = turn_of(pose_s, i)
        column = (f"CHASSIS {panel.index}", f"{left:+.2f}", f"{right:+.2f}", f"{right - left:+.2f}",
                  "--" if panel.yaw_now is None else f"{panel.yaw_now:+.1f}", f"{panel.yaw_target:+.1f}" if panel.yaw_mode else "--",
                  "straight" if abs(k_i) < 1e-9 else f"{abs(1 / k_i):.1f} {'port' if k_i > 0 else 'stbd'}")
        tx = column_x(view, g, i)                                        # one column of numbers per chassis, named by the legend
        for k, line in enumerate(column):
            c.create_text(tx, TABLE_Y + 17 * k, text=line, fill=INK, font=("Courier", 10) if k else ("TkDefaultFont", 10, "bold"))
    if not view.world:
        for k, line in enumerate(LEGEND):
            c.create_text(14, TABLE_Y + 17 * (k + 1), anchor="w", text=line, fill=INK, font=("TkDefaultFont", 9))
    for (kind, i, _), at in handles(sb, view).items():
        fill = BLUE if kind == now or (kind, now) == ("kappa", "L3") else "white"
        if kind == "L1":
            c.create_rectangle(at[0] - 6, at[1] - 6, at[0] + 6, at[1] + 6, fill=fill, outline=BLUE, width=2)
        elif kind == "L2":
            _dot(c, at, 9, fill=fill, outline=BLUE, width=3)
        elif kind == "turn":
            mid = column_x(view, g, i - 1)
            c.create_line(mid - turn_half(view, g), TURN_Y, mid + turn_half(view, g), TURN_Y, fill="#9aa3ad", width=3)
            c.create_line(mid, TURN_Y - 7, mid, TURN_Y + 7, fill="#9aa3ad")
            c.create_polygon(at[0], at[1] - 8, at[0] + 8, at[1], at[0], at[1] + 8, at[0] - 8, at[1],
                             fill=BLUE if now == "L3" else "white", outline=BLUE, width=2)
    # gauges, ladder, path controls
    c.create_line(GAUGE_X, GAUGE_TOP, GAUGE_X, GAUGE_BOT, fill="#9aa3ad", width=4)
    for k, label in ((KAPPA_MAX, "port"), (0.0, "straight"), (-KAPPA_MAX, "stbd")):
        c.create_line(GAUGE_X - 10, gauge_y(k), GAUGE_X + 10, gauge_y(k), fill="#9aa3ad")
        c.create_text(GAUGE_X - 16, gauge_y(k), anchor="e", text=label, fill=GREY, font=("TkDefaultFont", 8))
    c.create_text(GAUGE_X, GAUGE_TOP - 22, text="L3 all", fill=INK, font=("TkDefaultFont", 9))
    at = handles(sb, view)[("kappa", 0, "")]
    c.create_polygon(at[0], at[1] - 11, at[0] + 11, at[1], at[0], at[1] + 11, at[0] - 11, at[1], fill=BLUE if now == "L3" else "white", outline=BLUE, width=3)
    if now != "L1":
        c.create_line(SPEED_X0, SPEED_Y, SPEED_X1, SPEED_Y, fill="#9aa3ad", width=4)
        c.create_line(0.5 * (SPEED_X0 + SPEED_X1), SPEED_Y - 9, 0.5 * (SPEED_X0 + SPEED_X1), SPEED_Y + 9, fill="#9aa3ad")
        _dot(c, (speed_x(sb, pose_s.speed), SPEED_Y), 9, fill=BLUE, outline=BLUE)
        label = f"path speed {pose_s.speed or PATH_SPEED:.2f} m/s" if now == "L4" else f"forward speed {pose_s.speed:+.2f} m/s"
        c.create_text(SPEED_X0 - 12, SPEED_Y, anchor="e", text=label, fill=INK, font=("TkDefaultFont", 9))
    for k, (name, what) in enumerate(LADDER):
        y = LAD_Y + k * LAD_H
        on = name == now
        c.create_rectangle(LAD_X, y, LAD_X + LAD_W, y + LAD_H - 3, fill=BLUE if on else "#eef0f3", outline="#9aa3ad")
        c.create_text(LAD_X + 8, y + (LAD_H - 3) / 2, anchor="w", text=f"{name}  {what}", fill="white" if on else INK,
                      font=("TkDefaultFont", 9, "bold" if on else "normal"))
    if view.world:
        c.create_rectangle(*CLEAR_BOX, fill="#fff2cc", outline="#b08a2e")
        c.create_text(0.5 * (CLEAR_BOX[0] + CLEAR_BOX[2]), 0.5 * (CLEAR_BOX[1] + CLEAR_BOX[3]), text="clear path", fill=INK, font=("TkDefaultFont", 9))
        c.create_text(540, 24, text="click to add points to the lead's path, or drag the stick; mouse wheel zooms", fill=GREY, font=("TkDefaultFont", 9))
        _dot(c, PAD, PAD_R, fill="#f4f5f7", outline="#9aa3ad", width=2)
        _dot(c, (PAD[0] + sb.ctl.joy[0] * PAD_R, PAD[1] - sb.ctl.joy[1] * PAD_R), 13, fill=BLUE, outline="")
        c.create_text(PAD[0], PAD[1] + PAD_R + 14, text="joystick (lead)", fill=INK, font=("TkDefaultFont", 9))
    c.create_text(W - 10, H - 6, anchor="se", fill=GREY, font=("TkDefaultFont", 8), text="right-click a handle to type a value")
    if tip is not None:
        what, x, y = tip
        text = tip_text(sb, what)
        w = 8.0 * len(text) + 14
        x0 = max(4.0, min(W - w - 4.0, x + 16))
        y0 = y - 42 if y > 60 else y + 18
        c.create_rectangle(x0, y0, x0 + w, y0 + 24, fill="#ffffe1", outline=INK)
        c.create_text(x0 + w / 2, y0 + 12, text=text, font=("Courier", 9), fill=INK)
