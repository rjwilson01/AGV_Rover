"""Drawing, hit testing and dragging for the graphical Hitch window (hitchwin.py). No Tk here: draw() takes any canvas with the usual
create_* / delete methods, so it can be tested headless (test_hitch.py).

SIDE view, lead to the right: chassis 1's rear end on the right, chassis 2's front end on the left, the rigid drawbar between the two
pivots and a brace under each end. Solid = measured, dashed blue = where the present command should come to rest (flat straight pair).
Every handle can be dragged, and dragging it takes that level:
    big circle on a chassis     L3  that chassis's pitch
    diamond on the drawbar      L2  the drawbar pitch relative to that chassis
    square on a brace           L1  that brace's stroke (drag up = longer)
The braces are drawn to scale from D, H and the length L that the numbers give.
"""
from __future__ import annotations

import math

import hitch_levels as hl

W, H = 1080, 640
S = 215.0                       # px per metre
X1, GROUND = 930.0, 330.0       # chassis 1's axle on screen
CHASSIS_HALF_L, CHASSIS_HALF_H, WHEEL_R = 0.45, 0.12, 0.15
L3_LIMIT_DEG = 30.0
BLUE, INK, GREY, AMBER, RED = "#1f5fbf", "#222222", "#8a8a8a", "#d9822b", "#c0392b"
LADDER = (("L3", "chassis pitches"), ("L2", "drawbar pitch"), ("L1", "brace length"), ("Auto", "braces held level"))
LAD_X, LAD_Y, LAD_W, LAD_H = 14, 14, 150, 34
MODE_BOX = (178, 14, 448, 48)


FLAT = (S, X1, GROUND, 0.0, 0.0)        # a view: (px per m, screen x and y of chassis 1's axle, chassis 2's axle shift x, z in m)


def px(x: float, z: float, v: tuple = FLAT) -> tuple[float, float]:
    """Metres (x from chassis 1's axle, + forward; z above its axle) -> canvas."""
    return v[1] + x * v[0], v[2] - z * v[0]


def axle_x(g: hl.Geom, end: int) -> float:
    return 0.0 if end == 1 else -(g.bar_m + 2.0 * g.pivot_m)


def view_for(g: hl.Geom, th1: float, th2: float, bar: float) -> tuple:
    """Where to draw the pair so that the drawbar has the angle `bar` (deg, + = chassis 1's end higher): the two chassis are not on the same
    ground on plates or a slope, so chassis 2 is moved to where the bar puts it, and everything is shrunk if it would not fit."""
    a, b = pivot(g, 1, th1), pivot(g, 2, th2)
    dx = a[0] - g.bar_m * math.cos(math.radians(bar)) - b[0]
    dz = a[1] - g.bar_m * math.sin(math.radians(bar)) - b[1]
    s = min(S, 170.0 / (abs(dz) + 0.7))
    mid_px = X1 + 0.5 * axle_x(g, 2) * S                  # the pair stays centred where a flat one is
    return s, mid_px - 0.5 * (axle_x(g, 2) + dx) * s, GROUND + 0.5 * dz * s, dx, dz


def measured_bar_deg(m: dict) -> float:
    return 0.5 * ((m["pitch1"] - m["q1"]) + (m["pitch2"] + m["q2"]))


def measured_view(g: hl.Geom, m: dict) -> tuple:
    return view_for(g, m["pitch1"], m["pitch2"], measured_bar_deg(m))


def on_chassis(g: hl.Geom, end: int, pitch: float, x: float, z: float, v: tuple = FLAT) -> tuple[float, float]:
    """A point fixed to chassis `end` (x, z from its CENTRE) in metres on screen axes, the chassis pitched about its axle."""
    t = math.radians(pitch)
    zz = z + g.axle_drop_m
    dx, dz = (v[3], v[4]) if end == 2 else (0.0, 0.0)
    return axle_x(g, end) + dx + x * math.cos(t) - zz * math.sin(t), dz + x * math.sin(t) + zz * math.cos(t)


def pivot(g: hl.Geom, end: int, pitch: float, v: tuple = FLAT) -> tuple[float, float]:
    return on_chassis(g, end, pitch, -g.pivot_m if end == 1 else g.pivot_m, 0.0, v)


def brace_points(g: hl.Geom, end: int, pitch: float, q: float, v: tuple = FLAT):
    """(top of the post on the chassis, attachment on the drawbar), metres, to scale: H over the pivot and D out along the bar."""
    top = on_chassis(g, end, pitch, -g.pivot_m if end == 1 else g.pivot_m, g.brace_h_m, v)
    bar = math.radians(pitch - q if end == 1 else pitch + q)          # drawbar pitch this end sees
    px_, pz = pivot(g, end, pitch, v)
    d = -1.0 if end == 1 else 1.0                                     # out along the bar: backwards from chassis 1, forwards from chassis 2
    return top, (px_ + d * g.brace_d_m * math.cos(bar), pz + d * g.brace_d_m * math.sin(bar))


def command(g: hl.Geom, panel) -> tuple[float, float]:
    """(q1, q2) the panel asks of the braces right now (the algorithm holds them level)."""
    if not panel.hitch_on:
        return 0.0, 0.0
    if panel.brace_mode.startswith("length"):
        a = hl.angle_deg(g, panel.brace_mm)
        return a, a if panel.brace_combined else hl.angle_deg(g, panel.brace_front_mm)
    return panel.brace_deg, panel.brace_deg if panel.brace_combined else panel.brace_front_deg


def level_name(panel) -> str:
    if panel.l3_on:
        return "L3"
    if not panel.hitch_on:
        return "Auto"
    return "L1" if panel.brace_mode.startswith("length") else "L2"


def measured(g: hl.Geom, panel) -> dict:
    """The measured pose; before the first reading, the commanded one."""
    f = panel.feed
    if "pitch1" in f:
        return f
    th1, th2, _ = hl.settle(g, *command(g, panel))
    q1, q2 = command(g, panel)
    return dict(pitch1=th1, pitch2=th2, q1=q1, q2=q2, yaw1=0.0, yaw2=0.0, roll=0.0, rise=0.0)


def handles(g: hl.Geom, panel) -> dict:
    """{(level, end): canvas (x, y)}."""
    m = measured(g, panel)
    out = {}
    v = measured_view(g, m)
    for end in (1, 2):
        th, q = m[f"pitch{end}"], m[f"q{end}"]
        out[("L3", end)] = px(*on_chassis(g, end, th, CHASSIS_HALF_L if end == 1 else -CHASSIS_HALF_L, 0.0, v), v)
        a, b = pivot(g, 1, m["pitch1"], v), pivot(g, 2, m["pitch2"], v)
        f = 0.27 if end == 1 else 0.73
        out[("L2", end)] = px(a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), v)
        p0, p1 = brace_points(g, end, th, q, v)
        out[("L1", end)] = px(0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1]), v)
    return out


def hit(g: hl.Geom, panel, x: float, y: float, radius: float = 16.0):
    """What is under the pixel: ("L3"|"L2"|"L1", end), ("level", name), ("mode", None) or None."""
    for i, (name, _) in enumerate(LADDER):
        if LAD_X <= x <= LAD_X + LAD_W and LAD_Y + i * LAD_H <= y < LAD_Y + (i + 1) * LAD_H:
            return "level", name
    x0, y0, x1, y1 = MODE_BOX
    if x0 <= x <= x1 and y0 <= y <= y1:
        return "mode", None
    best = min(handles(g, panel).items(), key=lambda kv: math.dist(kv[1], (x, y)))
    return best[0] if math.dist(best[1], (x, y)) <= radius else None


def take(g: hl.Geom, panel, name: str) -> None:
    """Switch to a level without a jump: it starts from what is there now."""
    q1, q2 = command(g, panel)
    if name == "Auto":
        panel.set_hitch_level(0)
    elif name == "L3":
        if not panel.l3_on:
            th1, th2, _ = hl.settle(g, q1, q2, panel.feed.get("rise", 0.0))
            panel.start_l3(th1, th2)
    else:
        panel.set_hitch_level(1 if name == "L1" else 2)
        panel.brace_deg, panel.brace_front_deg = q1, q2
        panel.brace_mm, panel.brace_front_mm = hl.stroke_mm(g, q1), hl.stroke_mm(g, q2)


def drag(g: hl.Geom, panel, what, start: dict, x: float, y: float) -> None:
    """Move the handle `what` = (level, end) to the pixel (x, y). `start` = {"y": press y, "mm": stroke at the press}."""
    level, end = what
    if level == "level" or level == "mode":
        return
    v = measured_view(g, measured(g, panel))
    mx, mz = (x - v[1]) / v[0], (v[2] - y) / v[0]
    lim = g.limit_deg
    clip = lambda v, a: max(-a, min(a, v))
    if level == "L3":
        take(g, panel, "L3")
        x0, z0 = (CHASSIS_HALF_L if end == 1 else -CHASSIS_HALF_L), g.axle_drop_m
        dx = mx - axle_x(g, end) - (v[3] if end == 2 else 0.0)
        a, a0 = math.atan2(mz - (v[4] if end == 2 else 0.0), dx), math.atan2(z0, x0)
        th = clip(math.degrees(math.atan2(math.sin(a - a0), math.cos(a - a0))), L3_LIMIT_DEG)
        panel.set_l3(end, th)
        return
    if level == "L2":
        take(g, panel, "L2")
        m = measured(g, panel)
        ox, oz = pivot(g, end, m[f"pitch{end}"], v)
        bar = math.degrees(math.atan2(oz - mz, ox - mx) if end == 1 else math.atan2(mz - oz, mx - ox))
        q = clip(m["pitch1"] - bar if end == 1 else bar - m["pitch2"], lim)
        panel.brace_combined = False
        if end == 1:
            panel.brace_deg = q
        else:
            panel.brace_front_deg = q
        return
    take(g, panel, "L1")
    mm = max(hl.stroke_mm(g, lim), min(hl.stroke_mm(g, -lim), start["mm"] - (y - start["y"]) * 0.5))
    panel.brace_combined = False
    if end == 1:
        panel.brace_mm = mm
    else:
        panel.brace_front_mm = mm


# -- drawing ----------------------------------------------------------------------------------------------------------------
def _poly(c, pts, v, **kw):
    flat = []
    for p in pts:
        flat += list(px(*p, v))
    c.create_polygon(*flat, **kw)


def _line(c, a, b, v, **kw):
    c.create_line(*px(*a, v), *px(*b, v), **kw)


def _dot(c, at, r, **kw):
    c.create_oval(at[0] - r, at[1] - r, at[0] + r, at[1] + r, **kw)


def _pair(c, g: hl.Geom, th1, th2, q1, q2, ghost: bool, v: tuple):
    dash = {"dash": (5, 4)} if ghost else {}
    for end, th in ((1, th1), (2, th2)):
        hlx, hh = CHASSIS_HALF_L, CHASSIS_HALF_H
        corners = [on_chassis(g, end, th, a, b, v) for a, b in ((hlx, hh), (-hlx, hh), (-hlx, -hh), (hlx, -hh))]
        _poly(c, corners, v, outline=BLUE if ghost else INK, fill="" if ghost else "#e8eef7", width=1 if ghost else 2, **dash)
        if not ghost:
            ax, az = axle_x(g, end) + (v[3] if end == 2 else 0.0), v[4] if end == 2 else 0.0
            _dot(c, px(ax, az, v), WHEEL_R * v[0], outline="#444", fill="", width=5)
            _dot(c, px(ax, az, v), 3, fill="#444", outline="")
            _line(c, (ax - 0.6, az - WHEEL_R), (ax + 0.6, az - WHEEL_R), v, fill="#bbbbbb", width=2)      # the ground under this wheel
        p0, p1 = brace_points(g, end, th, q1 if end == 1 else q2, v)
        _line(c, pivot(g, end, th, v), p0, v, fill=BLUE if ghost else INK, width=1 if ghost else 4, **dash)
        _line(c, p0, p1, v, fill=BLUE if ghost else AMBER, width=1 if ghost else 6, **dash)
    a, b = pivot(g, 1, th1, v), pivot(g, 2, th2, v)
    _line(c, a, b, v, fill=BLUE if ghost else "#555", width=2 if ghost else 8, **dash)
    if not ghost:
        for p in (a, b):
            _dot(c, px(*p, v), 6, fill="white", outline=INK, width=2)


def _insets(c, m: dict, panel):
    """What is fed in: end yaws from above, centre roll from behind."""
    y = 500.0
    c.create_text(30, y - 62, anchor="w", text="fed in: yaw, seen from above", font=("TkDefaultFont", 9, "bold"), fill=INK)
    y1, y2 = math.radians(m["yaw1"]), math.radians(m["yaw2"])
    a = (330.0, y)                                                    # chassis 1 pivot
    phi = math.pi + y1
    b = (a[0] + 150 * math.cos(phi), a[1] - 150 * math.sin(phi))      # chassis 2 pivot
    c.create_line(*a, *b, fill="#555", width=5)
    for at, head, sgn in ((a, 0.0, 1.0), (b, y1 + y2, -1.0)):
        ux, uy = math.cos(head), -math.sin(head)
        cx, cy = at[0] + sgn * 30 * ux, at[1] + sgn * 30 * uy
        pts = []
        for s_, t_ in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
            pts += [cx + 30 * s_ * ux - 22 * t_ * uy, cy + 30 * s_ * uy + 22 * t_ * ux]
        c.create_polygon(*pts, outline=INK, fill="#e8eef7")
        _dot(c, at, 4, fill="white", outline=INK)
    c.create_text(30, y + 62, anchor="w", text=f"chassis {panel.index} {m['yaw1']:+6.1f} deg    chassis {panel.index + 1} {m['yaw2']:+6.1f} deg", font=("Courier", 10), fill=INK)
    c.create_text(470, y - 62, anchor="w", text="fed in: centre roll, seen from behind", font=("TkDefaultFont", 9, "bold"), fill=INK)
    cx, r = 570.0, math.radians(m["roll"])
    pts = []
    for dx, dy in ((55, 20), (-55, 20), (-55, -20), (55, -20)):
        pts += [cx + dx * math.cos(r) - dy * math.sin(r), y + dx * math.sin(r) + dy * math.cos(r)]
    c.create_polygon(*pts, outline=INK, fill="#e8eef7")
    c.create_line(cx - 90, y, cx + 90, y, fill=GREY, dash=(2, 3))
    _dot(c, (cx, y), 4, fill="white", outline=INK)
    c.create_text(470, y + 62, anchor="w", text=f"roll {m['roll']:+6.1f} deg    ground rise {m.get('rise', 0.0) * 100:+5.1f} cm",
                  font=("Courier", 10), fill=INK)


def chassis(panel, end: int) -> int:
    """The number of the chassis at this hitch's end 1 (ahead) or 2 (behind)."""
    return panel.index + end - 1


def tip_text(g: hl.Geom, panel, what) -> str:
    """What the dragged handle `what` = (level, end) sets, and its present value."""
    level, end = what
    q = command(g, panel)[end - 1]
    if level == "L3":
        q1, q2 = command(g, panel)
        return f"L3 chassis {chassis(panel, end)} pitch: {getattr(panel, f'l3_pitch{end}'):+.1f} deg  -> braces {q1:+.1f} / {q2:+.1f}"
    if level == "L2":
        return f"L2 drawbar pitch at chassis {chassis(panel, end)}: {q:+.1f} deg"
    mm = hl.stroke_mm(g, q)
    return f"L1 brace at chassis {chassis(panel, end)} stroke: {mm:+.1f} mm (length {1000.0 * hl.length_m(g.brace_d_m, g.brace_h_m, 0.0) + mm:.0f} mm)"


def value(g: hl.Geom, panel, what) -> tuple[float, str, float, float]:
    """(value now, unit, lowest, highest) of the handle `what`, for typing it in."""
    level, end = what
    q = command(g, panel)[end - 1]
    if level == "L3":
        th = getattr(panel, f"l3_pitch{end}") if panel.l3_on else measured(g, panel)[f"pitch{end}"]
        return th, "deg", -L3_LIMIT_DEG, L3_LIMIT_DEG
    if level == "L2":
        return q, "deg", -g.limit_deg, g.limit_deg
    return hl.stroke_mm(g, q), "mm", hl.stroke_mm(g, g.limit_deg), hl.stroke_mm(g, -g.limit_deg)


def set_value(g: hl.Geom, panel, what, new: float) -> None:
    """The same as dragging the handle, with a typed number (clipped to the range)."""
    level, end = what
    _, _, lo, hi = value(g, panel, what)
    new = max(lo, min(hi, float(new)))
    take(g, panel, level)
    if level == "L3":
        panel.set_l3(end, new)
        return
    panel.brace_combined = False
    name = ("brace_deg" if end == 1 else "brace_front_deg") if level == "L2" else ("brace_mm" if end == 1 else "brace_front_mm")
    setattr(panel, name, new)


def _tooltip(c, text: str, x: float, y: float) -> None:
    w = 8.0 * len(text) + 14                     # generous: small fonts round up to whole pixels
    x0 = max(4.0, min(W - w - 4.0, x + 16))
    y0 = y - 42 if y > 60 else y + 18
    c.create_rectangle(x0, y0, x0 + w, y0 + 24, fill="#ffffe1", outline=INK)
    c.create_text(x0 + w / 2, y0 + 12, text=text, font=("Courier", 9), fill=INK)


def draw(c, g: hl.Geom, panel, screws: dict | None = None, tip: tuple | None = None) -> None:
    """tip = (what, x, y) while a handle is being dragged."""
    c.delete("all")
    m = measured(g, panel)
    q1, q2 = command(g, panel)
    now = level_name(panel)
    for i, (name, what) in enumerate(LADDER):
        y = LAD_Y + i * LAD_H
        on = name == now
        c.create_rectangle(LAD_X, y, LAD_X + LAD_W, y + LAD_H - 3, fill=BLUE if on else "#eef0f3", outline="#9aa3ad")
        c.create_text(LAD_X + 8, y + (LAD_H - 3) / 2, anchor="w", text=f"{name}  {what}",
                      font=("TkDefaultFont", 9, "bold" if on else "normal"), fill="white" if on else INK)
    x0, y0, x1, y1 = MODE_BOX
    c.create_rectangle(x0, y0, x1, y1, fill="#fff2cc", outline="#b08a2e")
    c.create_text((x0 + x1) / 2, (y0 + y1) / 2, font=("TkDefaultFont", 9), fill=INK,
                  text="L3 rule: share the angle equally" if panel.l3_mode == "share" else "L3 rule: hold each chassis pitch")
    gq = hl.settle(g, q1, q2, m.get("rise", 0.0))
    v = measured_view(g, m)
    ghost = view_for(g, gq[0], gq[1], gq[2])
    _pair(c, g, gq[0], gq[1], q1, q2, ghost=True, v=(v[0], v[1], GROUND + 0.5 * ghost[4] * v[0], ghost[3], ghost[4]))       # same scale, centred the same
    _pair(c, g, m["pitch1"], m["pitch2"], m["q1"], m["q2"], ghost=False, v=v)
    c.create_text(W / 2, 192, font=("Courier", 10), fill=INK,
                  text=f"drawbar slope {measured_bar_deg(m):+5.1f} deg    chassis 2 is {100.0 * abs(v[4]):.0f} cm {'higher' if v[4] >= 0 else 'lower'} than chassis 1")
    hs = handles(g, panel)
    for (level, end), (hx, hy) in hs.items():
        on = level == now
        fill = BLUE if on else "white"
        if level == "L3":
            _dot(c, (hx, hy), 11, fill=fill, outline=BLUE, width=3)
        elif level == "L2":
            c.create_polygon(hx, hy - 11, hx + 11, hy, hx, hy + 11, hx - 11, hy, fill=fill, outline=BLUE, width=3)
        else:
            c.create_rectangle(hx - 8, hy - 8, hx + 8, hy + 8, fill=fill, outline=BLUE, width=3)
    # numbers, one block per end, under the level they belong to: chassis 2 on the left, chassis 1 on the right
    for end, q in ((1, q1), (2, q2)):
        tx = px(axle_x(g, end) + (-0.25 if end == 1 else 0.25), 0.0)[0]          # fixed places: the chassis move
        ask = f"  asked {getattr(panel, f'l3_pitch{end}'):+5.1f}" if panel.l3_on else ""
        lim = "  AT LIMIT" if abs(q) >= g.limit_deg - 0.05 else ""
        s = (screws or {}).get(end)
        c.create_text(tx, 92, text=f"CHASSIS {chassis(panel, end)}", font=("TkDefaultFont", 10, "bold"), fill=INK)
        c.create_text(tx, 112, text=f"L3 pitch {m[f'pitch{end}']:+6.1f} deg{ask}", font=("Courier", 10), fill=INK)
        c.create_text(tx, 130, text=f"L2 bar   {m[f'q{end}']:+6.1f} deg  cmd {q:+5.1f}{lim}", font=("Courier", 10), fill=RED if lim else INK)
        mm = s["actual_mm"] if s else hl.stroke_mm(g, m[f"q{end}"])
        c.create_text(tx, 148, text=f"L1 stroke{mm:+6.1f} mm   cmd {hl.stroke_mm(g, q):+5.1f}", font=("Courier", 10), fill=INK)
        c.create_text(tx, 166, text=f"brace L {1000.0 * hl.length_m(g.brace_d_m, g.brace_h_m, 0.0) + mm:4.0f} mm (D {1000 * g.brace_d_m:.0f}, H {1000 * g.brace_h_m:.0f})",
                      font=("Courier", 10), fill=GREY)
    _insets(c, m, panel)
    c.create_text(W - 10, H - 10, anchor="se", justify="right", font=("TkDefaultFont", 8), fill=GREY,
                  text="solid = measured   dashed blue = where the command should rest   right-click a handle to type a value\n"
                       "drag: circle = L3, diamond = L2, square = L1 (up = longer)   brace to scale: D, H and L")
    if tip is not None:
        what, x, y = tip
        _tooltip(c, tip_text(g, panel, what), x, y)
