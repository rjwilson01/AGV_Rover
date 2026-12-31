"""Drawing and mouse handling for the Levels window (tkpanel.LevelsWindow). No Tk imports here: every function takes a canvas with
the usual create_* / delete methods, so the geometry can be tested headless (test_levelview.py).

The chart is TOP-DOWN in the LEAD's frame: the lead is at the origin and points right (+x), left of the lead is up (+y). When the caboose
leads (Swap lead) this is the caboose's own frame, so the train still trails off to the left.

    Level 1  each chassis's curvature (label, from the lead's trail at that chassis's arc distance)
    Level 2  desired chassis poses (blue boxes, centre dots) on the lead's trail (grey line); your dragged poses are orange, the
             controller's own then stay as grey dotted boxes
    Level 3  where the chassis really are (green boxes) and the error line from desired to measured centre
    Level 4  the bars and ball the poses ask for (black), and the measured ball (red) when the model can tell it
Drag a centre to move a chassis, drag the little dot ahead of it to turn it. The lead cannot be moved (it defines the frame).
"""
from __future__ import annotations

import math

PAD_M = 0.45          # heading handle distance ahead of the chassis front


class View:
    """metres (lead frame) <-> canvas pixels."""

    def __init__(self, width: int = 860, height: int = 420, px_per_m: float = 55.0):
        self.w, self.h, self.s = width, height, px_per_m
        self.ox, self.oy = width * 0.78, height * 0.5

    def to_px(self, x: float, y: float) -> tuple[float, float]:
        return self.ox + x * self.s, self.oy - y * self.s

    def to_m(self, px: float, py: float) -> tuple[float, float]:
        return (px - self.ox) / self.s, (self.oy - py) / self.s

    def fit(self, points, margin_px: int = 60) -> None:
        """Scale and shift so every (x, y) metre point is on screen (never zoom past 200 px/m)."""
        pts = list(points)
        if not pts:
            return
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
        sx = (self.w - 2 * margin_px) / max(x1 - x0, 1.0)
        sy = (self.h - 2 * margin_px) / max(y1 - y0, 1.0)
        self.s = min(sx, sy, 200.0)
        self.ox = self.w / 2.0 - 0.5 * (x0 + x1) * self.s
        self.oy = self.h / 2.0 + 0.5 * (y0 + y1) * self.s

    def zoom(self, f: float) -> None:
        cx, cy = self.to_m(self.w / 2.0, self.h / 2.0)
        self.s = max(8.0, min(250.0, self.s * f))
        self.ox = self.w / 2.0 - cx * self.s
        self.oy = self.h / 2.0 + cy * self.s


def box_corners(pose, half_len: float, half_w: float):
    """The four corners (metres) of a chassis at (x, y, heading)."""
    x, y, t = pose
    c, s = math.cos(t), math.sin(t)
    return [(x + c * a - s * b, y + s * a + c * b) for a, b in ((half_len, half_w), (-half_len, half_w), (-half_len, -half_w), (half_len, -half_w))]


def heading_handle(pose, half_len: float) -> tuple[float, float]:
    x, y, t = pose
    d = half_len + PAD_M
    return x + d * math.cos(t), y + d * math.sin(t)


def hit_test(view: View, poses, half_len: float, px: float, py: float, radius_px: float = 12.0):
    """(index, 'pos' | 'hdg') of the handle under the pixel, or None. The lead (index 0) has no handles."""
    best = None
    for i, pose in enumerate(poses):
        if i == 0:
            continue
        for kind, (mx, my) in (("hdg", heading_handle(pose, half_len)), ("pos", (pose[0], pose[1]))):
            qx, qy = view.to_px(mx, my)
            d = math.hypot(px - qx, py - qy)
            if d <= radius_px and (best is None or d < best[0]):
                best = (d, i, kind)
    return None if best is None else (best[1], best[2])


def drag_pose(poses, index: int, kind: str, mx: float, my: float):
    """New poses list with chassis `index` moved (kind 'pos') or turned to face the point (kind 'hdg'). Metres, lead frame."""
    out = [tuple(p) for p in poses]
    x, y, t = out[index]
    if kind == "pos":
        out[index] = (float(mx), float(my), t)
    else:
        out[index] = (x, y, math.atan2(my - y, mx - x))
    return out


def _poly(canvas, view: View, corners, **kw):
    flat = []
    for x, y in corners:
        flat += list(view.to_px(x, y))
    return canvas.create_polygon(*flat, **kw)


def _label_k(k: float) -> str:
    return "straight" if abs(k) < 1e-3 else f"k {k:+.3f}/m  R {1.0 / abs(k):.1f} m"


def draw(canvas, view: View, lev: dict | None, half_len: float, half_w: float, ball_measured=None, hint: str = "") -> None:
    """Redraw everything. `lev` is controller.last_levels (None: nothing yet)."""
    canvas.delete("all")
    ox, oy = view.to_px(0.0, 0.0)
    canvas.create_line(0, oy, view.w, oy, fill="#e2e2e2")
    canvas.create_line(ox, 0, ox, view.h, fill="#e2e2e2")
    for m in range(-12, 4):                                   # 1 m ticks on the lead's axis
        px, _ = view.to_px(float(m), 0.0)
        canvas.create_line(px, oy - 3, px, oy + 3, fill="#bbb")
    canvas.create_text(8, view.h - 8, anchor="sw", fill="#777", font=("TkDefaultFont", 8),
                       text=f"lead frame, lead at the origin facing right | {view.s:.0f} px/m | ticks 1 m" + (f" | {hint}" if hint else ""))
    if not lev:
        canvas.create_text(view.w / 2, view.h / 2, text="(waiting for the controller: needs A2 with control_levels = true)", fill="#888")
        return
    manual = bool(lev.get("manual"))
    poses, kappas = lev["poses"], lev["kappa"]
    trail = lev.get("trail") or []
    if len(trail) >= 2:
        flat = []
        for x, y, _ in trail:
            flat += list(view.to_px(x, y))
        canvas.create_line(*flat, fill="#9a9a9a", width=2, dash=(6, 3))
    if manual:                                                # the controller's own poses stay visible for comparison
        for pose in lev.get("auto_poses", []):
            _poly(canvas, view, box_corners(pose, half_len, half_w), outline="#aaaaaa", fill="", dash=(2, 3))
    meas = lev.get("measured")
    col = "#d9822b" if manual else "#1f5fbf"
    for i, pose in enumerate(poses):
        if meas:
            _poly(canvas, view, box_corners(meas[i], half_len, half_w), outline="#2e9e4f", fill="#d9f2df", width=2)
            if i:
                a, b = view.to_px(pose[0], pose[1]), view.to_px(meas[i][0], meas[i][1])
                canvas.create_line(*a, *b, fill="#c0392b", width=2)
        _poly(canvas, view, box_corners(pose, half_len, half_w), outline=col, fill="", width=2)
        cx, cy = view.to_px(pose[0], pose[1])
        r = 7 if (manual and i) else 4
        canvas.create_oval(cx - r, cy - r, cx + r, cy + r, fill=col, outline="black")
        hx, hy = heading_handle(pose, half_len)
        hpx, hpy = view.to_px(hx, hy)
        canvas.create_line(cx, cy, hpx, hpy, fill=col)
        if manual and i:
            canvas.create_oval(hpx - 5, hpy - 5, hpx + 5, hpy + 5, fill="white", outline=col, width=2)
        top = view.to_px(pose[0], pose[1] + half_w + 0.12)
        canvas.create_text(top[0], top[1], anchor="s", font=("TkDefaultFont", 8), fill=col, text=f"{i + 1}: {_label_k(kappas[i])}")
    for j, (rp, ball, fp) in enumerate(lev.get("bar_points", [])):
        pts = [view.to_px(*rp), view.to_px(*ball), view.to_px(*fp)]
        reach = lev.get("rigid_reach")                         # A5: one straight bar; dragged poses may ask for a length it does not have
        wrong = reach is not None and abs(math.dist(rp, fp) - reach) > 0.02
        canvas.create_line(*pts[0], *pts[1], *pts[2], fill="#c0392b" if wrong else "black", width=3, **({"dash": (6, 4)} if wrong else {}))
        if reach is not None:                                  # A5: nothing to see at the middle in plan view (only a roll joint)
            continue
        bx, by = pts[1]
        canvas.create_oval(bx - 5, by - 5, bx + 5, by + 5, fill="black")
        if ball_measured and j < len(ball_measured) and ball_measured[j] is not None:
            mx, my = view.to_px(*ball_measured[j])
            canvas.create_oval(mx - 5, my - 5, mx + 5, my + 5, outline="#c0392b", width=2)
    canvas.create_text(view.w - 8, 8, anchor="ne", font=("TkDefaultFont", 8), fill="#333", justify="right",
                       text=("blue/orange box = desired (L2) | green box = measured | red line = error | black = bars (L4)" + ("" if lev.get("rigid_reach") is not None else ", ball dot") + "\n"
                             "grey dotted line = lead's trail | " + ("DRAG centres to move, the white dot to turn" if manual else "tick 'Set poses myself' to drag")))


def levels_text(lev: dict | None) -> str:
    """The numbers behind the picture, one block per chassis and per hitch."""
    if not lev:
        return "(no layered-control data: A2 with control_levels = true)"
    deg = math.degrees
    lines = ["L1/L2: desired      L3: measured error (own frame)               L3 wheels          "]
    meas, errs, states = lev.get("measured"), lev.get("errors"), lev.get("states", [])
    for i, (pose, k) in enumerate(zip(lev["poses"], lev["kappa"])):
        s = f"{i + 1}: k {k:+.3f}  x {pose[0]:+6.2f} y {pose[1]:+6.2f} hdg {deg(pose[2]):+6.1f}"
        if meas:
            m = meas[i]
            s += f" | meas x {m[0]:+6.2f} y {m[1]:+6.2f} hdg {deg(m[2]):+6.1f}"
        if errs:
            e = errs[i]
            s += f" | err long {e[0]:+5.2f} lat {e[1]:+5.2f} m hdg {deg(e[2]):+5.1f}"
        if i < len(states):
            s += f" | v {states[i][0]:+.2f} w {states[i][1]:+.2f}"
        lines.append(s)
    for j, (l_r, l_f, yr, yf, psi) in enumerate(lev.get("bars", []), start=1):
        if lev.get("rigid_reach") is not None:
            rp, _, fp = lev["bar_points"][j - 1]
            lines.append(f"hitch {j}: rigid drawbar {lev['rigid_reach']:.3f} m pivot to pivot (poses ask {math.dist(rp, fp):.3f}) | "
                         f"hinge yaws rear {deg(yr):+6.1f} front {deg(-yf):+6.1f} | hitch yaw {deg(psi):+6.1f} deg")
            continue
        lines.append(f"hitch {j}: bars rear {l_r:.3f} front {l_f:.3f} m | tubes rear {deg(yr):+6.1f} front {deg(yf):+6.1f} | hitch yaw {deg(psi):+6.1f} deg")
    return "\n".join(lines)
