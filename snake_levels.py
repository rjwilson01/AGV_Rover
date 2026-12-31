"""Layered control for the snake, built bottom-up from the path (A2). Pure functions, no simulator.

Level 1  what the path asks of every chassis: its own curvature (turn radius 1/kappa_i), read from the lead's trail at the
         arc distance where that chassis is. They differ, because chassis 2 is still on the old curve while the lead has moved on.
Level 2  the desired pose of every chassis (x, y, heading) in the lead's frame (origin at the lead's centre, lead heading 0),
         by integrating that curvature along the trail. The desired hitch yaw is psi_i = heading_(i+1) - heading_i.
Level 3  wheels turn the path: v_i = v, w_i = v * kappa_i. With pose-error correction (level3_pose_correction) each follower's wheels
         also null the error between its measured pose and its desired pose (L2, or poses the user dragged), in the lead's frame.
Level 4  drawbars from the desired poses: the total bar reach is the distance between the two tube pivots (rear pivot of chassis i,
         front pivot of chassis i+1), split between the bars; each tube yaw is the angle from its chassis to the ball.
Level 5  cables (not here): they only hold the bar steady around the Level 4 state.

Sign convention is the controller's: yaw positive counter-clockwise, so in a left turn the follower's yaw relative to its leader
is negative, and the rear tube yaw is negative. Bar lengths (l_r, l_f) are axle-to-ball distances, i.e. pivot reach + p.
"""
from __future__ import annotations

import math
from typing import Callable, Sequence

import numpy as np


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def level1_curvatures(kappa_at: Callable[[float], float], arcs: Sequence[float]) -> list[float]:
    """Desired curvature of each chassis = the trail's curvature `arc` metres behind the lead."""
    return [float(kappa_at(a)) for a in arcs]


def level2_poses(kappa_at: Callable[[float], float], arcs: Sequence[float], du: float = 0.05) -> list[tuple[float, float, float]]:
    """(x, y, heading) of each chassis in the lead's frame. Going back along the trail the heading changes by -kappa per metre."""
    out = []
    x = y = th = 0.0
    u = 0.0
    for a in arcs:
        while u < a - 1e-12:
            step = min(du, a - u)
            k = kappa_at(u + 0.5 * step)
            th_mid = th - 0.5 * k * step
            x -= np.cos(th_mid) * step
            y -= np.sin(th_mid) * step
            th -= k * step
            u += step
        out.append((float(x), float(y), float(th)))
    return out


def trail_from_curvature(kappa_at: Callable[[float], float], du: float = 0.05) -> Callable[[float], tuple[float, float, float]]:
    """pose_at(arc) giving the same as level2_poses(kappa_at, [arc])[0], keeping the whole du steps already integrated."""
    nodes = [(0.0, 0.0, 0.0, 0.0)]                                   # (u, x, y, heading)

    def forward(u, x, y, th, step):
        k = kappa_at(u + 0.5 * step)
        th_mid = th - 0.5 * k * step
        return u + step, x - float(np.cos(th_mid)) * step, y - float(np.sin(th_mid)) * step, th - k * step

    def pose_at(a):
        while nodes[-1][0] + du <= a:
            nodes.append(forward(*nodes[-1], du))
        i = min(len(nodes) - 1, max(0, int(a / du) + 1))
        while i > 0 and nodes[i][0] > a:
            i -= 1
        u, x, y, th = nodes[i]
        if u < a - 1e-12:
            u, x, y, th = forward(u, x, y, th, a - u)
        return float(x), float(y), float(th)
    return pose_at


def level3_wheels(v: float, kappas: Sequence[float], wheel_radius: float, track: float) -> tuple[list[float], list[tuple[float, float]]]:
    """Wheel speeds (left, right per chassis) that run each chassis round its own radius. Left turn: right wheel faster."""
    half = 0.5 * track
    states, wheels = [], []
    for k in kappas:
        w = v * k
        states.append((float(v), float(w)))
        wheels.extend([(v - w * half) / wheel_radius, (v + w * half) / wheel_radius])
    return wheels, states


def trail_world(S, X, Y, s_now: float, arcs: Sequence[float], half: float = 0.4, wide: float = 0.8, curvature: bool = True):
    """Where the lead REALLY went. (S, X, Y) are breadcrumbs of the lead (arc length travelled, world x, y), the newest at s_now.
    For each arc distance `a` behind the lead returns (x, y, heading, curvature) of the trail there: the point itself, the tangent over
    +-half metres, and the heading change per metre over +-wide metres (left turn: positive). Near the ends the windows shrink."""
    S, X, Y = np.asarray(S, float), np.asarray(X, float), np.asarray(Y, float)
    lo, hi = float(S[0]) + half, float(s_now) - half

    n = len(S)

    def at(s):                                                    # np.interp for one value, without its overhead (called very often)
        i = int(S.searchsorted(s, side="right"))
        if i <= 0 or i >= n:
            j = 0 if i <= 0 else n - 1
            return X.item(j), Y.item(j)
        s0, s1 = S.item(i - 1), S.item(i)
        f = (s - s0) / (s1 - s0) if s1 > s0 else 1.0
        x0, y0 = X.item(i - 1), Y.item(i - 1)
        return x0 + f * (X.item(i) - x0), y0 + f * (Y.item(i) - y0)

    def theta(s):
        s = min(max(s, lo), hi) if hi > lo else 0.5 * (lo + hi)
        (xa, ya), (xb, yb) = at(s - half), at(s + half)
        return math.atan2(yb - ya, xb - xa)

    out = []
    for a in arcs:
        s = s_now - a
        x, y = at(min(max(s, float(S[0])), float(s_now)))
        s1, s0 = min(s + wide, hi), max(s - wide, lo)
        k = _wrap(theta(s1) - theta(s0)) / (s1 - s0) if curvature and s1 - s0 > 0.2 else 0.0
        out.append((x, y, theta(s), float(k)))
    return out


def wheels_from_states(states: Sequence[tuple[float, float]], wheel_radius: float, track: float) -> list[float]:
    """[left, right, ...] wheel speeds (rad/s) from one (v, w) per chassis. Left turn (w > 0): right wheel faster."""
    half = 0.5 * track
    wheels: list[float] = []
    for v, w in states:
        wheels.extend([(v - w * half) / wheel_radius, (v + w * half) / wheel_radius])
    return wheels


def poses_to_lead_frame(world: Sequence[tuple[float, float, float]]) -> list[tuple[float, float, float]]:
    """World (x, y, heading) of every chassis, lead first -> the lead's frame (origin at the lead's centre, lead heading 0)."""
    x0, y0, t0 = world[0]
    c, s = np.cos(t0), np.sin(t0)
    out = []
    for x, y, t in world:
        dx, dy = x - x0, y - y0
        out.append((float(c * dx + s * dy), float(-s * dx + c * dy), _wrap(t - t0)))
    return out


def pose_errors(desired: Sequence[tuple[float, float, float]], measured: Sequence[tuple[float, float, float]]):
    """Per chassis (e_long, e_lat, e_heading): desired minus measured, in the chassis's own frame (long = along its heading,
    lat = to its left, heading in rad). Zero for the lead, which defines the frame."""
    out = []
    for (xd, yd, td), (x, y, t) in zip(desired, measured):
        dx, dy = xd - x, yd - y
        out.append((float(np.cos(t) * dx + np.sin(t) * dy), float(-np.sin(t) * dx + np.cos(t) * dy), _wrap(td - t)))
    if out:
        out[0] = (0.0, 0.0, 0.0)
    return out


def level3_pose_correction(v: float, kappas: Sequence[float], desired, measured, wheel_radius: float, track: float,
                           kx: float = 1.0, ky: float = 1.0, kth: float = 1.0, dv_max: float = 0.5, dw_max: float = 0.8):
    """Level 3 with correction. Each follower runs its own radius (feed-forward w = v * kappa_i) plus a Kanayama-style correction of
    its pose error (e_long, e_lat, e_hdg) in its own frame:
        v_i = v * cos(e_hdg) + kx * e_long          (clipped to v +- dv_max)
        w_i = v * kappa_i + ky * v * e_lat + kth * e_hdg   (correction clipped to +- dw_max)
    The heading term is not scaled by v, so a stopped chassis still turns to a dragged heading. The lead is never corrected.
    Returns (wheels, states, errors)."""
    errs = pose_errors(desired, measured)
    states = []
    for i, (k, (el, ey, eth)) in enumerate(zip(kappas, errs)):
        if i == 0:
            states.append((float(v), float(v * k)))
            continue
        vi = float(np.clip(v * np.cos(eth) + kx * el, v - dv_max, v + dv_max))
        dw = float(np.clip(ky * v * ey + kth * eth, -dw_max, dw_max))
        states.append((vi, float(v * k + dw)))
    return wheels_from_states(states, wheel_radius, track), states, errs


def rigid_poses(pose_at: Callable[[float], tuple[float, float, float]], n: int, p: float, reach: float, du: float = 0.05):
    """Level 2 for a rigid drawbar (A5): each follower sits on the lead's trail where its front pivot is exactly `reach` from the leader's
    rear pivot (both p from their chassis centres). pose_at(arc) -> (x, y, heading) of the trail, lead frame. The arc distance is solved,
    not assumed, because the bar holds the pivot-to-pivot chord, not the length along the path. Returns (poses, arcs); the lead is first."""
    poses, arcs = [(0.0, 0.0, 0.0)], [0.0]
    for _ in range(n - 1):
        x, y, t = poses[-1]
        rx, ry = x - p * np.cos(t), y - p * np.sin(t)

        def gap(a):
            xb, yb, tb = pose_at(a)
            return float(np.hypot(xb + p * np.cos(tb) - rx, yb + p * np.sin(tb) - ry)) - reach
        lo, a, end = arcs[-1], arcs[-1] + du, arcs[-1] + 2.0 * (reach + 2.0 * p)
        while a < end and gap(a) < 0.0:
            lo, a = a, a + du
        hi = a
        for _ in range(30):
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if gap(mid) < 0.0 else (lo, mid)
        arcs.append(float(hi))
        poses.append(tuple(float(c) for c in pose_at(hi)))
    return poses, arcs


def rigid_bars(poses, p: float, l_r: float, l_f: float):
    """Level 4 for a rigid drawbar (A5): one straight bar from pivot to pivot, so each end's yaw is the angle from its chassis to that line.
    Same tuple as level4_bars. l_r + l_f are the fixed lengths; nothing bends in the middle."""
    res = []
    for j in range(len(poses) - 1):
        xa, ya, ta = poses[j]
        xb, yb, tb = poses[j + 1]
        dx = xb + p * np.cos(tb) - (xa - p * np.cos(ta))
        dy = yb + p * np.sin(tb) - (ya - p * np.sin(ta))
        phi = float(np.arctan2(dy, dx))
        res.append((float(l_r), float(l_f), _wrap(phi - (ta + np.pi)), _wrap(phi + np.pi - tb), _wrap(tb - ta)))
    return res


def level4_points(poses, p: float, bars):
    """Where the level-4 command puts each hitch, in the lead's frame: (rear tube pivot, ball, front tube pivot), for drawing."""
    out = []
    for j, (l_r, l_f, yr, yf, _psi) in enumerate(bars):
        xa, ya, ta = poses[j]
        xb, yb, tb = poses[j + 1]
        rp = np.array([xa - p * np.cos(ta), ya - p * np.sin(ta)])
        fp = np.array([xb + p * np.cos(tb), yb + p * np.sin(tb)])
        d = ta + np.pi + yr
        ball = rp + (l_r - p) * np.array([np.cos(d), np.sin(d)])
        out.append((rp.tolist(), ball.tolist(), fp.tolist()))
    return out


def level4_bars(poses: Sequence[tuple[float, float, float]], p: float, r_range: tuple[float, float], f_range: tuple[float, float],
                limit: Callable[[int, float, float], tuple[float, float]] | None = None):
    """For each hitch: (l_r, l_f, yaw_rear_tube, yaw_front_tube, hitch_yaw), from desired chassis poses.

    The ball sits where the two bars meet. With room to spare the bars are collinear along the pivot-to-pivot chord, so the ball takes
    no angle. If a length limit stops the bars reaching, the ball is placed at the circle intersection nearest straight."""
    r_mid, f_mid = 0.5 * sum(r_range), 0.5 * sum(f_range)
    frac = (r_mid - p) / max((r_mid - p) + (f_mid - p), 1e-9)
    res = []
    for j in range(len(poses) - 1):
        xa, ya, ta = poses[j]
        xb, yb, tb = poses[j + 1]
        rp = np.array([xa - p * np.cos(ta), ya - p * np.sin(ta)])          # rear tube pivot of the leader
        fp = np.array([xb + p * np.cos(tb), yb + p * np.sin(tb)])          # front tube pivot of the follower
        c = fp - rp
        C = float(np.linalg.norm(c))
        s_r, s_f = frac * C, (1.0 - frac) * C
        l_r = min(max(s_r + p, r_range[0]), r_range[1])
        l_f = min(max(s_f + p, f_range[0]), f_range[1])
        if limit is not None:
            l_r, l_f = limit(j, l_r, l_f)
        s_r, s_f = l_r - p, l_f - p
        phi = float(np.arctan2(c[1], c[0]))                                  # chord direction, leader pivot -> follower pivot
        if C > 1e-9 and abs(C - (s_r + s_f)) < 1e-9:
            ball_dir_r = phi
            ball_dir_f = phi + np.pi
        elif C > 1e-9 and abs(s_r - s_f) <= C <= s_r + s_f:
            a = (s_r * s_r - s_f * s_f + C * C) / (2.0 * C)
            h = float(np.sqrt(max(s_r * s_r - a * a, 0.0)))
            best = None
            for sg in (1.0, -1.0):
                n = np.array([-c[1], c[0]]) / C * sg
                ball = rp + a * c / C + h * n
                dr = float(np.arctan2((ball - rp)[1], (ball - rp)[0]))
                df = float(np.arctan2((ball - fp)[1], (ball - fp)[0]))
                cost = abs(_wrap(dr - (ta + np.pi))) + abs(_wrap(df - tb))
                if best is None or cost < best[0]:
                    best = (cost, dr, df)
            ball_dir_r, ball_dir_f = best[1], best[2]
        else:                                                                # cannot reach: point both bars along the chord
            ball_dir_r = phi
            ball_dir_f = phi + np.pi
        yaw_r = _wrap(ball_dir_r - (ta + np.pi))                             # rear tube yaw relative to the leader (0 = straight back)
        yaw_f = _wrap(ball_dir_f - tb)                                       # front tube yaw relative to the follower (0 = straight ahead)
        res.append((float(l_r), float(l_f), yaw_r, yaw_f, _wrap(tb - ta)))
    return res
