"""Geometry of the yaw-controlled drawbars (chassis B / algorithm A2 with cfg.bar_yaw_control = true).

Each trailer end has a tube that pivots (yaw hinge, axis +Z) near the chassis edge. The drawbar
slides inside the tube and ends in the passive ball joint. In the real build two horizontal cables
(pull/pull) set the tube's yaw; the simulation commands the hinge angle directly. Per hitch, between trailer j (ahead) and
trailer j+1 (behind), the kinematic chain is

    X = Tr(-p) Rz(psi_r) Tr(-s_r) Rb Tr(-s_f) Rz(psi_f) Tr(-p)

(trailer j+1 frame expressed in trailer j frame) where
    p       pivot distance from the trailer centre (chassis half length minus bar_pivot_inset_m)
    s_r/s_f pivot-to-ball reach of the rear / front bar  (bar length from trailer centre minus p)
    psi_r   rear tube hinge angle (rotates the rear bar about trailer j's rear pivot)
    psi_f   front tube hinge angle (rotates trailer j+1 about its front pivot, relative to the tube)
    Rb      passive ball joint rotation Rz(yaw) Ry(pitch) Rx(roll)

Coupling part (cfg.coupling_pin_spacing_m = d > 0, Balljoint part.fcmacro): the ball is really a pitch pin (horizontal),
a roll swivel and a yaw pin (vertical) in a part d long: Rb = Ry(a) Rx(phi) Rz(b), and the bar lengths r, f are measured to
the yaw pin. Then the rear rod ends at the pitch pin, d short of the yaw pin, and the yaw pin sits Ry(a) (-d, 0, 0) from it.
With a = 0 this is exactly the single-ball geometry, so every planar law (tube yaw, wheel speeds, planner) is unchanged;
the part only matters out of plane (pitch moves the yaw pin down by d sin a and back by d (1 - cos a)).

With Rb = I the two bars form one straight line and the trailer-to-trailer yaw is psi_r + psi_f.
Bar lengths r, f follow the existing meaning: distance from the trailer centre to the ball when
the bar is straight (psi = 0).

All angles in radians.
"""

import numpy as np

from config import AGVConfig

def rot_z(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rot_y(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rot_x(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def ball_rotation(yaw: float, pitch: float, roll: float) -> np.ndarray:
    """Rotation matrix for the ball joint, same ZYX convention as quat_to_euler()."""
    return rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)


def euler_from_matrix(R: np.ndarray) -> tuple[float, float, float]:
    """(yaw, pitch, roll) of a rotation matrix, inverse of ball_rotation()."""
    pitch = -np.arcsin(np.clip(R[2, 0], -1.0, 1.0))
    yaw = np.arctan2(R[1, 0], R[0, 0])
    roll = np.arctan2(R[2, 1], R[2, 2])
    return float(yaw), float(pitch), float(roll)


def hinge_angles_from_rotation(R: np.ndarray) -> tuple[float, float, float]:
    """(pitch pin a, roll swivel phi, yaw pin b) with R = Ry(a) Rx(phi) Rz(b): the coupling part is a horizontal pitch pin,
    a roll swivel, then a vertical yaw pin. Singular only at phi = +-90 deg (the two pins parallel)."""
    phi = np.arcsin(np.clip(-R[1, 2], -1.0, 1.0))
    return float(np.arctan2(R[0, 2], R[2, 2])), float(phi), float(np.arctan2(R[1, 0], R[1, 1]))


def rotation_from_hinge_angles(a: float, phi: float, b: float) -> np.ndarray:
    return rot_y(a) @ rot_x(phi) @ rot_z(b)


def ball_ypr_from_joints(cfg: AGVConfig, data, n: int) -> tuple[float, float, float]:
    """(yaw, pitch, roll) of hitch n's ball / coupling part, from whichever joints the model has."""
    if cfg.chassis_type in ("A3", "A5"):
        return 0.0, 0.0, 0.0          # rigid tip: the bars' pitch and roll joints are elsewhere (pitch_rear_, roll_front_)
    if cfg.coupling_pin_spacing_m > 0:
        a = float(data.joint(f"pitch_pin_{n}").qpos.item())
        phi = float(data.joint(f"swivel_{n}").qpos.item())
        b = float(data.joint(f"yaw_pin_{n}").qpos.item())
        return euler_from_matrix(rotation_from_hinge_angles(a, phi, b))
    q = np.asarray(data.joint(f"ball_joint_{n}").qpos, dtype=float)
    w, x, y, z = q / np.linalg.norm(q)
    R = np.array([[1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
                  [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
                  [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)]])
    return euler_from_matrix(R)


def pivot_x_m(cfg: AGVConfig) -> float:
    """Distance of the tube pivot from the trailer centre (along the trailer axis)."""
    return cfg.chassis_half_len_m - cfg.bar_pivot_inset_m


def validate_bar_config(cfg: AGVConfig) -> None:
    """Raise ValueError if the bar/tube dimensions cannot be built."""
    p = pivot_x_m(cfg)
    if p <= 0.0:
        raise ValueError(f"bar_pivot_inset_m={cfg.bar_pivot_inset_m} puts the pivot at or past the trailer centre")
    for name, (b_min, _) in (("rear", cfg.rear_bar_range_m), ("front", cfg.front_bar_range_m)):
        if b_min - p <= 0.05:
            raise ValueError(
                f"{name}_bar_range_m minimum {b_min} leaves only {b_min - p:.3f} m of bar beyond the pivot at {p:.3f} m"
            )


_PRINTED_WARNINGS: set[str] = set()


def warn_once(tag: str, msg: str) -> None:
    """Print "[tag] WARNING: msg" the first time only. The viewer and config session rebuild the model on every change, so
    unguarded prints repeat dozens of times; the viewer's model panel (viewmodel.py) still lists the current warnings."""
    key = f"{tag}|{msg}"
    if key not in _PRINTED_WARNINGS:
        _PRINTED_WARNINGS.add(key)
        print(f"[{tag}] WARNING: {msg}")


def bar_packaging_warnings(cfg: AGVConfig) -> list[str]:
    """Mechanical check on the telescoping bars for ranges given explicitly (with [bars] tube_outward_m the range is derived from the
    tube geometry and always fits, see config.derived_bar_range_m).

    The tube is fixed to the pivot: it runs TOx = b_min - p outward and, inward, to the chassis centre line (p), so its length is
    b_min and the rod end slides out of its outer end. At full extension the rod is out by b_max - b_min, leaving
    b_min - (b_max - b_min) = 2*b_min - b_max inside the tube, which must be at least the minimum engagement."""
    out = []
    for name, (b_min, b_max) in (("rear", cfg.rear_bar_range_m), ("front", cfg.front_bar_range_m)):
        engage = 2.0 * b_min - b_max
        if b_max > b_min and engage < cfg.bar_min_engagement_m:
            out.append(
                f"{name} bar: only {engage * 100:.0f} cm of rod stays inside the tube at full extension "
                f"(tube {b_min:.2f} m from the chassis centre to its outer end, stroke {b_max - b_min:.2f} m, "
                f"want >= {cfg.bar_min_engagement_m * 100:.0f} cm)"
            )
    return out


def hitch_transform(
    psi_r: float,
    psi_f: float,
    ball_ypr: tuple[float, float, float],
    r: float,
    f: float,
    cfg: AGVConfig,
) -> tuple[np.ndarray, np.ndarray]:
    """Pose (R, t) of trailer j+1's frame in trailer j's frame."""
    p = pivot_x_m(cfg)
    s_r, s_f = r - p, f - p
    d = cfg.coupling_pin_spacing_m
    Rb = ball_rotation(*ball_ypr)
    Rz_r, Rz_f = rot_z(psi_r), rot_z(psi_f)

    # r and f are measured to the YAW pin. With a coupling part (d > 0) the rear rod ends d short of it, at the pitch pin,
    # and the yaw pin sits d further along the part, which has swung through the pitch pin angle a.
    t = np.array([-p, 0.0, 0.0]) + Rz_r @ np.array([-(s_r - d), 0.0, 0.0])    # pitch pin (ball position when d = 0)
    if d != 0.0:
        a = hinge_angles_from_rotation(Rb)[0]
        t = t + Rz_r @ (rot_y(a) @ np.array([-d, 0.0, 0.0]))                  # yaw pin
    R = Rz_r @ Rb                                                          # front bar frame orientation
    t = t + R @ np.array([-s_f, 0.0, 0.0])                                 # front pivot
    R = R @ Rz_f                                                           # trailer j+1 orientation
    t = t + R @ np.array([-p, 0.0, 0.0])                                   # trailer j+1 centre
    return R, t


def trailer_cable_len(
    psi_r: float,
    psi_f: float,
    ball_ypr: tuple[float, float, float],
    y_sign: float,
    z_sign: float,
    cfg: AGVConfig,
    r: float,
    f: float,
) -> float:
    """Length of the trailer-to-trailer cable (corner y_sign, z_sign) for the full bar geometry.

    Generalises calc_cable_len(): with psi_r = psi_f = 0 and ball_ypr = (y, p, r) it equals
    calc_cable_len(-y, -p, r, ...).
    """
    R, t = hitch_transform(psi_r, psi_f, ball_ypr, r, f, cfg)
    site_front = np.array([cfg.chassis_half_len_m, y_sign * cfg.cable_anchor_y_m, cfg.cable_z(z_sign)])
    site_rear = np.array([-cfg.chassis_half_len_m, y_sign * cfg.cable_anchor_y_m, cfg.cable_z(z_sign)])
    return float(np.linalg.norm(R @ site_front + t - site_rear))


def axle_distance(
    psi_r: float,
    psi_f: float,
    ball_ypr: tuple[float, float, float],
    r: float,
    f: float,
    cfg: AGVConfig,
) -> float:
    """Distance between the centres of trailer j and j+1 implied by the bar geometry."""
    _, t = hitch_transform(psi_r, psi_f, ball_ypr, r, f, cfg)
    return float(np.linalg.norm(t))


def ball_ypr_from_trailer_relative(
    trailer_ypr: tuple[float, float, float],
    psi_r: float,
    psi_f: float,
) -> tuple[float, float, float]:
    """Recover the ball joint rotation from the trailer-to-trailer R/P/Y (what the IR camera sees)
    and the two measured tube angles:  R_trailer = Rz(psi_r) Rb Rz(psi_f)."""
    R_t = ball_rotation(*trailer_ypr)
    Rb = rot_z(-psi_r) @ R_t @ rot_z(-psi_f)
    return euler_from_matrix(Rb)
