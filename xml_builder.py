import re

import terrain
from bar_geometry import bar_packaging_warnings, pivot_x_m, validate_bar_config, warn_once
from config import AGVConfig, CHASSIS_WITH_BARS, CHASSIS_NO_CABLES

SITE_CORNERS = (
    ("tl",  1,  1),
    ("tr", -1,  1),
    ("bl",  1, -1),
    ("br", -1, -1),
)



# Pitch-pin and swivel bodies carry a joint but no geom; MuJoCo needs explicit mass/inertia (> mjMINVAL) on them.
COUPLING_LINK_MASS_KG = 0.05
COUPLING_LINK_INERTIA = 1e-5


def wheel_marks_xml(cfg) -> list[str]:
    """Contrasting cross on each wheel face (two thin bars, a little proud of the tyre) so rotation can be seen."""
    r, hw = 0.92 * cfg.wheel_radius_m, cfg.wheel_half_width_m + 0.004
    return [
        f'<geom type="box" size="{r:.3f} {hw:.3f} 0.012" contype="0" conaffinity="0" mass="0.001" material="wheel_mark"/>',
        f'<geom type="box" size="0.012 {hw:.3f} {r:.3f}" contype="0" conaffinity="0" mass="0.001" material="wheel_mark"/>',
    ]


def _rig_h(cfg: AGVConfig) -> float:
    """Height the whole train starts at when the test rig (plates) is on."""
    return float(cfg.view_plate_height_m) if cfg.view_plates else 0.0


def _plates_xml(cfg: AGVConfig) -> str:
    """Test rig: one mocap plate under every chassis. The plate's frame is its pivot, on its top surface; the sandbox moves it (roll, pitch).
    priority=1 makes MuJoCo use THIS geom's friction in a contact instead of the larger of the two (the wheels' 1.0)."""
    if not cfg.view_plates:
        return ""
    gap = cfg.rear_bar_range_m[1] + cfg.front_bar_range_m[1]
    # Shortening the bars pulls each follower toward the one ahead (+x) by up to gap - (shortest bars): the plate is extended forward by that
    # much (its pivot, where it tilts and where the chassis is tethered, stays at the centre of the original footprint). Wider for the yaw swing.
    reach = max(0.0, gap - (cfg.rear_bar_range_m[0] + cfg.front_bar_range_m[0])) + 0.20
    hx0, hy = cfg.chassis_half_len_m + 0.10, cfg.wheel_y_offset_m + cfg.wheel_half_width_m + 0.40
    hx, shift = hx0 + reach / 2.0, reach / 2.0
    out = []
    for i in range(1, cfg.num_trailers + 1):
        out.append(f'\t\t<body name="plate_{i}" mocap="true" pos="{-(i - 1) * gap:.3f} 0 {cfg.view_plate_height_m:.3f}">\n'
                   f'\t\t\t<geom name="plate_{i}_geom" type="box" size="{hx:.3f} {hy:.3f} 0.03" pos="{shift:.3f} 0 -0.03" priority="1" '
                   f'friction="{cfg.view_plate_friction:g} 0.005 0.0001" rgba="0.80 0.60 0.20 1"/>\n'
                   f'\t\t</body>')
    return "\n".join(out) + "\n"


def _battery_xml(idx: int, cfg: AGVConfig, indent: str) -> str:
    """Battery pack as its own (non-colliding) mass block, so its height is part of the cart's CG."""
    if cfg.battery_mass_kg <= 0.0:
        return ""
    z = cfg.battery_z_m if cfg.battery_z_m is not None else cfg.wheel_z_offset_m
    return (
        f'{indent}<geom name="t{idx}_battery" type="box" pos="0 0 {z:.3f}" '
        f'size="{cfg.chassis_half_len_m * 0.6:.3f} {cfg.chassis_half_width_m * 0.8:.3f} 0.04" '
        f'mass="{cfg.battery_mass_kg:.1f}" rgba="0.9 0.8 0.1 0.5" contype="0" conaffinity="0"/>\n'
    )


def _build_slosh_tank_xml(idx: int, cfg: AGVConfig, indent: str) -> str:
    if cfg.water_liters_per_trailer <= 0.0:
        return ""
    total_water_kg = cfg.water_liters_per_trailer
    m_slosh = total_water_kg * cfg.slosh_mass_fraction
    m_rigid = total_water_kg - m_slosh
    pivot_z = cfg.slosh_pivot_z_m if cfg.slosh_pivot_z_m is not None else cfg.chassis_half_height_m + cfg.slosh_pendulum_len_m

    return (
        f'{indent}<geom name="t{idx}_water_rigid" type="box" pos="0 0 {cfg.water_rigid_z_m:g}" '
        f'size="{cfg.chassis_half_len_m * 0.75:.3f} {cfg.chassis_half_width_m * 0.80:.3f} 0.05" '
        f'mass="{m_rigid:.1f}" rgba="0.1 0.5 0.9 0.35" contype="0" conaffinity="0"/>\n'
        f'{indent}<body name="t{idx}_slosh_pivot" pos="0 0 {pivot_z:.3f}">\n'
        f'{indent}\t<joint name="t{idx}_slosh_roll" type="hinge" axis="1 0 0" damping="{cfg.slosh_damping}" '
        f'stiffness="{cfg.slosh_roll_stiffness}" limited="true" range="-{cfg.slosh_roll_limit_deg} {cfg.slosh_roll_limit_deg}"/>\n'
        f'{indent}\t<joint name="t{idx}_slosh_pitch" type="hinge" axis="0 1 0" damping="{cfg.slosh_damping}" '
        f'stiffness="{cfg.slosh_pitch_stiffness}" limited="true" range="-{cfg.slosh_pitch_limit_deg} {cfg.slosh_pitch_limit_deg}"/>\n'
        f'{indent}\t<geom name="t{idx}_water_slosh" type="sphere" pos="0 0 -{cfg.slosh_pendulum_len_m:.3f}" '
        f'size="0.13" mass="{m_slosh:.1f}" rgba="0.0 0.7 1.0 0.6" contype="0" conaffinity="0"/>\n'
        f'{indent}</body>'
    )


def _build_trailer_body(idx: int, cfg: AGVConfig, depth: int = 2) -> str:
    ind = "\t" * depth
    is_lead = (idx == 1)
    is_last = (idx == cfg.num_trailers)
    is_var = (cfg.chassis_type in CHASSIS_WITH_BARS)

    cx = cfg.chassis_half_len_m
    r_min, r_max = cfg.rear_bar_range_m
    f_min, f_max = cfg.front_bar_range_m
    has_rear_slider = is_var and (r_max > r_min)
    has_front_slider = is_var and (f_max > f_min)
    hinged = (cfg.hitch_joint == "yaw_roll") and not is_var     # chassis A: yaw hinge at c1rdby, rigid bar, roll hinge at c2fdbo

    lines = []
    if is_lead:
        body_pos = f"0 0 {cfg.wheel_radius_m - cfg.wheel_z_offset_m + _rig_h(cfg):.3f}"
        lines.append(f'{ind}<body name="trailer_{idx}" pos="{body_pos}">')
        lines.append(f'{ind}\t<freejoint name="root_jnt"/>')
    else:
        j_idx = idx - 1
        socket_pos = "0 0 0" if has_rear_slider else (f"{-(r_max - cx):.3f} 0 0" if hinged else f"{-r_max:.3f} 0 0")
        lines.append(f'{ind}<body name="t{idx}_front_socket" pos="{socket_pos}">')
        if hinged:
            sw = cfg.coupling_swivel_range_deg
            lines.append(
                f'{ind}\t<joint name="roll_hitch_{j_idx}" type="hinge" axis="1 0 0" pos="0 0 0" '
                f'damping="{cfg.ball_joint_damping}" limited="true" range="-{sw:g} {sw:g}"/>'
            )
        else:
            lines.append(
                f'{ind}\t<joint name="ball_joint_{j_idx}" type="ball" pos="0 0 0" '
                f'damping="{cfg.ball_joint_damping}" limited="true" range="0 {cfg.ball_joint_limit_deg}"/>'
            )
        lines.append(f'{ind}\t<geom name="hitch_{j_idx}_ball" type="sphere" pos="0 0 0" size="0.036" material="cable_mat"/>')

        if has_front_slider:
            # Inner telescoping rod attached to the ball-joint socket (slides inside front outer sleeve)
            rod_len_f = max(0.05, f_max - cx)
            lines.append(
                f'{ind}\t<geom name="t{idx}_drawbar_front_rod" type="capsule" '
                f'fromto="0 0 0 -{rod_len_f:.3f} 0 0" size="0.022" mass="2.0" '
                f'material="drawbar" contype="0" conaffinity="0"/>'
            )

        lines.append(f'{ind}\t<body name="trailer_{idx}" pos="{-f_max:.3f} 0 0">')
        if has_front_slider:
            stroke_f = f_max - f_min
            lines.append(
                f'{ind}\t\t<joint name="slide_front_{idx}" type="slide" axis="1 0 0" '
                f'limited="true" range="0 {stroke_f:.4f}" damping="{cfg.bar_slide_damping:g}"/>'
            )
            # Outer sleeve fixed to chassis from +cx to +f_min
            sleeve_end_f = max(cx + 0.05, f_min)
            lines.append(
                f'{ind}\t\t<geom name="t{idx}_drawbar_front_sleeve" type="capsule" '
                f'fromto="{sleeve_end_f:.3f} 0 0 {cx:.3f} 0 0" size="0.032" mass="3.0" '
                f'material="drawbar" contype="0" conaffinity="0"/>'
            )
        else:
            lines.append(
                f'{ind}\t\t<geom name="t{idx}_drawbar_front" type="capsule" '
                f'fromto="{f_max:.3f} 0 0 {cx:.3f} 0 0" size="0.025" material="drawbar"/>'
            )

        for code, ys, zs in SITE_CORNERS:
            lines.append(
                f'{ind}\t\t<site name="j_t{idx}_b{code}" '
                f'pos="{cx:.3f} {ys * cfg.cable_anchor_y_m:.3f} {cfg.cable_z(zs):.3f}" size="0.015"/>'
            )

    b_ind = ind if is_lead else ind + "\t"
    mass = cfg.lead_dry_mass_kg if is_lead else cfg.trailer_dry_mass_kg
    mat = "chassis_lead" if is_lead else "chassis_trl"

    lines.append(
        f'{b_ind}\t<geom name="t{idx}_chassis" type="box" '
        f'size="{cx:.3f} {cfg.chassis_half_width_m:.3f} {cfg.chassis_half_height_m:.3f}" mass="{mass - cfg.battery_mass_kg:.1f}" material="{mat}"/>'
    )
    if cfg.imu_enabled:
        lines.append(f'{b_ind}\t<site name="t{idx}_imu" pos="0 0 0" size="0.01"/>')
    batt_xml = _battery_xml(idx, cfg, b_ind + "\t")
    if batt_xml:
        lines.append(batt_xml.rstrip("\n"))
    slosh_xml = _build_slosh_tank_xml(idx, cfg, b_ind + "\t")
    if slosh_xml:
        lines.append(slosh_xml)

    # Wheels
    for side, y_sign in (("l", 1), ("r", -1)):
        lines.append(f'{b_ind}\t<body name="t{idx}_{side}" pos="0 {y_sign * cfg.wheel_y_offset_m:.3f} {cfg.wheel_z_offset_m:.3f}">')
        lines.append(f'{b_ind}\t\t<joint name="j_t{idx}_{side}" type="hinge" axis="0 1 0"/>')
        lines.append(
            f'{b_ind}\t\t<geom type="cylinder" size="{cfg.wheel_radius_m:.3f} {cfg.wheel_half_width_m:.3f}" '
            f'euler="90 0 0" mass="{cfg.wheel_mass_kg:.1f}" material="tire"/>'
        )
        for mark in wheel_marks_xml(cfg):
            lines.append(f'{b_ind}\t\t{mark}')
        lines.append(f'{b_ind}\t</body>')

    # Rear drawbar + sites + nested next trailer
    if not is_last:
        for code, ys, zs in SITE_CORNERS:
            lines.append(
                f'{b_ind}\t<site name="j_t{idx}_f{code}" '
                f'pos="-{cx:.3f} {ys * cfg.cable_anchor_y_m:.3f} {cfg.cable_z(zs):.3f}" size="0.015"/>'
            )

        if has_rear_slider:
            stroke_r = r_max - r_min
            # Outer sleeve fixed to chassis from -cx to -r_min
            sleeve_end_r = max(cx + 0.05, r_min)
            lines.append(
                f'{b_ind}\t<geom name="t{idx}_drawbar_rear_sleeve" type="capsule" '
                f'fromto="-{cx:.3f} 0 0 -{sleeve_end_r:.3f} 0 0" size="0.032" mass="3.0" '
                f'material="drawbar" contype="0" conaffinity="0"/>'
            )
            lines.append(f'{b_ind}\t<body name="t{idx}_rear_slider" pos="-{r_max:.3f} 0 0">')
            lines.append(
                f'{b_ind}\t\t<joint name="slide_rear_{idx}" type="slide" axis="1 0 0" '
                f'limited="true" range="0 {stroke_r:.4f}" damping="{cfg.bar_slide_damping:g}"/>'
            )
            # Inner telescoping rod extending from hitch tip (0 0 0) back into outer sleeve
            rod_len_r = max(0.05, r_max - cx)
            lines.append(
                f'{b_ind}\t\t<geom name="t{idx}_drawbar_rear_rod" type="capsule" '
                f'fromto="{rod_len_r:.3f} 0 0 0 0 0" size="0.022" mass="2.0" '
                f'material="drawbar" contype="0" conaffinity="0"/>'
            )
            lines.append(_build_trailer_body(idx + 1, cfg, depth + (2 if is_lead else 3)))
            lines.append(f'{b_ind}\t</body>')
        elif hinged:
            yl = cfg.ball_joint_limit_deg
            lines.append(f'{b_ind}\t<body name="t{idx}_rear_bar" pos="-{cx:.3f} 0 0">')
            lines.append(
                f'{b_ind}\t\t<joint name="yaw_hitch_{idx}" type="hinge" axis="0 0 1" '
                f'damping="{cfg.ball_joint_damping}" limited="true" range="-{yl:g} {yl:g}"/>'
            )
            lines.append(
                f'{b_ind}\t\t<geom name="t{idx}_drawbar_rear" type="capsule" '
                f'fromto="0 0 0 -{r_max - cx:.3f} 0 0" size="0.025" material="drawbar" contype="0" conaffinity="0"/>'
            )
            lines.append(_build_trailer_body(idx + 1, cfg, depth + (2 if is_lead else 3)))
            lines.append(f'{b_ind}\t</body>')
        else:
            lines.append(
                f'{b_ind}\t<geom name="t{idx}_drawbar_rear" type="capsule" '
                f'fromto="-{cx:.3f} 0 0 -{r_max:.3f} 0 0" size="0.025" material="drawbar"/>'
            )
            lines.append(_build_trailer_body(idx + 1, cfg, depth + (1 if is_lead else 2)))

    lines.append(f'{b_ind}</body>')
    if not is_lead:
        lines.append(f'{ind}</body>')
    return "\n".join(lines)


def _build_trailer_body_bars(idx: int, cfg: AGVConfig, depth: int = 2) -> str:
    """Trailer body for the yaw-tube drawbar build (cfg.bar_yaw_control). Geometry: see bar_geometry.py.

    Chain per hitch:  trailer j -> rear tube (yaw hinge at pivot) -> rear slider (slide) -> ball joint
    -> front tube (slide along the front bar) -> trailer j+1 (yaw hinge at its front pivot).
    Joints: yaw_rear_{j}, slide_rear_{j}, ball_joint_{j}, slide_front_{j+1}, yaw_front_{j+1}.
    """
    out: list[str] = []

    def add(level: int, text: str) -> None:
        out.append("\t" * (depth + level) + text)

    is_lead = (idx == 1)
    is_last = (idx == cfg.num_trailers)
    cx = cfg.chassis_half_len_m
    p = pivot_x_m(cfg)
    r_min, r_max = cfg.rear_bar_range_m
    f_min, f_max = cfg.front_bar_range_m
    s_r_min, s_r_max = r_min - p, r_max - p      # pivot-to-ball reach of the rear bar
    s_f_min, s_f_max = f_min - p, f_max - p      # pivot-to-ball reach of the front bar
    has_rear_slider = r_max > r_min
    has_front_slider = f_max > f_min
    brace = cfg.chassis_type in CHASSIS_NO_CABLES      # A3: pitch hinge on the rear tube, roll hinge on the front tube, rigid tip
    d = 0.0 if brace else cfg.coupling_pin_spacing_m      # > 0: ball replaced by the pitch pin / swivel / yaw pin coupling part
    margin = cfg.bar_yaw_hinge_margin_deg
    rear_lo, rear_hi = cfg.rear_bar_yaw_range_deg[0] - margin, cfg.rear_bar_yaw_range_deg[1] + margin
    front_lo, front_hi = cfg.front_bar_yaw_range_deg[0] - margin, cfg.front_bar_yaw_range_deg[1] + margin
    damp = cfg.bar_yaw_damping

    if is_lead:
        add(0, f'<body name="trailer_{idx}" pos="0 0 {cfg.wheel_radius_m - cfg.wheel_z_offset_m + _rig_h(cfg):.3f}">')
        add(1, '<freejoint name="root_jnt"/>')
        lv = 1
    else:
        j_idx = idx - 1
        rod_len_f = max(0.05, s_f_min - 0.02)
        if brace:
            add(0, f'<body name="t{idx}_front_socket" pos="0 0 0">')      # rigid tip: no joint between the two bars
        elif d > 0:
            # Coupling part: pitch pin (horizontal), roll swivel, yaw pin (vertical) d further along. Rb = Ry(a) Rx(phi) Rz(b).
            sw, yw = cfg.coupling_swivel_range_deg, cfg.coupling_yaw_pin_range_deg
            add(0, f'<body name="t{idx}_pitch_pin" pos="{d:.4f} 0 0">')
            add(1, f'<joint name="pitch_pin_{j_idx}" type="hinge" axis="0 1 0" damping="{cfg.ball_joint_damping}" '
                   f'limited="true" range="-{cfg.ball_joint_limit_deg:g} {cfg.ball_joint_limit_deg:g}"/>')
            add(1, f'<inertial pos="0 0 0" mass="{COUPLING_LINK_MASS_KG}" diaginertia="{COUPLING_LINK_INERTIA} {COUPLING_LINK_INERTIA} {COUPLING_LINK_INERTIA}"/>')
            add(1, f'<body name="t{idx}_swivel" pos="0 0 0">')
            add(2, f'<joint name="swivel_{j_idx}" type="hinge" axis="1 0 0" damping="{cfg.ball_joint_damping}" '
                   f'limited="true" range="-{sw:g} {sw:g}"/>')
            add(2, f'<inertial pos="0 0 0" mass="{COUPLING_LINK_MASS_KG}" diaginertia="{COUPLING_LINK_INERTIA} {COUPLING_LINK_INERTIA} {COUPLING_LINK_INERTIA}"/>')
            add(2, f'<body name="t{idx}_yaw_pin" pos="-{d:.4f} 0 0">')
            add(3, f'<joint name="yaw_pin_{j_idx}" type="hinge" axis="0 0 1" damping="{cfg.ball_joint_damping}" '
                   f'limited="true" range="-{yw:g} {yw:g}"/>')
            add(3, f'<geom name="hitch_{j_idx}_coupling" type="capsule" fromto="{d:.4f} 0 0 0 0 0" size="0.016" '
                   f'mass="0.5" material="drawbar" contype="0" conaffinity="0"/>')
            add(3, f'<body name="t{idx}_front_socket" pos="0 0 0">')
        else:
            add(0, f'<body name="t{idx}_front_socket" pos="0 0 0">')
            add(1, f'<joint name="ball_joint_{j_idx}" type="ball" pos="0 0 0" '
                   f'damping="{cfg.ball_joint_damping}" limited="true" range="0 {cfg.ball_joint_limit_deg}"/>')
        add(1, f'<geom name="hitch_{j_idx}_ball" type="sphere" pos="0 0 0" size="0.036" material="{"drawbar" if brace else "cable_mat"}"/>')
        # Front bar (rod) is fixed to the ball socket and slides inside the front tube
        add(1, f'<geom name="t{idx}_drawbar_front_rod" type="capsule" fromto="0 0 0 -{rod_len_f:.3f} 0 0" '
               f'size="0.022" mass="2.0" material="drawbar" contype="0" conaffinity="0"/>')
        tube_len = max(0.05, s_f_min - 0.02)
        if cfg.chassis_type == "A5":     # A5's pitch hinge is at the tube's pivot: the tube is drawn as part of the bar, not swinging with the chassis
            add(1, f'<geom name="t{idx}_drawbar_front_tube_view" type="capsule" fromto="{-s_f_max:.3f} 0 0 {-s_f_max + tube_len:.3f} 0 0" '
                   f'size="0.032" mass="0" material="drawbar" contype="0" conaffinity="0"/>')
        # Front tube: origin is the pivot, it slides along the bar to change the bar length
        add(1, f'<body name="t{idx}_front_tube" pos="{-s_f_max:.3f} 0 0">')
        if has_front_slider:
            add(2, f'<joint name="slide_front_{idx}" type="slide" axis="1 0 0" '
                   f'limited="true" range="0 {f_max - f_min:.4f}" damping="{cfg.bar_slide_damping:g}"/>')
        if cfg.chassis_type == "A5":      # A5: pitch hinge at the front bar's root too (brace servo act_pitch_front_), before the roll hinge
            add(2, f'<joint name="pitch_front_{idx}" type="hinge" axis="0 1 0" damping="{cfg.bar_yaw_damping}" '
                   f'limited="true" range="-{cfg.brace_pitch_range_deg:g} {cfg.brace_pitch_range_deg:g}"/>')
        if brace:        # the follower's front bar rolls about its own axis (c2fdbo): free, damped
            add(2, f'<joint name="roll_front_{idx}" type="hinge" axis="1 0 0" damping="{cfg.bar_roll_damping:g}" '
                   f'limited="true" range="-{cfg.bar_roll_range_deg:g} {cfg.bar_roll_range_deg:g}"/>')
        hidden = ' rgba="0 0 0 0"' if cfg.chassis_type == "A5" else ""      # A5: mass only, see the view geom above
        add(2, f'<geom name="t{idx}_drawbar_front_tube" type="capsule" fromto="0 0 0 {tube_len:.3f} 0 0" '
               f'size="0.032" mass="3.0" material="drawbar" contype="0" conaffinity="0"{hidden}/>')
        # The trailer pivots about the tube origin (its front pivot, p ahead of the trailer centre)
        add(2, f'<body name="trailer_{idx}" pos="{-p:.3f} 0 0">')
        add(3, f'<joint name="yaw_front_{idx}" type="hinge" axis="0 0 1" pos="{p:.3f} 0 0" '
               f'damping="{damp}" limited="true" range="{front_lo:.2f} {front_hi:.2f}"/>')
        for code, ys, zs in SITE_CORNERS:
            add(3, f'<site name="j_t{idx}_b{code}" '
                   f'pos="{cx:.3f} {ys * cfg.cable_anchor_y_m:.3f} {cfg.cable_z(zs):.3f}" size="0.015"/>')
        lv = 3

    mass = cfg.lead_dry_mass_kg if is_lead else cfg.trailer_dry_mass_kg
    mat = "chassis_lead" if is_lead else "chassis_trl"
    add(lv, f'<geom name="t{idx}_chassis" type="box" '
            f'size="{cx:.3f} {cfg.chassis_half_width_m:.3f} {cfg.chassis_half_height_m:.3f}" mass="{mass - cfg.battery_mass_kg:.1f}" material="{mat}"/>')
    if cfg.imu_enabled:
        add(lv, f'<site name="t{idx}_imu" pos="0 0 0" size="0.01"/>')
    batt_xml = _battery_xml(idx, cfg, "\t" * (depth + lv))
    if batt_xml:
        out.append(batt_xml.rstrip("\n"))
    slosh_xml = _build_slosh_tank_xml(idx, cfg, "\t" * (depth + lv))
    if slosh_xml:
        out.append(slosh_xml)

    for side, y_sign in (("l", 1), ("r", -1)):
        add(lv, f'<body name="t{idx}_{side}" pos="0 {y_sign * cfg.wheel_y_offset_m:.3f} {cfg.wheel_z_offset_m:.3f}">')
        add(lv + 1, f'<joint name="j_t{idx}_{side}" type="hinge" axis="0 1 0"/>')
        add(lv + 1, f'<geom type="cylinder" size="{cfg.wheel_radius_m:.3f} {cfg.wheel_half_width_m:.3f}" '
                    f'euler="90 0 0" mass="{cfg.wheel_mass_kg:.1f}" material="tire"/>')
        for mark in wheel_marks_xml(cfg):
            add(lv + 1, mark)
        add(lv, '</body>')

    if not is_last:
        for code, ys, zs in SITE_CORNERS:
            add(lv, f'<site name="j_t{idx}_f{code}" '
                    f'pos="-{cx:.3f} {ys * cfg.cable_anchor_y_m:.3f} {cfg.cable_z(zs):.3f}" size="0.015"/>')

        # Rear tube pivots (yaw) about a point p behind the trailer centre
        add(lv, f'<body name="t{idx}_rear_tube" pos="{-p:.3f} 0 0">')
        add(lv + 1, f'<joint name="yaw_rear_{idx}" type="hinge" axis="0 0 1" '
                    f'damping="{damp}" limited="true" range="{rear_lo:.2f} {rear_hi:.2f}"/>')
        if brace:        # pitch hinge c1rdbp at the bar's root, after the yaw hinge; the brace servo holds it (act_pitch_rear_)
            add(lv + 1, f'<joint name="pitch_rear_{idx}" type="hinge" axis="0 1 0" damping="{cfg.bar_yaw_damping}" '
                        f'limited="true" range="-{cfg.brace_pitch_range_deg:g} {cfg.brace_pitch_range_deg:g}"/>')
        add(lv + 1, f'<geom name="t{idx}_drawbar_rear_tube" type="capsule" fromto="0 0 0 -{max(0.05, s_r_min - 0.02):.3f} 0 0" '
                    f'size="0.032" mass="3.0" material="drawbar" contype="0" conaffinity="0"/>')
        # Rear bar (rod) slides inside the rear tube; its tip carries the next trailer's ball joint
        add(lv + 1, f'<body name="t{idx}_rear_slider" pos="{-s_r_max:.3f} 0 0">')
        if has_rear_slider:
            add(lv + 2, f'<joint name="slide_rear_{idx}" type="slide" axis="1 0 0" '
                        f'limited="true" range="0 {r_max - r_min:.4f}" damping="{cfg.bar_slide_damping:g}"/>')
        add(lv + 2, f'<geom name="t{idx}_drawbar_rear_rod" type="capsule" fromto="{max(0.05, s_r_min - 0.02):.3f} 0 0 {(f'{d:.4f}' if d > 0 else '0')} 0 0" '
                    f'size="0.022" mass="2.0" material="drawbar" contype="0" conaffinity="0"/>')
        out.append(_build_trailer_body_bars(idx + 1, cfg, depth + lv + 2))
        add(lv + 1, '</body>')
        add(lv, '</body>')

    add(lv - 1, '</body>')          # trailer body
    if not is_lead:
        add(1, '</body>')           # front tube
        add(0, '</body>')           # front socket
        if d > 0:
            add(0, '</body></body></body>')    # yaw pin, swivel, pitch pin
    return "\n".join(out)


def _mesh_dir(cfg: AGVConfig):
    import os
    import sys
    if cfg.view_mesh_dir:
        return cfg.view_mesh_dir
    here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "Subdesigns")
    if here not in sys.path:
        sys.path.insert(0, here)
    import agv_paths
    return os.path.join(agv_paths.mirror_dir(here), "meshes")


def _with_cad_meshes(xml: str, cfg: AGVConfig) -> str:
    """Draw the FreeCAD STL meshes (one per body, in the body's frame, millimetres) on the chassis and wheel bodies.

    The simple chassis box and wheel cylinders stay as the collision shapes but move to group 3 (hidden in the viewer); the meshes are
    visual only (no contact, no mass). spec body names: c<i> chassis, c<i>lw / c<i>rw wheels (the spec's lw is at -y, the model's t<i>_r).
    A body without a file keeps its simple shape. Chassis i uses c<i>.stl, or c1.stl when that is the only one."""
    import os
    import re
    d = _mesh_dir(cfg)
    if not os.path.isdir(d):
        print(f"[meshes] view_meshes is on but {d} does not exist: run Subdesigns/freecad_export_stl.fcmacro in FreeCAD")
        return xml
    assets, done = [], []

    def pick(*names):
        return next((os.path.join(d, n + ".stl") for n in names if os.path.isfile(os.path.join(d, n + ".stl"))), None)

    def visual(name, path):
        assets.append(f'\t\t<mesh name="{name}" file="{path.replace(chr(92), "/")}" scale="0.001 0.001 0.001"/>')
        done.append(name)
        return f'<geom type="mesh" mesh="{name}" contype="0" conaffinity="0" mass="0" group="2" rgba="0.72 0.74 0.78 1"/>'

    for i in range(1, cfg.num_trailers + 1):
        ch = pick(f"c{i}", "c1")
        if ch:
            tag = f'<body name="trailer_{i}"'
            m = re.search(re.escape(tag) + r"[^>]*>", xml)
            if m:
                xml = xml[:m.end()] + "\n" + visual(f"cad_c{i}", ch) + xml[m.end():]
                xml = xml.replace(f'<geom name="t{i}_chassis" type="box"', f'<geom name="t{i}_chassis" group="3" type="box"', 1)
        for side, spec_side in (("l", "rw"), ("r", "lw")):          # model l is +y = the spec's right wheel
            wp = pick(f"c{i}{spec_side}", f"c1{spec_side}")
            if wp:
                m = re.search(rf'<body name="t{i}_{side}"[^>]*>(\s*<joint[^>]*/>)?', xml)
                if m:
                    xml = xml[:m.end()] + "\n" + visual(f"cad_c{i}{side}w", wp) + xml[m.end():]
    if assets:
        xml = xml.replace("\t</asset>", "\n".join(assets) + "\n\t</asset>", 1)
        xml = re.sub(r'(<geom type="cylinder" size="[^"]*" euler="90 0 0")', r'\1 group="3"', xml)
    return xml


def generate_mujoco_xml(cfg: AGVConfig) -> str:
    xml = _generate_mujoco_xml(cfg)
    if cfg.chassis_type == "A5":        # A5 has no ball joint and no cables: hide the centre-joint marker and the unused cable points
        xml = re.sub(r'(<geom name="hitch_\d+_ball"[^>]*?)/>', r'\1 rgba="0 0 0 0"/>', xml)
        xml = re.sub(r'(<site name="j_t\d+_[^>]*?)/>', r'\1 rgba="0 0 0 0"/>', xml)
    return _with_cad_meshes(xml, cfg) if cfg.view_meshes else xml


def _generate_mujoco_xml(cfg: AGVConfig) -> str:
    is_var = (cfg.chassis_type in CHASSIS_WITH_BARS)
    bars = cfg.bar_yaw_control
    if bars and not is_var:
        raise ValueError("[bars] yaw_control = true requires [drawbar] chassis = \"A2\", \"A3\" or \"A4\"")
    if bars:
        validate_bar_config(cfg)
        for w in bar_packaging_warnings(cfg):
            warn_once("bars", w)
    trailers_xml = _build_trailer_body_bars(1, cfg) if bars else _build_trailer_body(1, cfg)
    tendons, wheel_acts, capstan_acts, slide_acts = [], [], [], []
    no_cables = (cfg.chassis_type == "A1" and cfg.hitch_joint == "yaw_roll") or cfg.chassis_type in CHASSIS_NO_CABLES      # A1: no cables, the bar and hinges hold the train
    r_min, r_max = cfg.rear_bar_range_m
    f_min, f_max = cfg.front_bar_range_m

    for i in range(1, cfg.num_trailers + 1):
        kv = cfg.lead_wheel_kv if i == 1 else cfg.trailer_wheel_kv
        for side in ("l", "r"):
            wheel_acts.append(f'\t\t<velocity name="m_t{i}_{side}" joint="j_t{i}_{side}" kv="{kv}"/>')

    for i in range(1, cfg.num_trailers):
        nxt = i + 1
        for code, _, _ in SITE_CORNERS:
            t_name = f"t{i}_t{nxt}_{code}"
            if no_cables:      # A1 has no cables: keep the elements (telemetry expects them) but make them invisible and force-free
                tendons.append(
                    f'\t\t<spatial name="{t_name}" width="{cfg.cable_width_m:g}" damping="0" stiffness="0" rgba="0 0 0 0">\n'
                    f'\t\t\t<site site="j_t{i}_f{code}"/>\n'
                    f'\t\t\t<site site="j_t{nxt}_b{code}"/>\n'
                    f'\t\t</spatial>'
                )
                capstan_acts.append(
                    f'\t\t<position name="cap_{t_name}" tendon="{t_name}" kp="0" kv="0" forcerange="0 0"/>'
                )
                continue
            tendons.append(
                f'\t\t<spatial name="{t_name}" width="{cfg.cable_width_m:g}" damping="{cfg.cable_damping * cfg.cable_strength:g}" material="cable_mat">\n'
                f'\t\t\t<site site="j_t{i}_f{code}"/>\n'
                f'\t\t\t<site site="j_t{nxt}_b{code}"/>\n'
                f'\t\t</spatial>'
            )
            capstan_acts.append(
                f'\t\t<position name="cap_{t_name}" tendon="{t_name}" '
                f'kp="{cfg.capstan_kp * cfg.cable_strength:g}" kv="{cfg.capstan_kv * cfg.cable_strength:g}" '
                f'forcerange="-{cfg.capstan_max_pull_n * cfg.cable_strength:g} 0"/>'
            )

        if bars:
            # Each tube's yaw is a commanded hinge (the real build drives it with pull/pull cables)
            for owner, kind in ((i, "rear"), (nxt, "front")):
                slide_acts.append(
                    f'\t\t<position name="act_yaw_{kind}_{owner}" joint="yaw_{kind}_{owner}" '
                    f'kp="{cfg.bar_yaw_kp}" kv="{cfg.bar_yaw_kv}" '
                    f'forcerange="-{cfg.bar_yaw_max_torque_nm} {cfg.bar_yaw_max_torque_nm}"/>'
                )

        if cfg.chassis_type in CHASSIS_NO_CABLES:
            slide_acts.append(
                f'\t\t<position name="act_pitch_rear_{i}" joint="pitch_rear_{i}" kp="{cfg.brace_pitch_kp:g}" kv="{cfg.brace_pitch_kv:g}" '
                f'forcerange="-{cfg.brace_pitch_max_torque_nm:g} {cfg.brace_pitch_max_torque_nm:g}"/>'
            )

        if cfg.chassis_type == "A5":
            slide_acts.append(
                f'\t\t<position name="act_pitch_front_{nxt}" joint="pitch_front_{nxt}" kp="{cfg.brace_pitch_kp:g}" kv="{cfg.brace_pitch_kv:g}" '
                f'forcerange="-{cfg.brace_pitch_max_torque_nm:g} {cfg.brace_pitch_max_torque_nm:g}"/>'
            )

        if is_var and (r_max > r_min):
            slide_acts.append(
                f'\t\t<position name="act_slide_rear_{i}" joint="slide_rear_{i}" '
                f'kp="{cfg.telescoping_kp}" kv="{cfg.telescoping_kv}" '
                f'forcerange="-{cfg.telescoping_max_force_n} {cfg.telescoping_max_force_n}"/>'
            )
        if is_var and (f_max > f_min):
            slide_acts.append(
                f'\t\t<position name="act_slide_front_{nxt}" joint="slide_front_{nxt}" '
                f'kp="{cfg.telescoping_kp}" kv="{cfg.telescoping_kv}" '
                f'forcerange="-{cfg.telescoping_max_force_n} {cfg.telescoping_max_force_n}"/>'
            )

    sensor_xml = ""
    if cfg.imu_enabled:
        rows = []
        for i in range(1, cfg.num_trailers + 1):
            rows.append(f'\t\t<accelerometer name="t{i}_acc" site="t{i}_imu"/>')
            rows.append(f'\t\t<gyro name="t{i}_gyro" site="t{i}_imu"/>')
        sensor_xml = "\t<sensor>\n" + "\n".join(rows) + "\n\t</sensor>\n"
    rough_asset, rough_geom = terrain.xml(cfg)
    test_blocks = "" if not cfg.test_blocks else (      # low blocks to drive over
        '\t\t<geom name="rut_1" type="box" pos="2.2 0.30 0.025" size="0.35 0.25 0.025" euler="0 5 0" material="rut"/>\n'
        '\t\t<geom name="rut_2" type="box" pos="3.6 -0.30 0.030" size="0.40 0.25 0.030" euler="0 -6 0" material="rut"/>\n'
        '\t\t<geom name="rut_3" type="box" pos="5.0 0.28 0.028" size="0.35 0.25 0.028" euler="4 0 0" material="rut"/>\n'
    )
    return f"""<mujoco model="agv_{cfg.num_trailers}trailer_{cfg.chassis_type}">
\t<option timestep="{cfg.sim_timestep_s:g}" gravity="0 0 -{cfg.sim_gravity_mps2:g}" integrator="{cfg.sim_integrator}"/>
\t<visual>
\t\t<global offwidth="1280" offheight="720"/>
\t\t<headlight ambient="0.45 0.45 0.45" diffuse="0.8 0.8 0.8"/>
\t\t<rgba haze="0.2 0.3 0.4 1"/>
\t</visual>
\t<asset>
\t\t<texture type="skybox" builtin="gradient" rgb1="0.85 0.9 0.95" rgb2="0.2 0.3 0.4" width="512" height="512"/>
\t\t<texture name="grid" type="2d" builtin="checker" rgb1="0.2 0.25 0.3" rgb2="0.3 0.35 0.4" width="512" height="512" mark="edge" markrgb="0.8 0.8 0.8"/>
\t\t<material name="paddock" texture="grid" texrepeat="1 1" texuniform="true" reflectance="0.2"/>
{rough_asset}\t\t<material name="rut" rgba="0.38 0.42 0.47 1"/>
\t\t<material name="chassis_lead" rgba="0.20 0.40 0.65 1"/>
\t\t<material name="chassis_trl" rgba="0.25 0.55 0.35 1"/>
\t\t<material name="drawbar" rgba="0.35 0.35 0.38 1"/>
\t\t<material name="tire" rgba="0.12 0.12 0.14 1"/>\n\t\t<material name="wheel_mark" rgba="0.95 0.95 0.95 1"/>
\t\t<material name="cable_mat" rgba="0.90 0.25 0.15 1"/>
\t</asset>
\t<worldbody>
\t\t<light pos="0 0 8" dir="0 0 -1" diffuse="0.9 0.9 0.9" directional="true"/>
\t\t<geom name="ground" type="plane" size="50 50 0.1" material="paddock" friction="{cfg.ground_friction[0]:g} {cfg.ground_friction[1]:g} {cfg.ground_friction[2]:g}"/>
{rough_geom}{test_blocks}{_plates_xml(cfg)}{trailers_xml}
\t</worldbody>
\t<tendon>
{chr(10).join(tendons)}
\t</tendon>
\t<actuator>
{chr(10).join(wheel_acts)}
{chr(10).join(capstan_acts)}
{chr(10).join(slide_acts)}
\t</actuator>
{sensor_xml}</mujoco>"""
