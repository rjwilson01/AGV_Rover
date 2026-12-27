"""Which constants belong to each algorithm (TUNE: words matched against dotted config keys), and what each algorithm does (DOCS: title,
description, equation lines). Used by the Actuators window's tune buttons and the single-panel tuning view of the Parameters window.
Everything here was read from the code named in the comments; if a law changes, change its text here."""

TUNE = {
    # Exact config keys, traced from the code (which cfg fields each law reads): see the comment on each line for the function.
    # follower wheel speeds: A2Controller.step -> _ir_wheel_vels / _path_wheel_vels; motor gains in [actuators]
    "wheel_law": ["controller.wheel_law.", "controller.v_center_mps", "actuators.lead_wheel_kv", "actuators.trailer_wheel_kv"],
    # _ir_wheel_vels: cfg.wheel_use_tube_geometry (nothing else)
    "tube_geometry": ["controller.tube_geometry."],
    # A2Controller.step tightness law: yaw_gain, the bar travel, the yaw ranges, the actuator lead offset, ref_dev_gain through _follow_curvature
    "bar_len_law": ["controller.yaw_gain", "controller.actuator_lead_offset_m", "controller.ref_dev_gain", "drawbar.yaw_angle_range_deg",
                    "bars.rear_yaw_range_deg", "bars.front_yaw_range_deg", "bars.tube_outward_m", "bars.min_engagement_m"],
    # A2Controller.step raw_yaw / yaw_r / yaw_f: yaw_gain and the yaw ranges; the tube servo itself: bars.yaw_kp / yaw_kv
    "bar_yaw_law": ["controller.yaw_gain", "drawbar.yaw_angle_range_deg", "bars.rear_yaw_range_deg", "bars.front_yaw_range_deg", "bars.yaw_kp",
                    "bars.yaw_kv", "actuators.bar_slide_damping"],
    # BaseSnakeController._ground_limited_bars: bar_pitch_limit, bar_ground_margin_m
    "pitch_limit": ["controller.pitch_limit."],
    # sandbox.step cable sizing: cable_use_measured_tubes, cable_preload_offset_m; the capstan servo and the cables themselves
    "cable_measured": ["controller.cable_measured.", "geometry.cable_preload_offset_m", "actuators.capstan_", "actuators.cable_"],
    # sandbox.step ball hold: use_ir_camera_feedback; the camera's own model ir_camera.* (its noise is on the sensor row)
    "ball_hold_ir": ["controller.ball_hold_ir.", "ir_camera.latency_s", "ir_camera.quantization_deg"],
    # A2Controller._levels_step (control levels): levels_* and control_levels
    "pose_corr": ["controller.control_levels", "controller.pose_corr.", "controller.levels_"],
    # the lead path, split the way BaseSnakeController / planner / navfilter split it
    "path_pursuit": ["controller.lookahead_", "controller.goal_tol_m", "controller.max_curvature", "controller.v_center_mps"],
    "path_curv_filter": ["controller.curv_"],
    "path_reference": ["controller.follow_ideal_path", "controller.ref_"],
    "path_planner": ["controller.planner_"],
    "path_nav": ["nav.", "gnss.latency_s", "gnss.rate_hz"],
}
# an algorithm whose constants are live set-points of the sandbox (the main window's list), not config parameters: a small window of sliders
TUNE_LIVE = {"level_wheels": ["level_kp", "level_kd", "level_pitch", "level_max"]}

# the path, as the sub-algorithms its tune menu offers (label, name)
PATH_PARTS = (("path follower (pure pursuit)", "path_pursuit"), ("curvature filter", "path_curv_filter"),
              ("reference path and deviation", "path_reference"), ("planner (corner arcs)", "path_planner"),
              ("navigation filter (GNSS + gyro)", "path_nav"))

DOCS = {
    "wheel_law": ("Wheel law (follower wheel speeds)",
        "The lead drives the path curvature. Each follower's wheel speeds follow from the hitch: the hitch point must move the same on both "
        "trailers, using the MEASURED joint yaw (IR camera) psi, rear bar L_r and front bar L_f. Speed is kept between min and max fraction of "
        "the lead's, and the yaw rate is limited. In a left turn the right wheel is faster.",
        ["w0 = v * kappa", "v(j+1) = v(j) cos(psi) - w(j) L_r sin(psi)", "w(j+1) = -(v(j) sin(psi) + w(j) L_r cos(psi)) / L_f",
         "v in [min_speed_frac, max_speed_frac] * |v_cmd|,  |w| <= max_yaw_rate", "wheel = (v -/+ w * track / 2) / wheel_radius"]),
    "tube_geometry": ("Tube geometry in the wheel law",
        "With yaw tubes the hitch point is the ball, which sits off the trailer's centre line whenever a tube is yawed. The wheel law then "
        "uses the ball's true position in each trailer's frame (p = tube pivot distance, s = pivot-to-ball reach). Off: the straight-bar formulas.",
        ["ball in trailer j:    b = (-p - s_r cos(psi_r), -s_r sin(psi_r))", "ball in trailer j+1:  a = (p + s_f cos(psi_f), -s_f sin(psi_f))",
         "match the ball's velocity on both sides (no sideways slip of the axle)"]),
    "bar_len_law": ("Bar-length law (tightness)",
        "The bars shorten as the turn tightens. Tightness is how much of the hitch's yaw range a turn of the current curvature would need at "
        "full bar length; the bars shorten in proportion, down to their minimum.",
        ["tightness = clip(|yaw needed at full length| / yaw limit, 0, 1)", "r = r_max - tightness (r_max - r_min)", "f = f_max - tightness (f_max - f_min)"]),
    "bar_yaw_law": ("Tube-yaw law (feed-forward)",
        "Each tube is turned to the angle the bar would settle at in a steady turn of curvature kappa. If the two together exceed the joint "
        "range both are scaled down equally; each is then clipped to its own range, and the ball takes up the rest. The tube servo is a "
        "position servo with gain yaw_kp and damping yaw_kv.",
        ["yaw_rear = yaw_gain * atan(r * kappa)", "yaw_front = yaw_gain * atan(f * kappa)", "torque = yaw_kp (target - angle) - yaw_kv * rate"]),
    "pitch_limit": ("Pitch limit (bars near the ground)",
        "When a hitch pitches, the far end of a bar drops by L sin(pitch). The bars are shortened so that drop stays under the clearance "
        "available (axle height less the margin), never below their minimum length. Uses the IR pitch of the hitch.",
        ["h = wheel_radius - wheel_z_offset - ground_margin", "L <= h / |sin(pitch)|,  L >= L_min"]),
    "cable_measured": ("Cables sized for measured tubes",
        "The four hitch cables are sized for where the tubes and bars really are (measured), not where they were commanded, so the cables "
        "take up the lag instead of fighting it. Off: sized for the commanded values. The capstan servos then pull to that length.",
        ["cable length = f(measured tube yaw, measured bar length)", "capstan force = capstan_kp (length error) - capstan_kv * rate,  <= max pull"]),
    "ball_hold_ir": ("Ball held by the IR camera",
        "The ball's pitch and roll are trimmed through the cable lengths from the IR camera readings. Off: the trims are held at the manual "
        "values (zero).",
        ["cable trim = IR pitch / roll reading (after the camera's delay and quantisation)"]),
    "pose_corr": ("Pose correction (level 3)",
        "Each follower runs its own radius from the path (feed-forward), plus a Kanayama-style correction of its pose error (e_long, e_lat, "
        "e_hdg) in its own frame, measured against where it should be. The lead is never corrected. Needs measured poses.",
        ["v_i = v cos(e_hdg) + kx * e_long        (within v +- 0.5)", "w_i = v kappa_i + ky * v * e_lat + kth * e_hdg   (correction within +- 0.8)"]),
    "level_wheels": ("Level wheels (experimental)",
        "Each chassis is an inverted pendulum about its axle: both wheels get the same extra speed toward the side it is tipping (nose up: "
        "reverse). Pitch comes straight from the IMU.",
        ["extra wheel speed = clip(-(kp (pitch - ref) + kd * pitch_rate), -max, max)"]),
    "path_pursuit": ("Path follower (pure pursuit)",
        "The lead steers toward a point a lookahead distance ahead on the path. The lookahead grows with speed so the loop stays stable. "
        "The curvature is clipped to what the hitches can follow; the train stops within the goal tolerance of the end.",
        ["ld = max(lookahead_dist_m, lookahead_gain_s * |v|)", "kappa = 2 * y_local / ld^2,  clipped to +- max_curvature"]),
    "path_curv_filter": ("Curvature filter",
        "Smooths the curvature command in distance travelled (not time), then limits how fast it can change per metre.",
        ["a = 1 - exp(-ds / curv_filter_m);  kappa_f += a (kappa - kappa_f)", "|d kappa| <= curv_rate_limit_per_m * ds"]),
    "path_reference": ("Reference path and deviation",
        "The followers take the curvature of the smooth planned path at the lead's progress, plus a share of how far the lead has wandered "
        "from it. The progress is rate-limited so a wiggling lead cannot jerk it; the reference is smoothed over a distance.",
        ["s_ref advances <= ref_progress_gain * ds", "kappa_follow(d) = kappa_ref(s_ref - d) + ref_dev_gain * dev(d)", "dev: low-passed over ref_dev_filter_m, clipped to +- ref_dev_max"]),
    "path_planner": ("Planner (corner arcs)",
        "Rounds the waypoint corners with arcs and caps the curvature at what the hitches can follow (a margin of their yaw range), places "
        "points at a fixed spacing and extends the path straight past the goal so the lookahead never collapses onto it.",
        ["kappa_max = curvature at which hitch yaw = planner_margin * yaw limit", "radius <= planner_radius_cap_m;  spacing = planner_spacing_m;  runout = planner_runout_m"]),
    "path_nav": ("Navigation filter (GNSS + gyro)",
        "What the controller is told about the lead's pose. Position is dead-reckoned from wheel speed, heading from the gyro (its offset is "
        "learned). Each GNSS fix pulls the position in, after allowing for its age, and corrects the heading from the course over ground when "
        "moving fast enough. Used only when nav.gnss_in_loop is on.",
        ["pos += v * dt * (cos h, sin h);   h += (gyro - bias) * dt", "pos += nav_pos_gain * (gnss + vel * age - pos)", "h += (1 - exp(-dt / course_tau_s)) * (course - h)  if speed >= min_course_speed"]),
}
