import numpy as np
import snake_levels as lv
from bar_geometry import pivot_x_m
from BaseSnakeController import BaseSnakeController, NUMERIC_EPS, STRAIGHT_LINE_YAW_EPS


class A2Controller(BaseSnakeController):
    """
    Telescoping front/rear drawbars [L_min, L_max] with asymmetric angle bounds.
    Shortens drawbars toward L_min in sharp curves so the train bends tighter
    without saturating asymmetric joint stops, and extends toward L_max on straights.
    """

    def step(self, pos_xy, lead_hdg_rad: float, v_center=None, lookahead_dist=None, ir_readings=None, imu_readings=None):
        self.last_imu = imu_readings
        self._store_ir(ir_readings)
        v_cmd = self.cfg.v_center_mps if v_center is None else v_center
        drive = self._drive_cmd()
        if drive is not None:
            v_cmd = drive[0]
        ld_cmd = self._lookahead_for(v_cmd, lookahead_dist)
        num_wheels = 2 * self.num_trailers

        if self.prev_pos is not None:
            self.dist_traveled += float(np.linalg.norm(pos_xy - self.prev_pos))
        self.prev_pos = pos_xy.copy()

        target_pt, at_goal = self._get_lookahead_point(pos_xy, ld_cmd)
        self.last_lookahead = target_pt.copy()
        self._advance_reference()

        if drive is None and self._passed_end(pos_xy):
            return [0.0] * num_wheels, list(self.last_joint_yaws), list(self.last_bar_lengths)

        kappa = drive[1] if drive is not None else self._shape_curvature(self._compute_pure_pursuit_curvature(pos_xy, lead_hdg_rad, target_pt))
        if drive is not None:
            self.kappa_raw = self.kappa_shaped = float(kappa)
        self.path_history.append((self.dist_traveled, kappa))
        self._record_dev(kappa)

        if self.cfg.control_levels:
            self._note_lead(pos_xy, lead_hdg_rad)
            return self._levels_step(v_cmd, kappa)

        r_min, r_max = self.cfg.rear_bar_range_m
        f_min, f_max = self.cfg.front_bar_range_m

        joint_yaws = []
        bar_lengths = []
        bar_yaws = []
        cum_dist_m = 0.0

        for j in range(self.num_joints):
            delay_m = max(0.0, cum_dist_m + 0.5 * (r_min + r_max) - self.cfg.actuator_lead_offset_m)
            k_j = self._follow_curvature(delay_m)

            psi_at_max = self.cfg.yaw_gain * (np.arctan(r_max * k_j) + np.arctan(f_max * k_j))
            yaw_limit = self.yaw_max_rad if psi_at_max >= 0.0 else abs(self.yaw_min_rad)

            if yaw_limit > STRAIGHT_LINE_YAW_EPS:
                tightness = float(np.clip(abs(psi_at_max) / yaw_limit, 0.0, 1.0))
            else:
                tightness = 0.0

            r_cmd = r_max - tightness * (r_max - r_min)
            f_cmd = f_max - tightness * (f_max - f_min)
            r_cmd, f_cmd = self._ground_limited_bars(j, r_cmd, f_cmd)

            raw_yaw = self.cfg.yaw_gain * (np.arctan(r_cmd * k_j) + np.arctan(f_cmd * k_j))
            psi_cmd = float(np.clip(raw_yaw, self.yaw_min_rad, self.yaw_max_rad))

            # Split the joint yaw between the two bar tubes: each arctan term is that bar's own
            # steady-state angle. If the joint limit clipped the total, shrink both bars equally.
            # Each tube is then limited to its own range; whatever is left over (psi - rear - front)
            # is taken by the passive ball joint.
            yaw_r = self.cfg.yaw_gain * float(np.arctan(r_cmd * k_j))
            yaw_f = self.cfg.yaw_gain * float(np.arctan(f_cmd * k_j))
            if abs(raw_yaw) > NUMERIC_EPS and abs(raw_yaw) > abs(psi_cmd):
                scale = psi_cmd / raw_yaw
                yaw_r *= scale
                yaw_f *= scale
            bar_yaws.append((
                float(np.clip(yaw_r, self.rear_yaw_min_rad, self.rear_yaw_max_rad)),
                float(np.clip(yaw_f, self.front_yaw_min_rad, self.front_yaw_max_rad)),
            ))

            joint_yaws.append(psi_cmd)
            bar_lengths.append((r_cmd, f_cmd))
            cum_dist_m += (r_cmd + f_cmd)

        wheel_vels = []
        use_ir_wheels = self.cfg.wheel_use_ir_yaw and ir_readings is not None
        if use_ir_wheels:
            if self.cfg.follower_wheel_law == "path":
                wheel_vels = self._path_wheel_vels(pos_xy, lead_hdg_rad, v_cmd, kappa, bar_lengths)
            else:
                wheel_vels = self._ir_wheel_vels(v_cmd, kappa, bar_lengths, self._ref_curvature(0.0) if self._use_ref() else None, bar_yaws)
        for i in range(0 if use_ir_wheels else self.num_trailers):
            if i == 0:
                psi = joint_yaws[0]
                eff_len = bar_lengths[0][0]
            elif i == self.num_trailers - 1:
                psi = joint_yaws[-1]
                eff_len = bar_lengths[-1][1]
            else:
                psi = 0.5 * (joint_yaws[i - 1] + joint_yaws[i])
                eff_len = 0.5 * (bar_lengths[i - 1][1] + bar_lengths[i][0])

            if abs(psi) < STRAIGHT_LINE_YAW_EPS:
                wl = wr = v_cmd / self.cfg.wheel_radius_m
            else:
                turn_radius = eff_len / np.tan(psi / 2.0)
                wl = (v_cmd * (1.0 + self.cfg.track_width_m / (2.0 * turn_radius))) / self.cfg.wheel_radius_m
                wr = (v_cmd * (1.0 - self.cfg.track_width_m / (2.0 * turn_radius))) / self.cfg.wheel_radius_m
            wheel_vels.extend([wl, wr])

        self.last_joint_yaws = list(joint_yaws)
        self.last_bar_lengths = list(bar_lengths)
        self.last_bar_yaws = list(bar_yaws)
        return wheel_vels, joint_yaws, bar_lengths
    
    # Set from outside (the sandbox / the Levels window), all in the lead's OWN frame and numbering:
    levels_manual_poses = None      # list of (x, y, heading) the user set; None = the controller's own Level-2 poses
    measured_world = None           # list of (x, y, heading) of every chassis, world frame, lead first (own heading); enables L3 correction

    CRUMB_DS_M = 0.05
    CRUMB_TAIL_M = 15.0

    def reset(self) -> None:
        super().reset()
        self._crumbs = None

    def _note_lead(self, pos_xy, hdg: float) -> None:
        """Breadcrumbs of where the lead really is: (arc length along the trail, x, y). The train starts straight, so the trail begins with a
        straight tail behind the starting pose.
        The arc length must NOT grow from jitter or from creeping backwards: that shortens the followers' desired spacing, the bars pull the
        followers in, the lead is pushed back, and it runs away. So a crumb is only added when the lead is at least CRUMB_DS_M AHEAD of the
        last one along its own heading (and mostly moving that way); the lead's arc position is the last crumb's plus the signed projection."""
        x, y = float(pos_xy[0]), float(pos_xy[1])
        c, sn = np.cos(hdg), np.sin(hdg)
        if getattr(self, "_crumbs", None) is None:
            self._crumbs = [(-d, x - c * d, y - sn * d) for d in np.arange(self.CRUMB_TAIL_M, 0.0, -self.CRUMB_DS_M)]
            self._crumbs.append((0.0, x, y))
        sl, lx, ly = self._crumbs[-1]
        dx, dy = x - lx, y - ly
        fwd, dist = dx * c + dy * sn, float(np.hypot(dx, dy))
        if fwd >= self.CRUMB_DS_M and fwd >= 0.7 * dist:
            self._crumbs.append((sl + dist, x, y))
            if len(self._crumbs) > 6000:
                del self._crumbs[:1000]
            sl, fwd = sl + dist, 0.0
        self._lead_pose = (x, y, float(hdg), sl + max(fwd, 0.0))      # behind the last crumb: the trail stays where it is (world-anchored), it is not dragged along

    def _measured_trail(self, arcs):
        """(world poses, curvatures) of the chassis from the lead's breadcrumbs, or None before there are any."""
        if getattr(self, "_crumbs", None) is None:
            return None
        x, y, hdg, s = self._lead_pose
        rows_ = [c for c in self._crumbs[-3000:] if c[0] < s - 1e-6]
        S = [c[0] for c in rows_] + [s]
        X = [c[1] for c in rows_] + [x]
        Y = [c[2] for c in rows_] + [y]
        rows = lv.trail_world(S, X, Y, s, arcs[1:])
        return [(x, y, hdg)] + [(rx, ry, rt) for rx, ry, rt, _ in rows], [None] + [rk for *_, rk in rows], (S, X, Y, s)

    def _rigid_auto(self, kappa_at, p: float, reach: float):
        """A5 Level 2 on the commanded curvature history."""
        pose_at = lv.trail_from_curvature(kappa_at)      # the solver asks for many arcs: integrate the trail once, not once per question
        return lv.rigid_poses(pose_at, self.num_trailers, p, reach)

    def _levels_step(self, v_cmd: float, kappa: float):
        """Layered control (snake_levels.py): L1 per-chassis curvature, L2 desired poses, L3 wheels, L4 bars. A2 only."""
        cfg = self.cfg
        # Axle-to-axle spacing ALONG THE PATH is set by where the chassis were put and, with every chassis at the lead's speed, it stays
        # put: it is the build spacing (bars fully extended), not the chord the bars currently span.
        spacing = cfg.rear_bar_range_m[1] + cfg.front_bar_range_m[1]
        arcs = [i * spacing for i in range(self.num_trailers)]
        kappa_at = lambda d: kappa if d <= 0.0 else self._follow_curvature(d)         # noqa: E731  (the lead itself uses the live command)
        kappas = lv.level1_curvatures(kappa_at, arcs)
        kappas[0] = float(kappa)
        auto = lv.level2_poses(kappa_at, arcs)
        trail_pts = None
        p_piv = pivot_x_m(cfg)
        rigid = cfg.chassis_type == "A5"                       # one straight drawbar: no joint in the middle to take a bend
        reach = spacing - 2.0 * p_piv
        if rigid:
            auto, arcs = self._rigid_auto(kappa_at, p_piv, reach)
            kappas = [float(kappa)] + [float(kappa_at(a)) for a in arcs[1:]]
        mt = self._measured_trail(arcs) if cfg.levels_trail == "measured" else None
        if mt is not None:                                    # the followers' path = where the lead really went
            world, ks, (S, X, Y, s_now) = mt
            kappas = [float(kappa)] + [float(k) for k in ks[1:]]
            auto = lv.poses_to_lead_frame(world)
            if rigid:                                         # solve on the real trail: the chord from the lead as it is now
                S, X, Y = (np.asarray(v, float) for v in (S, X, Y))      # once, not at every question the solver asks
                def pose_at(a):
                    return lv.poses_to_lead_frame([world[0], lv.trail_world(S, X, Y, s_now, [a], curvature=False)[0][:3]])[1]
                auto, arcs = lv.rigid_poses(pose_at, self.num_trailers, p_piv, reach)
                kappas = [float(kappa)] + [float(k) for *_, k in lv.trail_world(S, X, Y, s_now, arcs[1:])]
            t_arcs = [0.25 * n for n in range(1, int((arcs[-1] + 0.5 * spacing) / 0.25) + 1)]
            tw = lv.trail_world(S, X, Y, s_now, t_arcs)
            trail_pts = lv.poses_to_lead_frame([world[0]] + [(a_, b_, c_) for a_, b_, c_, _ in tw])
        manual = self.levels_manual_poses
        if manual is not None and len(manual) == len(auto):
            poses = [(0.0, 0.0, 0.0)] + [tuple(float(c) for c in p) for p in list(manual)[1:]]        # the lead defines the frame
        else:
            manual, poses = None, auto
        measured = lv.poses_to_lead_frame(self.measured_world) if self.measured_world and len(self.measured_world) == len(poses) else None
        errors = None
        # In auto mode the correction only runs while the lead is moving (a stopped train stays stopped); with your dragged poses it always runs.
        if measured is not None and ((cfg.levels_pose_correction and abs(v_cmd) > 0.02) or manual is not None):
            wheels, states, errors = lv.level3_pose_correction(v_cmd, kappas, poses, measured, cfg.wheel_radius_m, cfg.track_width_m,
                                                               cfg.levels_kx, cfg.levels_ky, cfg.levels_kth)
        else:
            wheels, states = lv.level3_wheels(v_cmd, kappas, cfg.wheel_radius_m, cfg.track_width_m)
            if measured is not None:
                errors = lv.pose_errors(poses, measured)
        if rigid:
            bars = lv.rigid_bars(poses, p_piv, cfg.rear_bar_range_m[1], cfg.front_bar_range_m[1])
        else:
            bars = lv.level4_bars(poses, p_piv, cfg.rear_bar_range_m, cfg.front_bar_range_m, self._ground_limited_bars)
        joint_yaws, bar_lengths, bar_yaws = [], [], []
        for l_r, l_f, yr, yf, psi in bars:
            joint_yaws.append(float(np.clip(psi, self.yaw_min_rad, self.yaw_max_rad)))
            bar_lengths.append((l_r, l_f))
            bar_yaws.append((float(np.clip(yr, self.rear_yaw_min_rad, self.rear_yaw_max_rad)),
                             float(np.clip(yf, self.front_yaw_min_rad, self.front_yaw_max_rad))))
        trail_arcs = [0.25 * n for n in range(int((arcs[-1] + 0.5 * spacing) / 0.25) + 1)]
        points = lv.level4_points(poses, p_piv, bars)
        if rigid:                                             # drawn pivot to pivot; the "ball" is the roll joint on that line
            points = []
            for j in range(len(poses) - 1):
                (xa, ya, ta), (xb, yb, tb) = poses[j], poses[j + 1]
                rp = [float(xa - p_piv * np.cos(ta)), float(ya - p_piv * np.sin(ta))]
                fp = [float(xb + p_piv * np.cos(tb)), float(yb + p_piv * np.sin(tb))]
                points.append((rp, [0.5 * (rp[0] + fp[0]), 0.5 * (rp[1] + fp[1])], fp))
        self.last_levels = {"rigid_reach": reach if rigid else None, "kappa": kappas, "poses": poses, "auto_poses": auto, "manual": manual is not None, "measured": measured,
                            "errors": errors, "states": list(states), "wheels": list(wheels), "bars": bars,
                            "bar_points": points, "arcs": arcs,
                            "trail": trail_pts if trail_pts is not None else lv.level2_poses(kappa_at, trail_arcs, du=0.25)}
        self.last_follow_states = states
        self.last_joint_yaws = list(joint_yaws)
        self.last_bar_lengths = list(bar_lengths)
        self.last_bar_yaws = list(bar_yaws)
        return wheels, joint_yaws, bar_lengths

    def get_telemetry(self) -> dict[str, float]:
        metrics: dict[str, float] = super().get_telemetry()
        for idx, (r_cmd, f_cmd) in enumerate(self.last_bar_lengths, start=1):
            metrics[f"joint{idx}/rear_bar_cmd_m"] = round(float(r_cmd), 4)
            metrics[f"joint{idx}/front_bar_cmd_m"] = round(float(f_cmd), 4)
        lev = getattr(self, "last_levels", None)
        if self.cfg.control_levels and lev:
            for i, (k, (x, y, th)) in enumerate(zip(lev["kappa"], lev["poses"]), start=1):
                metrics[f"trailer{i}/L1_kappa_des"] = round(float(k), 4)
                metrics[f"trailer{i}/L2_x_des_m"] = round(float(x), 3)
                metrics[f"trailer{i}/L2_y_des_m"] = round(float(y), 3)
                metrics[f"trailer{i}/L2_hdg_des_deg"] = round(float(np.degrees(th)), 2)
        return metrics
